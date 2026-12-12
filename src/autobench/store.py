"""Content-addressed artifacts and optimistic, immutable project revisions."""
from __future__ import annotations
import copy, json, re, time, uuid
from pathlib import Path
from .jobs import JobStore, Conflict, atomic_json, canonical, digest

ARTIFACT_TYPES = {'IntentSpec','MeasurementSpec','ResourceQuery','AssetBlueprint','AssetBundle',
 'SceneSpec','SceneInstance','RobotProfile','ProtocolSpec','TaskSpec','ScoreSpec','CheckReport',
 'BindingMap','RunManifest','ChangeRequest','DecisionRecord','ResourceSelection','DerivedOverride'}


def identifier(value):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}',value): raise ValueError('Invalid stable ID')
    return value


class ProjectStore:
    def __init__(self, workspace):
        self.root = Path(workspace).resolve()
        self.jobs = JobStore(self.root)
        with self.jobs.db() as db:
            db.executescript('''CREATE TABLE IF NOT EXISTS snapshots(project TEXT,revision INTEGER,body TEXT,
              PRIMARY KEY(project,revision));
              CREATE TABLE IF NOT EXISTS releases(id TEXT PRIMARY KEY,body TEXT);
              CREATE TABLE IF NOT EXISTS applications(job_id TEXT PRIMARY KEY,body TEXT);''')

    def read_blob(self, content_hash):
        if not re.fullmatch('[0-9a-f]{64}', content_hash): raise ValueError('Invalid content hash')
        body = json.loads((self.root/'objects'/content_hash).read_text())
        if digest(body) != content_hash: raise ValueError('Corrupt content-addressed object')
        return body

    def put_blob(self, body):
        h = digest(body)
        path = self.root/'objects'/h
        if not path.exists(): atomic_json(path,body)
        return h

    def get(self, project, revision=None):
        identifier(project)
        with self.jobs.db() as db:
            row = db.execute('SELECT body FROM snapshots WHERE project=? '+
                ('ORDER BY revision DESC LIMIT 1' if revision is None else 'AND revision=?'),
                (project,) if revision is None else (project,revision)).fetchone()
        if not row: raise KeyError(project)
        return json.loads(row[0])

    def create(self, project, raw_input):
        identifier(project)
        snapshot = {'id':project,'revision':0,'schema_version':'1','artifacts':{},'raw_input':raw_input,
                    'created_at':time.time(),'parent':None,'locks':{},'evidence':{},'build_dag':{},'history':[]}
        with self.jobs.db() as db:
            if db.execute('SELECT 1 FROM snapshots WHERE project=?',(project,)).fetchone(): raise Conflict('Project exists')
            db.execute('INSERT INTO snapshots VALUES(?,?,?)',(project,0,canonical(snapshot)))
            db.execute('INSERT OR IGNORE INTO projects VALUES(?,?)',(project,0))
        atomic_json(self.root/'projects'/project/'revisions'/'0.json',snapshot)
        return snapshot

    def impact(self, project, changes, revision=None):
        snap = self.get(project,revision)
        affected = set(changes)
        while True:
            extra = {a for a,refs in snap['build_dag'].items() if any(r['id'] in affected for r in refs)}
            if extra <= affected: break
            affected |= extra
        reports = {k:'stale' for k,v in snap['evidence'].items() if any(r['id'] in affected for r in v['inputs'])}
        return {'changed':sorted(changes),'affected':sorted(affected),'evidence':reports,
                'actions':{a:('rebuild' if a not in changes else 'validate') for a in sorted(affected)}}

    def commit(self, project, base_revision, artifacts, producer, locks=None, reason='', unknown_impact=False, receipt_id=None, dry_run=False):
        snap = self.get(project,base_revision)
        # Joint scene/task edits may refer to other outputs of this same commit.
        # Resolve those IDs to exact candidate versions in dependency order.
        artifacts=copy.deepcopy(artifacts)
        by_id={a['id']:a for a in artifacts}
        if len(by_id)!=len(artifacts):raise ValueError('Duplicate artifact ID in one change')
        ordered=[];visited=set()
        def order(aid,stack):
            if aid in stack:raise ValueError('Build DAG cycle')
            if aid in visited:return
            art=by_id[aid]
            if 'input_ids' in art:
                if art.get('inputs'):raise ValueError('Use exact inputs or candidate input_ids, not both')
                if not isinstance(art['input_ids'],list) or any(not isinstance(x,str) for x in art['input_ids']):
                    raise ValueError('Candidate input_ids must be artifact IDs')
            for dep in art.get('input_ids',[r['id'] for r in art.get('inputs',[])]):
                if dep in by_id:order(dep,stack|{aid})
            visited.add(aid);ordered.append(art)
        for aid in by_id:order(aid,set())
        artifacts=ordered
        candidate = copy.deepcopy(snap)
        candidate.update(revision=base_revision+1,parent=base_revision,created_at=time.time())
        candidate_id = uuid.uuid4().hex
        try:
            for art in artifacts:
                if 'input_ids' in art:
                    refs=[]
                    for aid in art.pop('input_ids'):
                        source=candidate['artifacts'].get(aid)
                        if source is None:raise Conflict('Missing candidate input: '+aid)
                        refs.append({k:source[k] for k in ('id','version','content_hash')})
                    art['inputs']=refs
                identifier(art['id'])
                if art['type'] not in ARTIFACT_TYPES: raise ValueError('Unknown artifact type')
                if art['type'] in {'CheckReport','RunManifest'} and producer.get('kind') != 'tool':
                    raise ValueError('Evidence artifacts require tool producer')
                if art['id'] in snap['locks'] and digest(art['content']) != snap['locks'][art['id']]:
                    raise Conflict('Locked artifact changed: '+art['id'])
                prev = snap['artifacts'].get(art['id'])
                if (producer.get('kind')=='model' and prev and prev.get('producer',{}).get('kind')=='tool'
                        and prev['type'] in {'AssetBundle','SceneInstance','BindingMap','CheckReport','RunManifest'}):
                    if digest(art['content'])!=prev['content_hash'] or art.get('inputs',[])!=prev['inputs']:
                        raise Conflict('Model cannot overwrite verified tool output; request a build/rebind tool: '+art['id'])
                content_hash = self.put_blob(art['content'])
                version = prev['version'] if prev and prev['content_hash']==content_hash and prev['inputs']==art.get('inputs',[]) else (prev['version']+1 if prev else 1)
                inputs = art.get('inputs',[])
                for ref in inputs:
                    source = candidate['artifacts'].get(ref['id'])
                    if not source or source['content_hash'] != ref['content_hash'] or source['version'] != ref['version']:
                        raise Conflict('Missing or mismatched exact input reference')
                candidate['artifacts'][art['id']] = dict(id=art['id'],type=art['type'],version=version,
                    schema_version='1',content_hash=content_hash,inputs=inputs,producer=producer,evidence_refs=art.get('evidence_refs',[]))
                candidate['build_dag'][art['id']] = inputs
            # Detect a true build dependency cycle; task event graphs are separate content.
            def visit(node, stack, seen):
                if node in stack: raise ValueError('Build DAG cycle')
                if node in seen: return
                for dep in candidate['build_dag'].get(node,[]): visit(dep['id'],stack|{node},seen)
                seen.add(node)
            seen=set()
            for node in candidate['build_dag']: visit(node,set(),seen)
            changes = [a['id'] for a in artifacts if snap['artifacts'].get(a['id'],{}).get('version')!=candidate['artifacts'][a['id']]['version']]
            submitted={a['id'] for a in artifacts}
            impact = self.impact(project,changes,base_revision)
            from .changes import classify
            impact['change_details']={a['id']:classify(a['type'],self.read_blob(snap['artifacts'][a['id']]['content_hash']) if a['id'] in snap['artifacts'] else {},a['content']) for a in artifacts if a['id'] in changes}
            for aid in impact['affected']:
                kind=candidate['artifacts'].get(aid,{}).get('type')
                impact['actions'][aid]='revalidate_evidence' if kind in ('CheckReport','RunManifest') else 'rebind_and_check' if aid not in changes else 'validate'
            impact['geometry_rebuild_required']=any(d['category']=='geometry_binding' for d in impact['change_details'].values())
            for key,val in candidate['evidence'].items():
                if unknown_impact or key in impact['evidence']: val['freshness']='stale'
            if unknown_impact:
                for aid,a in candidate['artifacts'].items():
                    if a['type'] in {'CheckReport','RunManifest'} or (a['inputs'] and aid not in changes):a['freshness']='stale'
            for aid in impact['affected']:
                if aid in candidate['artifacts']: candidate['artifacts'][aid]['freshness']='current' if aid in submitted else 'stale'
            if locks:
                for aid in locks:
                    if aid not in candidate['artifacts']:raise ValueError('Lock must name an existing or submitted artifact ID: '+str(aid))
                    candidate['locks'][aid]=candidate['artifacts'][aid]['content_hash']
            for art in artifacts:
                if art['type']=='CheckReport':
                    candidate['evidence'][art['id']]={'outcome':art['content'].get('outcome','inconclusive'),
                        'inputs':art.get('inputs',[]),'freshness':'current','producer':producer}
            candidate['history'].append({'reason':reason,'changes':changes,'impact':impact,'unknown_impact':unknown_impact,'producer':producer})
            if dry_run:return candidate
            with self.jobs.db() as db:
                current=db.execute('SELECT MAX(revision) FROM snapshots WHERE project=?',(project,)).fetchone()[0]
                if current!=base_revision: raise Conflict('Concurrent project revision advanced')
                db.execute('INSERT INTO snapshots VALUES(?,?,?)',(project,candidate['revision'],canonical(candidate)))
                db.execute('UPDATE projects SET revision=? WHERE id=?',(candidate['revision'],project))
                if receipt_id:db.execute('INSERT INTO applications VALUES(?,?)',(receipt_id,canonical(candidate)))
        except Exception as exc:
            atomic_json(self.root/'projects'/project/'failed_candidates'/f'{candidate_id}.json',{'candidate':candidate,'error':str(exc)})
            raise
        atomic_json(self.root/'projects'/project/'revisions'/f'{candidate["revision"]}.json',candidate)
        return candidate

    def restore(self, project, revision):
        old,current=self.get(project,revision),self.get(project)
        for aid,h in current['locks'].items():
            if old['artifacts'].get(aid,{}).get('content_hash')!=h:raise Conflict('Restore would alter locked artifact '+aid)
        restored=copy.deepcopy(old)
        restored.update(revision=current['revision']+1,parent=current['revision'],created_at=time.time(),locks=current['locks'])
        # Rebind exact restored content to newly versioned artifact identities.
        for aid,a in restored['artifacts'].items():
            now=current['artifacts'].get(aid)
            a['version']=(now['version'] if now['content_hash']==a['content_hash'] else now['version']+1) if now else a['version']
            if a['type'] in {'CheckReport','RunManifest'} or a['inputs']:a['freshness']='stale'
        for aid,a in restored['artifacts'].items():
            a['inputs']=[{k:restored['artifacts'][r['id']][k] for k in ('id','version','content_hash')} for r in a['inputs']]
            restored['build_dag'][aid]=a['inputs']
        for report in restored['evidence'].values():report['freshness']='stale'
        restored['history']=current['history']+[{'reason':'restore','from_revision':revision,'revalidation_required':True}]
        with self.jobs.db() as db:
            actual=db.execute('SELECT MAX(revision) FROM snapshots WHERE project=?',(project,)).fetchone()[0]
            if actual!=current['revision']:raise Conflict('Concurrent restore')
            db.execute('INSERT INTO snapshots VALUES(?,?,?)',(project,restored['revision'],canonical(restored)))
            db.execute('UPDATE projects SET revision=? WHERE id=?',(restored['revision'],project))
        atomic_json(self.root/'projects'/project/'revisions'/f'{restored["revision"]}.json',restored)
        return restored

    def register_override(self, project, source_id, path):
        import hashlib,shutil
        snap=self.get(project);source=snap['artifacts'][source_id];path=Path(path).resolve()
        if not path.is_file():raise FileNotFoundError(path)
        h=hashlib.sha256(path.read_bytes()).hexdigest()
        target=self.root/'overrides'/(h+path.suffix);target.parent.mkdir(exist_ok=True)
        if not target.exists():shutil.copy2(path,target)
        return self.commit(project,snap['revision'],[{'id':'override.'+source_id,'type':'DerivedOverride',
          'content':{'source_id':source_id,'file':str(target),'sha256':h,'state':'requires_rebind_and_revalidation',
                     'rebuild_policy':'Preserve immutable override; explicit model/user decision to consume or backport before recompilation.'},
          'inputs':[{k:source[k] for k in ('id','version','content_hash')}]}],{'kind':'user'},reason='Explicit derived-file override',unknown_impact=True)

    def publish(self, project, *, explicit=False, test_release=False):
        if not explicit: raise PermissionError('Publishing requires an explicit user action')
        snap=self.get(project)
        stale=[k for k,v in snap['artifacts'].items() if v.get('freshness')=='stale']
        if stale: raise Conflict('Stale artifacts cannot be frozen: '+','.join(stale))
        if any(v.get('freshness')!='current' for v in snap['evidence'].values()):
            raise Conflict('Stale evidence requires revalidation before freezing')
        if not test_release:
            checks=[self.read_blob(a['content_hash']) for a in snap['artifacts'].values() if a['type']=='CheckReport']
            import yaml
            policy=yaml.safe_load((Path(__file__).resolve().parents[2]/'configs/release_policy.yaml').read_text())
            available={a['type'] for a in snap['artifacts'].values()}
            if set(policy['required_artifact_types'])-available:raise Conflict('Required release artifacts missing')
            required=set(policy['required_check_scopes'])
            if any(c.get('scope') in required and c.get('outcome')!='pass' for c in checks):raise Conflict('Required validation has a failing or inconclusive current report')
            passing={c.get('scope') for c in checks if c.get('outcome')=='pass'}
            if required-passing:raise Conflict('Required current validation scopes missing or not passing')
            coverage={'AssetBundle':'asset_physics','SceneInstance':'scene_physics','ScoreSpec':'scoring_contract','ProtocolSpec':'protocol_contract'}
            for artifact in snap['artifacts'].values():
                if artifact['type'] not in coverage:continue
                relevant=[a for a in snap['artifacts'].values() if a['type']=='CheckReport' and self.read_blob(a['content_hash']).get('scope')==coverage[artifact['type']]]
                if not any(any(all(ref.get(k)==artifact[k] for k in ('id','version','content_hash')) for ref in a['inputs']) for a in relevant):
                    raise Conflict('Missing object-specific current validation: '+artifact['id'])
        rid=project+'-r'+str(snap['revision'])+'-'+uuid.uuid4().hex[:8]
        manifest={'id':rid,'type':'ReleaseManifest','schema_version':'1','snapshot':snap,
                  'snapshot_hash':digest(snap),'test_release':test_release,'policy':{'version':'test_release'} if test_release else policy,'created_at':time.time()}
        with self.jobs.db() as db: db.execute('INSERT INTO releases VALUES(?,?)',(rid,canonical(manifest)))
        atomic_json(self.root/'releases'/f'{rid}.json',manifest)
        return manifest

    def export(self, release_id, destination):
        with self.jobs.db() as db:
            row=db.execute('SELECT body FROM releases WHERE id=?',(release_id,)).fetchone()
        if not row: raise KeyError(release_id)
        manifest=json.loads(row[0])
        dest=Path(destination)
        dest.mkdir(parents=True,exist_ok=False)
        # Reject unresolved host paths rather than producing a false portable claim.
        def check(value):
            if isinstance(value,str) and (value.startswith('/') and not value.startswith('/World')):
                raise ValueError('Unresolved machine path in portable artifact: '+value)
            if isinstance(value,dict):
                for v in value.values(): check(v)
            elif isinstance(value,list):
                for v in value: check(v)
        check(manifest)
        for a in manifest['snapshot']['artifacts'].values():
            data=self.read_blob(a['content_hash']); check(data)
            atomic_json(dest/'objects'/a['content_hash'],data)
        atomic_json(dest/'release.json',manifest)
        return {'path':str(dest),'snapshot_hash':manifest['snapshot_hash'],'scope':'specification bundle; external runtime dependencies required'}
