"""Durable orchestration of native generation and verified artifact import.

This module never answers a model job or invents scene geometry. Background
advance only starts/polls native tools; semantic selection remains an explicit
frozen plan. Import is a transactional ProjectStore change, not robot acceptance.
"""
from __future__ import annotations
import copy
import fcntl
import hashlib
import json
import math
import time
from pathlib import Path
from jsonschema import validate
from .jobs import Conflict,atomic_json,digest
from .store import ProjectStore,identifier
from .providers.artisan_media import DESIGN_SOURCE_SCHEMA

ID={'type':'string','pattern':'^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$'}
REFERENCE_MEDIA_SCHEMA={'type':'array','maxItems':8,'items':{'type':'object','additionalProperties':False,
    'required':['sha256'],'properties':{'sha256':{'type':'string','pattern':'^[0-9a-f]{64}$'}}}}
QUERY_KEYS={'joint_types','operation_intents','dimensions_m_min','dimensions_m_max',
            'requires_cavity','requires_support_surface','providers','asset_ids','limit'}
RESOURCE_QUERY_SCHEMA={'type':'object','additionalProperties':False,'properties':{
    'joint_types':{'type':'array','items':{'enum':['revolute','continuous','prismatic','fixed','floating','planar','spherical']},
                   'description':'Canonical mechanical types read from source URDF. Semantic categories such as door are not joint types.'},
    'operation_intents':{'type':'array','items':{'type':'string'},'description':'Operation task_intent values in resource metadata; unknown intent does not match.'},
    'dimensions_m_min':{'type':'array','items':{'type':'number','minimum':0},'minItems':3,'maxItems':3},
    'dimensions_m_max':{'type':'array','items':{'type':'number','minimum':0},'minItems':3,'maxItems':3},
    'requires_cavity':{'type':'boolean'},'requires_support_surface':{'type':'boolean'},
    'limit':{'type':'integer','minimum':1,'maximum':20,'description':'Public candidate-summary limit; default 8. Internal build selection retains full matching candidates.'},
    'providers':{'type':'array','items':{'type':'string'},'description':'Provider names such as humaforge, artisan or robolab.'},
    'asset_ids':{'type':'array','items':{'type':'string'},'description':'Exact IDs returned by a preceding search. Send {} to inspect all candidates.'}}}
BUILD_PLAN_SCHEMA={'type':'object','additionalProperties':False,'required':['requirements','assets','scene'],
 'properties':{
  'requirements':{'type':'object'},
  'stop_after':{'enum':['blueprint','assets','scene']},
  'unused_reference_media':{'type':'array','items':{'type':'object','additionalProperties':False,
      'required':['sha256','reason'],'properties':{'sha256':{'type':'string','pattern':'^[0-9a-f]{64}$'},
          'reason':{'type':'string','minLength':10}}},'description':'Explicitly explain user images that do not constrain generated asset appearance; never silently omit relevant references.'},
  'assets':{'type':'array','minItems':0,'maxItems':16,'items':{'type':'object','additionalProperties':False,
   'required':['id','strategy','request','resource_query'],'properties':{
    'id':ID,'label':{'type':'string','minLength':1,'maxLength':80},'strategy':{'enum':['generate','reuse','search']},'request':{'type':'string','minLength':20},
    'resource_query':RESOURCE_QUERY_SCHEMA,'artifact_id':{'type':'string'},'resource_id':{'type':'string'},
    'reference_media':REFERENCE_MEDIA_SCHEMA,'design_source':DESIGN_SOURCE_SCHEMA,
    'validation_contract':{'enum':['static-rigid.v1'],'description':'For a single rigid body such as a nonfolding table or carried rigid prop: no artificial articulation; applicable physics/QA still required.'}}}},
  'scene':{'type':'object','additionalProperties':False,'required':['strategy'],
   'properties':{'strategy':{'enum':['generate','reuse']},'prompt':{'type':'string','minLength':20},
    'artifact_id':{'type':'string'},'resource_id':{'type':'string'},'translation':{'type':'array','items':{'type':'number'},'minItems':3,'maxItems':3}}}}}


def file_hash(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def ref(artifact):return {k:artifact[k] for k in ('id','version','content_hash')}


def validate_reference_coverage(plan,media):
    """Require an explicit use/omission decision for every conversation image."""
    expected={m['sha256'] for m in media}
    selected={m['sha256'] for a in plan['assets'] for m in a.get('reference_media',[])}
    omitted={m['sha256'] for m in plan.get('unused_reference_media',[])}
    if selected&omitted:raise ValueError('An image cannot be both used and declared unused')
    if (selected|omitted)-expected:raise ValueError('Build references must come from this frozen conversation')
    missing=expected-selected-omitted
    if missing:raise ValueError('User reference images were not assigned: '+', '.join(sorted(missing))+'. Assign relevant images to assets[].reference_media, or record a specific unused_reference_media reason. This is an engineering mapping, not a new user question.')


def _matches(row,query):
    if query.get('providers') and row['provider'] not in query['providers']:return False
    if query.get('asset_ids') and row['id'] not in query['asset_ids']:return False
    if query.get('requires_cavity') and row.get('cavity') is not True:return False
    if query.get('requires_support_surface') and not row.get('support_surfaces'):return False
    kinds={j.get('type') for j in row.get('joints',[])}
    if query.get('joint_types') and not kinds.intersection(query['joint_types']):return False
    operations={op.get('task_intent') for op in row.get('operations',[]) if isinstance(op,dict)}
    if query.get('operation_intents') and not operations.intersection(query['operation_intents']):return False
    for bound,minimum in [('dimensions_m_min',True),('dimensions_m_max',False)]:
        if bound in query:
            dims=row.get('dimensions_m')
            if dims is None:return False
            if any(x<y if minimum else x>y for x,y in zip(dims,query[bound])):return False
    return True


def search_resources(workspace,paths,query):
    from .registry import ResourceRegistry
    validate(query,RESOURCE_QUERY_SCHEMA)
    if set(query)-QUERY_KEYS:raise ValueError('Unsupported resource-query constraints')
    for key in ('dimensions_m_min','dimensions_m_max'):
        if key in query and (len(query[key])!=3 or any(type(v) not in (int,float) or not math.isfinite(v) or v<0 for v in query[key])):
            raise ValueError('Dimension bounds require three finite nonnegative values')
    diagnostics=[]
    try:
        import xml.etree.ElementTree as ET
        rows=[]
        for original in ResourceRegistry(paths,workspace).inventory():
            row=copy.deepcopy(original);types={}
            urdf=row.get('provenance',{}).get('urdf')
            if urdf and paths.get('artisan'):
                source=Path(paths['artisan'])/urdf
                if source.is_file():types={j.attrib['name']:j.attrib['type'] for j in ET.parse(source).getroot().findall('joint')}
            for joint in row.get('joints',[]):
                name=joint.get('name',joint.get('source_joint'));original_type=joint.get('type')
                if name in types:joint['type']=types[name]
                elif original_type=='hinge':joint['type']='continuous' if joint.get('limited') is False else 'revolute'
                elif original_type=='slide':joint['type']='prismatic'
                if original_type and original_type!=joint.get('type'):joint['source_joint_type']=original_type
                # A semantic category never fills a missing mechanical type.
            if _matches(row,query):rows.append(row)
    except (FileNotFoundError,KeyError) as exc:
        rows=[];diagnostics.append({'source':'legacy_inventory','error':str(exc)})
    store=ProjectStore(workspace)
    with store.jobs.db() as db:projects=[r[0] for r in db.execute('SELECT DISTINCT project FROM snapshots')]
    for project in projects:
        snapshot=store.get(project)
        for aid,entry in snapshot['artifacts'].items():
            if entry['type']!='AssetBundle' or entry.get('freshness')=='stale':continue
            content=store.read_blob(entry['content_hash']);source=content.get('source',{})
            inventory_content=content
            if not source and content.get('runtime_asset',{}).get('source_exports'):
                from .providers.artisan_assets import normalize
                runtime=content['runtime_asset'];urdf=Path(runtime['source_exports'])/'object.urdf'
                if not urdf.is_file() or file_hash(urdf)!=runtime.get('source_urdf_sha256'):continue
                inventory_content=normalize(urdf,aid,urdf.parent/'manipulation.json' if (urdf.parent/'manipulation.json').is_file() else None)
                source=inventory_content['source']
            path=source.get('path')
            if not path or not Path(path).is_file() or file_hash(path)!=source.get('sha256'):continue
            operations=inventory_content.get('operations') or {}
            row={'id':f'project:{project}:{aid}','provider':content.get('provider','artisan'),
                 'source':path,'source_hash':source['sha256'],'manifest_hash_matches':True,
                 'joints':inventory_content.get('joints',[]),'runtime_asset':content.get('runtime_asset'),'operations':operations.get('operations',[]) if isinstance(operations,dict) else operations,
                 'dimensions_m':content.get('dimensions_m'),'cavity':content.get('cavity'),
                 'support_surfaces':content.get('support_surfaces'),'unknown_fields':content.get('unknown',[]),
                 'provenance':{'project':project,'artifact_id':aid,'artifact_ref':ref(entry)},
                 'verification_scope':'Exact imported source identity only; new robot task requires checks'}
            if _matches(row,query):rows.append(row)
    # Accepted native assets at an explicit user checkpoint are reusable even
    # before the surrounding scene has been generated/imported.
    for path in (Path(workspace)/'builds').glob('*/build.json'):
        build=json.loads(path.read_text())
        for aid,state in build.get('assets',{}).items():
            if state.get('state')!='ready':continue
            content=state['result']['content'];source=content.get('source',{})
            if not source.get('path') or not Path(source['path']).is_file() or file_hash(source['path'])!=source.get('sha256'):continue
            operations=content.get('operations') or {}
            row={'id':f"build:{build['build_id']}:{aid}",'provider':content.get('provider','artisan'),
                 'source':source['path'],'source_hash':source['sha256'],'manifest_hash_matches':True,
                 'joints':content.get('joints',[]),'operations':operations.get('operations',[]) if isinstance(operations,dict) else operations,
                 'dimensions_m':content.get('dimensions_m'),'cavity':content.get('cavity'),'support_surfaces':content.get('support_surfaces'),
                 'provenance':{'build_id':build['build_id'],'asset_id':aid,'content_hash':digest(content)},
                 'verification_scope':'Ready native asset at a build checkpoint; no new task or scene acceptance'}
            if _matches(row,query):rows.append(row)
    return {'query':query,'matches':rows,'diagnostics':diagnostics,'unknown_fields_policy':'Unknown never satisfies a hard constraint'}


def resource_search_summary(workspace,paths,query):
    return _search_summary(search_resources(workspace,paths,query))


def _search_summary(result):
    query=result['query'];limit=query.get('limit',8);summaries=[]
    for row in result['matches'][:limit]:
        summary={k:row.get(k) for k in ('id','provider','source','source_hash','manifest_hash_matches','source_available',
                'dimensions_m','cavity','support_surfaces','unknown_fields','verification_scope','runtime_asset') if k in row}
        joints=row.get('joints',[]);operations=row.get('operations',[])
        summary.update(joint_count=len(joints),joint_types=sorted({j['type'] for j in joints if j.get('type')}),
            joints=[{k:j[k] for k in ('name','source_joint','type','category') if k in j} for j in joints[:8]],
            operation_intents=sorted({op['task_intent'] for op in operations if isinstance(op,dict) and op.get('task_intent')}),
            inspect_tool={'name':'resources.inspect','arguments':{'resource_id':row['id']}})
        summaries.append(summary)
    return {'query':query,'matches':summaries,'total':len(result['matches']),'limit':limit,
            'truncated':len(result['matches'])>limit,'diagnostics':result['diagnostics'],
            'unknown_fields_policy':result['unknown_fields_policy'],
            'detail_policy':'Compact discovery only; call resources.inspect on a selected ID for its complete frozen source contract.'}


def inspect_resource(workspace,paths,resource_id):
    matches=search_resources(workspace,paths,{'asset_ids':[resource_id]})['matches']
    if len(matches)!=1:raise ValueError('Resource ID is missing or ambiguous: '+resource_id)
    return {'resource':matches[0],'source_contract_digest':digest(matches[0])}


class BuildPipeline:
    def __init__(self,workspace,paths):
        self.workspace=Path(workspace).resolve();self.paths=paths;self.store=ProjectStore(workspace)
        self.runs=self.workspace/'builds';self.runs.mkdir(parents=True,exist_ok=True)
        from .providers.artisan_tools import ArtisanTools
        from .providers.scenesmith_tools import SceneSmithTools
        self.artisan=ArtisanTools(workspace,paths) if paths.get('artisan') else None
        self.scenesmith=SceneSmithTools(workspace,paths) if paths.get('scenesmith') else None

    def _directory(self,build_id):
        if len(build_id)!=64 or any(c not in '0123456789abcdef' for c in build_id):raise ValueError('Invalid build id')
        return self.runs/build_id

    def _load(self,args,context):
        directory=self._directory(args['build_id']);record=json.loads((directory/'build.json').read_text())
        if record['project']!=context['project'] or record['budget_group']!=context['budget_group']:
            raise Conflict('Build belongs to another project or budget group')
        snapshot=self.store.get(context['project'])
        if snapshot['revision']!=context['revision']:raise Conflict('Stale build-tool caller')
        if not record.get('import_receipt_id'):
            receipt='build-import:'+record['build_id']
            with self.store.jobs.db() as db:committed=db.execute('SELECT body FROM applications WHERE job_id=?',(receipt,)).fetchone()
            if committed:
                saved=json.loads(committed[0]);record.update(state='imported',import_receipt_id=receipt,
                    imported_revision=saved['revision'],imported_snapshot_hash=digest(saved))
        if not record.get('import_receipt_id'):
            for dependency in record['inputs']:
                current=snapshot['artifacts'].get(dependency['id'])
                if not current or ref(current)!=dependency:raise Conflict('Build input changed; retain old outputs and start a new plan')
        return directory,record,snapshot

    def _native_context(self,record,scene=False):
        # Native model subjobs do not become stale when unrelated task artifacts
        # are added to the parent project while generation is waiting.
        return {'project':f"build.{record['project']}.{record['build_id'][:16]}" if scene else record['project'],
                'revision':record['origin_revision'],'budget_group':record['budget_group'],'workspace':str(self.workspace)}

    def start(self,args,context):
        plan=copy.deepcopy(args['plan']);validate(plan,BUILD_PLAN_SCHEMA)
        if len({a['id'] for a in plan['assets']})!=len(plan['assets']):raise ValueError('Duplicate asset IDs')
        for asset in plan['assets']:
            identifier('asset.'+asset['id'])
            if asset['strategy']=='reuse' and bool(asset.get('artifact_id'))==bool(asset.get('resource_id')):
                raise ValueError('Reuse requires exactly one artifact_id or resource_id')
        scene=plan['scene']
        if scene['strategy']=='reuse' and bool(scene.get('artifact_id'))==bool(scene.get('resource_id')):raise ValueError('Scene reuse requires exactly one artifact_id or resource_id')
        if scene['strategy']=='generate' and not scene.get('prompt'):raise ValueError('Native scene generation requires its explicit prompt')
        snapshot=self.store.get(context['project'])
        if snapshot['revision']!=context['revision']:raise Conflict('Stale build plan')
        selected={part['artifact_id'] for part in [*plan['assets'],scene] if part.get('artifact_id')}
        for asset in plan['assets']:
            source=asset.get('design_source')
            if source:
                previous=json.loads((self._directory(source['build_id'])/'build.json').read_text())['assets'][source['asset_id']]['result']['content']
                selected.update(aid for aid,a in snapshot['artifacts'].items() if a['type']=='AssetBundle' and self.store.read_blob(a['content_hash']).get('source')==previous.get('source'))
        frozen={'project':context['project'],'origin_revision':context['revision'],
                'budget_group':context['budget_group'],'plan':plan,'inputs':[ref(snapshot['artifacts'][aid]) for aid in sorted(selected)],
                'dependency_contract':'explicit-plan-inputs.v1','source_snapshot_hash':digest(snapshot)}
        build_id=digest(frozen)
        for path in self.runs.glob('*/build.json'):
            old=json.loads(path.read_text())
            reuses_checkpoint=old['state']=='awaiting_user' and all(a['strategy']=='reuse' and a.get('resource_id','').startswith('build:'+old['build_id']+':') for a in plan['assets'])
            if old['project']==context['project'] and old['origin_revision']==context['revision'] and old['build_id']!=build_id and not old.get('import_receipt_id') and not reuses_checkpoint:
                raise Conflict('This frozen revision already has build '+old['build_id']+'. Inspect/resume that build; a changed design requires a confirmed new project revision. Do not regenerate assets to bypass a failed gate.')
        directory=self._directory(build_id);directory.mkdir(exist_ok=True)
        with (directory/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            if not (directory/'build.json').exists():
                record={**frozen,'build_id':build_id,'created_at':time.time(),'state':'planned','assets':{},'scene':{},'events':[]}
                for asset in plan['assets']:
                    search=search_resources(self.workspace,self.paths,asset['resource_query'])
                    record['assets'][asset['id']]={'state':'planned','search':search}
                atomic_json(directory/'build.json',record)
        current=json.loads((directory/'build.json').read_text())
        for old_path in self.runs.glob('*/build.json'):
            if old_path.parent==directory:continue
            with (old_path.parent/'lock').open('a') as old_lock:
                fcntl.flock(old_lock,fcntl.LOCK_EX);old=json.loads(old_path.read_text())
                if old['project']==context['project'] and old['created_at']<current['created_at'] and old['state']=='awaiting_user':
                    old.update(state='superseded',superseded_by=build_id)
                    old.setdefault('events',[]).append({'kind':'confirmed_new_plan_supersedes_paused_build','replacement_build':build_id,'at':time.time()})
                    atomic_json(old_path,old)
        return self.advance({'build_id':build_id},context)

    def _reuse(self,aid,snapshot,kind):
        entry=snapshot['artifacts'][aid]
        if entry['type']!=kind or entry.get('freshness')=='stale':raise Conflict('Selected artifact has wrong type or is stale')
        content=self.store.read_blob(entry['content_hash'])
        if kind=='AssetBundle':
            source=content.get('source',{})
            if not source and content.get('runtime_asset'):
                runtime=content['runtime_asset'];source={'path':str(Path(runtime['source_exports'])/'object.urdf'),'sha256':runtime['source_urdf_sha256']}
            if not source.get('path') or file_hash(source['path'])!=source['sha256']:raise Conflict('Reused asset source changed')
            for resource in content.get('resources',[]):
                if resource.get('sha256'):
                    path=Path(source['path']).parent/resource['uri']
                    if file_hash(path)!=resource['sha256']:raise Conflict('Reused asset mesh changed')
        elif kind=='SceneInstance':
            runtime=content.get('runtime_scene',{});path=runtime.get('room_usd') or content.get('room_usd')
            if not path:raise ValueError('SceneInstance lacks a real room USD; cannot treat an authored placeholder as reusable generation')
            if not Path(path).is_file():raise FileNotFoundError(path)
            expected=runtime.get('room_usd_sha256') or content.get('room_usd_sha256')
            if expected and file_hash(path)!=expected:raise Conflict('Reused scene USD changed')
            for dependency,h in runtime.get('dependency_hashes',{}).items():
                if file_hash(dependency)!=h:raise Conflict('Reused scene dependency changed')
        result={'content':content,'source_artifact':ref(entry),'source_project':snapshot['id'],
                'original_inputs':entry['inputs']}
        if kind=='AssetBundle':
            exports=content.get('source_exports') or content.get('runtime_asset',{}).get('source_exports')
            if exports:
                case=Path(exports).resolve().parent
                if case.is_relative_to(self.workspace) and (case/'acceptance.json').is_file():
                    acceptance=json.loads((case/'acceptance.json').read_text())
                    if acceptance.get('status')=='accepted_asset' and acceptance.get('candidate_id')==content.get('candidate_id',content.get('runtime_asset',{}).get('candidate_id')):
                        result['case']=str(case)
        return result

    def scene_resources(self,args):
        rows=[];diagnostics=[]
        with self.store.jobs.db() as db:projects=[r[0] for r in db.execute('SELECT DISTINCT project FROM snapshots')]
        for project in projects:
            snapshot=self.store.get(project)
            for aid,entry in snapshot['artifacts'].items():
                if entry['type']!='SceneInstance' or entry.get('freshness')=='stale':continue
                try:
                    data=self._reuse(aid,snapshot,'SceneInstance');content=data['content'];runtime=content.get('runtime_scene',{})
                    rows.append({'id':f"scene:{project}:{aid}:{entry['content_hash']}",'project':project,'artifact_id':aid,
                        'source_artifact':ref(entry),'runtime_scene':runtime,'elements':content.get('elements',[]),
                        'scope':'Verified reusable geometry source; old run evidence is not evidence for the new benchmark'})
                except (ValueError,KeyError,OSError,Conflict) as exc:diagnostics.append({'project':project,'artifact_id':aid,'error':str(exc)})
        return {'matches':rows,'diagnostics':diagnostics}

    def _resource(self,asset,state):
        rows=[r for r in state['search']['matches'] if r['id']==asset['resource_id']]
        if len(rows)!=1:raise ValueError('Resource selection is absent or ambiguous under the frozen query')
        row=rows[0];origin=row.get('provenance',{})
        if origin.get('build_id'):
            build=json.loads((self._directory(origin['build_id'])/'build.json').read_text())
            state=build['assets'][origin['asset_id']]
            if state.get('state')!='ready' or digest(state['result']['content'])!=origin['content_hash']:raise Conflict('Source build asset changed after search')
            data=copy.deepcopy(state['result']);data['resource_id']=row['id']
            for path,h in data.get('source_hashes',{}).items():
                if file_hash(path)!=h:raise Conflict('Source build asset files changed')
            return data
        if origin.get('artifact_id'):
            snapshot=self.store.get(origin['project'])
            if ref(snapshot['artifacts'][origin['artifact_id']])!=origin['artifact_ref']:raise Conflict('Resource artifact changed after search')
            return self._reuse(origin['artifact_id'],snapshot,'AssetBundle')
        source=Path(row['source'])
        if row.get('source_hash') and file_hash(source)!=row['source_hash']:raise Conflict('Resource source changed after search')
        if row['provider']=='humaforge':
            from .runtime.scene_build import packaged_asset_content
            return {'content':packaged_asset_content(row,asset['id'],self.paths,self.workspace),'resource_id':row['id']}
        if row['provider']=='artisan' and origin.get('urdf'):
            source=Path(self.paths['artisan'])/origin['urdf']
        if source.suffix=='.urdf':
            from .providers.artisan_assets import normalize
            content=normalize(source,asset['id'])
        else:content={'type':'AssetBundle','id':asset['id'],'provider':row['provider'],
                      'source':{'path':str(source),'sha256':file_hash(source),'format':source.suffix.lstrip('.')},
                      'unknown':['New consumer geometry, collision and task suitability require validation']}
        content['resource_provenance']=row
        return {'content':content,'resource_id':row['id']}

    def _accepted_asset(self,case,asset_id):
        from .providers.artisan_assets import normalize
        case=Path(case);acceptance=json.loads((case/'acceptance.json').read_text())
        if acceptance.get('status')!='accepted_asset':raise ValueError('Native asset has not passed its acceptance gates')
        manifest_path=Path(acceptance['export']['manifest']);manifest=json.loads(manifest_path.read_text())
        if manifest.get('candidate_id')!=acceptance['candidate_id'] or manifest.get('status')!='accepted':raise Conflict('Export is not the accepted native candidate')
        if (case/'model.py').exists() and file_hash(case/'model.py')!=acceptance['model_sha256']:raise Conflict('Accepted model program changed')
        exports=acceptance['export']['exports'];urdf=Path(exports['urdf'])
        candidate=case/'candidate/object.urdf'
        if candidate.exists() and file_hash(candidate)!=file_hash(urdf):raise Conflict('Export differs from the accepted candidate')
        content=normalize(urdf,asset_id,exports.get('manipulation'))
        content.update(provider='artisan',candidate_id=acceptance['candidate_id'],
                       source_exports=str(urdf.parent),native_acceptance=acceptance,
                       export_manifest={'path':str(manifest_path),'sha256':file_hash(manifest_path)},
                       acceptance_scope='Original Artisan asset gates only; backend conversion/binding and robot acceptance remain required')
        result={'content':content,'case':str(case),'source_hashes':{str(urdf):file_hash(urdf),str(manifest_path):file_hash(manifest_path),str(case/'acceptance.json'):file_hash(case/'acceptance.json')}}
        if acceptance.get('authored_metadata'):
            from .providers.artisan_metadata import import_authored_metadata,declared_support_surfaces
            metadata_source=acceptance['authored_metadata']
            authored=import_authored_metadata(metadata_source,acceptance['model_sha256'])
            content['authored_metadata']={'source':metadata_source,'content':authored}
            surfaces=declared_support_surfaces(authored)
            if surfaces:
                content['support_surfaces']=surfaces
                content['support_surfaces_verification']='Source-bound author metadata; physical support and robot reachability require separate checks'
            if authored.get('visual_geometry_dimensions_m') is not None:
                content['dimensions_m']=authored['visual_geometry_dimensions_m']
                content['dimensions_provenance']='Computed visual geometry bounds in source-bound sandbox metadata, not collision/contact evidence'
            result['source_hashes'][metadata_source['path']]=metadata_source['sha256']
        if (case/'validation_contract.json').exists():
            from .providers.artisan_static import load_contract
            contract=load_contract(case)
            source={'path':str(case/'validation_contract.json'),'sha256':file_hash(case/'validation_contract.json'),'version':contract['version']}
            if acceptance.get('validation_contract')!=source:raise Conflict('Accepted static validation contract changed')
            content['validation_contract']=source
            content['acceptance_scope']='Static-rigid.v1 adapter plus unchanged applicable native checks; internal articulation/open-pose N/A; backend conversion/binding and robot acceptance remain required'
            result['source_hashes'][source['path']]=source['sha256']
        for resource in content.get('resources',[]):
            if resource.get('sha256'):result['source_hashes'][str((urdf.parent/resource['uri']).resolve())]=resource['sha256']
        for name in ('model.py','blueprint.json','review_result.json'):
            if (case/name).is_file():result['source_hashes'][str(case/name)]=file_hash(case/name)
        if (case/'blueprint.json').exists():result['blueprint']=json.loads((case/'blueprint.json').read_text())
        return result

    def _accepted_scene(self,output,plan):
        output=Path(output);normalized=output/'normalized'
        for name in ('completed.json','house_layout.json'):
            if not (output/name).is_file():raise FileNotFoundError(output/name)
        marker=json.loads((normalized/'normalization_complete.json').read_text())
        for filename,key in [('SceneInstance.json','scene_instance_sha256'),('room.usda','room_usd_sha256')]:
            if file_hash(normalized/filename)!=marker[key]:raise Conflict('Normalized scene changed after completion')
        spec=json.loads((normalized/'SceneSpec.json').read_text());instance=json.loads((normalized/'SceneInstance.json').read_text())
        if not spec.get('rooms') or not instance.get('elements'):raise ValueError('Native architectural geometry is empty')
        if spec['source_sha256']!=file_hash(output/'house_layout.json'):raise Conflict('Native layout source changed')
        instance['runtime_scene']={'room_usd':str(normalized/'room.usda'),'room_usd_sha256':file_hash(normalized/'room.usda'),
            'room_translation':plan.get('translation',[0,0,0]),'source_layout_sha256':spec['source_sha256']}
        instance['build_scope']='Actual native architectural geometry; interactive-asset placement, backend bindings and physical task checks remain required'
        hashes={str(p):file_hash(p) for p in normalized.rglob('*') if p.is_file()}
        for room in spec['rooms']:
            if room.get('source_sdf'):
                if file_hash(room['source_sdf'])!=room['source_sdf_sha256']:raise Conflict('Native architectural SDF changed')
                hashes[room['source_sdf']]=room['source_sdf_sha256']
        hashes[str(output/'house_layout.json')]=file_hash(output/'house_layout.json')
        instance['runtime_scene']['dependency_hashes']=hashes
        return {'spec':spec,'instance':instance,'bindings':json.loads((normalized/'BindingMap.json').read_text()),
                'source_hashes':hashes,'output_directory':str(output)}

    def _advance(self,directory,record,snapshot,resume=False):
        if record.get('import_receipt_id') or record.get('superseded_by'):return
        if record['state']=='awaiting_user':return
        native_context=self._native_context(record)
        for asset in record['plan']['assets']:
            state=record['assets'][asset['id']]
            if state['state']=='ready':continue
            if state.get('last_error') and not resume and not state.get('native_run_id'):continue
            if resume:state.pop('last_error',None)
            try:
                if asset['strategy']=='search':state['state']='selection_required';continue
                if asset['strategy']=='reuse':
                    state['result']=self._reuse(asset['artifact_id'],snapshot,'AssetBundle') if asset.get('artifact_id') else self._resource(asset,state)
                    state['state']='ready';atomic_json(directory/'build.json',record);continue
                if self.artisan is None:raise ValueError('Artisan provider is not configured')
                run_id='build_'+record['build_id'][:20]+'_'+asset['id'][:24]
                if not state.get('native_run_id'):
                    # Native start is idempotent across the crash before this save.
                    native_args={'run_id':run_id,'request':asset['request']}
                    if self._should_pause(record,'blueprint'):native_args['stop_after']='blueprint'
                    if 'reference_media' in asset:native_args['reference_media']=asset['reference_media']
                    if 'design_source' in asset:native_args['design_source']=asset['design_source']
                    if 'validation_contract' in asset:native_args['validation_contract']=asset['validation_contract']
                    native=self.artisan.start(native_args,native_context)
                    state['native_run_id']=run_id
                else:
                    native=self.artisan.status({'run_id':run_id},native_context)
                    if resume and not native['supervisor_alive'] and native['status']!='accepted_asset':
                        native=self.artisan.resume({'run_id':run_id},native_context)
                state['native_status']=native
                if native.get('diagnostic'):state['last_error']={'type':native['status'],'message':native['diagnostic'],'at':time.time()}
                elif native.get('supervisor_alive') or native['status']=='accepted_asset':state.pop('last_error',None)
                if native['status']=='awaiting_blueprint_review':state['state']='awaiting_blueprint_review'
                elif native['status']=='accepted_asset':
                    state['result']=self._accepted_asset(native['case'],asset['id']);state['state']='ready'
                else:state['state']=('waiting_model' if native['pending_jobs'] else 'running') if native['supervisor_alive'] and not native.get('terminal_model_failure') else 'blocked'
                atomic_json(directory/'build.json',record)
            except Exception as exc:
                state.update(state='blocked',last_error={'type':type(exc).__name__,'message':str(exc),'at':time.time()})
                atomic_json(directory/'build.json',record)
        if self._should_pause(record,'blueprint') and all(s['state'] in ('ready','awaiting_blueprint_review') for s in record['assets'].values()):
            record.update(state='awaiting_user',waiting_after='blueprint');return
        if not all(s['state']=='ready' for s in record['assets'].values()):
            states={s['state'] for s in record['assets'].values()}
            record['state']='assets_pending' if states.intersection({'running','waiting_model','planned'}) else 'blocked' if 'blocked' in states else 'selection_required'
            return
        if self._should_pause(record,'assets'):
            record.update(state='awaiting_user',waiting_after='assets');return
        scene_plan=record['plan']['scene'];scene=record['scene']
        if scene.get('state')!='ready':
            if scene_plan['strategy']=='reuse':
                if scene_plan.get('resource_id'):
                    matches=[r for r in self.scene_resources({})['matches'] if r['id']==scene_plan['resource_id']]
                    if len(matches)!=1:raise Conflict('Reusable scene is missing or changed')
                    row=matches[0];source=self.store.get(row['project'])
                    scene['result']=self._reuse(row['artifact_id'],source,'SceneInstance')
                else:scene['result']=self._reuse(scene_plan['artifact_id'],snapshot,'SceneInstance')
                scene['state']='ready'
            else:
                if self.scenesmith is None:raise ValueError('SceneSmith provider is not configured')
                scene_context=self._native_context(record,scene=True)
                if not scene.get('native_run_id'):
                    metadata={aid:{'source':s['result']['content'].get('source'),'joints':s['result']['content'].get('joints',[])} for aid,s in record['assets'].items()}
                    scene['native_prompt']=scene_plan['prompt']+'\nActual selected/generated asset metadata for layout planning (not a placement or physics success claim):\n'+json.dumps(metadata,ensure_ascii=False)
                    native=self.scenesmith.start({'prompt':scene['native_prompt']},scene_context);scene['native_run_id']=native['run_id']
                else:
                    native=self.scenesmith.status({'run_id':scene['native_run_id']},scene_context)
                    if resume and not native['alive'] and native['state']!='completed':
                        native=self.scenesmith.resume({'run_id':scene['native_run_id']},scene_context)
                scene['native_status']=native
                if native['state']=='completed':
                    scene['result']=self._accepted_scene(native['output_directory'],scene_plan);scene['state']='ready'
                else:scene['state']=('waiting_model' if native.get('model_job',{}).get('state') in ('pending','claimed') else 'running') if native['alive'] and not native.get('terminal_model_failure') else 'blocked'
        record['state']='ready_to_import' if scene.get('state')=='ready' else 'blocked' if scene.get('state')=='blocked' else 'scene_pending'
        if record['state']=='ready_to_import' and self._should_pause(record,'scene'):
            record.update(state='awaiting_user',waiting_after='scene')

    @staticmethod
    def _should_pause(record,checkpoint):
        return (record.get('pause_request',{}).get('effective_checkpoint')==checkpoint or
                (record.get('execution_stop_after',record['plan'].get('stop_after'))==checkpoint and checkpoint not in record.get('acknowledged_stops',[])))

    def pause(self,args,context):
        directory,_,_=self._load(args,context)
        after=args.get('after','assets')
        if after not in ('assets','scene'):raise ValueError('Pause checkpoint must be assets or scene')
        with (directory/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX);directory,record,_=self._load(args,context)
            if record.get('import_receipt_id'):raise Conflict('Imported build has no remaining generation checkpoint')
            previous=record.get('pause_request')
            if previous and previous['requested_checkpoint']==after:return self._view(record)
            effective='scene' if after=='assets' and (record['scene'].get('native_run_id') or record['scene'].get('result')) else after
            event={'kind':'build_pause_requested','build_id':record['build_id'],'requested_checkpoint':after,
                   'effective_checkpoint':effective,'reason':args.get('reason','Explicit user request to review intermediate outputs'),
                   'at':time.time(),'project':context['project'],'revision':context['revision']}
            event['request_id']=digest(event)
            record['pause_request']=event;record.setdefault('events',[]).append(event)
            if (effective=='assets' and all(s['state']=='ready' for s in record['assets'].values())) or (effective=='scene' and record['scene'].get('state')=='ready'):
                record.update(state='awaiting_user',waiting_after=effective)
            record['updated_at']=time.time();atomic_json(directory/'build.json',record)
            with self.store.jobs.db() as db:self.store.jobs._audit(db,'build_pause_requested',event)
            return self._view(record)

    def inspection(self,record):
        """Source-bound intermediates for human review and conversational context."""
        items=[]
        for asset in record['plan']['assets']:
            state=record['assets'][asset['id']];label=asset.get('label') or asset.get('request',asset['id']).split('。')[0][:45]
            root=state.get('native_status',{}).get('case') or state.get('result',{}).get('case')
            if root and (Path(root)/'blueprint.json').is_file():
                path=Path(root)/'blueprint.json';body=json.loads(path.read_text())
                items.append({'asset_id':asset['id'],'label':label,'kind':'blueprint','source':{'path':str(path),'sha256':file_hash(path)},
                    'design_source':{'build_id':record['build_id'],'asset_id':asset['id'],'sha256':file_hash(path)},
                    'dimensions':body.get('target_dimensions'),'parts':body.get('parts',[]),'joints':body.get('joints',[]),
                    'acceptance':body.get('acceptance',[]),'scope':'设计蓝图；不是已生成物体或已通过物理验证。'})
            if state.get('state')=='ready':
                result=state['result'];content=result['content']
                items.append({'asset_id':asset['id'],'label':label,'kind':'asset','source':content.get('source'),
                    'content_hash':digest(content),'dimensions':content.get('dimensions_m'),'joints':content.get('joints',[]),
                    'source_project':result.get('source_project'),'resource_id':result.get('resource_id'),
                    'runtime_asset':content.get('runtime_asset'),'scope':content.get('acceptance_scope','已核对来源的物体；本项目机器人任务尚需实测。')})
            elif root:
                from .selection import candidate_content
                try:content=candidate_content(self.store,record['project'],record['build_id'],asset['id'])
                except (Conflict,OSError,ValueError):continue
                items.append({'asset_id':asset['id'],'label':label,'kind':'candidate','content_hash':digest(content),
                    'scope':content['scope'],'candidate_id':content['candidate_id'],'historical':content['historical']})
        return items

    def _view(self,record):
        pending=[]
        for state in record['assets'].values():pending+=state.get('native_status',{}).get('pending_jobs',[])
        scene_job=record['scene'].get('native_status',{}).get('model_job')
        if scene_job and scene_job['state'] in ('pending','claimed'):pending.append(scene_job)
        media=[];seen=set()
        roots=[('asset',aid,s.get('native_status',{}).get('case') or s.get('result',{}).get('case')) for aid,s in record['assets'].items()]
        roots.append(('scene',None,record['scene'].get('native_status',{}).get('output_directory') or record['scene'].get('result',{}).get('output_directory')))
        for stage,aid,root in roots:
            if not root:continue
            for path in sorted(Path(root).rglob('*')):
                if len(media)>=24:break
                if not path.is_file() or path.suffix.lower() not in {'.png','.jpg','.jpeg','.webp','.mp4'}:continue
                relative=path.relative_to(root)
                if 'textures' in relative.parts or ('material' in str(relative).lower() and 'preview' not in path.name.lower()):continue
                if stage=='scene' and not any(k in str(relative).lower() for k in ('floor_plan','render','preview','diagnostic')):continue
                h=file_hash(path)
                if h in seen:continue
                seen.add(h);media.append({'path':str(path),'sha256':h,'stage':stage,'asset_id':aid,
                    'mime_type':'video/mp4' if path.suffix.lower()=='.mp4' else 'image/jpeg' if path.suffix.lower() in {'.jpg','.jpeg'} else 'image/'+path.suffix[1:].lower()})
        def compact_stage(stage):
            view={k:stage[k] for k in ('state','native_run_id','last_error') if k in stage}
            if 'search' in stage:view['search']=_search_summary(stage['search'])
            if 'native_status' in stage:
                view['native_status']={k:stage['native_status'][k] for k in (
                    'run_id','state','status','supervisor_alive','alive','pending_jobs','model_job',
                    'model_decision','terminal_model_failure','case','output_directory','supervisor_log',
                    'safe_resume','exit_code','timed_out','blueprint_checkpoint') if k in stage['native_status']}
            if 'result' in stage:
                result=stage['result'];content=result.get('content',{})
                view['result']={k:result[k] for k in ('case','output_directory','source_artifact','resource_id') if k in result}
                view['result'].update(content_hash=digest(content) if content else None,
                    source=content.get('source'),candidate_id=content.get('candidate_id'),
                    source_file_count=len(result.get('source_hashes',{})),
                    room_usd=result.get('instance',{}).get('runtime_scene',{}).get('room_usd'))
            return view
        manifest=self._directory(record['build_id'])/'build.json'
        return {'build_id':record['build_id'],'project':record['project'],'origin_revision':record['origin_revision'],
                'state':record['state'],'assets':{aid:compact_stage(stage) for aid,stage in record['assets'].items()},
                'scene':compact_stage(record['scene']),'pending_jobs':pending,
                'full_manifest':{'path':str(manifest),'sha256':file_hash(manifest)},
                'project_revision':record.get('imported_revision'),'snapshot_hash':record.get('imported_snapshot_hash'),
                'import_receipt_id':record.get('import_receipt_id'),'benchmark_success':False,
                'waiting_after':record.get('waiting_after'),'updated_at':record.get('updated_at',record['created_at']),
                'superseded_by':record.get('superseded_by'),'pause_request':record.get('pause_request'),'inspection':self.inspection(record),
                'media':media,'last_error':record.get('last_error'),
                'next_action':'build.import' if record['state']=='ready_to_import' else ('service_pending_native_jobs_or_advance' if pending else 'inspect_build_state'),
                'model_calls_by_advance':0,'physical_task_acceptance':'not asserted by generation/import'}

    def advance(self,args,context):
        directory,_,_=self._load(args,context)
        with (directory/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX);directory,record,snapshot=self._load(args,context)
            if args.get('resume') and record.get('superseded_by'):raise Conflict('A newer confirmed plan superseded this paused build; its outputs remain available for inspection and reuse')
            if args.get('resume'):
                if 'next_stop_after' in args:
                    current=record.get('waiting_after')
                    selected=args['next_stop_after']
                    from .checkpoints import ORDER as order
                    if record['state']!='awaiting_user' or (selected is not None and (selected not in order or order[selected]<=order.get(current,-1))):
                        raise Conflict('请选择尚未完成的下一个检查点。')
                    record['execution_stop_after']=selected
                request=record.pop('pause_request',None)
                checkpoint=record.pop('waiting_after',None)
                if checkpoint:record.setdefault('acknowledged_stops',[]).append(checkpoint)
                if request or checkpoint:
                    event={'kind':'build_pause_acknowledged','build_id':record['build_id'],
                           'request_id':request.get('request_id') if request else None,
                           'checkpoint':checkpoint,'next_stop_after':record.get('execution_stop_after'), 'at':time.time(),'project':context['project'],'revision':context['revision']}
                    record.setdefault('events',[]).append(event)
                    if record['state']=='awaiting_user':record['state']='resuming'
                    with self.store.jobs.db() as db:self.store.jobs._audit(db,'build_pause_acknowledged',event)
            try:self._advance(directory,record,snapshot,resume=args.get('resume',False))
            except Exception as exc:
                record['state']='blocked'
                record['last_error']={'type':type(exc).__name__,'message':str(exc),'at':time.time()}
                atomic_json(directory/'build.json',record);raise
            record['updated_at']=time.time();atomic_json(directory/'build.json',record)
            return self._view(record)

    def status(self,args,context):
        _,record,_=self._load(args,context);return self._view(record)

    def list_views(self,project):
        views=[]
        for path in sorted(self.runs.glob('*/build.json')):
            record=json.loads(path.read_text())
            if record['project']==project:views.append(self._view(record))
        return views

    def import_assets(self,args,context):
        """Accept ready asset checkpoint without manufacturing an unrelated room."""
        directory,record,snapshot=self._load(args,context)
        with (directory/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            directory,record,snapshot=self._load(args,context)
            receipt='build-assets-import:'+record['build_id']
            with self.store.jobs.db() as db:
                old=db.execute('SELECT body FROM applications WHERE job_id=?',(receipt,)).fetchone()
            if old:return {'state':'assets_imported','revision':json.loads(old[0])['revision'],'reused':True}
            if not all(s.get('state')=='ready' for s in record['assets'].values()):
                raise Conflict('All assets must pass their native checks before checkpoint acceptance')
            artifacts=[]
            for aid,state in record['assets'].items():
                data=state['result']
                for path,h in data.get('source_hashes',{}).items():
                    if file_hash(path)!=h:raise Conflict('Generated source changed before import: '+path)
                source=data['content'].get('source')
                if source and file_hash(source['path'])!=source['sha256']:raise Conflict('Asset source changed')
                content=copy.deepcopy(data['content'])
                plan_asset=next(a for a in record['plan']['assets'] if a['id']==aid)
                asset_inputs=[]
                if data.get('source_artifact') and data.get('source_project')==record['project']:asset_inputs=[data['source_artifact']]
                if plan_asset.get('design_source'):
                    source=plan_asset['design_source'];prior=json.loads((self._directory(source['build_id'])/'build.json').read_text())['assets'][source['asset_id']]['result']['content']
                    original=next((ref(a) for a in snapshot['artifacts'].values() if a['type']=='AssetBundle' and self.store.read_blob(a['content_hash']).get('source')==prior.get('source')),None)
                    content['revision_source']={**source,'artifact_ref':original,'scope':'Independent native directed revision; previous source preserved, checks do not transfer'}
                    if original:asset_inputs=[original]
                if data.get('blueprint'):
                    artifacts.append({'id':'blueprint.'+aid,'type':'AssetBlueprint','content':data['blueprint'],'inputs':asset_inputs})
                artifacts.append({'id':'asset.'+aid,'type':'AssetBundle','content':content,'inputs':asset_inputs})
            result=self.store.commit(record['project'],snapshot['revision'],artifacts,
                {'kind':'tool','tool':'build.import_assets','build_id':record['build_id']},
                reason='Accepted actual assets at their checkpoint; scene/task remain separately editable',receipt_id=receipt)
            return {'state':'assets_imported','revision':result['revision'],'artifacts':[a['id'] for a in artifacts]}

    def import_outputs(self,args,context):
        directory,loaded,_=self._load(args,context)
        if loaded.get('superseded_by'):raise Conflict('Superseded build cannot overwrite the current plan')
        with (directory/'lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX);directory,record,snapshot=self._load(args,context)
            receipt='build-import:'+record['build_id']
            with self.store.jobs.db() as db:old=db.execute('SELECT body FROM applications WHERE job_id=?',(receipt,)).fetchone()
            if old:result=json.loads(old[0])
            else:
                if record['state']!='ready_to_import':raise Conflict('Native asset and scene outputs are not all ready')
                for kind,state in [('AssetBundle',s) for s in record['assets'].values()]+[('SceneInstance',record['scene'])]:
                    data=state['result']
                    if data.get('source_artifact'):
                        source_snapshot=self.store.get(data['source_project'])
                        selected=data['source_artifact']
                        if ref(source_snapshot['artifacts'][selected['id']])!=selected:raise Conflict('Reused source artifact changed before import')
                        self._reuse(selected['id'],source_snapshot,kind)
                    source=data.get('content',{}).get('source')
                    if source and file_hash(source['path'])!=source['sha256']:raise Conflict('Reused source changed before import')
                    for path,h in state['result'].get('source_hashes',{}).items():
                        if file_hash(path)!=h:raise Conflict('Generated source changed before import: '+path)
                artifacts=[];known=copy.deepcopy(snapshot['artifacts'])
                def add(aid,kind,content,inputs):
                    identifier(aid);h=digest(content);previous=known.get(aid)
                    version=previous['version'] if previous and previous['content_hash']==h and previous['inputs']==inputs else previous['version']+1 if previous else 1
                    artifacts.append({'id':aid,'type':kind,'content':content,'inputs':inputs})
                    known[aid]={'id':aid,'version':version,'content_hash':h,'inputs':inputs}
                    return ref(known[aid])
                outputs={'asset.'+a['id'] for a in record['plan']['assets']}|{'blueprint.'+a['id'] for a in record['plan']['assets']}|{'scene','scene.instance','scene.bindings'}
                def depends_on_output(aid,seen=None):
                    seen=seen or set()
                    if aid in outputs:return True
                    if aid in seen:return False
                    return any(depends_on_output(r['id'],seen|{aid}) for r in snapshot['build_dag'].get(aid,[]))
                roots=[ref(a) for a in snapshot['artifacts'].values() if a['type'] in {'IntentSpec','MeasurementSpec','ResourceQuery','ChangeRequest'} and not depends_on_output(a['id'])]
                decision=add('build.decision.'+record['build_id'][:12],'DecisionRecord',
                    {'plan':record['plan'],'build_id':record['build_id'],'source_snapshot_inputs':record['inputs'],'generation_is_not_task_acceptance':True},roots)
                selection=add('build.resources.'+record['build_id'][:12],'ResourceSelection',
                    {aid:{'search':s['search'],'source_artifact':s['result'].get('source_artifact'),'resource_id':s['result'].get('resource_id')} for aid,s in record['assets'].items()},[decision])
                asset_refs=[]
                for aid,state in record['assets'].items():
                    data=state['result'];inputs=[selection]
                    if data.get('blueprint'):inputs=[add('blueprint.'+aid,'AssetBlueprint',data['blueprint'],inputs)]
                    # Reusing the same artifact preserves content AND inputs,
                    # therefore its hash/version stay stable across scene edits.
                    target='asset.'+aid
                    if data.get('source_project')==record['project'] and data.get('source_artifact',{}).get('id')==target:inputs=data['original_inputs']
                    asset_refs.append(add(target,'AssetBundle',data['content'],inputs))
                scene=record['scene']['result']
                if 'instance' in scene:
                    scene_ref=add('scene','SceneSpec',scene['spec'],asset_refs)
                    instance_ref=add('scene.instance','SceneInstance',scene['instance'],[scene_ref])
                    add('scene.bindings','BindingMap',{'bindings':scene['bindings'],'scope':'native static architecture only'},[instance_ref])
                else:
                    inputs=scene.get('original_inputs',[]) if scene.get('source_project')==record['project'] and scene.get('source_artifact',{}).get('id')=='scene.instance' else [selection]
                    add('scene.instance','SceneInstance',scene['content'],inputs)
                result=self.store.commit(record['project'],snapshot['revision'],artifacts,
                    {'kind':'tool','tool':'build.import','build_id':record['build_id']},
                    reason='Import hash-verified native generation/reuse outputs; physical task remains unverified',receipt_id=receipt)
            record.update(state='imported',import_receipt_id=receipt,imported_revision=result['revision'],imported_snapshot_hash=digest(result))
            atomic_json(directory/'build.json',record)
            return self._view(record)


def register_build_tools(registry,paths):
    pipeline=BuildPipeline(registry.root,paths)
    schema={'type':'object','additionalProperties':False,'required':['build_id'],
            'properties':{'build_id':{'type':'string','pattern':'^[a-f0-9]{64}$'}}}
    registry.register('scenes.search',{'type':'object','additionalProperties':False,'properties':{}},pipeline.scene_resources,
        'Discover hash-verified existing SceneInstance geometry, including other projects. Use the returned exact ID as build.start plan.scene.resource_id with strategy reuse. Historical success does not transfer.')
    registry.register('build.start',{'type':'object','additionalProperties':False,'required':['plan'],
        'properties':{'plan':BUILD_PLAN_SCHEMA}},pipeline.start,
        'Freeze an explicit asset selection/generation and native scene plan. Start native asynchronous tools; never answer their model jobs.',context_aware=True)
    for name,callback in [('status',pipeline.status),('advance',pipeline.advance),('import',pipeline.import_outputs),('import_assets',pipeline.import_assets)]:
        registry.register('build.'+name,schema,callback,
            'Inspect/advance native pipeline or import exact ready outputs. Import commits a new project revision; no robot success is implied.',context_aware=True)
    resume_schema={**schema,'properties':{**schema['properties'],'next_stop_after':{'enum':['assets','scene',None]}}}
    registry.register('build.resume',resume_schema,lambda args,context:pipeline.advance({**args,'resume':True},context),
        'Explicitly resume stopped native stages at their own validated checkpoints; ordinary background advance never retries stopped work.',context_aware=True)
    registry.register('build.pause',{'type':'object','additionalProperties':False,'required':['build_id'],
        'properties':{**schema['properties'],'after':{'enum':['assets','scene'],'default':'assets'},'reason':{'type':'string','maxLength':2000}}},
        pipeline.pause,'Request a safe pause after assets or scene without terminating native work or changing the frozen plan. If scene already started, assets pause moves to scene. build.resume acknowledges and clears the request.',context_aware=True)
    return pipeline
