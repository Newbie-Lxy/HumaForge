"""Repair only provable false invalidation caused by diagnostic-only revisions."""
import copy,time
from autobench.jobs import Conflict,atomic_json,canonical,digest


def repair_diagnostic_invalidation(store, project, prior_revision):
    before=store.get(project,prior_revision);current=store.get(project)
    if current['revision']<=prior_revision:raise Conflict('A later diagnostic revision is required')
    if before['locks']!=current['locks']:raise Conflict('Locks changed; this recovery cannot alter them')
    for aid,entry in before['artifacts'].items():
        present=current['artifacts'].get(aid)
        if not present or {k:v for k,v in entry.items() if k!='freshness'}!={k:v for k,v in present.items() if k!='freshness'}:
            raise Conflict('Actual artifact identity changed: '+aid)
    additions=set(current['artifacts'])-set(before['artifacts'])
    if not additions or any(current['artifacts'][a]['type']!='DecisionRecord' for a in additions):
        raise Conflict('Only added diagnostic DecisionRecords qualify')
    for change in current['history'][len(before['history']):]:
        if set(change.get('changes',[]))-additions:raise Conflict('Non-diagnostic changes occurred')
    for aid,entry in before['evidence'].items():
        if {k:v for k,v in entry.items() if k!='freshness'}!={k:v for k,v in current['evidence'].get(aid,{}).items() if k!='freshness'}:
            raise Conflict('Evidence outcome or input changed')
    result=copy.deepcopy(current);restored=[]
    for aid,entry in before['artifacts'].items():
        if current['artifacts'][aid].get('freshness')!=entry.get('freshness'):
            result['artifacts'][aid].pop('freshness',None)
            if 'freshness' in entry:result['artifacts'][aid]['freshness']=entry['freshness']
            restored.append(aid)
    for aid,entry in before['evidence'].items():result['evidence'][aid]['freshness']=entry['freshness']
    if not restored:raise Conflict('No false freshness differences to repair')
    result.update(revision=current['revision']+1,parent=current['revision'],created_at=time.time())
    event={'reason':'Repair diagnostic-only false invalidation; no artifact, evidence outcome or source identity changed',
           'repair_kind':'diagnostic_only_false_invalidation','prior_revision':prior_revision,
           'prior_snapshot_sha256':digest(before),'diagnostic_snapshot_sha256':digest(current),
           'restored_freshness_ids':restored,'changes':[],'producer':{'kind':'tool','tool':'diagnostic_recovery'}}
    result['history'].append(event)
    with store.jobs.db() as db:
        latest=db.execute('SELECT MAX(revision) FROM snapshots WHERE project=?',(project,)).fetchone()[0]
        if latest!=current['revision']:raise Conflict('Concurrent project revision advanced')
        db.execute('INSERT INTO snapshots VALUES(?,?,?)',(project,result['revision'],canonical(result)))
        db.execute('UPDATE projects SET revision=? WHERE id=?',(result['revision'],project))
        store.jobs._audit(db,'diagnostic_recovery',event)
    atomic_json(store.root/'projects'/project/'revisions'/f"{result['revision']}.json",result)
    return {'project':project,'revision':result['revision'],**event}
