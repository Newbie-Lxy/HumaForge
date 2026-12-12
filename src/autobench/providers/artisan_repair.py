"""Archive rejected candidates and enter the original native repair harness."""
import json,shutil,time
from pathlib import Path
from autobench.jobs import JobStore,atomic_json


def prepare_review_repair(case,state,workspace):
    case=Path(case);review=case/'review_result.json'
    if state.get('stages',{}).get('review',{}).get('status')!='completed' or not review.is_file():return False
    body=json.loads(review.read_text())
    if body.get('kind')!='submitted' or not any(i.get('severity')=='blocking' for i in body.get('issues',[])):return False
    digest=__import__('hashlib').sha256(review.read_bytes()).hexdigest()
    if any(r['review_sha256']==digest for r in state.get('repairs',[])):
        state['status']='blocked_repeated_review';atomic_json(case/'artisan_run_state.json',state)
        raise RuntimeError('Same rejected review repeated; retain evidence and diagnose before another repair')
    for repair in state.get('repairs',[]):
        prior=Path(repair['archive']);old=prior/'review_result.json'
        if not old.is_file() or not (prior/'model.py').is_file():continue
        old_issues={i.get('issue_id',i.get('problem')) for i in json.loads(old.read_text()).get('issues',[]) if i.get('severity')=='blocking'}
        new_issues={i.get('issue_id',i.get('problem')) for i in body.get('issues',[]) if i.get('severity')=='blocking'}
        if old_issues==new_issues and (prior/'model.py').read_bytes()==(case/'model.py').read_bytes():
            state['status']='blocked_unchanged_candidate';atomic_json(case/'artisan_run_state.json',state)
            raise RuntimeError('Independent review still rejects the unchanged candidate; repair the diagnosed infrastructure before another native retry')
    JobStore(workspace).charge(state['budget_group'],'asset_repairs',1)
    folder=case/'repair_history'/f"round_{len(state.get('repairs',[]))+1:02d}";folder.mkdir(parents=True,exist_ok=False)
    # Preserve exact rejected sources, candidate, QA, reports and harness history.
    for source in list(case.iterdir()):
        if source.name in ('repair_history','.sandbox','renders'):continue
        if source.is_dir():shutil.copytree(source,folder/source.name)
        elif source.is_file():shutil.copyfile(source,folder/source.name)
    state.setdefault('repairs',[]).append({'review_sha256':digest,'archive':str(folder),'started_at':time.time()})
    state['repair_review']=str(folder/'review_result.json')
    for stage in ('coding','review','finalize'):
        state['stages'].pop(stage,None)
        for suffix in ('result.json','checkpoint.json','checkpoint.boundary.json'):
            p=case/f'{stage}_{suffix}'
            if p.exists():p.unlink() # exact prior bytes are in immutable repair_history
    state['stages']['coding']={'status':'repair_pending'}
    state.pop('status',None);atomic_json(case/'artisan_run_state.json',state)
    return True
