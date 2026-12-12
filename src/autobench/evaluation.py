"""Freeze common episode denominators before comparing any policies."""
from pathlib import Path
import json
from .jobs import atomic_json,digest,Conflict

def freeze_plan(path,instances,policies,budgets,invalid_rule='exclude_with_reason'):
    path=Path(path)
    if not instances or not policies:raise ValueError('Non-empty instances and policies required')
    ids=[x['id'] for x in instances]
    if len(set(ids))!=len(ids):raise ValueError('Duplicate instance ID')
    for instance in instances:
        if not all(x in instance for x in ('id','seed','actual_initial_state','snapshot_hash')):
            raise ValueError('EpisodePlan requires actual initial state, not seed alone')
    body={'schema_version':'1','instances':instances,'policies':policies,'budgets':budgets,'invalid_rule':invalid_rule}
    body['plan_hash']=digest(body)
    if path.exists():
        if json.loads(path.read_text())!=body:raise Conflict('Frozen plan cannot be resampled for a policy')
    else:atomic_json(path,body)
    return body

def summarize(plan,records):
    seen=set();rows={p:{'requested':len(plan['instances']),'success':0,'policy_failure':0,'infrastructure_failure':0,
       'invalid_task':0,'scoring_error':0,'pending':len(plan['instances'])} for p in plan['policies']}
    ids={i['id'] for i in plan['instances']}
    for record in records:
        key=(record['policy'],record['instance_id'])
        if key in seen:raise Conflict('Duplicate episode result; retries require explicit separate attempt accounting')
        if record['plan_hash']!=plan['plan_hash'] or key[0] not in rows or key[1] not in ids:raise Conflict('Result does not belong to frozen plan')
        outcome=record['outcome']
        if outcome not in {'success','policy_failure','infrastructure_failure','invalid_task','scoring_error'}:raise ValueError('Unknown outcome')
        seen.add(key);rows[key[0]][outcome]+=1;rows[key[0]]['pending']-=1
    for row in rows.values():
        row['valid_completed']=row['success']+row['policy_failure']
        row['success_rate']=row['success']/row['valid_completed'] if row['valid_completed'] else None
    return {'plan_hash':plan['plan_hash'],'policies':rows,'all_requests_retained':True}
