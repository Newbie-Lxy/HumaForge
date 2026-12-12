"""Report observed subscription CLI token usage, never infer quota percentages."""
import argparse,json,time
from pathlib import Path
from autobench.jobs import JobStore,atomic_json


def report(workspace,project):
    store=JobStore(workspace);calls=[];unknown=[];totals={}
    for job in store.list():
        if job['budget_group']!=project:continue
        path=store.root/'jobs'/job['job_id']/'codex_cli/metadata.json'
        if not path.is_file():continue  # Deterministic replay jobs have no new CLI invocation.
        meta=json.loads(path.read_text());tokens=meta.get('tokens')
        row={'job_id':job['job_id'],'role':job['role'],'surface':job.get('surface'),'state':job['state'],
             'model_requested':meta.get('model_requested'),'reasoning_effort_requested':meta.get('reasoning_effort_requested'),
             'elapsed_s':meta.get('elapsed_s'),'tokens':tokens,'job_status':meta.get('job_status'),
             'paid_api_calls':meta.get('paid_api_calls'),'metadata':str(path)}
        calls.append(row)
        if tokens:
            for key,value in tokens.items():
                if type(value) is int:totals[key]=totals.get(key,0)+value
        else:unknown.append(job['job_id'])
    with store.db() as db:
        budget=db.execute('SELECT limits,usage FROM budget_groups WHERE id=?',(project,)).fetchone()
    stages={}
    for call in calls:
        key='research_chat' if call['surface']=='research_chat' else call['role']
        stage=stages.setdefault(key,{'calls':0,'reported_tokens':{},'elapsed_s':0.,'unknown_usage':0})
        stage['calls']+=1
        if isinstance(call['elapsed_s'],(int,float)):stage['elapsed_s']+=call['elapsed_s']
        if not call['tokens']:stage['unknown_usage']+=1
        else:
            for key,value in call['tokens'].items():
                if type(value) is int:stage['reported_tokens'][key]=stage['reported_tokens'].get(key,0)+value
    from .recovery_budget import RecoveryBudget
    ledger=RecoveryBudget(workspace);authorization=ledger.for_group(project)
    recovery=ledger.report(authorization) if authorization else None
    if recovery:recovery.pop('executions',None)
    return {'project':project,'observed_at':time.time(),'cli_invocations_with_metadata':len(calls),'recovery_allowance':recovery,
        'stage_usage':stages,'reported_model_elapsed_s':sum(s['elapsed_s'] for s in stages.values()),
        'observed_token_totals':totals,'unknown_usage_jobs':unknown,'calls':calls,
        'finite_project_budget':{'limits':json.loads(budget[0]),'used':json.loads(budget[1])} if budget else None,
        'subscription_quota_percent':None,'subscription_cost':None,
        'scope':'Only this project budget group. Cached input is a subset of input and reasoning output may be a subset of output; do not add these subsets again. No conversion from tokens to Pro 10x subscription percentage. Current Codex development session and other projects excluded. Missing usage is unknown, not zero.',
        'official_reference':'https://learn.chatgpt.com/docs/pricing'}

