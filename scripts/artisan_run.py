"""Run/resume real native Artisan stages; current session services queued jobs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import signal
import sys
import time
from autobench.jobs import atomic_json,JobStore
from autobench.providers.artisan_tools import _process_identity
from autobench.runtime.sandbox import stage_policy
from autobench.providers.artisan_media import initialize_case_references,case_references

def main(*, schedule=False):
    p=argparse.ArgumentParser()
    p.add_argument('operation',choices=['run','resume'])
    p.add_argument('--request',type=Path,required=True)
    p.add_argument('--case',type=Path,required=True)
    p.add_argument('--jobs',type=Path,required=True)
    p.add_argument('--upstream',type=Path,required=True)
    p.add_argument('--python',type=Path,required=True)
    p.add_argument('--project',required=True)
    p.add_argument('--revision',type=int,default=1)
    p.add_argument('--budget-group',required=True)
    p.add_argument('--stage-timeout',type=int,default=3600,
        help='Infrastructure wall timeout including model wait; not simulated time. Safe waits can resume.')
    p.add_argument('--candidate-worker-timeout',type=float,
        help='Optional native candidate-worker wall seconds; positive and <= min(stage-timeout,7200). Omit for SDK default.')
    a=p.parse_args()
    if a.stage_timeout<=0: p.error('Finite positive stage timeout required')
    from autobench.providers.artisan_worker_policy import validate_candidate_worker_timeout
    try: validate_candidate_worker_timeout(a.candidate_worker_timeout,a.stage_timeout)
    except ValueError as exc:p.error(str(exc))
    from autobench.parallel import infer_source, authorize
    from autobench import resource_queue
    source=os.environ.get('AUTOBENCH_SOURCE') or infer_source([a.case,a.request,a.project]) or a.project
    worker=os.environ.get('AUTOBENCH_WORKER','legacy-native')
    authorize(source,worker)
    if schedule and not os.environ.get('AUTOBENCH_RESOURCE_JOB'):
        env={k:os.environ[k] for k in ('PYTHONPATH','AUTOBENCH_CLAIM_TOKEN') if k in os.environ}
        # A new committed response/checkpoint is a legitimate resume, while
        # retrying the same frozen boundary returns the same durable job.
        with JobStore(a.jobs).db() as db:
            responses=[tuple(r) for r in db.execute('SELECT id,state,result FROM jobs WHERE project=? ORDER BY created',(a.project,))]
        boundary=a.case/'artisan_run_state.json'
        resume_key=hashlib.sha256((json.dumps(responses)+(boundary.read_text() if boundary.exists() else '')+a.operation).encode()).hexdigest()
        job=resource_queue.submit([sys.executable,str(Path(__file__).resolve()),*sys.argv[1:]],
            worker,source,resource='native_cpu',env=env,request_key='native:'+str(a.case.resolve())+':'+resume_key)
        print('Persistent native job:',job['id'],'log:',job['log'],flush=True)
        job=resource_queue.wait(job['id'],stream=True)
        return job['exit_code'] or (0 if job['state']=='succeeded' else 1)
    # One supervisor per actual case, including catalog-free diagnostic jobs.
    import fcntl
    a.case.mkdir(parents=True,exist_ok=True)
    case_lock=(a.case.parent/('.'+a.case.name+'.producer.lock')).open('a+')
    fcntl.flock(case_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    case=a.case.resolve(); request=json.loads(a.request.read_text())
    # This batch's explicit source selection supersedes historical pending jobs.
    # Other projects and catalog-free runs remain unaffected.
    request_path = a.request.resolve()
    batch_plan = request_path.parent.parent.parent / 'generation_plan.json'
    if request_path.parent.parent.name == 'runs' and batch_plan.is_file():
        plan = json.loads(batch_plan.read_text())
        if plan.get('subtype_policy') == 'one_representative_per_source_catalog_row':
            item = next((i for i in plan.get('items', [])
                         if i['asset_id'] == request_path.parent.name), None)
            if item and item.get('production_scope') == 'future_work':
                p.error('Asset deferred by explicit user scope: one representative per catalog source. '
                        'Preserved checkpoints must not auto-resume; restore this asset to the current plan before running.')
    identity=hashlib.sha256(a.request.read_bytes()).hexdigest()
    state_path=case/'artisan_run_state.json'
    if a.operation=='run':
        if case.exists() and any(case.iterdir()): p.error('New run requires an empty case; use resume for existing state')
        case.mkdir(parents=True,exist_ok=True)
        (case/'prompt.txt').write_text(request['request'])
        references=initialize_case_references(case,request)
        if request.get('prior_blueprint'):
            source=request['prior_blueprint'];raw=Path(source['path']).read_bytes()
            if hashlib.sha256(raw).hexdigest()!=source['sha256']:raise ValueError('Frozen prior blueprint changed')
            (case/'prior_blueprint.json').write_bytes(raw)
            if source.get('code'):
                code=source['code'];raw_code=Path(code['path']).read_bytes()
                if hashlib.sha256(raw_code).hexdigest()!=code['sha256']:raise ValueError('Frozen prior code changed')
                (case/'prior_model.py').write_bytes(raw_code)
                (case/'model.py').write_bytes(raw_code)
                atomic_json(case/'modification_baseline.json',{'blueprint_sha256':source['sha256'],'code':code})
        state={'schema_version':1,'request_sha256':identity,'source_request':str(a.request.resolve()),
               'project':a.project,'revision':a.revision,'budget_group':a.budget_group,'stages':{},
               'driver':'codex_session','paid_api_enabled':False,'reference_media':references,
               'route':'original native Design/Coding/Review harnesses plus SDK gates; optional frozen references, no design board'}
        if 'validation_contract' in request:state['validation_contract_requested']=request['validation_contract']
        atomic_json(state_path,state)
    else:
        state=json.loads(state_path.read_text())
        if (state['request_sha256']!=identity or state['revision']!=a.revision
                or state['project']!=a.project or state['budget_group']!=a.budget_group):
            p.error('Frozen request/revision changed; create a new case instead of overwriting')
        references=case_references(case)
        if [r['sha256'] for r in references]!=[r['sha256'] for r in request.get('reference_media',[])]:
            p.error('Reference images differ from the frozen request; create a new run')
    if not state.get('candidate_budget_reserved'):
        JobStore(a.jobs).charge(a.budget_group,'asset_candidates',1)
        state['candidate_budget_reserved']=True
        atomic_json(state_path,state)
    if a.candidate_worker_timeout is not None:
        state['candidate_worker_timeout_s']=a.candidate_worker_timeout
        state['candidate_worker_stage_timeout_s']=a.stage_timeout
        atomic_json(state_path,state)
    elif 'candidate_worker_timeout_s' in state:
        # An omitted option on a later resume restores the SDK default; do not
        # leave a previous explicit wall deadline looking like current policy.
        state.pop('candidate_worker_timeout_s',None)
        state.pop('candidate_worker_stage_timeout_s',None)
        atomic_json(state_path,state)
    scripts=Path(__file__).resolve().parent
    common=['--upstream',str(a.upstream.resolve()),'--case',str(case),
            '--jobs',str(a.jobs.resolve()),'--project',a.project,'--revision',str(a.revision),
            '--budget-group',a.budget_group]
    from autobench.providers.artisan_repair import prepare_review_repair
    prepare_review_repair(case,state,a.jobs)
    for stage in ('intake','blueprint','coding','review','finalize'):
        if stage=='finalize' and prepare_review_repair(case,state,a.jobs):
            # Re-enter with the preserved request and finite original budget.
            command=[sys.executable,sys.argv[0],'resume',*sys.argv[2:]]
            os.execv(sys.executable,command)
        if request.get('prior_blueprint') and hashlib.sha256((case/'prior_blueprint.json').read_bytes()).hexdigest()!=request['prior_blueprint']['sha256']:
            raise RuntimeError('Prior design baseline changed; preserve evidence and start a new revision')
        # A frozen review stop is enforced before any generated code starts.
        if stage=='coding' and request.get('stop_after')=='blueprint':
            from autobench.providers.artisan_checkpoint import blueprint_gate
            if not blueprint_gate(case,state):
                atomic_json(state_path,state);return 0
        if state['stages'].get(stage,{}).get('status')=='completed': continue
        previous=state['stages'].get(stage,{})
        if previous.get('pid') and previous.get('status')=='running':
            live=_process_identity(previous['pid'])
            if live and (not previous.get('process_identity') or live==previous['process_identity']):
                raise RuntimeError(f"Stage process {previous['pid']} is still alive; refusing duplicate execution")
        if stage in ('intake','blueprint'):
            command=[str(a.python),str(scripts/'artisan_design.py'),stage,*common]
        elif stage=='finalize':
            command=[str(a.python),str(scripts/'artisan_finalize.py'),'--upstream',str(a.upstream.resolve()),
                     '--case',str(case),'--jobs',str(a.jobs.resolve()),'--budget-group',a.budget_group,'--project',a.project,
                     '--lock-timeout',str(a.stage_timeout)]
        else:
            command=[str(a.python),str(scripts/'artisan_generate.py'),stage,*common]
            command.extend(['--lock-timeout',str(a.stage_timeout)])
            if a.candidate_worker_timeout is not None:
                command.extend(['--candidate-worker-timeout',str(a.candidate_worker_timeout),
                                '--stage-timeout',str(a.stage_timeout)])
            if stage=='coding' and previous.get('status')=='repair_pending':
                command.extend(['--repair-review',state['repair_review']])
            elif previous and previous.get('status')!='blocked_sandbox_setup':
                result_path=case/f'{stage}_result.json'
                if result_path.exists():
                    result=json.loads(result_path.read_text())
                    if result.get('success') is True or result.get('kind')=='submitted':
                        state['stages'][stage]={'status':'completed','recovered_from_durable_result':True}
                        atomic_json(state_path,state); continue
                if not (case/f'{stage}_checkpoint.json').exists():
                    raise RuntimeError(f'{stage}: no safe checkpoint; preserve evidence and diagnose before retry')
                command.append('--resume')
        # No native harness or generated Python runs before OS confinement.
        # Pass the allowlist directly, not via a writable file a previous stage
        # could replace between supervisor validation and child execution.
        try:
            policy=stage_policy(case,a.jobs,a.upstream,a.python,scripts.parent)
        except Exception as exc:
            state['status']='blocked_sandbox_setup'
            state['stages'][stage]={'status':'blocked_sandbox_setup',
                'error':f'{type(exc).__name__}: {exc}', 'finished_at':time.time()}
            atomic_json(state_path,state)
            return 78
        sandbox_report=case/f'{stage}_sandbox.json'
        command=[str(a.python),'-m','autobench.runtime.sandbox',
                 '--policy-json',json.dumps(policy),'--report',str(sandbox_report),
                 '--',*command[1:]]
        state['stages'][stage]={'status':'running','command':command,'started_at':time.time(),
            'sandbox_report':str(sandbox_report),'isolation':'required_landlock_seccomp'}
        state.pop('status',None)
        atomic_json(state_path,state)
        log=case/f'{stage}_process.log'
        with log.open('a') as out:
            proc=subprocess.Popen(command,env=policy['env'],stdin=subprocess.DEVNULL,
                stdout=out,stderr=subprocess.STDOUT,start_new_session=True,pass_fds=(case_lock.fileno(),),
                cwd=scripts.parent)
            state['stages'][stage]['pid']=proc.pid
            state['stages'][stage]['process_identity']=_process_identity(proc.pid)
            atomic_json(state_path,state)
            try: proc.wait(timeout=a.stage_timeout)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                try: proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                state['stages'][stage].update(status='infrastructure_timeout',log=str(log))
                atomic_json(state_path,state); return 3
        state['stages'][stage].update(status='completed' if proc.returncode==0 else 'failed',
            exit_status=proc.returncode,finished_at=time.time(),log=str(log))
        if proc.returncode==78:
            state['status']='blocked_sandbox_setup'
            state['stages'][stage]['status']='blocked_sandbox_setup'
        atomic_json(state_path,state)
        if proc.returncode: return proc.returncode
    state['status']='accepted_asset'; state['benchmark_released']=False
    atomic_json(state_path,state)
    print(json.dumps({'status':state['status'],'case':str(case),'acceptance':str(case/'acceptance.json')}))
    return 0

if __name__=='__main__': raise SystemExit(main(schedule=True))
