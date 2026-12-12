"""Durable asynchronous native Artisan tools; no paid API or embedded model worker."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import yaml
import copy
from autobench.jobs import atomic_json,canonical,Conflict
from autobench.providers.artisan_media import REFERENCE_MEDIA_SCHEMA,freeze_references,DESIGN_SOURCE_SCHEMA,freeze_prior_blueprint

RUN_ID={'type':'string','pattern':'^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$'}

def _process_identity(pid):
    try:
        stat=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        if stat[0]=='Z': return None
        return stat[19]
    except (OSError,IndexError): return None

class ArtisanTools:
    def __init__(self,workspace,paths):
        self.workspace=Path(workspace).resolve()
        self.runs=self.workspace/'artisan_runs';self.runs.mkdir(parents=True,exist_ok=True)
        self.upstream=Path(paths['artisan']).resolve()/'upstream'
        self.python=self.upstream/'.artisan/venv/bin/python'
        self.script=Path(__file__).resolve().parents[3]/'scripts/artisan_run.py'
        self.budget_config=yaml.safe_load((self.script.parent.parent/'configs/budgets.yaml').read_text())
        self.stage_timeout_limit=self.budget_config['tool_timeout_seconds']['artisan']
        if type(self.stage_timeout_limit) is not int or self.stage_timeout_limit<30:
            raise ValueError('Configured Artisan wall-time limit must be an integer >=30 seconds')

    def _timeout(self,value,frozen_config=None):
        limit=self.stage_timeout_limit
        if frozen_config is not None:
            limit=min(limit,frozen_config['tool_timeout_seconds']['artisan'])
        if type(value) is not int or not 30<=value<=limit:
            raise ValueError(f'Artisan stage_timeout must be between 30 and frozen configured limit {limit} seconds')
        return value

    def _directory(self,args,context):
        run_id=args['run_id']
        if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}',run_id):raise ValueError('Invalid run_id')
        # Upper project identity is trusted registry context, never a model argument.
        owner=hashlib.sha256(context['project'].encode()).hexdigest()[:16]
        return self.runs/owner/run_id

    def _load(self,directory,context):
        record=json.loads((directory/'supervisor.json').read_text())
        if any(record[k]!=context[k] for k in ('project','revision','budget_group')):
            raise Conflict('Run belongs to a different frozen project/revision/budget group')
        return record

    def _launch(self,directory,record,operation):
        record.setdefault('budget_config',copy.deepcopy(self.budget_config))
        self._timeout(record['stage_timeout'],record['budget_config'])
        if _process_identity(record.get('pid',-1))==record.get('process_identity') and record.get('process_identity'):
            raise Conflict('Artisan supervisor is already running')
        for path in (self.python,self.script,self.upstream):
            if not path.exists():raise FileNotFoundError(path)
        command=[sys.executable,str(self.script),operation,'--request',str(directory/'request.json'),
            '--case',str(directory/'case'),'--jobs',str(self.workspace),'--upstream',str(self.upstream),
            '--python',str(self.python),'--project',record['tool_project'],'--revision',str(record['revision']),
            '--budget-group',record['budget_group'],'--stage-timeout',str(record['stage_timeout'])]
        env=dict(os.environ);env['PYTHONPATH']=str(self.script.parent.parent/'src')+os.pathsep+env.get('PYTHONPATH','')
        # Write intent before launch. A crash at this boundary is diagnosed, never auto-repeated.
        record.update(status='launching',command=command,operation=operation,started_at=time.time())
        atomic_json(directory/'supervisor.json',record)
        with (directory/'supervisor.log').open('a') as log:
            proc=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                env=env,start_new_session=True)
        record.update(status='launched',pid=proc.pid,process_identity=_process_identity(proc.pid))
        atomic_json(directory/'supervisor.json',record)

    def start(self,args,context):
        if 'validation_contract' in args and args['validation_contract']!='static-rigid.v1':
            raise ValueError('Unsupported Artisan validation contract')
        if args.get('stop_after') not in (None,'blueprint'):raise ValueError('Unknown native checkpoint')
        timeout=self._timeout(args.get('stage_timeout',self.stage_timeout_limit))
        directory=self._directory(args,context);directory.mkdir(parents=True,exist_ok=True)
        with (directory/'supervisor.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            if (directory/'supervisor.json').exists():
                self._load(directory,context)
                saved=json.loads((directory/'request.json').read_text())
                if saved['request']!=args['request'] or [r['sha256'] for r in saved.get('reference_media',[])]!=[r['sha256'] for r in args.get('reference_media',[])]:
                    raise Conflict('run_id reused with a changed request')
            request={'request':args['request'],'upstream_project':context['project'],
                'revision':context['revision'],'budget_group':context['budget_group']}
            if args.get('reference_media'):
                request['reference_media']=freeze_references(self.workspace,args['reference_media'],directory/'reference_media')
            if 'validation_contract' in args:request['validation_contract']=args['validation_contract']
            if args.get('stop_after'):request['stop_after']=args['stop_after']
            if args.get('design_source'):request['prior_blueprint']=freeze_prior_blueprint(self.workspace,args['design_source'],directory/'design_source',context['project'])
            identity=hashlib.sha256(canonical(request).encode()).hexdigest()
            if (directory/'supervisor.json').exists():
                record=self._load(directory,context)
                if record['request_digest']!=identity:raise Conflict('run_id reused with a changed request')
                if record['stage_timeout']!=timeout:raise Conflict('run_id reused with a changed frozen stage_timeout')
                return self.status(args,context)
            atomic_json(directory/'request.json',request)
            record={k:context[k] for k in ('project','revision','budget_group')}
            record.update(schema_version=1,run_id=args['run_id'],request_digest=identity,
                tool_project=f"artisan:{context['project']}:{args['run_id']}",stage_timeout=timeout,
                budget_config=copy.deepcopy(self.budget_config),
                time_accounting={'stage_timeout':'infrastructure wall time including model waits',
                    'simulation_seconds':'separate physical-time ledger; model waits excluded'})
            self._launch(directory,record,'run')
        return self.status(args,context)

    def resume(self,args,context):
        requested_revision=context['revision']
        if 'origin_revision' in args:
            if type(args['origin_revision']) is not int or args['origin_revision']<0:raise ValueError('Invalid frozen origin revision')
            context={**context,'revision':args['origin_revision']}
        directory=self._directory(args,context)
        with (directory/'supervisor.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            record=self._load(directory,context)
            if record['status']=='launching':raise Conflict('Interrupted launch requires process inspection; refusing duplicate')
            state_path=directory/'case/artisan_run_state.json'
            if not state_path.exists():raise Conflict('No durable stage state; inspect supervisor log')
            state=json.loads(state_path.read_text())
            if state.get('status')=='accepted_asset':return self.status(args,context)
            if state.get('status')=='awaiting_blueprint_review':
                checkpoint=state['blueprint_checkpoint'];source=Path(checkpoint['path'])
                if hashlib.sha256(source.read_bytes()).hexdigest()!=checkpoint['sha256']:raise Conflict('Reviewed blueprint changed')
                atomic_json(directory/'blueprint_acknowledgement.json',{'sha256':checkpoint['sha256'],'at':time.time(),'project':context['project'],'revision':context['revision']})
            record.setdefault('resume_requests',[]).append({'requested_from_revision':requested_revision,'frozen_revision':record['revision'],'at':time.time()})
            self._launch(directory,record,'resume')
        return self.status(args,context)

    def status(self,args,context):
        directory=self._directory(args,context)
        # Reading an older run is allowed within its project and budget. Execution
        # still uses _load's exact frozen revision; never rebind a running job.
        record=json.loads((directory/'supervisor.json').read_text())
        if any(record[k]!=context[k] for k in ('project','budget_group')):
            raise Conflict('Run belongs to a different project/budget group')
        alive=bool(record.get('process_identity') and _process_identity(record.get('pid',-1))==record['process_identity'])
        state_path=directory/'case/artisan_run_state.json'
        state=json.loads(state_path.read_text()) if state_path.exists() else {}
        from autobench.jobs import JobStore
        all_jobs=JobStore(self.workspace).list(project=record['tool_project'])
        jobs=[{'job_id':j['job_id'],'role':j['role'],'state':j['state']} for j in all_jobs if j['state'] in ('pending','claimed')]
        latest=all_jobs[-1] if all_jobs else None
        decision=({'job_id':latest['job_id'],'state':latest['state'],
                   'status':(latest.get('result') or {}).get('status')} if latest else None)
        terminal_failure=bool(decision and decision['state']=='completed' and decision['status']!='completed')
        status=state.get('status') or ('waiting_for_model' if alive and jobs else 'running' if alive else 'stopped')
        if terminal_failure and status!='accepted_asset':status='blocked_model_decision'
        diagnostic=None
        if not alive:
            for name,stage in state.get('stages',{}).items():
                log=Path(stage.get('log',''))
                if stage.get('status')!='failed':continue
                detail=log.read_text(errors='replace')[-12000:] if log.is_file() else ''
                result_file=directory/'case'/f'{name}_result.json'
                if result_file.is_file():
                    result=json.loads(result_file.read_text())
                    detail+='\n'+json.dumps(result.get('blocking_signals',[]),ensure_ascii=False)
                if 'BudgetExceeded' in detail:
                    kind=next((k for k in ('simulation_runs','simulation_seconds','model_decisions','asset_repairs','asset_candidates') if k in detail),'unknown')
                    label={'simulation_runs':'仿真次数','simulation_seconds':'模拟时长','model_decisions':'模型调用次数','asset_repairs':'资产修复次数','asset_candidates':'候选资产次数'}.get(kind,'内部工作')
                    status='legacy_quota_failure';diagnostic=f'历史运行曾受内部{label}额度阻断；本地额度限制现已撤销。先核对旧进程与检查点，再续跑，历史失败证据保留。'
        acceptance=directory/'case/acceptance.json'
        return {'run_id':record['run_id'],'status':status,'supervisor_alive':alive,'pending_jobs':jobs,
            'diagnostic':diagnostic,'model_decision':decision,'terminal_model_failure':terminal_failure,
            'project':record['project'],'revision':record['revision'],'budget_group':record['budget_group'],
            'budget_config':record.get('budget_config'),'stage_timeout':record['stage_timeout'],
            'time_accounting':record.get('time_accounting'),'case':str(directory/'case'),'supervisor_log':str(directory/'supervisor.log'),'stages':state.get('stages',{}),
            'acceptance':json.loads(acceptance.read_text()) if acceptance.exists() else None,
            'blueprint_checkpoint':state.get('blueprint_checkpoint'),
            'reference_media':json.loads((directory/'request.json').read_text()).get('reference_media',[]),
            'benchmark_released':False,'route':'original native Design/Coding/Review harnesses with optional frozen references and deterministic SDK gates'}

def register_artisan_tools(registry,paths):
    service=ArtisanTools(registry.root,paths)
    registry.register('artisan.start',{'type':'object','additionalProperties':False,
        'properties':{'run_id':RUN_ID,'request':{'type':'string','minLength':20},
            'reference_media':REFERENCE_MEDIA_SCHEMA,'design_source':DESIGN_SOURCE_SCHEMA,
            'stop_after':{'enum':['blueprint']},
            'validation_contract':{'enum':['static-rigid.v1'],'description':'Explicitly select single rigid body with zero internal joints; all applicable native QA/physics/review remains required. Omit for original articulated validation.'},
            'stage_timeout':{'type':'integer','minimum':30,'maximum':service.stage_timeout_limit}},'required':['run_id','request']},
        service.start,'Start real native Artisan generation asynchronously. Model turns become frozen jobs; no automatic model or paid API.',context_aware=True)
    for name,callback in [('resume',service.resume),('status',service.status)]:
        registry.register('artisan.'+name,{'type':'object','additionalProperties':False,
            'properties':{'run_id':RUN_ID,**({'origin_revision':{'type':'integer','minimum':0,'description':'Explicit continuation of original frozen request from a later project revision; never changes source requirements or budget.'}} if name=='resume' else {})},'required':['run_id']},callback,
            'Inspect or resume the same frozen native Artisan run; preserve budget and revision.',context_aware=True)
    return service
