"""Coordinator tools for durable native SceneSmith processes, with local jobs.

The background worker is independent of a coordinator/model turn. Resume is
limited to the native wrapper's proven initial model checkpoint or completion.
"""
import fcntl
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from autobench.jobs import JobStore, atomic_json, digest, Conflict


def _identity(pid):
    try:
        fields=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        return None if fields[0]=='Z' else fields[19]
    except (FileNotFoundError,ProcessLookupError):return None


def freeze_timeouts(root):
    import yaml
    config_path=Path(root)/'configs/budgets.yaml'
    config=yaml.safe_load(config_path.read_text())
    limit=config['tool_timeout_seconds']['scenesmith']
    if not isinstance(limit,(int,float)) or not math.isfinite(limit) or limit<=0:
        raise ValueError('SceneSmith tool wall timeout must be finite and positive')
    return {'generation_wall_seconds':limit,'normalization_wall_seconds':limit,
            'model_wait_seconds':limit,'config_digest':digest(config),
            'config_source':'configs/budgets.yaml',
            'scope':'Each stage attempt has a hard wall deadline including model waiting; waiting is reported separately and never charged as physics'}


def _model_wait_seconds(out,started,ended):
    """Native provider timestamps distinguish job waiting from stage wall time."""
    calls=Path(out)/'model_calls';seconds=0.0
    for path in calls.glob('*.consumed.json'):
        if path.stat().st_mtime>=started:
            seconds+=max(0,float(json.loads(path.read_text()).get('waiting_wall_seconds',0)))
    waiting=calls/'waiting.json'
    if waiting.exists() and waiting.stat().st_mtime>=started:
        body=json.loads(waiting.read_text());consumed=calls/(body['job_id']+'.consumed.json')
        if not consumed.exists() or consumed.stat().st_mtime<waiting.stat().st_mtime:
            seconds+=max(0,ended-max(started,waiting.stat().st_mtime))
    return min(max(0,ended-started),seconds)


def _stop_owned_group(proc):
    # This group was created exclusively for this stage by start_new_session.
    try:os.killpg(proc.pid,signal.SIGTERM)
    except ProcessLookupError:return
    try:proc.wait(timeout=2)
    except subprocess.TimeoutExpired:pass
    # A child may ignore TERM after its parent exits. Clean the owned group too.
    try:os.killpg(proc.pid,signal.SIGKILL)
    except ProcessLookupError:pass
    proc.wait(timeout=3)


def run_bounded_stage(command,run,out,stage,wall_limit):
    if not math.isfinite(wall_limit) or wall_limit<=0:raise ValueError('Finite positive stage timeout required')
    run=Path(run);started=time.time();monotonic=time.monotonic()
    proc=subprocess.Popen(command,stdin=subprocess.DEVNULL,start_new_session=True)
    atomic_json(run/('stage_'+stage+'_process.json'),{'pid':proc.pid,'start_ticks':_identity(proc.pid),
        'stage':stage,'command':command,'started_at':started,'wall_limit_seconds':wall_limit})
    handlers={};interrupted=None;timed_out=False;code=None
    def interrupt(signum,frame):
        nonlocal interrupted
        interrupted=signum
        raise SystemExit(128+signum)
    for signum in (signal.SIGTERM,signal.SIGINT):
        handlers[signum]=signal.signal(signum,interrupt)
    try:
        try:code=proc.wait(timeout=wall_limit)
        except subprocess.TimeoutExpired:timed_out=True;code=124
    finally:
        for signum,handler in handlers.items():signal.signal(signum,handler)
        _stop_owned_group(proc)
        ended=time.time();wall=time.monotonic()-monotonic
        wait=_model_wait_seconds(out,started,ended) if stage=='generation' else 0.0
        report={'stage':stage,'command':command,'started_at':started,'ended_at':ended,
                'wall_seconds':wall,'model_wait_wall_seconds':wait,
                'non_model_wall_seconds':max(0,wall-wait),'simulation_seconds':0,
                'wall_limit_seconds':wall_limit,'timed_out':timed_out,'interrupted_signal':interrupted,
                'exit_code':128+interrupted if interrupted else code,
                'status':'interrupted' if interrupted else ('timeout' if timed_out else ('completed' if code==0 else 'failed'))}
        atomic_json(run/'stage_history'/(stage+'_'+str(time.time_ns())+'.json'),report)
        atomic_json(run/('stage_'+stage+'.json'),report)
    return report


class SceneSmithTools:
    def __init__(self,workspace,paths):
        self.workspace=Path(workspace).resolve();self.paths=paths
        self.root=Path(__file__).resolve().parents[3]
        self.runs=self.workspace/'scenesmith_runs';self.runs.mkdir(parents=True,exist_ok=True)

    def _path(self,run_id):
        if len(run_id)!=64 or any(c not in '0123456789abcdef' for c in run_id):
            raise ValueError('Invalid SceneSmith run id')
        return self.runs/run_id

    def _load(self,args,context):
        run=self._path(args['run_id']);body=json.loads((run/'launch.json').read_text())
        if (body['project'],body['revision'])!=(context['project'],context['revision']):
            raise Conflict('SceneSmith run belongs to another project/revision')
        return run,body

    def start(self,args,context):
        frozen={'project':context['project'],'revision':context['revision'],
                'budget_group':context['budget_group'],'prompt':args['prompt']}
        run_id=digest(frozen);run=self._path(run_id);run.mkdir(exist_ok=True)
        with (run/'lock').open('w') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            if (run/'launch.json').exists():return self.status({'run_id':run_id},context)
            source=Path(self.paths.get('scenesmith',self.root/'third_party/scenesmith'))
            python=Path(self.paths.get('scenesmith_python',source/'.venv/bin/python'))
            if not python.is_file() or not (source/'scenesmith').is_dir():
                raise FileNotFoundError('Configured isolated SceneSmith Python/source unavailable')
            body={**frozen,'run_id':run_id,'workspace':str(self.workspace),
                  'python':str(python),'source':str(source),'root':str(self.root),
                  'output':str(run/'output'),'created_at':time.time(),
                  'paid_api_enabled':False,'resume_scope':'initial unconsumed checkpoint only',
                  'timeouts':freeze_timeouts(self.root)}
            atomic_json(run/'launch.json',body)
            self._spawn(run,body)
        return self.status({'run_id':run_id},context)

    def _spawn(self,run,body):
        # Legacy initial probes remain resumable, but receive an explicit frozen
        # timeout policy before any new process is launched.
        if 'timeouts' not in body:
            body['timeouts']=freeze_timeouts(self.root);body['timeout_policy_adopted_at']=time.time()
            atomic_json(run/'launch.json',body)
        env=dict(os.environ,PYTHONPATH=str(self.root/'src'),CUDA_VISIBLE_DEVICES='',
                 LIBGL_ALWAYS_SOFTWARE='1',__GLX_VENDOR_LIBRARY_NAME='mesa',
                 __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/50_mesa.json')
        with (run/'process.log').open('ab') as log:
            proc=subprocess.Popen([body['python'],'-m',__name__,'_worker',str(run/'launch.json')],
                cwd=self.root,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
        atomic_json(run/'process.json',{'pid':proc.pid,'start_ticks':_identity(proc.pid),'started_at':time.time()})

    def status(self,args,context):
        run,body=self._load(args,context);out=Path(body['output'])
        process=json.loads((run/'process.json').read_text()) if (run/'process.json').exists() else {}
        alive=bool(process.get('start_ticks')) and _identity(process['pid'])==process['start_ticks']
        completed=(out/'completed.json').exists()
        result={'run_id':body['run_id'],'project':body['project'],'revision':body['revision'],
                'alive':alive,'state':'running' if alive else 'interrupted',
                'output_directory':str(out),'paid_api_enabled':False}
        result['timeouts']=body.get('timeouts')
        result['stages']={stage:json.loads(path.read_text()) for stage in ('generation','normalization')
                          if (path:=run/('stage_'+stage+'.json')).exists()}
        if (run/'exit.json').exists():result.update(json.loads((run/'exit.json').read_text()))
        waiting=out/'model_calls/waiting.json'
        if waiting.exists():
            job_id=json.loads(waiting.read_text())['job_id'];job=JobStore(self.workspace).get(job_id)
            result['model_job']={'job_id':job_id,'state':job['state'],'input_digest':job['input_digest'],
                                 'status':job.get('result',{}).get('status')}
            result['terminal_model_failure']=job['state']=='completed' and job.get('result',{}).get('status')!='completed'
            if alive and job['state'] in ('pending','claimed'):result['state']='waiting_for_model'
            elif result['terminal_model_failure']:result['state']='blocked_model_decision'
        if completed:
            normalized=(out/'normalized/normalization_complete.json').exists()
            if normalized and result.get('exit_code')==0 and not alive:result['state']='completed'
            elif alive:result['state']='normalizing'
            elif result.get('timed_out'):result['state']='timeout'
            elif result.get('exit_code'):result['state']='failed'
            else:result['state']='native_completed'
            result['native_output']=str(out/'completed.json')
            result['scene_instance']=str(out/'normalized/SceneInstance.json') if (out/'normalized/SceneInstance.json').exists() else None
        result['safe_resume']=not any((out/'model_calls').glob('*.consumed.json')) or completed
        return result

    def resume(self,args,context):
        run,body=self._load(args,context)
        with (run/'lock').open('w') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            status=self.status(args,context)
            if status['alive'] or status['state']=='completed':return status
            if not status['safe_resume']:
                raise Conflict('Consumed native tool side effects: no validated arbitrary checkpoint; preserve evidence and use a new revision')
            if (run/'exit.json').exists():(run/'exit.json').unlink()
            self._spawn(run,body)
        return self.status(args,context)


def register_scenesmith_tools(reg,paths):
    service=SceneSmithTools(reg.root,paths)
    prompt={'type':'object','properties':{'prompt':{'type':'string','minLength':1}},'required':['prompt'],'additionalProperties':False}
    run={'type':'object','properties':{'run_id':{'type':'string','pattern':'^[a-f0-9]{64}$'}},'required':['run_id'],'additionalProperties':False}
    for name,schema,callback,description in [
        ('scenesmith.start',prompt,service.start,'Start native room generation as a durable process; model requests wait as frozen jobs.'),
        ('scenesmith.status',run,service.status,'Inspect actual process, waiting model job, native artifacts and safe resume scope.'),
        ('scenesmith.resume',run,service.resume,'Resume only the verified initial unconsumed model checkpoint; never replay consumed side effects.')]:
        reg.register(name,schema,callback,description,context_aware=True)
    return service


def _worker(launch):
    body=json.loads(Path(launch).read_text());run=Path(launch).parent;root=Path(body['root'])
    command=[body['python'],str(root/'scripts/scenesmith_run.py'),'--source',body['source'],
             '--workspace',body['workspace'],'--output',body['output'],'--project',body['project'],
             '--revision',str(body['revision']),'--prompt',body['prompt'],'--budget-group',body['budget_group'],
             '--wait-timeout',str(body['timeouts']['model_wait_seconds'])]
    report=run_bounded_stage(command,run,body['output'],'generation',body['timeouts']['generation_wall_seconds'])
    code=report['exit_code']
    out=Path(body['output'])
    if code==0 and (out/'completed.json').exists() and not (out/'normalized/normalization_complete.json').exists():
        completed=json.loads((out/'completed.json').read_text())
        if not (out/'house_layout.json').exists():atomic_json(out/'house_layout.json',completed['layout'])
        if (out/'normalized').exists():
            (out/'normalized').rename(out/('normalization_incomplete_'+str(time.time_ns())))
        report=run_bounded_stage([body['python'],str(root/'scripts/scenesmith_normalize.py'),str(out)],
                                 run,out,'normalization',body['timeouts']['normalization_wall_seconds'])
        code=report['exit_code']
    atomic_json(run/'exit.json',{'state':'timeout' if code==124 else ('exited' if code==0 else 'failed'),
                'exit_code':code,'ended_at':time.time(),'last_stage':report['stage'],'timed_out':report['timed_out']})
    return code


if __name__=='__main__':
    if len(sys.argv)!=3 or sys.argv[1]!='_worker':raise SystemExit('Internal worker entry only')
    raise SystemExit(_worker(sys.argv[2]))
