"""Legacy shared migration gate plus case-local CPU/native compute exclusion."""
import contextlib
import fcntl
import functools
import json
import threading
import time
from pathlib import Path
from autobench.jobs import JobStore

def install(workspace, budget_group, lock_path, lock_timeout=180, *,
            candidate_worker_timeout=None, stage_timeout=3600, case_path=None):
    if type(lock_timeout) is not int or not 1<=lock_timeout<=7200:raise ValueError('Finite shared-lock timeout required')
    from autobench.providers.artisan_worker_policy import validate_candidate_worker_timeout, install_candidate_worker_policy
    candidate_worker_timeout=validate_candidate_worker_timeout(candidate_worker_timeout,stage_timeout)
    from sdk.runtime import runtime, render
    from autobench.providers.artisan_collision import install as collision_stage
    from autobench.providers.artisan_collision import install_spawn_workers
    collision_stage()
    install_spawn_workers()
    store=JobStore(workspace)
    from autobench.recovery_budget import RecoveryBudget
    recovery_metered=bool(RecoveryBudget(workspace).for_group(budget_group))
    if recovery_metered:
        # Native probe_model can load MuJoCo in its isolated subprocess. Meter that
        # actual child rather than inferring simulation cost from generated text.
        import os,subprocess
        native_run=subprocess.run
        def metered_run(command,*args,**kwargs):
            if isinstance(command,(list,tuple)) and list(command[1:])==['-m','pipeline.tools.probe_model.runner']:
                command=[command[0],'-m','autobench.providers.metered_probe']
                env=dict(kwargs.get('env') or os.environ)
                env.update(AUTOBENCH_PROBE_WORKSPACE=str(workspace),AUTOBENCH_PROBE_GROUP=budget_group)
                kwargs['env']=env
            return native_run(command,*args,**kwargs)
        subprocess.run=metered_run
    if recovery_metered or candidate_worker_timeout is not None:
        from sdk.runtime import candidate_validation_worker
        install_candidate_worker_policy(candidate_validation_worker,runtime,workspace,budget_group,
            timeout_s=candidate_worker_timeout,stage_timeout=stage_timeout,
            case_path=case_path,metered=recovery_metered)
    depth=threading.local()
    @contextlib.contextmanager
    def locked():
        if getattr(depth,'n',0):
            depth.n+=1
            try: yield
            finally: depth.n-=1
            return
        Path(lock_path).parent.mkdir(parents=True,exist_ok=True)
        with open(lock_path,'a') as stream:
            started=time.monotonic()
            while True:
                try:
                    fcntl.flock(stream,fcntl.LOCK_SH|fcntl.LOCK_NB); break
                except BlockingIOError:
                    if time.monotonic()-started>=lock_timeout: raise TimeoutError('Artisan shared compute lock unavailable')
                    time.sleep(.2)
            depth.n=1
            # Native sandbox already isolates Blender, OSMesa, compiler scratch,
            # and output per case. No singleton GPU service is used in this path.
            local=Path(case_path or Path.cwd())/'.compute.lock'
            try:
                with local.open('a+') as case_lock:
                    fcntl.flock(case_lock,fcntl.LOCK_EX)
                    yield
            finally:
                depth.n=0
                fcntl.flock(stream,fcntl.LOCK_UN)

    def wrap(module,name,physics=False):
        original=getattr(module,name)
        @functools.wraps(original)
        def guarded(*args,**kwargs):
            with locked():
                if physics:
                    # Conservative single-candidate allowance, reserved BEFORE execution.
                    # Native P4 uses finite sampled poses and <=5s settling per pose.
                    model_path=Path(args[0] if args else kwargs['model_path'])
                    blueprint=json.loads((model_path.parent/'blueprint.json').read_text())
                    moving=sum(j.get('type')!='fixed' for j in blueprint.get('joints',[]))
                    store.charge(budget_group,'simulation_runs',1)
                    store.charge(budget_group,'simulation_seconds',60*max(1,moving))
                collision_stage()
                return original(*args,**kwargs)
        setattr(module,name,guarded)
    for name in ('compile_gate','run_qa_tests','build_motion_review_evidence'):
        wrap(runtime,name)
    wrap(runtime,'build_validated_release_candidate',physics=True)
    wrap(render,'render_views')
