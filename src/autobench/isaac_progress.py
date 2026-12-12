"""Observe actual SimulationContext calls without changing scene or physics."""
import atexit
import json
import os
from pathlib import Path
import sys
import time

_joined=False
def rendezvous():
    """Optional acceptance-only start barrier; no production synchronization."""
    global _joined
    path=os.environ.get('AUTOBENCH_START_BARRIER')
    if not path or _joined:return
    _joined=True
    folder=Path(path);folder.mkdir(parents=True,exist_ok=True)
    (folder/(os.environ['AUTOBENCH_WORKER']+'.ready')).write_text(str(time.time()))
    while not all((folder/(w+'.ready')).exists() for w in ['W1','W2','W3','SCENE']):time.sleep(.2)


def install():
    from isaaclab.sim import SimulationContext
    if getattr(SimulationContext,'_parallel_observed',False):return
    SimulationContext._parallel_observed=True
    directory=Path(os.environ['AUTOBENCH_JOB_DIR'])
    count={'physics_steps':0,'render_calls':0};last=[0.];progress_disabled=[False]
    def flush(force=False):
        if progress_disabled[0]:return
        now=time.time()
        if not force and now-last[0]<1:return
        last[0]=now
        row=dict(time=now,pid=os.getpid(),**count)
        try:
            with (directory/'progress.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
        except OSError as exc:
            # Optional observation must not turn a successful physics call into
            # a failure. Required device/result evidence keeps its own guards.
            progress_disabled[0]=True
            try:
                print(f'[asset_parallel] Optional progress logging disabled after {exc!r}; '
                      'simulation and required result validation continue.',file=sys.stderr)
            except OSError:
                pass  # A failed optional warning sink is not a physics failure.
    for method,key in [('step','physics_steps'),('render','render_calls')]:
        original=getattr(SimulationContext,method)
        def measured(self,*args,_original=original,_key=key,**kwargs):
            if _key=='physics_steps' and os.environ.get('AUTOBENCH_WORKER')!='SCENE':rendezvous()
            result=_original(self,*args,**kwargs)
            count[_key]+=1;flush()
            return result
        setattr(SimulationContext,method,measured)
    atexit.register(lambda:flush(True))
    import carb,torch
    settings=carb.settings.get_settings()
    (directory/'device_readback.json').write_text(json.dumps(dict(
        pid=os.getpid(),visible_cuda_uuid=os.environ.get('CUDA_VISIBLE_DEVICES'),
        cuda_count=torch.cuda.device_count(),cuda_properties=str(torch.cuda.get_device_properties(0)),
        settings={k:settings.get(k) for k in ['/renderer/activeGpu','/renderer/multiGpu/enabled','/physics/cudaDevice']}),indent=2))
