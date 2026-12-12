"""Run the unchanged native CoACD solver inside the bounded stage process.

The original forkserver requires sockets blocked by the native-stage sandbox.
The stage is already a separate process with a supervisor wall-time limit. Keep
CoACD parameters, seed, mesh repair, caching and cavity gates unchanged. A native
crash fails the stage; never substitute a convex hull to report acceptance.
"""
import tempfile
from pathlib import Path
import json

def compile_feedback_worker(*args, **kwargs):
    # Spawn starts a fresh interpreter: the parent's SDK patch is not inherited.
    install()
    from sdk.runtime.compile_worker import _worker
    return _worker(*args, **kwargs)

def compile_model_worker(*args, **kwargs):
    install()
    from pipeline.compiler import _compile_worker
    return _compile_worker(*args, **kwargs)

def motion_worker(*args, **kwargs):
    install()
    from sdk._core.v0.motion_engine.executor import _leader_entry
    # Keep the existing native progress record informative during long scans.
    # Auxiliary progress must never turn into a geometry verdict or stop physics.
    if args and args[0]=='scan':
        from sdk._core.v0.motion_engine import report
        import time
        original_timed=report._timed
        progress=Path(args[3])
        def timed(timings,name,function):
            try:
                temp=progress.with_suffix('.phase.tmp')
                temp.write_text(json.dumps({'stage':'scan','substage':name,'updated_at':time.time()}))
                temp.replace(progress)
            except OSError:pass
            return original_timed(timings,name,function)
        report._timed=timed
    return _leader_entry(*args, **kwargs)

def install_spawn_workers():
    from sdk.runtime import compile_worker
    from pipeline import compiler
    compile_worker._worker = compile_feedback_worker
    compiler._compile_worker = compile_model_worker
    from sdk._core.v0.motion_engine import executor
    executor._leader_entry=motion_worker
    original_stop=compile_worker._stop
    if not getattr(original_stop,'_confined_join',False):
        def stop(process,directory):
            # Native _stop signals the group even after normal completion. The
            # confined stage cannot signal other processes; first reap its child.
            process.join(timeout=2)
            if not process.is_alive():return
            return original_stop(process,directory)
        stop._confined_join=True
        compile_worker._stop=stop


def install():
    from autobench.providers.artisan_pair_memo import install as install_exact_pair_memo
    install_exact_pair_memo()
    from autobench.providers.artisan_pair_memo import install_depth
    install_depth()
    import numpy as np
    from sdk._core.v0 import _coacd
    def bounded_stage(vertices, faces, call_params, seed):
        with tempfile.TemporaryDirectory(prefix='.coacd-stage.') as folder:
            path=Path(folder)/'in.npz'
            np.savez(path,vertices=vertices,faces=faces)
            path.with_suffix('.params.json').write_text(json.dumps({**call_params,'__seed__':seed}))
            _coacd._coacd_child(str(path))
            with np.load(path.with_suffix('.out.npz'),allow_pickle=False) as result:
                return [(result[f'v{i}'].copy(),result[f'f{i}'].copy()) for i in range(int(result['count'][0]))]
    _coacd._run_coacd_isolated=bounded_stage
