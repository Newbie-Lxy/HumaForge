"""Native cloth task entry, preserving the archived task/scoring/control path."""
from .cloth_task_legacy import *
from .cloth_task_legacy import factory as _original_factory


def factory(*, task_class, device, seed):
    env, cfg = _original_factory(task_class=task_class, device=device, seed=seed)
    cloth = env.sim._autobench_cloth
    if cloth.__class__.__name__ == "SurfaceAdapter":
        original_reset = env.reset

        def reset_surface(*args, **kwargs):
            observation = original_reset(*args, **kwargs)
            # Lab's reset calls sim.forward() after recorder.reset(). Restore
            # surface nodes afterwards so that forward cannot overwrite them
            # with the previous solver output. Arbitrary contact snapshots are
            # not restored by this initial-node operation.
            cloth.reset()
            cloth.read()
            return observation

        env.reset = reset_surface
    return env, cfg
