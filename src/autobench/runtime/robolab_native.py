"""Direct native Task entrypoint. No conversion to the declarative task schema."""
from pathlib import Path


def load_native_environment(task: str, *, device='cuda:0', seed=0):
    from robolab.core.environments.factory import get_envs
    from robolab.core.environments.runtime import create_env
    from robolab.core.task.task import verify_task_valid
    from robolab.core.task.task_utils import load_task_from_file
    from robolab.registrations.droid.auto_env_registrations_jointpos import auto_register_droid_envs

    evaluation_path = None
    if task.endswith('.py'):
        task = str(Path(task).resolve(strict=True))
        cls = load_task_from_file(task, allow_multiple=False)
        valid, error = verify_task_valid(cls)
        if not valid:
            raise ValueError(error)
        name = cls.__name__
        evaluation_path = getattr(cls, 'generated_evaluation_path', None)
        # Robot registration and evaluation are separate contracts. A Task may
        # provide its own audited environment factory without entering DROID's
        # registration path or the legacy three-object evaluation bridge.
        factory = getattr(cls, 'environment_factory', None)
        if factory is not None:
            if not callable(factory):
                raise TypeError('Task environment_factory must be callable')
            return factory(task_class=cls, device=device, seed=seed)
    else:
        name = task
    auto_register_droid_envs(task=task)
    names = get_envs(task=name)
    if len(names) != 1:
        raise ValueError(f'Expected one DROID environment for {name}, got {names}')
    if evaluation_path is not None:
        from robolab.core.environments.config import parse_env_cfg
        from .generated_evaluation import configure
        cfg = parse_env_cfg(names[0], device=device, seed=seed, num_envs=1,
                            env_spacing=None, eye=None, lookat=None, use_fabric=True)
        configure(cfg, evaluation_path)
        # The fixed upstream registry infers difficulty from native subtasks;
        # generated evaluators declare their own audited metadata instead.
        from robolab.core.environments.factory import get_global_env_factory
        factory = get_global_env_factory()
        tags = factory._env_info[names[0]]['tags']
        tags.difference_update({'simple', 'moderate', 'complex'})
        factory.register_env_to_tag(names[0], cfg.generated_evaluation_metadata['difficulty'])
        return create_env(cfg, device=device, seed=seed, num_envs=1, use_fabric=True)
    return create_env(names[0], device=device, seed=seed, num_envs=1, use_fabric=True)
