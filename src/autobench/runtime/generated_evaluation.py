"""Small runtime bridge for a generated evaluator artifact.

RoboLab supplies physics/sensors and the recorder lifecycle; the selected local
module owns geometry predicates, success and progress. No upstream score calls.
"""
import hashlib
import importlib.util
from pathlib import Path
import sys
import torch
from isaaclab.managers.recorder_manager import RecorderTerm, RecorderTermCfg
from isaaclab.utils import configclass


def load_rules(path):
    path=Path(path).resolve();name='generated_evaluation_'+hashlib.sha256(str(path).encode()).hexdigest()[:16]
    if name not in sys.modules:
        spec=importlib.util.spec_from_file_location(name,path)
        module=importlib.util.module_from_spec(spec);sys.modules[name]=module;spec.loader.exec_module(module)
    return sys.modules[name]


class EvaluationContext:
    def __init__(self,env):
        from robolab.core.world.world_state import get_world
        self.env=env;self.rules=load_rules(env.cfg.generated_evaluation_path)
        self.world=get_world(env)
        names=(*self.rules.TARGETS,self.rules.CONTAINER)
        self.geometry={n:self.rules.mesh_geometry(self.world._get_prim(n,env_id=0),env.device) for n in names}
        self.progress=self.rules.Progress(env.num_envs,env.device)

    def read(self):
        names=(*self.rules.TARGETS,self.rules.CONTAINER)
        poses={n:self.world.get_pose(n) for n in names}
        contacts={n:self.world.in_contact(n,'gripper',force_threshold=self.rules.CONTACT_THRESHOLD)
                  for n in self.rules.TARGETS}
        return self.rules.evaluate_frame(self.geometry,poses,contacts)


def context(env):
    if getattr(env,'_generated_evaluation_context',None) is None:
        env._generated_evaluation_context=EvaluationContext(env)
    return env._generated_evaluation_context


def success(env):return context(env).read()['success']


def timeout(env):
    return load_rules(env.cfg.generated_evaluation_path).timeout(env.episode_length_buf,env.max_episode_length)


class GeneratedEvaluationRecorder(RecorderTerm):
    def __init__(self,cfg,env):
        super().__init__(cfg,env)
        # Compatibility with native get_all_env_subtask_infos; this attribute
        # is a protocol marker, not a native ConditionalsStateMachine instance.
        self.subtask_state_machines=[]
        self.infos=[self._empty() for _ in range(env.num_envs)]
        self._events=[[] for _ in range(env.num_envs)]
        self.last_step=-1

    @staticmethod
    def _empty():return {'status':0,'completed':0,'total':6,'info':'generated evaluator','score':0.0}

    def _sync(self):
        ctx=context(self._env);step=int(self._env.episode_length_buf.max())
        if step!=self.last_step:
            old=ctx.progress.stage.clone();frame=ctx.read();scores=ctx.progress.step(frame)
            for eid in range(self._env.num_envs):
                states=ctx.progress.stage[eid].tolist()
                self.infos[eid]={'status':0,'completed':sum(states),'total':6,
                                 'info':str(dict(zip(ctx.rules.TARGETS,states))),
                                 'score':float(scores[eid])}
                if not torch.equal(old[eid],ctx.progress.stage[eid]):
                    self._events[eid].append({'step':step,'name':'PROGRESS_CHANGED','states':states,'score':float(scores[eid])})
            self.last_step=step
        return 'subtask',{'score':ctx.progress.score.to(torch.float32),
                          'completed':ctx.progress.stage.sum(-1).to(torch.uint8),
                          'stages':ctx.progress.stage.to(torch.uint8)}

    def record_post_step(self):return self._sync()
    def record_final_status(self):return self._sync()

    def reset(self,env_ids=None):
        ctx=getattr(self._env,'_generated_evaluation_context',None)
        if ctx is not None:ctx.progress.reset(env_ids)
        ids=range(self._env.num_envs) if env_ids is None else env_ids
        for eid in ids:self.infos[int(eid)]=self._empty();self._events[int(eid)]=[]
        self.last_step=-1

    def get_events(self,env_id=None):
        return self._events if env_id is None else self._events[env_id]

    def get_final_info(self,env_id=None):
        return self.infos if env_id is None else self.infos[env_id]

    def clear(self):pass


@configclass
class GeneratedEvaluationRecorderCfg(RecorderTermCfg):
    class_type: type[RecorderTerm]=GeneratedEvaluationRecorder


def configure(cfg,module_path):
    cfg.generated_evaluation_path=str(Path(module_path).resolve(strict=True))
    rules=load_rules(cfg.generated_evaluation_path)
    cfg.generated_evaluation_metadata=dict(rules.METADATA)
    difficulty=rules.METADATA['difficulty']
    if difficulty not in ('simple','moderate','complex'):
        raise ValueError('Unknown generated evaluator difficulty: '+difficulty)
    attributes=[v for v in cfg.task_attributes if v not in ('simple','moderate','complex')]
    cfg.task_attributes=attributes+[difficulty]
    cfg._task_attributes=list(cfg.task_attributes)
    cfg.subtasks=None
    cfg.recorders.record_subtask_completion=GeneratedEvaluationRecorderCfg()
