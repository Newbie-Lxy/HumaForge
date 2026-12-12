"""Native RoboLab Task factory for cloth storage, G1 Dex1 and task-owned GPU settings."""
import json
from pathlib import Path
import numpy as np
import torch
from isaaclab.utils import configclass
from isaaclab.managers import TerminationTermCfg, ObservationTermCfg, ObservationGroupCfg
from isaaclab.managers.recorder_manager import RecorderTerm, RecorderTermCfg
from .cloth_evaluation import Evaluator

def read(p):return json.loads(Path(p).read_text())
def context(env):
 if not hasattr(env,'_cloth_evaluator'):
  cloth=env.sim._autobench_cloth
  if cloth.view is None:cloth.initialize()
  env._cloth_evaluator=Evaluator(read(Path(env.cfg.cloth_package)/'requirements.json')['evaluation'],cloth.faces,cloth.areas)
  env._cloth_t0=env._sim_step_counter
 return env._cloth_evaluator

def state_frame(env):
 context(env)
 try:
  frame=env.sim._autobench_cloth.read()
  if not hasattr(env,'_cloth_hand_clearance'):env._cloth_hand_clearance=HandClearance(env)
  frame['hand_clear']=env._cloth_hand_clearance.clear(frame['positions'],frame['faces'])
  return {**frame,'time_s':(env._sim_step_counter-env._cloth_t0)*env.physics_dt}
 except Exception as exc:return {'read_error':str(exc)}

class HandClearance:
 """Conservative separation from live hand collider bounds, not contact-force inference."""
 def __init__(self,env):
  from pxr import Usd,UsdGeom,UsdPhysics
  self.robot=env.scene['robot'];self.bounds=[]
  cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy'])
  for prim in env.sim.stage.Traverse():
   if not prim.HasAPI(UsdPhysics.CollisionAPI) or '/robot/' not in str(prim.GetPath()):continue
   body=prim
   while body and not body.HasAPI(UsdPhysics.RigidBodyAPI):body=body.GetParent()
   if not body:continue
   name=body.GetName()
   if 'dex1' not in name and 'wrist_yaw' not in name:continue
   box=cache.ComputeRelativeBound(prim,body).ComputeAlignedRange()
   self.bounds.append((self.robot.body_names.index(name),np.array(box.GetMin())-.008,np.array(box.GetMax())+.008))
  if not self.bounds:raise RuntimeError('no hand collision geometry available')
 def clear(self,positions,faces):
  from .cloth_evaluation import clipped_fraction
  transforms=self.robot.root_physx_view.get_link_transforms()[0].cpu().numpy()
  for idx,lo,hi in self.bounds:
   pose=transforms[idx];q=pose[3:6];w=pose[6];d=positions-pose[:3]
   # Inverse quaternion application; PhysX tensor convention xyzw.
   local=d-2*w*np.cross(q,d)+2*np.cross(q,np.cross(q,d))
   triangles=local[faces];candidate=np.all(triangles.max(1)>=lo,1)&np.all(triangles.min(1)<=hi,1)
   if any(clipped_fraction(tri,lo,hi)>0 for tri in triangles[candidate]):return False
  return True
def result(env):return context(env).update(state_frame(env))
def success(env):return torch.tensor([result(env)['success']],device=env.device)
def invalid(env):return torch.tensor([not result(env)['valid_evaluation']],device=env.device)
def timeout(env):return torch.tensor([result(env)['timeout']],device=env.device)
@configclass
class Terminations:
 success=TerminationTermCfg(func=success)
 invalid=TerminationTermCfg(func=invalid)
 time_out=TerminationTermCfg(func=timeout,time_out=True)
class ClothRecorder(RecorderTerm):
 def reset(self,env_ids=None):
  cloth=getattr(self._env.sim,'_autobench_cloth',None)
  if cloth is not None:
   if cloth.view is None:cloth.initialize()
   cloth.reset()
  if hasattr(self._env,'_cloth_evaluator'):self._env._cloth_evaluator.reset()
  self._env._cloth_t0=self._env._sim_step_counter
 def record_post_physics_decimation_step(self):
  result(self._env);return None,None
 def record_post_step(self):
  r=result(self._env)
  return 'cloth',{'success':torch.tensor([r['success']],device=self._env.device),'process_score':torch.tensor([r['process_score']],device=self._env.device)}
 def record_final_status(self):return self.record_post_step()
@configclass
class ClothRecorderCfg(RecorderTermCfg):class_type=ClothRecorder

def task_scene(package,seed):
 import isaaclab.sim as sim
 from isaaclab.assets import AssetBaseCfg
 from .cloth import ClothAdapter
 package=Path(package);req=read(package/'requirements.json');binding=read(package/f'seed_{seed}.json')
 def spawn_cloth(prim_path,cfg,translation=None,orientation=None):
  simulation=sim.SimulationContext.instance()
  simulation._autobench_cloth=ClothAdapter(simulation,package/'asset',path='/World/TaskCloth',position=binding['position'],rotation=binding['rotation'])
  sim.standardize_xform_ops(simulation.stage.GetPrimAtPath('/World/TaskCloth'))
  return simulation.stage.GetPrimAtPath('/World/TaskCloth')
 attrs={'ground':AssetBaseCfg(prim_path='/World/ground',spawn=sim.GroundPlaneCfg()),'cloth':AssetBaseCfg(prim_path='/World/TaskCloth',spawn=sim.UsdFileCfg(usd_path=str(package/'asset/visual.usda'),func=spawn_cloth))}
 center=req['evaluation']['container']['center'];sx,sy,sz=req['basket_size_m'];th=.025
 boxes=[('bottom',(sx+2*th,sy+2*th,th),(0,0,th/2)),('left',(th,sy+2*th,sz),(-sx/2-th/2,0,sz/2)),('right',(th,sy+2*th,sz),(sx/2+th/2,0,sz/2)),('front',(sx,th,sz),(0,-sy/2-th/2,sz/2)),('back',(sx,th,sz),(0,sy/2+th/2,sz/2)),('table',(.8,.8,.04),(-.9,0,.6))]
 for name,size,pos in boxes:
  xyz=tuple(np.asarray(center)+pos)
  attrs[name]=AssetBaseCfg(prim_path='/World/'+name,spawn=sim.CuboidCfg(size=size,collision_props=sim.CollisionPropertiesCfg(contact_offset=.005),visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.32,.28,.2) if name=='table' else (.32,.4,.38))),init_state=AssetBaseCfg.InitialStateCfg(pos=xyz))
 return configclass(type('ClothScene',(),attrs))

def factory(*,task_class,device,seed):
 import isaaclab.sim as sim
 import isaaclab.envs.mdp as mdp
 from isaaclab.assets import AssetBaseCfg
 from isaaclab.sensors import CameraCfg
 from robolab.core.environments.config import generate_scene_env_cfg,generate_task_env_cfg
 from robolab.core.environments.runtime import create_env
 from robolab.core.observations.observation_utils import generate_obs_cfg
 from autobench.runtime.g1_dex1 import candidate_resources,make_isaac_configs
 package=Path(task_class.package);req=read(package/'requirements.json')
 from .cloth_package import verify_package
 verify_package(package)
 if seed not in req['seeds']:raise ValueError('seed not in frozen package')
 if not device.startswith('cuda'):raise ValueError('particle cloth requires GPU simulation')
 resources=candidate_resources({'candidate_id':'bigym_g1_dex1_v2','experimental_opt_in':True});Robot,Actions,contacts=make_isaac_configs(resources['usd_path'],resources['report'])
 robot_cfg=Robot().robot;robot_cfg.init_state.pos=(-.9,-.9,.8)
 Robot=configclass(type('ClothG1',(Robot,),{'robot':robot_cfg}))
 @configclass
 class Cameras:
  inspection_camera=CameraCfg(prim_path='/World/inspection_camera',width=640,height=480,data_types=['rgb'],spawn=sim.PinholeCameraCfg(focal_length=18.,horizontal_aperture=26.,clipping_range=(.05,30.)))
 @configclass
 class Lights:
  dome=AssetBaseCfg(prim_path='/World/light',spawn=sim.DomeLightCfg(intensity=1200.))
 task_class.scene=task_scene(package,seed)
 scene=generate_scene_env_cfg(task_class,Robot,camera_cfg=[Cameras],lighting_cfg=Lights,background_cfg=None)
 @configclass
 class Proprio(ObservationGroupCfg):
  q=ObservationTermCfg(func=mdp.joint_pos)
  dq=ObservationTermCfg(func=mdp.joint_vel)
  def __post_init__(self):self.enable_corruption=False;self.concatenate_terms=False
 obs=generate_obs_cfg({'proprio':Proprio()})()
 cfg=generate_task_env_cfg(task_class,scene,obs,Actions(),contacts,dt=.005,render_interval=4,decimation=4,seed=seed,num_envs=1,ee_recorder_bodies={})()
 cfg.cloth_package=str(package);cfg.sim.device=device;cfg.sim.use_fabric=False;cfg.sim.enable_scene_query_support=True;cfg.recorders.cloth=ClothRecorderCfg()
 cfg.task_attributes=['cloth','storage','humanoid','difficulty_uncalibrated'];cfg._task_attributes=cfg.task_attributes
 env,cfg=create_env(cfg,device=device,seed=seed,num_envs=1,use_fabric=False)
 original_render=env.sim.render
 def render_live_cloth(*args,**kwargs):
  cloth=env.sim._autobench_cloth
  if cloth.view is not None:cloth.read()
  return original_render(*args,**kwargs)
 env.sim.render=render_live_cloth
 return env,cfg
