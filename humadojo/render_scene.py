"""Real D1 simulation snapshots. Stand-hold is not a task completion controller."""
import argparse,json,math,time,hashlib,sys,shutil
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--task',required=True);p.add_argument('--scene-seed',type=int,default=1001);p.add_argument('--out',required=True);p.add_argument('--draft',action='store_true');p.add_argument('--all-preview-views',action='store_true');p.add_argument('--p01-passive',choices=['implicit','explicit'],default='implicit');p.add_argument('--p01-activate-drives',action='store_true',default=True);p.add_argument('--p01-candidate-damping',type=float,default=.00002);p.add_argument('--p01-default-sleep',action='store_true');p.add_argument('--p01-passive-target-cache',action='store_true');p.add_argument('--p01-reset-pose-v2',action='store_true');p.add_argument('--p01-analytic-capsules',action='store_true');p.add_argument('--p01-exact-inertia',action='store_true');p.add_argument('--p01-dt',type=float,default=.0004);p.add_argument('--p01-solver',choices=['pgs','tgs'],default='pgs');p.add_argument('--settle-seconds',type=float);p.add_argument('--chair-support-probe',action='store_true');AppLauncher.add_app_launcher_args(p);args,_=p.parse_known_args();args.enable_cameras=True
app=AppLauncher(args).app

def main():
 import torch,numpy as np
 from PIL import Image,ImageDraw
 from pxr import UsdGeom,UsdShade,UsdLux,Gf,Sdf
 import isaaclab.sim as sim
 from isaaclab.assets import AssetBaseCfg,RigidObjectCfg,ArticulationCfg
 from isaaclab.actuators import ImplicitActuatorCfg
 from isaaclab.sensors import CameraCfg,ContactSensorCfg
 from isaaclab.utils import configclass
 from robolab.constants import set_output_dir
 from robolab.core.environments.config import generate_scene_env_cfg,generate_task_env_cfg
 from robolab.core.environments.runtime import create_env
 from robolab.core.environments.base import TerminationsCfg
 from robolab.core.observations.observation_utils import generate_image_obs_from_cameras,generate_obs_cfg
 from robolab.core.task.task import Task
 from autobench.runtime.g1_dex1 import candidate_resources,make_isaac_configs
 from scenes import scene
 from r3_finish import apply
 from passive_runtime import PassiveRuntime
 B=Path(__file__).parent;W=B.parent.parent;s=scene(args.task,seed=args.scene_seed);L,V,H=s['room'];A=B/'assets'
 if args.p01_analytic_capsules:
  assert args.task=='P01'
  for o in s['objects']:
   if o['asset'] in ['display_cord_p01_v2','lamp_cord_p01_v2']:o['asset']=o['asset'].replace('_v2','_v3')
  s['notes'].append('Analytic capsule contact representation; same native geometry within17.4micrometres tessellation bound. All collisions, source mass/inertia and SI law retained.')
 if args.p01_reset_pose_v2:
  assert args.task=='P01'
  reset=json.loads((A/'p01_reset_pose_v2.json').read_text())
  for o in s['objects']:
   if o['name'] in reset['cords']:o['joints']=reset['cords'][o['name']]['joint_q']
   if o['name'] in reset['plugs']:o.update(reset['plugs'][o['name']])
  s['notes']=[v for v in s['notes']if not v.startswith('Initial cable joint angles')]+['Initial pose from driven original-SI20s physical run '+reset['source']+'; reset once at zero velocity and independently settle. Source run did not pass rest; cache is not acceptance.']
 if args.chair_support_probe:
  assert args.task=='C01'
  chair=next(o for o in s['objects'] if o['name']=='chair');chair['pos']=(4.02,.45,.004);chair['yaw']=-math.pi/2;s['robot']=[4.02,.45,1.247];s['robot_yaw']=0.
  s['notes'].append('Diagnostic initialized-on-chair stand hold only. No claim of climbing onto chair or taking the box.')
 out=Path(args.out);out.mkdir(parents=True,exist_ok=False);set_output_dir(str(out));(out/'scene_spec.json').write_text(json.dumps(s,ensure_ascii=False,indent=2))
 prov=json.loads((A/'asset_provenance.json').read_text())
 from robot_deployment import resource as free_resource,check_free_robot
 resource=free_resource();Base,Actions,_=make_isaac_configs(resource['usd_path'],resource['report'])
 rc=Base().robot.copy();rc.spawn.articulation_props.enabled_self_collisions=True;rc.init_state.pos=tuple(s['robot']);rc.init_state.rot=(math.cos(s['robot_yaw']/2),0,0,math.sin(s['robot_yaw']/2));Robot=configclass(type('R3Robot',(Base,),{'robot':rc}))
 if args.chair_support_probe:
  rc.spawn.articulation_props.sleep_threshold=0.
  for pattern in list(rc.init_state.joint_pos):
   if any(x in pattern for x in ['shoulder','elbow','wrist']):del rc.init_state.joint_pos[pattern]
  for side in ['left','right']:
   for joint_name in ['shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw']:rc.init_state.joint_pos[side+'_'+joint_name+'_joint']=0.
   rc.init_state.joint_pos[side+'_shoulder_roll_joint']=.2 if side=='left' else -.2
 from u04_support import Garments
 garments=Garments()
 members={}
 for item in s.get('garments',[]):
  for key in ['asset','seed_path']:
   if item.get(key):item[key]=str(B/item[key])
  members['garment_'+item['name']]=AssetBaseCfg(prim_path='/World/U04_'+item['name'],spawn=sim.UsdFileCfg(usd_path='',func=garments.spawn_factory(item)))
 for b in s['boxes']:
  col=(.16,.36,.26) if b['finish']=='mark' else (.65,.63,.58)
  members[b['name']]=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/'+b['name'],spawn=sim.CuboidCfg(size=tuple(b['size']),collision_props=sim.CollisionPropertiesCfg() if b['collision'] else None,visual_material=sim.PreviewSurfaceCfg(diffuse_color=col,roughness=.7)),init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(b['pos'])))
 for assembly in s.get('assemblies',[]):
  members[assembly['name']]=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/'+assembly['name'],spawn=sim.UsdFileCfg(usd_path=str(A/(assembly.get('usd_asset',assembly['asset'])+'.usda')),activate_contact_sensors=True,collision_props=sim.CollisionPropertiesCfg(contact_offset=.0001,rest_offset=0.),rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=48,solver_velocity_iteration_count=16)),init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(assembly['pos']),rot=tuple(assembly['rot'])))
 for o in s['objects']:
  path=A/(o['asset']+'.usda');assert path.is_file(),path
  state=dict(pos=tuple(o['pos']),rot=tuple(o.get('rot',(math.cos(o['yaw']/2),0,0,math.sin(o['yaw']/2)))))
  spawn=sim.UsdFileCfg(usd_path=str(path),activate_contact_sensors=o['kind']!='fixed')
  if args.task=='P03':
   spawn.collision_props=sim.CollisionPropertiesCfg(contact_offset=.00003,rest_offset=0.)
   if o['kind']!='fixed':spawn.rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=128,solver_velocity_iteration_count=32,sleep_threshold=0.)
  if args.task=='P04' and o['asset'] in ['e27_bulb','parts_tray_p04']:
   spawn.collision_props=sim.CollisionPropertiesCfg(contact_offset=.0001,rest_offset=0.)
  if args.task in ['H03','I01','I04']:
   spawn.collision_props=sim.CollisionPropertiesCfg(contact_offset=.00001 if args.task=='I01' else .0001,rest_offset=0.)
   spawn.rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=128 if args.task=='I01' else 64,solver_velocity_iteration_count=32 if args.task=='I01' else 16)
  if args.chair_support_probe and o['name']=='chair':spawn.rigid_props=sim.RigidBodyPropertiesCfg(sleep_threshold=0.)
  if o['kind']=='articulation':
   spawn.articulation_props=sim.ArticulationRootPropertiesCfg(enabled_self_collisions=True,solver_position_iteration_count=16,solver_velocity_iteration_count=4)
   if args.task in ['U01','U03']:
    spawn.articulation_props.solver_position_iteration_count=128;spawn.articulation_props.solver_velocity_iteration_count=32
    spawn.rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=128,solver_velocity_iteration_count=32)
   members[o['name']]=ArticulationCfg(prim_path='{ENV_REGEX_NS}/'+o['name'],spawn=spawn,init_state=ArticulationCfg.InitialStateCfg(**state,joint_pos=o['joints'] or {'.*':0.},joint_vel={'.*':0.}),actuators={'passive':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=0.)})
  if o['kind']=='articulation' and o['asset'] in ['courtyard_door_i04_v1','courtyard_door_i04_push_only_v2']:
   members[o['name']].actuators={'native':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=0.,effort_limit_sim=80.,velocity_limit_sim=2.)}
  if o['kind']=='articulation' and o['asset']=='wheelchair':
   members[o['name']].actuators={'native':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=None,damping=None,effort_limit_sim=None,velocity_limit_sim=None)}
   spawn.articulation_props.solver_position_iteration_count=64 if args.task in ['I02','H05'] else 32;spawn.articulation_props.solver_velocity_iteration_count=16 if args.task in ['I02','H05'] else 1
   native_spawn=spawn.func
   def spawn_wheelchair(prim_path,config,*a,**kw):
    result=native_spawn(prim_path,config,*a,**kw)
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import PhysxSchema,UsdPhysics
    for pr in get_current_stage().Traverse():
     if pr.IsA(UsdPhysics.Scene):PhysxSchema.PhysxSceneAPI.Apply(pr).CreateCollisionSystemAttr('PCM')
     if '/wheelchair/' in str(pr.GetPath()) and pr.HasAPI(UsdPhysics.RigidBodyAPI):PhysxSchema.PhysxRigidBodyAPI.Apply(pr).CreateEnableCCDAttr(True)
    return result
   spawn.func=spawn_wheelchair
   members[o['name']].spawn=spawn
  if o['kind']=='articulation' and o['asset'] in ['display_cord_p01_v2','lamp_cord_p01_v2','display_cord_p01_v3','lamp_cord_p01_v3']:
   spawn.articulation_props.enabled_self_collisions=True
   spawn.articulation_props.solver_position_iteration_count=128;spawn.articulation_props.solver_velocity_iteration_count=32
   spawn.rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=128,solver_velocity_iteration_count=32,sleep_threshold=.00005 if args.p01_default_sleep else 0.)
   spawn.collision_props=sim.CollisionPropertiesCfg(contact_offset=.00005,rest_offset=0.)
   members[o['name']].spawn=spawn
   if args.p01_activate_drives:
    from p01_support import spawn_with_passive_drives
    spawn.func=spawn_with_passive_drives
   if args.p01_exact_inertia:
    from p01_support import spawn_with_mesh_inertia
    spawn.func=spawn_with_mesh_inertia
   members[o['name']].actuators={'native_cable':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=.005 if args.p01_passive=='implicit' else 0.,damping=args.p01_candidate_damping if args.p01_passive=='implicit' else 0.,effort_limit_sim=.02,velocity_limit_sim=8.)}
  if o['kind']=='articulation' and o['asset']=='pedal_bin':
   members[o['name']].actuators={'native':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping={'pedal_hinge':.12,'lid_hinge':.025,'wheel_hinge':.01})}
  if o['kind']=='articulation' and o['asset'] in ['laptop_gpu','laptop_gpu_visual_v2']:
   law=json.loads((A/'laptop_gpu_report.json').read_text())['native_effort_law']
   spawn.articulation_props.solver_position_iteration_count=64;spawn.articulation_props.solver_velocity_iteration_count=16
   spawn.collision_props=sim.CollisionPropertiesCfg(contact_offset=.0001,rest_offset=0.)
   members[o['name']].actuators={'native':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=law['damping'],effort_limit_sim=2.,velocity_limit_sim=1.5)}
  if o['kind']=='articulation' and o['asset']=='ladder':
   spawn.articulation_props.enabled_self_collisions=False
   spawn.articulation_props.solver_position_iteration_count=32;spawn.articulation_props.solver_velocity_iteration_count=1
   spawn.rigid_props=sim.RigidBodyPropertiesCfg(solver_position_iteration_count=32,solver_velocity_iteration_count=1)
   members[o['name']].actuators={'native':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=.15,effort_limit_sim=35.,velocity_limit_sim=1.5)}
   original_spawn=spawn.func
   def spawn_ladder(prim_path,config,*a,**kw):
    result=original_spawn(prim_path,config,*a,**kw)
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import PhysxSchema,UsdPhysics
    for pr in get_current_stage().Traverse():
     if pr.IsA(UsdPhysics.Scene):PhysxSchema.PhysxSceneAPI.Apply(pr).CreateCollisionSystemAttr('PCM')
     if '/ladder/' in str(pr.GetPath()) and pr.HasAPI(UsdPhysics.RigidBodyAPI):PhysxSchema.PhysxRigidBodyAPI.Apply(pr).CreateEnableCCDAttr(True)
    return result
   spawn.func=spawn_ladder
  if o['kind']=='rigid':members[o['name']]=RigidObjectCfg(prim_path=('{ENV_REGEX_NS}/'+o['assembly']+'/'+o['subprim']) if o.get('assembly') else '{ENV_REGEX_NS}/'+o['name'],spawn=None if o.get('assembly') else spawn,init_state=RigidObjectCfg.InitialStateCfg(**state))
  elif o['kind']=='fixed':members[o['name']]=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/'+o['name'],spawn=spawn,init_state=AssetBaseCfg.InitialStateCfg(**state))
 if args.task=='P01' and (A/'p01_cords.json').exists():
  from p01_support import endpoint_factory
  for m in json.loads((A/'p01_cords.json').read_text()).values():
   members[m['name']+'_plug_connection']=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/'+m['name']+'_plug_connection',spawn=sim.UsdFileCfg(usd_path='',func=endpoint_factory(m)))
 members['light']=AssetBaseCfg(prim_path='/World/Light',spawn=sim.DomeLightCfg(intensity=1000 if args.task=='I04' else 650,color=(1.,1.,1.),**({'texture_file':str(A/'courtyard_pbr/kloppenheim_06_puresky.hdr')} if args.task=='I04' else {})))
 light_span=s.get('indoor_length',L)
 for i in range(max(2,round(light_span/3))):members['light_'+str(i)]=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/light_'+str(i),spawn=sim.DiskLightCfg(intensity=s.get('ceiling_light_intensity',3000),radius=.48,color=(1.,.95,.88)),init_state=AssetBaseCfg.InitialStateCfg(pos=((i+.5)*light_span/max(2,round(light_span/3)),0,H-.1)))
 members['overview_camera']=CameraCfg(prim_path='{ENV_REGEX_NS}/overview_camera',width=1500,height=950,data_types=['rgb'],spawn=sim.PinholeCameraCfg(focal_length=s.get('camera_focal_length') or (22 if s['overview_cutaway'] else 19),horizontal_aperture=36,clipping_range=(.05,100)))
 torso=resource['report']['body_paths']['torso_link'].split('/',2)[2]
 members['robot_camera']=CameraCfg(prim_path='{ENV_REGEX_NS}/robot/'+torso+'/benchmark_rgb',width=640,height=480,data_types=['rgb'],spawn=sim.PinholeCameraCfg(focal_length=17,horizontal_aperture=24,clipping_range=(.03,50)),offset=CameraCfg.OffsetCfg(pos=(.10,0,.25),rot=(.5,-.5,.5,-.5),convention='ros'))
 members['robot_contacts']=ContactSensorCfg(prim_path='{ENV_REGEX_NS}/robot/pelvis/.*',update_period=0.,history_length=1)
 if args.chair_support_probe:
  for side in ['left','right']:
   suffix=resource['report']['body_paths'][side+'_ankle_roll_link'].split('/',2)[2]
   members['chair_foot_'+side]=ContactSensorCfg(prim_path='{ENV_REGEX_NS}/robot/'+suffix,filter_prim_paths_expr=['{ENV_REGEX_NS}/chair'],update_period=0.,max_contact_data_count_per_prim=256)
 if args.chair_support_probe:members['chair_ground']=ContactSensorCfg(prim_path='{ENV_REGEX_NS}/chair',filter_prim_paths_expr=['{ENV_REGEX_NS}/floor/geometry/mesh'],update_period=0.,max_contact_data_count_per_prim=512)
 if args.task=='U03':
  from u03_runtime_guard import sensor_members
  members.update(sensor_members(resource))
 if args.task=='U02':
  from u02_runtime_guard import sensor_members
  members.update(sensor_members(resource))
 Scene=configclass(type('R3Scene',(),members));task=type('R3Task',(Task,),{'scene':Scene,'instruction':s['design']['public_instruction'],'terminations':TerminationsCfg,'contact_object_list':[],'episode_length_s':30.})
 sc=generate_scene_env_cfg(task,Robot);obs=generate_obs_cfg({'viewport_cam':generate_image_obs_from_cameras(Scene)()})
 physics_dt=.0002 if args.task=='P03' else args.p01_dt if args.task=='P01' else 1/960 if args.task=='U04' else .0005 if args.task=='P04' else .0005 if args.task in ['C03','I01','I04','I02','H05'] else .001 if args.task in ['S02','U01','U02','U03','C02','C04','H02','H03','H01','P01'] or args.chair_support_probe else .005
 physical_device='cpu' if args.task in ['C03','P03','S02','U01','U02','U03','I01','I04','I02','H05','C02','C04','H02','H03','H01','P01'] or args.chair_support_probe else args.device
 C=generate_task_env_cfg(task,sc,obs(),Actions(),contact_gripper=None,dt=physics_dt,decimation=round(.02/physics_dt),render_interval=round(.02/physics_dt),seed=args.scene_seed,ee_recorder_bodies=Base.ee_recorder_bodies,object_state_obs=False)
 cfg=C();cfg.sim.device=physical_device;cfg.recorders=None
 if args.task in ['C03','P03','P01']:
  cfg.sim.physx.solver_type=0;cfg.sim.physx.max_position_iteration_count=128;cfg.sim.physx.max_velocity_iteration_count=32
 if args.task in ['I02','H05']:
  cfg.sim.physx.solver_type=0;cfg.sim.physx.max_position_iteration_count=128;cfg.sim.physx.max_velocity_iteration_count=32
 if args.task in ['I01','I02','H05','P04']:
  cfg.sim.physx.enable_ccd=True;cfg.sim.physx.enable_external_forces_every_iteration=True;cfg.sim.physx.enable_stabilization=False
  import carb
  from omni.physx.bindings._physx import SETTING_COLLISION_APPROXIMATE_CYLINDERS
  carb.settings.get_settings().set_bool(SETTING_COLLISION_APPROXIMATE_CYLINDERS,False)
 if args.task in ['I01','I04','U01','U03','H01','P01'] or args.chair_support_probe:cfg.sim.physx.solver_type=0
 for f in ['gpu_temp_buffer_capacity','gpu_heap_capacity','gpu_collision_stack_size']:setattr(cfg.sim.physx,f,128*1024*1024)
 cfg.sim.render.enable_direct_lighting=True;cfg.sim.render.enable_shadows=True;cfg.sim.render.enable_ambient_occlusion=True;cfg.sim.render.enable_global_illumination=True;cfg.sim.render.samples_per_pixel=16
 if args.task=='P01':cfg.sim.physx.solver_type=1 if args.p01_solver=='tgs' else 0
 if args.task=='U04':
  from multirate import environment_class
  import robolab.core.environments.runtime as env_runtime
  original_env=env_runtime.RobolabEnv;env_runtime.RobolabEnv=environment_class(original_env)
  cfg.decimation=20;cfg.sim.render_interval=20
  try:env,cfg=create_env(cfg,device=physical_device,seed=args.scene_seed,rendering_mode='quality')
  finally:env_runtime.RobolabEnv=original_env
 else:env,cfg=create_env(cfg,device=physical_device,seed=args.scene_seed,rendering_mode='quality')
 stage=env.sim.stage;robot=env.scene['robot'];cam=env.scene['overview_camera'];rcam=env.scene['robot_camera']
 for i,v in enumerate(s.get('practical_lights',[])):
  light=UsdLux.RectLight.Define(stage,'/World/RouteLED_'+str(i));light.CreateWidthAttr(v['width']);light.CreateHeightAttr(v['height']);light.CreateIntensityAttr(v['intensity']);light.CreateColorAttr(Gf.Vec3f(*v['color']));UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(*v['pos']))
 daylight=UsdLux.RectLight.Define(stage,'/World/WindowDaylight');daylight.CreateWidthAttr(1.2);daylight.CreateHeightAttr(1.35);daylight.CreateIntensityAttr(10000);daylight.CreateColorAttr(Gf.Vec3f(.92,.96,1.));dx=UsdGeom.Xformable(daylight);dx.AddTranslateOp().Set(Gf.Vec3d(.06,0,1.5));dx.AddOrientOp().Set(Gf.Quatf(.70710678,0,-.70710678,0))
 def material(n,col,metal=0):
  m=UsdShade.Material.Define(stage,'/World/Looks/'+n);sh=UsdShade.Shader.Define(stage,str(m.GetPath())+'/Surface');sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col));sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.5);sh.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(metal);m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return m
 shell=material('G1_shell',(.67,.70,.73),.3);joint=material('G1_joint',(.045,.052,.06),.2);white=material('window_white',(.68,.7,.7));glass=material('window_daylight',(.75,.83,.91));UsdShade.Shader(stage.GetPrimAtPath(str(glass.GetPath())+'/Surface')).CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.2,1.4,1.7))
 # The MJCF importer loses several per-geom RGBA bindings (head becomes white).
 # Restore the exact native XML palette by mesh identity, not by body name.
 import xml.etree.ElementTree as ET
 native_palette={g.get('mesh'):tuple(float(v) for v in g.get('rgba').split()[:3]) for g in ET.parse(resource['xml_path']).findall('.//geom') if g.get('mesh') and g.get('rgba')}
 palette_materials={c:material('G1_native_'+str(i),c,.12) for i,c in enumerate(sorted(set(native_palette.values())))}
 for pr in stage.Traverse():
  path=str(pr.GetPath())
  if pr.IsA(UsdGeom.Mesh) and '/robot/' in path and '/visuals/' in path:
   key=path.split('/visuals/')[1].split('/')[0]
   if key in native_palette:UsdShade.MaterialBindingAPI.Apply(pr).Bind(palette_materials[native_palette[key]])
  if pr.IsA(UsdGeom.Mesh) and '/window_' in path and '/vis_' in path:UsdShade.MaterialBindingAPI.Apply(pr).Bind(glass if path.endswith('/glazed_sash/vis_10') else white,bindingStrength=UsdShade.Tokens.strongerThanDescendants)
 architecture=apply(stage,s['boxes'])
 from labels import scene_labels
 scene_labels(stage,s['labels'],A)
 for n in ['render_scene.py','scenes.py','r3_finish.py','passive_runtime.py','labels.py']:shutil.copy2(B/n,out/n)
 check_free_robot(stage)
 env.reset_eval_state();env.reset();garments.initialize();passive=PassiveRuntime(env,s,A)
 cords=None
 if args.task=='P01' and (A/'p01_cords.json').exists():
  from p01_support import Cords
  cords=Cords(env,A,mode=args.p01_passive,damping=args.p01_candidate_damping)
  if args.p01_passive_target_cache:
   from p01_support import enable_unchanged_passive_targets
   enable_unchanged_passive_targets(cords)
 if args.chair_support_probe:
  print('ROBOT_RUNTIME_AUDIT',robot.is_fixed_base,[(str(p.GetPath()),p.GetAttribute('physxRigidBody:disableGravity').Get(),p.GetAttribute('physics:kinematicEnabled').Get()) for p in stage.Traverse() if str(p.GetPath()).startswith('/World/envs/env_0/robot') and p.HasAPI(__import__('pxr.UsdPhysics',fromlist=['RigidBodyAPI']).RigidBodyAPI)],flush=True)
  print('GRAVITY_FLAGS',robot.root_physx_view.get_disable_gravities().cpu().tolist(),flush=True)
  print('PHYSX_METHODS',[x for x in dir(robot.root_physx_view) if any(k in x for k in ['grav','fixed','kinematic'])],flush=True)
 guard=None
 if args.task=='U03':
  from u03_runtime_guard import U03RuntimeGuard
  guard=U03RuntimeGuard(env)
 if args.task=='U02':
  from u02_runtime_guard import U02RuntimeGuard
  guard=U02RuntimeGuard(env)
 original_step=env.sim.step;chair_substeps=[]
 def step(*a,**kw):
  passive.step(physics_dt)
  if cords:cords.step()
  ret=original_step(*a,**kw)
  if args.chair_support_probe:chair_substeps.append([env.scene['chair_foot_'+side].contact_physx_view.get_contact_force_matrix(dt=physics_dt).cpu().numpy().reshape(-1,3)[0].tolist() for side in ['left','right']])
  return ret
 env.sim.step=step
 if args.chair_support_probe:ground_forces=[]
 term=env.action_manager.get_term('wbc');action=torch.zeros((1,21),device=env.device);action[:,3]=.74;action[:,4:18]=robot.data.default_joint_pos[:,term.ids[15:]]
 states={'robot':[]};dynamic=[o['name'] for o in s['objects'] if o['kind']!='fixed'];states.update({n:[] for n in dynamic});art_states={o['name']:[] for o in s['objects'] if o['kind']=='articulation'};joint_states={n:[] for n in art_states};contacts=[];start=time.monotonic()
 chair_forces=[]
 settle_steps=1000 if args.task=='P01' else 500 if args.task=='I02' else 300 if args.task=='P04' else 600 if args.task=='H05' else 250
 if args.settle_seconds is not None:
  assert 1<=args.settle_seconds<=25
  settle_steps=round(args.settle_seconds/.02)
 for i in range(settle_steps):
  env.step(action)
  garments.sample()
  if cords:cords.sample()
  if guard:guard.update((i+1)*.02)
  if args.chair_support_probe:ground_forces.append(env.scene['chair_ground'].data.force_matrix_w.cpu().numpy().copy())
  if args.chair_support_probe:chair_forces.append([env.scene['chair_foot_'+side].data.force_matrix_w[0,0,0].cpu().tolist() for side in ['left','right']])
  for n in states:states[n].append(env.scene[n].data.root_state_w[0].cpu().numpy().copy())
  for n in art_states:
   art_states[n].append(env.scene[n].data.body_state_w[0].cpu().numpy().copy());joint_states[n].append(np.stack([env.scene[n].data.joint_pos[0].cpu().numpy(),env.scene[n].data.joint_vel[0].cpu().numpy()]))
  contacts.append(env.scene['robot_contacts'].data.net_forces_w[0].cpu().numpy().copy())
  if i%50==0:
   print('settling',args.task,i,states['robot'][-1][:3],flush=True)
   if cords:print('cord motion',[(n,float(np.linalg.norm(art_states[n][-1][:,7:10],axis=1).max()),float(np.abs(joint_states[n][-1][1]).max()))for n in ['display_cord','lamp_cord']],flush=True)
 states={n:np.array(v) for n,v in states.items()};r=states['robot'];q=r[-50:,3:7];upright=bool(np.all(1-2*(q[:,1]**2+q[:,2]**2)>.94));settled=bool(upright and np.max(np.linalg.norm(r[-50:,7:10],axis=1))<.12 and r[-1,2]>.6)
 object_checks={n:dict(max_last_s_speed=float(np.max(np.linalg.norm(states[n][-50:,7:10],axis=1))),finite=bool(np.isfinite(states[n]).all()),final_xyz=states[n][-1,:3].tolist()) for n in dynamic}
 for n in art_states:
  a=np.array(art_states[n]);j=np.array(joint_states[n]);object_checks[n]['max_body_speed']=float(np.max(np.linalg.norm(a[-50:,:,7:10],axis=2)));object_checks[n]['max_joint_speed']=float(np.max(np.abs(j[-50:,1,:])));object_checks[n]['final_joint_positions']=j[-1,0,:].tolist();object_checks[n]['joint_names']=env.scene[n].joint_names
 placement_ok=all(np.linalg.norm(np.array(object_checks[o['name']]['final_xyz'])-np.array(o['pos']))<.04 for o in s['objects'] if o['kind']!='fixed')
 cargo_ok=True
 if args.task=='U03':
  names=env.scene['cart'].body_names;idx=names.index('secured_load');a=np.array(art_states['cart']);v=a[-50:,idx,:3]-states['cart'][-50:,:3];q=states['cart'][-50:,3:7];cross=np.cross(q[:,1:],v);local=v-2*q[:,:1]*cross+2*np.cross(q[:,1:],cross);error=np.linalg.norm(local-np.array([0,-.1,.204]),axis=1)
  object_checks['cart']['cargo_restraint_max_error_m']=float(error.max());object_checks['cart']['body_names']=names;cargo_ok=bool(error.max()<.002)
 if cords:
  cords.prepare_render();cord_receipt=cords.receipt();(out/'cord_runtime_receipt.json').write_text(json.dumps(cord_receipt,indent=2));cargo_ok=cargo_ok and all(x['last_s_max_endpoint_error_m']<.002 for x in cord_receipt)
 cloth_checks=garments.save(out);cloth_stable=all(v['finite'] and not v['attachments'] and v['last_s_max_node_speed']<.05 and v['last_s_p99_speed']<.02 and v['min_z_m']>.36 for v in cloth_checks.values())
 stable=cloth_stable and all(v.get('max_body_speed',0)<.03 and v.get('max_joint_speed',0)<.1 and v['finite'] and v['max_last_s_speed']<.03 for v in object_checks.values());status='SETTLED / TASK UNVERIFIED' if settled and stable and placement_ok and cargo_ok else 'SETTLING FAILED / DIAGNOSTIC'
 if args.chair_support_probe:status='INITIALIZED CHAIR SUPPORT PROBE / NOT TASK EXECUTION'
 np.savez_compressed(out/'settling.npz',time_s=np.arange(1,len(r)+1)*.02,robot_contact_forces=np.array(contacts),**states,**{n+'_bodies':np.array(v) for n,v in art_states.items()},**{n+'_joints':np.array(v) for n,v in joint_states.items()})
 if args.chair_support_probe:np.save(out/'chair_ground_forces.npy',np.array(ground_forces))
 hidden=architecture['cutaway_hidden']+s.get('extra_roof_visuals',[])
 lows=architecture.get('cutaway_low',[])
 def visibility(hide):
  for path in hidden:
   pr=stage.GetPrimAtPath(path)
   if pr.IsValid():UsdGeom.Imageable(pr).GetVisibilityAttr().Set('invisible' if hide else 'inherited')
  for path in lows:UsdGeom.Imageable(stage.GetPrimAtPath(path)).GetVisibilityAttr().Set('inherited' if hide else 'invisible')
 for path in lows:UsdGeom.Imageable(stage.GetPrimAtPath(path)).GetVisibilityAttr().Set('invisible')
 import carb
 settings=carb.settings.get_settings();settings.set('/rtx/rendermode','PathTracing');settings.set('/rtx/pathtracing/spp',8 if args.draft else 16);settings.set('/rtx/pathtracing/totalSpp',128 if args.draft else 512);settings.set('/rtx/pathtracing/maxBounces',6);settings.set('/rtx/pathtracing/optixDenoiser/enabled',True)
 def capture(name,sensor,note):
  for _ in range(24 if args.draft else 40):env.sim.render();sensor.update(.02,force_recompute=True)
  im=Image.fromarray(sensor.data.output['rgb'][0,:,:,:3].cpu().numpy());canvas=Image.new('RGB',(im.width,im.height+48),(13,19,27));canvas.paste(im,(0,48));dr=ImageDraw.Draw(canvas);dr.text((12,7),f'{args.task} | D1 seed{args.scene_seed} | {name} | {status}',fill='white');dr.text((12,28),note,fill=(180,205,215));canvas.save(out/(name+'.png'))
 for n,(eye,target) in s['cameras'].items():
  if (args.draft or (not args.all_preview_views and not(settled and stable and placement_ok and cargo_ok))) and n!='overview':continue
  # Main and interaction photographs retain every wall. Only roof is removed
  # for the straight-down diagnostic layout; collisions are never changed.
  visibility(False)
  if n=='layout' or (n=='overview' and s.get('overview_roof_only',False)):
   for path in hidden:
    if any(token in path.rsplit('/',1)[-1] for token in ['ceiling','fixture','diffuser','route_lamp']):UsdGeom.Imageable(stage.GetPrimAtPath(path)).GetVisibilityAttr().Set('invisible')
  note='roof removed for diagnostic view; all walls/collisions retained' if n=='layout' or (n=='overview' and s.get('overview_roof_only',False)) else 'complete walls; external observer camera'
  cam.set_world_poses_from_view(torch.tensor([eye],device=env.device),torch.tensor([target],device=env.device));capture(n,cam,'Real Isaac Sim | Path Tracing | '+note)
 visibility(False)
 if not args.draft and (args.all_preview_views or (settled and stable and placement_ok and cargo_ok)):capture('robot_initial',rcam,'Actual torso-mounted RGB | complete physical room | after physics relaxation; see status')
 mass={}
 if args.task=='I02':
  from pxr import PhysxSchema
  (out/'wheelchair_solver_actual.json').write_text(json.dumps({str(pr.GetPath()):{a.GetName():str(a.Get())for a in pr.GetAttributes()if any(k in a.GetName() for k in ['IterationCount','collisionSystem','enableCCD'])}for pr in stage.Traverse()if pr.HasAPI(PhysxSchema.PhysxArticulationAPI) or pr.IsA(__import__('pxr.UsdPhysics',fromlist=['Scene']).Scene)},indent=2))
 for n in dynamic:
  ob=env.scene[n];view=ob.root_physx_view;mass[n]=dict(masses=view.get_masses().cpu().tolist(),inertias=view.get_inertias().cpu().tolist())
 checks=dict(robot_upright=upright,robot_settled=settled,objects_settled=stable,initial_placement_preserved=bool(placement_ok),garments_settled=cloth_stable,cargo_restraint_preserved=cargo_ok,gravity_enabled=True,actual_robot_camera=(out/'robot_initial.png').is_file(),render_preserved_state=bool(np.array_equal(robot.data.root_state_w[0].cpu().numpy(),r[-1])))
 if args.task=='P03':
  (out/'m6_runtime_receipt.json').write_text(json.dumps(passive.service_screws.receipt(),indent=2))
 result=dict(task_id=args.task,instance_id='D1',seed=args.scene_seed,status=status,checks=checks,object_checks=object_checks,actual_physics=mass,garments=cloth_checks,multirate=env.multirate_clock.receipt() if args.task=='U04' else None,settling_sim_s=len(r)*.02,physics_dt=physics_dt,physics_device=physical_device,passive_runtime=passive.receipt(),scene_spec='scene_spec.json',assets={o['asset']:prov.get(o['asset'],{}) for o in s['objects']},camera=dict(prim_path=rcam.cfg.prim_path,position=rcam.data.pos_w[0].tolist(),intrinsics=rcam.data.intrinsic_matrices[0].tolist()),notes=s['notes'],task_success=None,legal_execution_witness=False,formal_instance_frozen=False,remaining=(['Residual motion: initial rest acceptance not passed'] if not(settled and stable and placement_ok and cargo_ok) else [])+['Task controllers and continuous legal G1 witness','Contact-based scoring, positive/negative/reset tests','D2/D3 and formal E1/E2/E3'],wall_s=time.monotonic()-start)
 if guard and args.task=='U02':
  (out/'u02_guard_samples.json').write_text(json.dumps(guard.frames));result['task_guard']=guard.monitor.last;result['task_guard_scope']='Actual initial-state rejection under simplified area/unfold/stand gate; full G1 positive execution not verified'
  for n in ['u02_monitor.py','u02_runtime_guard.py']:shutil.copy2(B/n,out/n)
 if guard and args.task=='U03':
  (out/'u03_guard_samples.json').write_text(json.dumps(guard.frames));result['task_guard']=guard.monitor.last;result['task_guard_scope']='Actual contact binding and initial-state rejection; complete legal G1 route not yet executed'
  for n in ['u03_monitor.py','u03_runtime_guard.py']:shutil.copy2(B/n,out/n)
 if args.chair_support_probe:
  np.save(out/'chair_substep_forces.npy',np.array(chair_substeps));cf=np.array(chair_forces);np.save(out/'chair_foot_forces.npy',cf);result['chair_support_probe']={'actual_robot_mass_kg':float(robot.root_physx_view.get_masses().sum()),'actual_gravity':list(cfg.sim.gravity),'initialized_on_chair':True,'climb_executed':False,'last_s_min_summed_vertical_load_N':float(cf[-50:,:,2].sum(axis=1).min()),'last_s_mean_each_foot_vertical_N':cf[-50:,:,2].mean(axis=0).tolist(),'robot_base_final_m':r[-1,:3].tolist(),'robot_contact_body_names':env.scene['robot_contacts'].body_names,'last_s_mean_all_body_forces_N':np.array(contacts)[-50:].mean(axis=0).tolist(),'scope':'free chair and free G1 under gravity, WBC stand hold; not a reach/grasp/climb execution'}
 (out/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps(checks),flush=True);env.close()
code=0
try:main()
except Exception:
 import traceback
 code=1;Path(args.out).mkdir(parents=True,exist_ok=True);Path(args.out,'failure.txt').write_text(traceback.format_exc());traceback.print_exc()
finally:
 if code:app._app.post_quit(code)
 app.close()
raise SystemExit(code)
