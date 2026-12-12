"""Physical native Dex1 contact fixture; never a full G1 task acceptance.

Launch only via locked RoboLab run.sh with an independently reserved budget.
"""
import argparse,json,math,sys
from pathlib import Path
from isaaclab.app import AppLauncher
parser=argparse.ArgumentParser();parser.add_argument('--fixture',required=True);parser.add_argument('--spec',required=True);parser.add_argument('--out',required=True)
AppLauncher.add_app_launcher_args(parser);args,_=parser.parse_known_args();args.enable_cameras=True
sys.path.insert(0,str(Path(__file__).resolve().parents[2]));app=AppLauncher(args).app


def main():
    import torch,numpy as np
    import isaaclab.sim as sim
    from isaaclab.assets import AssetBaseCfg,ArticulationCfg,RigidObjectCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.envs.mdp.actions import JointPositionActionCfg
    from isaaclab.sensors import CameraCfg
    from isaaclab.utils import configclass
    from robolab.constants import set_output_dir
    from robolab.core.environments.config import generate_scene_env_cfg,generate_task_env_cfg
    from robolab.core.environments.runtime import create_env,end_episode
    from robolab.core.environments.base import TerminationsCfg
    from robolab.core.task.task import Task
    from robolab.core.observations.observation_utils import generate_obs_cfg,generate_image_obs_from_cameras
    from robolab.core.utils.video_utils import VideoWriter
    from autobench.jobs import atomic_json
    from autobench.scoring import evaluate_predicates,StrictMonitor
    from autobench.runtime.g1_dex1 import OPEN,CLOSED,FINGERS,hand_targets,sha
    spec=json.loads(Path(args.spec).read_text());folder=Path(args.fixture).resolve()
    conversion=json.loads((folder/'fixture_conversion.json').read_text())
    if conversion['status']!='fixture_mapping_checked' or sha(folder/'fixture.usd')!=conversion['usd_sha256']:raise ValueError('Verified fixture conversion required')
    out=Path(args.out).resolve();out.mkdir(parents=True,exist_ok=False);set_output_dir(str(out));atomic_json(out/'frozen_spec.json',spec)
    @configclass
    class Scene:
        ground=AssetBaseCfg(prim_path='/World/Ground',spawn=sim.GroundPlaneCfg())
        light=AssetBaseCfg(prim_path='/World/Light',spawn=sim.DomeLightCfg(intensity=2000))
        table=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/table',spawn=sim.CuboidCfg(size=tuple(spec['support']['size_m']),collision_props=sim.CollisionPropertiesCfg(),visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.3,.4,.5))),init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(spec['support']['center_xyz_m'])))
        test_object=RigidObjectCfg(prim_path='{ENV_REGEX_NS}/test_object',spawn=sim.CuboidCfg(size=tuple(spec['object']['size_m']),mass_props=sim.MassPropertiesCfg(mass=spec['object']['mass_kg']),rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=False),collision_props=sim.CollisionPropertiesCfg(),activate_contact_sensors=True,physics_material=sim.RigidBodyMaterialCfg(static_friction=1.,dynamic_friction=1.),visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.1,.6,.8))),init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(spec['object']['initial_xyz_m'])))
        overview_camera=CameraCfg(prim_path='{ENV_REGEX_NS}/overview_camera',width=640,height=480,data_types=['rgb'],spawn=sim.PinholeCameraCfg(focal_length=35,horizontal_aperture=26,clipping_range=(.02,10)))
    @configclass
    class Robot:
        robot=ArticulationCfg(prim_path='{ENV_REGEX_NS}/robot',spawn=sim.UsdFileCfg(usd_path=str(folder/'fixture.usd'),activate_contact_sensors=True,collision_props=sim.CollisionPropertiesCfg(contact_offset=.001,rest_offset=0.),articulation_props=sim.ArticulationRootPropertiesCfg(fix_root_link=True,enabled_self_collisions=False,solver_position_iteration_count=32,solver_velocity_iteration_count=4)),init_state=ArticulationCfg.InitialStateCfg(joint_pos={'fixture_lift':0.,FINGERS[2]:OPEN,FINGERS[3]:OPEN},joint_vel={'.*':0.}),actuators={
            'lift':ImplicitActuatorCfg(joint_names_expr=['fixture_lift'],stiffness=1000.,damping=50.,effort_limit_sim=1000.,velocity_limit_sim=.2),
            'hand':ImplicitActuatorCfg(joint_names_expr=list(FINGERS[2:]),stiffness=2000.,damping=30.,effort_limit_sim=20.,velocity_limit_sim=.2,armature=.001)})
    Robot.table_fixture=None;Robot.ee_recorder_bodies={'right_hand':'right_dex1_base_link'}
    @configclass
    class Actions:
        joints=JointPositionActionCfg(asset_name='robot',joint_names=spec['action_joints'],preserve_order=True,use_default_offset=False)
    bindings={}
    for i in (1,2):
        original=conversion['body_paths'][f'right_dex1_finger_link_{i}'];suffix='/'.join(original.strip('/').split('/')[1:])
        bindings[f'right_pad_{i}']='{ENV_REGEX_NS}/robot/'+suffix
    bindings['gripper']=['right_pad_1','right_pad_2']
    TaskClass=type('Dex1FixtureTask',(Task,),{'scene':Scene,'terminations':TerminationsCfg,'contact_object_list':['test_object','table'],'episode_length_s':spec['episode_seconds'],'instruction':'Controlled Dex1 fixture grasp/lift/release; not full G1 task'})
    obs=generate_obs_cfg({'viewport_cam':generate_image_obs_from_cameras(Scene)()})
    cfg_cls=generate_task_env_cfg(TaskClass,generate_scene_env_cfg(TaskClass,Robot),obs(),Actions(),contact_gripper=bindings,dt=.005,decimation=4,render_interval=4,seed=0,ee_recorder_bodies=Robot.ee_recorder_bodies,object_state_obs=False)
    cfg=cfg_cls();cfg.sim.device=args.device
    for field in ('gpu_temp_buffer_capacity','gpu_heap_capacity','gpu_collision_stack_size'):setattr(cfg.sim.physx,field,64*1024*1024)
    env,cfg=create_env(cfg,device=args.device,rendering_mode='performance');robot=env.scene['robot'];obj=env.scene['test_object'];cam=env.scene['overview_camera']
    original_update=env.scene.update;capture=[None];physics_index=[0]
    sensor_names=[name for name in env.scene.sensors if name.startswith('right_pad_')]
    def observed_update(dt):
        original_update(dt)
        if capture[0] is not None:
            physics_index[0]+=1
            forces={name:env.scene[name].data.force_matrix_w[0].tolist() for name in sensor_names if env.scene[name].data.force_matrix_w is not None}
            capture[0].write(json.dumps({'sample':physics_index[0],'time_s':physics_index[0]*.005,'object_state':obj.data.root_state_w[0].tolist(),'joint_q':robot.data.joint_pos[0].tolist(),'forces_N':forces})+'\n')
    env.scene.update=observed_update;reports=[]
    try:
        for episode,negative in enumerate((False,True)):
            ep=out/f'episode_{episode}';ep.mkdir();env.reset_eval_state();env.recorder_manager.clear();env.recorder_manager.set_hdf5_file(str(ep/'data.hdf5'));env.reset()
            cam.set_world_poses_from_view(torch.tensor([[.7,-.7,.85]],device=env.device,dtype=torch.float32),torch.tensor([[.15,0,.53]],device=env.device,dtype=torch.float32));env.sim.render();cam.update(.02,force_recompute=True)
            atomic_json(ep/'reset.json',{'object_state':obj.data.root_state_w[0].tolist(),'joint_q':robot.data.joint_pos[0].tolist(),'robot_is_fixed_base':robot.is_fixed_base,'joint_stiffness':robot.data.joint_stiffness[0].tolist(),'joint_damping':robot.data.joint_damping[0].tolist(),'drive_check':'linear DriveAPI required on 3 prismatic joints','object_mass_kg':obj.root_physx_view.get_masses().tolist(),'object_position_writes_after_reset':False})
            monitor=StrictMonitor(spec['score']['rule'],max_gap_s=.02001);initial=evaluate_predicates('isaac',env,spec['score']['predicates']);monitor.update(0.,initial)
            target=[OPEN]*4;lift=0.;grasp_seen=False;release_seen=False;max_z=float(obj.data.root_pos_w[0,2]);physics_index[0]=0
            writer=VideoWriter(str(ep/'fixture.mp4'),25)
            with (ep/'control.jsonl').open('w') as control,(ep/'physics.jsonl').open('w') as physical:
                try:
                    control.write(json.dumps({'time_s':0.,'initial':True,'predicates':initial})+'\n')
                    for step in range(round(spec['episode_seconds']/.02)):
                        t=step*.02
                        # Commands are fixed time schedule; they do not read score or use object state for control.
                        closure=0. if negative or t<.4 or t>=3.8 else 1.
                        desired_lift=0. if t<.9 else min(.12,(t-.9)*.12)
                        lift+=max(-.004,min(.004,desired_lift-lift));target=hand_targets([0.,closure],target)
                        action=torch.tensor([[lift,target[2],target[3]]],device=env.device,dtype=torch.float32)
                        capture[0]=physical
                        try:_,_,done,truncated,_=env.step(action)
                        finally:capture[0]=None
                        predicates=evaluate_predicates('isaac',env,spec['score']['predicates']);score=monitor.update((step+1)*.02,predicates)
                        grasp_seen=grasp_seen or score['success'];z=float(obj.data.root_pos_w[0,2]);max_z=max(max_z,z)
                        if t>=3.8 and not predicates['pad1'] and not predicates['pad2'] and z<.54:release_seen=True
                        control.write(json.dumps({'time_s':(step+1)*.02,'action':action[0].tolist(),'object_state':obj.data.root_state_w[0].tolist(),'joint_q':robot.data.joint_pos[0].tolist(),'predicates':predicates,'score':score})+'\n')
                        if step%2==0:writer.write(cam.data.output['rgb'][0,...,:3].cpu().numpy().copy())
                        if step%50==0:control.flush();physical.flush()
                        if bool(done[0]) or bool(truncated[0]):break
                finally:writer.release()
            end_episode(env)
            report={'episode':episode,'negative_control':negative,'grasp_lift_hold_pass':grasp_seen,'release_drop_seen':release_seen,'max_object_z_m':max_z,
                'steps':step+1,'physical_samples':physics_index[0],'complete_horizon':step+1==round(spec['episode_seconds']/.02),
                'initial_goal_false':not initial['lifted'],'joint_names':robot.joint_names,'contact_bindings':bindings,'no_object_state_writes_after_reset':True}
            atomic_json(ep/'summary.json',report);reports.append(report)
        summary={'scope':spec['scope'],'episodes':reports,'positive_pass':reports[0]['grasp_lift_hold_pass'] and reports[0]['release_drop_seen'] and reports[0]['complete_horizon'],
            'negative_pass':not reports[1]['grasp_lift_hold_pass'] and reports[1]['max_object_z_m']<.54 and reports[1]['complete_horizon'],
            'same_environment_reset':True,'full_G1_task_acceptance':False,'user_asset_acceptance':False,'physics_steps':sum(r['physical_samples'] for r in reports)}
        atomic_json(out/'summary.json',summary);print(json.dumps(summary),flush=True)
    finally:env.scene.update=original_update;env.close()

code=0
try:main()
except Exception:
    import traceback
    error=traceback.format_exc();print(error,flush=True);code=1
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True);(out/'failure.json').write_text(json.dumps({'traceback':error},indent=2))
finally:
    if code:app._app.post_quit(code)
    app.close()
raise SystemExit(code)
