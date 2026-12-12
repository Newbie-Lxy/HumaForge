"""Bound new Artisan asset → original RoboLab Task/runner/score/reference.

Invoked through the read-only RoboLab run.sh, never directly with host Python.
Only task geometry/semantic bindings are adapted; old scoring code is reused.
"""
import argparse,hashlib,json,math,os,sys
import faulthandler,signal
# Diagnose native startup stalls without attaching a debugger or altering physics.
faulthandler.register(signal.SIGUSR2,all_threads=True)
from pathlib import Path
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser();p.add_argument('--spec',required=True);p.add_argument('--out',required=True)
p.add_argument('--execution-json',default='{}')
AppLauncher.add_app_launcher_args(p);args,_=p.parse_known_args();args.enable_cameras=True
execution=json.loads(args.execution_json)
spec_path=Path(args.spec).resolve();spec=json.loads(spec_path.read_text())
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
if spec.get('schema_version') == 'autobench.declarative.isaac.v1':
    app=AppLauncher(args).app
    code=0
    try:
        from autobench.runtime.isaac_declarative import run
        run(spec,Path(args.out).resolve(),args.device,execution=execution)
    except Exception:
        import traceback
        diagnostic=traceback.format_exc();print(diagnostic,flush=True);code=1
        failure=Path(args.out).resolve();failure.mkdir(parents=True,exist_ok=True)
        (failure/'failure.json').write_text(json.dumps({'job_status':'failed','traceback':diagnostic},indent=2))
    finally:
        if code:app._app.post_quit(code)
        app.close()
    raise SystemExit(code)
def spec_dependency(value):
    path=Path(value)
    return path.resolve() if path.is_absolute() else (spec_path.parent/path).resolve()
package=spec_dependency(spec['asset']['usd_dir'])
os.environ['ARTISAN_USD_DIR']=str(package);os.environ['ARTISAN_ROBOT']='droid'
os.environ['ARTISAN_INITIAL_ANGLE']=str(spec['task']['initial_angle_rad'])
app=AppLauncher(args).app

def main():
    import numpy as np,torch
    import isaaclab.sim as sim
    from isaaclab.assets import ArticulationCfg,AssetBaseCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sensors import CameraCfg,ContactSensorCfg
    from isaaclab.utils import configclass
    from robolab.constants import set_output_dir
    from robolab.core.environments.factory import EnvFactory
    from robolab.core.environments.runtime import create_env,end_episode
    from robolab.core.observations.observation_utils import generate_image_obs_from_cameras,generate_obs_cfg
    from robolab.eval.episode import run_episode
    from robolab.robots.droid import DroidCfg,DroidIKActionCfg
    import integration.task_support as upstream
    out=Path(args.out).resolve();out.mkdir(parents=True,exist_ok=False)
    (out/'frozen_spec.json').write_text(json.dumps(spec,indent=2))
    binding=spec['bindings'];joint=binding['door_joint'];link=binding['door_link']
    frozen_thresholds=spec['score']['thresholds']
    if any(upstream.PROTOCOL.get(k)!=v for k,v in frozen_thresholds.items()):raise ValueError('Original scoring protocol differs from frozen ScoreSpec')
    report=json.loads((package/'conversion.json').read_text())
    if not report['pass']:raise ValueError('Conversion has not passed')
    if set(report['joints'])!={joint}:raise ValueError('This adapter requires exactly the declared single hinge')
    if report['joints'][joint]['type']!='revolute' or report['joints'][joint]['axis']!='0 0 -1':
        axis=[float(v) for v in report['joints'][joint]['axis'].split()]
        if report['joints'][joint]['type']!='revolute' or not np.allclose(axis,[0,0,-1]):raise ValueError('Unsupported hinge mechanics')
    xyz=spec['scene']['asset_xyz_m'];yaw=spec['scene']['asset_yaw_rad'];hinge=binding['hinge_asset_xyz_m']
    radius=binding['contact_radius_m'];height=binding['contact_height_asset_m'];front=binding['panel_front_offset_m']
    if not .08<spec['task']['initial_angle_rad']<report['joints'][joint]['limits']['upper']:
        raise ValueError('Initial state must be open and inside joint limits')
    c,s=math.cos(yaw),math.sin(yaw)
    def point_normal(angle,device='cpu',radius=radius):
        ca,sa=math.cos(angle),math.sin(angle)
        x=hinge[0]-radius*ca+front*sa;y=hinge[1]+radius*sa+front*ca
        return (torch.tensor([xyz[0]+c*x-s*y,xyz[1]+s*x+c*y,xyz[2]+height],device=device),
                torch.tensor([c*sa-s*ca,s*sa+c*ca,0.],device=device))
    def measurements(env):
        asset,robot=env.scene['artisan'],env.scene['robot'];ids=asset.find_joints(joint)[0]
        if len(ids)!=1:raise ValueError('Ambiguous hinge binding')
        j=ids[0];q=asset.data.joint_pos[:,j];ca,sa=torch.cos(q),torch.sin(q)
        normal=torch.stack((c*sa-s*ca,s*sa+c*ca,torch.zeros_like(q)),1)
        origin=torch.tensor([xyz[0]+c*hinge[0]-s*hinge[1],xyz[1]+s*hinge[0]+c*hinge[1],xyz[2]+height],device=env.device)+env.scene.env_origins
        hands=robot.find_bodies('(left|right)_inner_finger')[0]
        if len(hands)!=2:raise ValueError('DROID finger binding invalid')
        distance=((robot.data.body_pos_w[:,hands]-origin[:,None,:])*normal[:,None,:]).sum(-1).min(1).values
        force=torch.linalg.vector_norm(env.scene['door_contact'].data.force_matrix_w.flatten(1),dim=1)
        return q,asset.data.joint_vel[:,j],force,distance
    upstream.point_normal=point_normal;upstream.measurements=measurements
    # Existing ClosedReleasedStable resolves measurements in its original module.
    @configclass
    class RoomScene:
        ground=AssetBaseCfg(prim_path='/World/Ground',spawn=sim.GroundPlaneCfg(),init_state=AssetBaseCfg.InitialStateCfg(pos=(0,0,xyz[2])))
        light=AssetBaseCfg(prim_path='/World/Light',spawn=sim.DomeLightCfg(intensity=2000))
        back_wall=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/room_back',spawn=sim.CuboidCfg(size=(.12,4.,2.6),collision_props=sim.CollisionPropertiesCfg(),visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.68,.72,.75))),init_state=AssetBaseCfg.InitialStateCfg(pos=(2.,0,xyz[2]+1.3)))
        side_wall=AssetBaseCfg(prim_path='{ENV_REGEX_NS}/room_side',spawn=sim.CuboidCfg(size=(4.,.12,2.6),collision_props=sim.CollisionPropertiesCfg(),visual_material=sim.PreviewSurfaceCfg(diffuse_color=(.76,.73,.68))),init_state=AssetBaseCfg.InitialStateCfg(pos=(0,1.8,xyz[2]+1.3)))
        artisan=ArticulationCfg(prim_path='{ENV_REGEX_NS}/artisan',spawn=sim.UsdFileCfg(usd_path=str(package/'object.usd'),activate_contact_sensors=True,
            articulation_props=sim.ArticulationRootPropertiesCfg(enabled_self_collisions=True,solver_position_iteration_count=32,solver_velocity_iteration_count=4),rigid_props=sim.RigidBodyPropertiesCfg(max_depenetration_velocity=1.0)),
            init_state=ArticulationCfg.InitialStateCfg(pos=tuple(xyz),rot=(math.cos(yaw/2),0,0,math.sin(yaw/2)),joint_pos={joint:spec['task']['initial_angle_rad']},joint_vel={'.*':0.}),
            actuators={'passive':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=report['passive_damping'],effort_limit_sim=120.)},soft_joint_pos_limit_factor=1.)
        overview_camera=CameraCfg(prim_path='{ENV_REGEX_NS}/overview_camera',width=640,height=480,data_types=['rgb'],spawn=sim.PinholeCameraCfg(focal_length=18,horizontal_aperture=26,clipping_range=(.05,100)))
    room_asset_cfg=None
    if spec['scene'].get('room_usd'):
        room=spec_dependency(spec['scene']['room_usd'])
        if not room.is_file():raise ValueError('Declared SceneSmith room USD missing')
        room_asset_cfg=AssetBaseCfg(prim_path='/World/SceneSmithRoom',spawn=sim.UsdFileCfg(usd_path=str(room)),init_state=AssetBaseCfg.InitialStateCfg(pos=tuple(spec['scene']['room_translation_xyz_m'])))
    upstream.CabinetScene=RoomScene
    import integration.reference_close as reference
    reference.point_normal=point_normal;reference.measurements=measurements
    reference.env_angle=lambda env:env.scene['artisan'].data.joint_pos[0,env.scene['artisan'].find_joints(joint)[0][0]]
    class BoundReference(reference.CloseReference):
        def begin_episode(self,episode_idx):
            super().begin_episode(episode_idx)
            if not torch.allclose(self.env.scene['robot'].data.root_pos_w[0],torch.zeros(3,device=self.env.device),atol=1e-6):raise ValueError('Reference requires explicit identity robot base position')
            if not torch.allclose(self.env.scene['robot'].data.root_quat_w[0],torch.tensor([1.,0,0,0],device=self.env.device),atol=1e-6):raise ValueError('Reference requires identity robot base rotation')
            self.radius=radius  # Explicit frozen contact annotation, not old cabinet fallback.
    class StopReference(BoundReference):
        def infer(self,obs,instruction,*,env_id=0):
            action=torch.cat((self.target,self.quat,torch.ones(1,device=self.env.device)))
            return {'action':action.cpu().numpy(),'viz':None}
    @configclass
    class Robot(DroidCfg):wrist_cam=None
    Robot.ee_recorder_bodies={'ee_pose':'base_link'}
    obs=generate_obs_cfg({'viewport_cam':generate_image_obs_from_cameras(RoomScene)()})
    old_root=Path(upstream.__file__).resolve().parents[1]
    factory=EnvFactory(str(old_root/'integration/tasks'))
    cls=factory.create_env_cfg(str(old_root/'integration/tasks/close_cabinet.py'),env_name='AutoBenchmarkBoundSingleDoorDroid',robot_cfg=Robot,actions_cfg=DroidIKActionCfg(),observations_cfg=obs(),contact_gripper=None,dt=1/120,decimation=8,render_interval=8)
    oldpost=cls.__post_init__
    def post(self):
        oldpost(self);self.episode_length_s=spec['task']['max_sim_s'];self.sim.device=args.device;self.seed=execution.get('seed',spec['task'].get('seed',620000))
        if room_asset_cfg is not None:
            self.scene.ground=room_asset_cfg;self.scene.back_wall=None;self.scene.side_wall=None
        source_path=report['converted_links'][link]['path'];suffix='/'+'/'.join(source_path.split('/')[2:])
        self.scene.door_contact=ContactSensorCfg(prim_path='{ENV_REGEX_NS}/artisan'+suffix,history_length=8,filter_prim_paths_expr=upstream.robot_filters(self.scene.robot.spawn.usd_path))
        for name,act in self.scene.robot.actuators.items():
            if name!='gripper':act.stiffness=100.;act.damping=25.
        for name in ('gpu_temp_buffer_capacity','gpu_heap_capacity','gpu_collision_stack_size'):setattr(self.sim.physx,name,64*1024*1024)
    cls.__post_init__=post
    cls.seed=execution.get('seed',spec['task'].get('seed',620000))
    set_output_dir(str(out));env,cfg=create_env('AutoBenchmarkBoundSingleDoorDroid',rendering_mode='performance',seed=int(execution.get('seed',spec['task']['seed'])))
    (out/'robot_profile.json').write_text(json.dumps({'robot':'droid','body_name':'base_link','joint_names':env.scene['robot'].joint_names,'tcp_offset_xyz_m':[0,0,0],'tcp_offset_quaternion_wxyz':[1,0,0,0],'frame':'robot root','eef_frame_offset_quaternion_wxyz':[.5,-.5,.5,-.5],'controller':'DroidIKActionCfg dls absolute pose','action_units':'m, quaternion_wxyz, binary gripper 0..1','physics_hz':120,'control_hz':15,'physics_gravity':list(cfg.sim.gravity),'passive_asset_stiffness':0,'passive_asset_damping':report['passive_damping']},indent=2))
    current={'enabled':False,'step':0,'physics':[],'states':[],'resets':[]}
    original_update=env.scene.update;original_step=env.step;original_reset=env.reset
    def read_state():
        q,v,f,d=measurements(env)
        return {'door_rad':float(q[0]),'door_vel_rad_s':float(v[0]),'robot_contact_N':float(f[0]),'hand_plane_distance_m':float(d[0]),'robot_q':env.scene['robot'].data.joint_pos[0].cpu().tolist()}
    def update(dt):
        original_update(dt)
        if current['enabled']:
            row=read_state();row.update(physics_index=len(current['physics']),control_step=current['step'],time_s=(len(current['physics'])+1)/120)
            matrix=env.scene['door_contact'].data.force_matrix_w[0,0]
            row['robot_body_forces_N']={name:float(torch.linalg.vector_norm(v)) for name,v in zip(env.scene['door_contact'].cfg.filter_prim_paths_expr,matrix) if float(torch.linalg.vector_norm(v))>.05}
            current['physics'].append(row)
    def step(action):
        current['enabled']=True
        try:result=original_step(action)
        finally:current['enabled']=False
        row=read_state();row.update(step=current['step'],time_s=(current['step']+1)*env.step_dt,action=action[0].cpu().tolist())
        current['states'].append(row);current['step']+=1
        return result
    def reset(*a,**kw):
        result=original_reset(*a,**kw)
        env.scene['overview_camera'].set_world_poses_from_view(torch.tensor([[-1.,-1.6,.8]],device=env.device),torch.tensor([[.45,0,-.1]],device=env.device))
        env.sim.render();env.scene['overview_camera'].update(env.step_dt,force_recompute=True)
        result=(env.observation_manager.compute(),result[1])
        score=env.termination_manager.get_term_cfg('success').func
        current['resets'].append({**read_state(),'held_s':float(score.held[0]),'touched':bool(score.touched[0])})
        return result
    env.scene.update=update;env.step=step;env.reset=reset
    reports=[]
    ledger=None
    if execution.get('budget_workspace'):
        from autobench.recovery_budget import RecoveryBudget
        ledger=RecoveryBudget(execution['budget_workspace'])
    receipt=None
    try:
        for episode,mode in enumerate(execution.get('episode_modes',['reference','stopped_actions'])):
            kind='reference' if mode=='reference' else 'stopped_action_failure'
            ep=out/f'episode_{episode}_{kind}';ep.mkdir();set_output_dir(str(ep))
            current.update(enabled=False,step=0,physics=[],states=[],resets=[])
            env.reset_eval_state();env.recorder_manager.clear();env.recorder_manager.set_hdf5_file(str(ep/'data.hdf5'))
            client=BoundReference(env) if kind=='reference' else StopReference(env)
            receipt=ledger.begin(execution['budget_group'],'robot_episodes',seconds=spec['task']['max_sim_s'],context={'output':str(ep),'mode':mode}) if ledger else None
            result,subtasks,timing=run_episode(env,cfg,episode,client,headless=True,save_videos=execution.get('video_mode','none')!='none',video_mode=execution.get('video_mode','none'),enable_gt_state=False)
            if ledger:ledger.settle(receipt,seconds=len(current['physics'])*cfg.sim.dt)
            receipt=None
            final=read_state();score=env.termination_manager.get_term_cfg('success').func
            row={'episode':episode,'kind':kind,'success':bool(result[0]['success']),'result':result,'initial_states':current['resets'],'final':final,'held_s':float(score.held[0]),'physical_contact_seen':bool(score.touched[0]),'steps':len(current['states']),'physics_samples':len(current['physics']),'timing':timing,'controller_abort':client.abort_reason,'score_implementation':'integration.task_support.ClosedReleasedStable','initial_state_writes':'reset only','object_action_commands':False,'privileged_reference':kind=='reference'}
            for name,value in [('states',current['states']),('physics_substeps',current['physics']),('resets',current['resets']),('summary',row)]:
                (ep/(name+'.json')).write_text(json.dumps(value,indent=2))
            reports.append(row);end_episode(env)
            print('AUTO_BENCHMARK_EPISODE',json.dumps(row),flush=True)
        (out/'summary.json').write_text(json.dumps({'episodes':reports,'successes':sum(r['success'] for r in reports),'positive_pass':all(r['success'] for r in reports if r['kind']=='reference') if any(r['kind']=='reference' for r in reports) else None,'negative_pass':all(not r['success'] for r in reports if r['kind']!='reference') if any(r['kind']!='reference' for r in reports) else None,'same_environment_reset':True,'actual_seed':int(cfg.seed),'requested_seed':int(execution.get('seed',spec['task']['seed'])),'spec_sha256':hashlib.sha256(spec_path.read_bytes()).hexdigest(),'project_revision':spec.get('project_revision'),'binding':binding,'robot_protocol':{'action_mode':'absolute_tcp_wxyz_gripper','control_frame':'robot base_link; root identity verified by fixture','control_hz':15,'physics_hz':120,'policy_gt_state':False,'reference_inputs':'actual door angle/contact and robot FK, disclosed privileged'},'score_source_sha256':hashlib.sha256(Path(upstream.__file__).read_bytes()).hexdigest(),'reference_source_sha256':hashlib.sha256(Path(reference.__file__).read_bytes()).hexdigest()},indent=2))
    finally:
        if ledger and receipt:ledger.settle(receipt,seconds=len(current['physics'])*cfg.sim.dt,outcome='failed')
        if 'ep' in locals():
            for name in ('states','physics','resets'):
                (ep/(name+'_last_checkpoint.json')).write_text(json.dumps(current[name]))
        env.scene.update=original_update;env.step=original_step;env.reset=original_reset;env.close()

code=0
try:main()
except Exception:
    import traceback;traceback.print_exc();code=1
finally:
    if code:app._app.post_quit(code)
    app.close()
raise SystemExit(code)
