"""Declarative Isaac execution using original RoboLab robots, actions and predicates.

Imported only after AppLauncher. Policy state is privileged and explicitly labeled.
Physical acceptance comes from recorded predicates, never stage completion alone.
"""
from pathlib import Path
import json
import math


def run(spec, out, device, execution=None):
    execution=execution or {}
    run_seed=execution.get('seed',spec['task'].get('randomization',{}).get('seed',0))
    import torch
    import isaaclab.sim as sim
    from isaaclab.assets import AssetBaseCfg, ArticulationCfg, RigidObjectCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sensors import CameraCfg, ContactSensorCfg
    from isaaclab.utils import configclass
    from robolab.constants import set_output_dir
    from robolab.core.environments.config import generate_scene_env_cfg,generate_task_env_cfg
    from robolab.core.environments.runtime import create_env,end_episode
    from robolab.core.environments.base import TerminationsCfg
    from robolab.core.task.task import Task
    from robolab.core.observations.observation_utils import generate_image_obs_from_cameras,generate_obs_cfg
    from robolab.eval.episode import run_episode
    from robolab.eval.base_client import InferenceClient
    from isaaclab.managers import TerminationTermCfg
    from autobench.jobs import atomic_json
    from autobench.scoring import evaluate_predicates,StrictMonitor
    from autobench.runtime.declarative import analyze,stage_at,waypoint_velocity
    readiness=analyze(spec)
    if not readiness['executable']:raise ValueError('Unsupported capabilities: '+json.dumps(readiness['blockers']))
    out=Path(out);out.mkdir(parents=True,exist_ok=False);set_output_dir(str(out))
    atomic_json(out/'frozen_spec.json',spec)
    atomic_json(out/'execution.json',execution)
    scene=spec['scene'];profile=spec['robot_profile'];protocol=spec['protocol'];robot_id=profile['robot']
    device=profile.get('physics_device',device)
    if device not in ('cpu','cuda:0'):raise ValueError('Explicit CPU or selected CUDA physics device required')
    handle_mode=spec['score'].get('implementation') in ('autobench.handle-transfer.v1','autobench.handle-transfer.v2')
    members={};contacts=[]
    for entity in scene['entities']:
        name=entity['id'];kind=entity['kind'];pose=entity['pose']
        args={'prim_path':'{ENV_REGEX_NS}/'+name,'init_state':AssetBaseCfg.InitialStateCfg(pos=tuple(pose['xyz']),rot=tuple(pose['quaternion_wxyz']))}
        if kind=='ground':
            args['prim_path']='/World/'+name
            args['spawn']=sim.GroundPlaneCfg(physics_material=sim.RigidBodyMaterialCfg(static_friction=1.,dynamic_friction=1.))
            if execution.get('budget_workspace'):
                from autobench.runtime.native_resources import cached_native_resource
                local,receipt=cached_native_resource(args['spawn'].usd_path,Path(execution['budget_workspace'])/'native_resources')
                args['spawn'].usd_path=local
                if receipt:atomic_json(out/(name+'_native_resource.json'),receipt)
        elif kind in ('static_box','rigid_box'):
            args['spawn']=sim.CuboidCfg(size=tuple(entity['size_m']),collision_props=sim.CollisionPropertiesCfg(),
                visual_material=sim.PreviewSurfaceCfg(diffuse_color=tuple(entity.get('color',[.6,.65,.7]))))
        else:args['spawn']=sim.UsdFileCfg(usd_path=entity['usd_path'])
        if kind in ('rigid_box','usd_rigid'):
            args['spawn'].rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=False,kinematic_enabled=entity.get('motion')=='fixed',
                sleep_threshold=entity.get('sleep_threshold'))
            # Native USD carries its verified full inertia tensor and mass.
            if kind=='rigid_box':args['spawn'].mass_props=sim.MassPropertiesCfg(mass=entity['mass_kg'])
            args['spawn'].activate_contact_sensors=True
            args['init_state']=RigidObjectCfg.InitialStateCfg(pos=tuple(pose['xyz']),rot=tuple(pose['quaternion_wxyz']))
            members[name]=RigidObjectCfg(**args);contacts.append(name)
        elif kind=='usd_articulation':
            args['spawn'].activate_contact_sensors=True
            args['spawn'].articulation_props=sim.ArticulationRootPropertiesCfg(fix_root_link=entity.get('fixed_base',True))
            args['init_state']=ArticulationCfg.InitialStateCfg(pos=tuple(pose['xyz']),rot=tuple(pose['quaternion_wxyz']),joint_pos=entity.get('joint_positions',{}),joint_vel={'.*':0.})
            members[name]=ArticulationCfg(**args,actuators={'passive':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=entity.get('damping',0.))})
            contacts.append(name)
        else:members[name]=AssetBaseCfg(**args)
    members['light']=AssetBaseCfg(prim_path='/World/Light',spawn=sim.DomeLightCfg(intensity=scene['light']['intensity']))
    members['overview_camera']=CameraCfg(prim_path='{ENV_REGEX_NS}/overview_camera',width=640,height=480,data_types=['rgb'],spawn=sim.PinholeCameraCfg(focal_length=18,horizontal_aperture=26,clipping_range=(.05,100)))
    dex1_resources=None
    if robot_id=='g1_dex1':
        from autobench.runtime.g1_dex1 import candidate_resources,make_isaac_configs
        dex1_resources=candidate_resources(profile)
        BaseRobot,Actions,contact_gripper=make_isaac_configs(dex1_resources['usd_path'],dex1_resources['report']);actions=Actions()
    elif robot_id=='g1':
        from integration.wbc.robot import G1Robot as BaseRobot
        from integration.wbc.manipulation import ManipActions
        actions=ManipActions();contact_gripper=None
    else:
        from robolab.robots.droid import DroidCfg as BaseRobot,DroidIKActionCfg,contact_gripper
        actions=DroidIKActionCfg()
        if profile.get('gripper_control','binary')=='continuous_position':
            from isaaclab.envs.mdp.actions.actions_cfg import JointPositionActionCfg
            actions.finger_joint=JointPositionActionCfg(asset_name='robot',joint_names=['finger_joint'],
                scale=math.pi/4,offset=0.,use_default_offset=False,clip={'finger_joint':(0.,math.pi/4)})
    robot_cfg=BaseRobot().robot.copy()
    robot_cfg.init_state.pos=tuple(profile['initial_pose']['xyz']);robot_cfg.init_state.rot=tuple(profile['initial_pose']['quaternion_wxyz'])
    Robot=configclass(type('DeclaredRobot',(BaseRobot,),{'robot':robot_cfg}))
    if profile.get('mount_fixture')=='none':Robot.table_fixture=None
    # Explicit contact sensing at every physics substep; never injected into policy observations.
    members['robot_contacts']=ContactSensorCfg(prim_path='{ENV_REGEX_NS}/robot/.*',history_length=1,update_period=0.) if robot_id=='droid' else ContactSensorCfg(prim_path='{ENV_REGEX_NS}/robot/pelvis/.*',history_length=1,update_period=0.)
    Scene=configclass(type('DeclaredScene',(),members))
    # Native rigid assets have nested bodies; legacy object sensors assume a
    # rigid body at the entity root. Handle scoring uses actual collider reports
    # instead, retaining activate_contact_sensors on the real spawned bodies.
    if handle_mode:contacts=[];contact_gripper=None
    def native_success(env):
        # Native termination/logging reads the SAME score as the physics evidence.
        if capture[0] is None:
            return torch.zeros(env.num_envs,device=env.device,dtype=torch.bool)
        if handle_mode:
            current=handle_latest[0]['score']
        else:
            predicates=evaluate_predicates('isaac',env,spec['score']['predicates'])
            current=monitor.update(physical_count[0]*protocol['physics_dt'],predicates)
            control_latest[0]={'predicates':predicates,'score':current}
        full=physical_count[0]>=round(spec['task']['max_sim_s']/protocol['physics_dt'])
        upright=robot_id=='droid' or (float(robot.data.projected_gravity_b[0,2])<=-.5 and float(robot.data.root_pos_w[0,2])>=profile['initial_pose']['xyz'][2]-.4)
        return torch.full((env.num_envs,),bool(current['success'] and not initial_success and upright),device=env.device,dtype=torch.bool)
    NativeTerminations=configclass(type('NativeTerminations',(TerminationsCfg,),{'success':TerminationTermCfg(func=native_success)}))
    DeclaredTask=type('DeclaredTask',(Task,),{'scene':Scene,'instruction':spec['task']['instruction'],
        'terminations':NativeTerminations,'contact_object_list':contacts,'episode_length_s':spec['task']['max_sim_s']})
    scene_cfg=generate_scene_env_cfg(DeclaredTask,Robot)
    obs=generate_obs_cfg({'viewport_cam':generate_image_obs_from_cameras(Scene)()})
    cfg_cls=generate_task_env_cfg(DeclaredTask,scene_cfg,obs(),actions,contact_gripper=contact_gripper,
        dt=protocol['physics_dt'],decimation=protocol['control_decimation'],render_interval=protocol['control_decimation'],
        seed=run_seed,ee_recorder_bodies=BaseRobot.ee_recorder_bodies,object_state_obs=False)
    cfg=cfg_cls();cfg.sim.device=device
    if robot_id=='g1_dex1':
        from autobench.runtime.g1_dex1 import OPEN,CLOSED
        cfg.gripper_closure_cfg={f'{side}_pad_{index}':(f'{side}_dex1_finger_joint_{index}',OPEN,CLOSED)
            for side in ('left','right') for index in (1,2)}
    for field in ('gpu_temp_buffer_capacity','gpu_heap_capacity','gpu_collision_stack_size'):setattr(cfg.sim.physx,field,64*1024*1024)
    capture=[None];handle_latest=[None];control_latest=[None];physical_count=[0]
    env,cfg=create_env(cfg,device=device,rendering_mode='performance',seed=run_seed)
    robot=env.scene['robot'];cam=env.scene['overview_camera'];dt=env.step_dt
    handle=[None];handle_latest=[None];reports=None
    if handle_mode:
        from autobench.runtime.handle_transfer import HandleMonitor,ContactReports
        reports=ContactReports()
        import carb
        from omni.physx import get_physx_interface
        from pxr import UsdUtils,PhysicsSchemaTools,Sdf
        cup=env.scene[spec['score']['handle_binding']['cup_entity']]
        cup_body_path=cup.root_physx_view.prim_paths[0]
        stage_id=UsdUtils.StageCache.Get().GetId(env.sim.stage).ToLongInt()
        cup_body_id=PhysicsSchemaTools.sdfPathToInt(Sdf.Path(cup_body_path))
        atomic_json(out/'contact_reporting.json',{'physics_device':device,
            'cup_body_path':cup_body_path,
            'cup_sleep_threshold':env.sim.stage.GetPrimAtPath(cup_body_path).GetAttribute('physxRigidBody:sleepThreshold').Get(),
            'readback_suppressed':get_physx_interface().is_readback_suppressed(),
            'contact_processing_disabled':carb.settings.get_settings().get_as_bool('/physics/disableContactProcessing'),
            'method':'Native PhysX get_contact_report at every physics step; no geometry-based attribution substitute'})
        finger_ids=robot.find_bodies('(left|right)_inner_finger')[0]
        if len(finger_ids)!=2:raise ValueError('Expected two actual robot fingers')
    summaries=[];original_update=env.scene.update;capture=[None];physical_count=[0]
    def physics_update(dt):
        original_update(dt)
        if capture[0] is not None:
            physical_count[0]+=1
            row={'sample':physical_count[0],'time_s':physical_count[0]*protocol['physics_dt'],
                 'root_state':robot.data.root_state_w[0].tolist(),'joint_q':robot.data.joint_pos[0].tolist(),
                 'tcp_state':robot.data.body_state_w[0,robot.body_names.index('base_link')].tolist() if robot_id=='droid' else None,
                 'contact_force_N':env.scene['robot_contacts'].data.net_forces_w[0].tolist(),
                 'objects':{name:obj.data.root_state_w[0].tolist() for name,obj in env.scene.rigid_objects.items()},
                 'pairwise_forces_N':{name:sensor.data.force_matrix_w[0].tolist() for name,sensor in env.scene.sensors.items() if name.startswith(('left_pad_','right_pad_')) and sensor.data.force_matrix_w is not None}}
            if handle_mode:
                cup=env.scene[spec['score']['handle_binding']['cup_entity']]
                row['handle_sample']={'dt':protocol['physics_dt'],'contacts':reports.take(),'cup_state':cup.data.root_state_w[0].tolist(),
                    'finger_centers':robot.data.body_pos_w[0,finger_ids].tolist()}
                row['cup_sleeping']=reports.interface.is_sleeping(stage_id,cup_body_id)
                handle_latest[0]=handle[0].update(row['time_s'],row['handle_sample'])
                row['handle_result']=handle_latest[0]
            capture[0].write(json.dumps(row)+'\n')
    env.scene.update=physics_update
    from autobench.recovery_budget import RecoveryBudget
    ledger=RecoveryBudget(execution['budget_workspace']) if execution.get('budget_workspace') else None
    receipt=None
    try:
        for episode,mode in enumerate(execution.get('episode_modes',['reference','stopped_actions'])):
            negative=mode=='stopped_actions'
            ep=out/f'episode_{episode}';ep.mkdir();env.reset_eval_state();env.recorder_manager.clear()
            env.recorder_manager.set_hdf5_file(str(ep/'data.hdf5'));env.reset()
            cam.set_world_poses_from_view(torch.tensor([scene['camera']['position']],device=env.device,dtype=torch.float32),torch.tensor([scene['camera']['look_at']],device=env.device,dtype=torch.float32))
            env.sim.render();cam.update(dt,force_recompute=True)
            reset={'root_state':robot.data.root_state_w[0].tolist(),'joint_q':robot.data.joint_pos[0].tolist()}
            action=torch.zeros((1,protocol['shape'][0]),device=env.device)
            if robot_id in ('g1','g1_dex1'):
                term=env.action_manager.get_term('wbc');action[:,3]=.74;action[:,4:18]=robot.data.default_joint_pos[:,term.ids[15:]]
                reset.update(history_frames=len(term.policy.obs_history),last_policy_action_max=float(abs(term.policy.action).max()))
            else:
                # Native IK action targets are base-frame TCP; frozen reset hold is explicitly supplied.
                action[0]=torch.tensor(profile['hold_action'],device=env.device)
                if profile.get('hold_from_reset'):
                    from isaaclab.utils.math import subtract_frame_transforms
                    idx=robot.body_names.index('base_link')
                    xyz,quat=subtract_frame_transforms(robot.data.root_pos_w,robot.data.root_quat_w,robot.data.body_pos_w[:,idx],robot.data.body_quat_w[:,idx])
                    action[0,:3]=xyz[0];action[0,3:7]=quat[0];action[0,7]=0.
                    reset['hold_action_from_actual_reset_fk']=action[0].tolist()
            tcp_controller=None
            if robot_id=='g1_dex1':
                from autobench.runtime.g1_dex1_kinematics import Dex1TCPController
                tcp_controller=Dex1TCPController(env,dex1_resources['xml_path'])
                reset['hand_closure']=[0.,0.]
            baseline=action.clone();retained=action.clone();atomic_json(ep/'reset_state.json',reset)
            object_reference=None
            if robot_id=='droid':
                from autobench.runtime.droid_feedback import ObjectPoseReference
                object_reference=ObjectPoseReference(env)
            monitor=StrictMonitor(spec['score']['rule'],max_gap_s=dt*1.01)
            if handle_mode:
                handle[0]=HandleMonitor(spec['score']['handle_binding'],protocol['physics_dt'],spec['score']['implementation']);reports.take()
                cup=env.scene[spec['score']['handle_binding']['cup_entity']]
                reset['cup_state']=cup.data.root_state_w[0].tolist();atomic_json(ep/'reset_state.json',reset)
                zero={'dt':protocol['physics_dt'],'contacts':[],'cup_state':reset['cup_state'],'finger_centers':robot.data.body_pos_w[0,finger_ids].tolist()}
                handle_latest[0]=handle[0].update(0.,zero);initial=handle_latest[0]['predicates'];result=handle_latest[0]['score']
            else:
                initial=evaluate_predicates('isaac',env,spec['score']['predicates']);result=monitor.update(0.,initial)
            waypoint_id=None;waypoint_start=None
            initial_success=result['success'];fallen=False;physical_count[0]=0
            receipt=ledger.begin(execution['budget_group'],'robot_episodes',seconds=spec['task']['max_sim_s'],context={'output':str(ep),'mode':mode}) if ledger else None
            step=-1;controller_diagnostic=None;stage=None
            original_step=env.step;original_reset=env.reset
            def reset_with_camera(*a,**kw):
                answer=original_reset(*a,**kw)
                cam.set_world_poses_from_view(torch.tensor([scene['camera']['position']],device=env.device,dtype=torch.float32),torch.tensor([scene['camera']['look_at']],device=env.device,dtype=torch.float32))
                env.sim.render();cam.update(dt,force_recompute=True)
                return env.observation_manager.compute(),answer[1]
            def policy_action():
                nonlocal step,stage,retained,waypoint_id,waypoint_start,controller_diagnostic
                step+=1
                stage,local=stage_at(spec['task']['stages'],step*dt);action=baseline.clone()
                if robot_id=='g1_dex1' and not negative:
                    action=retained.clone();action[0,:3]=0. # Preserve held arms/fingers between stages; stop base commands.
                if robot_id=='droid' and not negative:action=retained.clone()
                controller_diagnostic=None
                if not negative:
                    if stage['controller']=='action_sequence':
                        sample=next(x for x in reversed(stage['samples']) if x['time_s']<=local+1e-9)
                        action[0]=torch.tensor(sample['action'],device=env.device)
                    elif stage['controller']=='droid_cartesian_waypoint':
                        from isaaclab.utils.math import quat_slerp
                        if waypoint_id!=stage['id']:
                            waypoint_id=stage['id'];waypoint_start=retained.clone()
                        target=torch.tensor(stage['target_action'],device=env.device,dtype=action.dtype)
                        alpha=min(1.,(local+dt)/max(dt,stage['duration_s']*.8));alpha=alpha*alpha*(3-2*alpha)
                        action[0,:3]=(1-alpha)*waypoint_start[0,:3]+alpha*target[:3]
                        action[0,3:7]=quat_slerp(waypoint_start[0,3:7].clone(),target[3:7].clone(),alpha)
                        action[0,7]=target[7]
                    elif stage['controller']=='droid_object_pose':
                        controller_diagnostic=object_reference.update(action,stage,local,dt)
                    elif stage['controller']=='droid_gripper':
                        if waypoint_id!=stage['id']:
                            waypoint_id=stage['id'];waypoint_start=retained.clone()
                        if stage.get('ramp_s'):
                            alpha=min(1.,(local+dt)/stage['ramp_s']);alpha=alpha*alpha*(3-2*alpha)
                            action[:,7]=waypoint_start[:,7]+alpha*(stage['gripper']-waypoint_start[:,7])
                        else:action[:,7]=stage['gripper']
                    elif stage['controller']=='droid_tcp_offset':
                        if waypoint_id!=stage['id']:
                            waypoint_id=stage['id'];waypoint_start=retained.clone()
                        alpha=min(1.,(local+dt)/max(dt,stage['duration_s']*.8));alpha=alpha*alpha*(3-2*alpha)
                        action[:,:3]=waypoint_start[:,:3]+alpha*torch.tensor([stage['offset_xyz_m']],device=action.device,dtype=action.dtype)
                        action[:,3:7]=waypoint_start[:,3:7];action[:,7]=stage['gripper']
                    elif stage['controller']=='g1_dex1_tcp':
                        controller_diagnostic=tcp_controller.update(action,stage,local,dt)
                    elif stage['controller']=='g1_waypoint':
                        q=robot.data.root_quat_w[0].tolist();yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
                        action[0,:3]=torch.tensor(waypoint_velocity(stage,robot.data.root_pos_w[0,:2].tolist(),yaw),device=env.device)
                if robot_id in ('g1_dex1','droid') and not negative:retained=action.clone()
                return action[0].detach().cpu().numpy()
            class ReferenceClient(InferenceClient):
                # Privileged controller adapter; all stepping/recording uses RoboLab.
                def _extract_observation(self,*a,**kw):raise NotImplementedError
                def _pack_request(self,*a,**kw):raise NotImplementedError
                def _query_server(self,*a,**kw):raise NotImplementedError
                def _unpack_response(self,*a,**kw):raise NotImplementedError
                def infer(self,obs,instruction,*,env_id=0):
                    return {'action':policy_action(),'viz':None}
            def measured_step(action):
                nonlocal result,fallen
                capture[0]=physics
                try:answer=original_step(action)
                finally:capture[0]=None
                if handle_mode:predicates=handle_latest[0]['predicates'];result=handle_latest[0]['score']
                else:predicates=control_latest[0]['predicates'];result=control_latest[0]['score']
                if robot_id in ('g1','g1_dex1'):fallen=fallen or float(robot.data.projected_gravity_b[0,2])>-.5 or float(robot.data.root_pos_w[0,2])<profile['initial_pose']['xyz'][2]-.4
                stream.write(json.dumps({'step':step,'time_s':(step+1)*dt,'stage':stage['id'],'action':action[0].tolist(),
                    'predicates':predicates,'score':result,'controller_diagnostic':controller_diagnostic,'root_state':robot.data.root_state_w[0].tolist(),'fallen':fallen})+'\n')
                if step%100==0:stream.flush();physics.flush()
                return answer
            with (ep/'control.jsonl').open('w') as stream,(ep/'physics.jsonl').open('w') as physics:
                stream.write(json.dumps({'time_s':0.,'predicates':initial,'score':result,'reset':True})+'\n')
                env.step=measured_step;env.reset=reset_with_camera;set_output_dir(str(ep))
                try:
                    native_result,subtasks,timing=run_episode(env,cfg,episode,ReferenceClient(),headless=True,
                        save_videos=execution.get('video_mode','none')!='none',video_mode=execution.get('video_mode','none'),enable_gt_state=False,reset_before_episode=False)
                finally:
                    env.step=original_step;env.reset=original_reset
            videos=list(ep.glob('*.mp4'))
            if len(videos)==1:videos[0].rename(ep/'overview.mp4')
            if ledger:ledger.settle(receipt,seconds=physical_count[0]*protocol['physics_dt'])
            receipt=None
            end_episode(env)
            complete=step+1==math.ceil(spec['task']['max_sim_s']/dt) and physical_count[0]==(step+1)*protocol['control_decimation']
            valid_prefix=physical_count[0]==(step+1)*protocol['control_decimation']
            complete=valid_prefix and (complete or env.all_terminated)
            success=bool(result['success'] and not fallen and not initial_success and complete)
            summary={'episode':episode,'negative_control':negative,'success':success,'initial_success':initial_success,
                'fallen':fallen,'complete_horizon':complete,'steps':step+1,'physical_samples':physical_count[0],'final_score':result,'video_recorded':bool(videos),'native_result':native_result,'native_timing':timing,'runner':'robolab.eval.episode.run_episode',
                'reason':'initial_goal_already_true' if initial_success else None,
                'stopped_action_definition':'Native balancing/reset target remains active; no task motion commands' if negative else None}
            atomic_json(ep/'summary.json',summary);summaries.append(summary)
        positives=[r for r in summaries if not r['negative_control']];negatives=[r for r in summaries if r['negative_control']]
        summary={'episodes':summaries,'positive_pass':all(r['success'] for r in positives) if positives else None,
            'negative_pass':all(not r['success'] and not r['initial_success'] and not r['fallen'] and r['complete_horizon'] and r['final_score']['status']=='fail' for r in negatives) if negatives else None,
            'same_environment_reset':True,'robot_variant':robot_id,'whole_body_variant_prevalidated':False if robot_id=='g1_dex1' else None,'scoring_implementation':spec['score']['implementation'],'actual_seed':int(cfg.seed),'requested_seed':run_seed,
            'robot_protocol':protocol,
            'public_observation':'RGB observation configuration; this run uses a privileged reference controller, not an RGB-only policy',
            'reference_observation':'Actual robot state and, for object-pose stages, actual object position/orientation; scorer uses private native contact reports'}
        atomic_json(out/'summary.json',summary)
    finally:
        if ledger and receipt:ledger.settle(receipt,seconds=physical_count[0]*protocol['physics_dt'],outcome='failed')
        env.scene.update=original_update;env.close()
    return summary
