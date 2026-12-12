"""JSON-only runtime contract. Unsupported stages remain in the frozen plan."""
from __future__ import annotations
import copy
import math
import re
from autobench.scoring import StrictMonitor

VERSION = 'autobench.declarative.isaac.v1'
PROFILES = {
    'g1_dex1': {'action_mode':'base_reference_arm_joints_and_dex1_closure_21','shape':[21], 'control_hz':50,'physics_dt':.005,'control_decimation':4},
    'g1': {'action_mode':'base_reference_and_arm_joints_19','shape':[19], 'control_hz':50, 'physics_dt':.005,'control_decimation':4},
    'droid': {'action_mode':'absolute_tcp_wxyz_gripper','shape':[8], 'control_hz':15, 'physics_dt':1/120,'control_decimation':8,'action_frame':'robot_base','pose_order':'xyz+quaternion_wxyz'},
}
CONTROLLERS = {'g1_dex1':['hold','action_sequence','g1_waypoint','g1_dex1_tcp'],'g1': ['hold','action_sequence','g1_waypoint'], 'droid':['hold','action_sequence','droid_cartesian_waypoint','droid_object_pose','droid_gripper','droid_tcp_offset']}
# These names resolve only against the installed original RoboLab conditionals.
PREDICATES = {'object_at','object_upright','objects_stationary','object_in_contact','gripper_fully_closed',
    'object_grabbed','object_picked_up','object_dropped','object_in_container','object_on_top',
    'object_inside','object_outside_of','object_next_to','object_above','object_below',
    'object_between','object_left_of','object_right_of','object_in_front_of','object_behind'}

def finite(value, label, positive=False):
    if type(value) not in (int,float) or not math.isfinite(value) or (positive and value<=0):
        raise ValueError(label+' must be finite'+(' and positive' if positive else ''))
    return value

def vector(value, n, label):
    if not isinstance(value,list) or len(value)!=n: raise ValueError(label+f' requires {n} values')
    for x in value: finite(x,label)
    return value

def pose(value, label):
    vector(value['xyz'],3,label+'.xyz');q=vector(value['quaternion_wxyz'],4,label+'.quaternion_wxyz')
    if abs(sum(x*x for x in q)-1)>1e-5:raise ValueError(label+' quaternion must have unit norm')

def analyze(spec):
    """Structural errors raise; unimplemented capabilities return explicit blockers."""
    blockers=[];robot=spec['robot_profile']['robot'];protocol=spec['protocol']
    if robot not in PROFILES: blockers.append({'capability':'robot','required':robot})
    else:
        for key,expected in PROFILES[robot].items():
            if protocol.get(key)!=expected: blockers.append({'capability':'protocol.'+key,'required':protocol.get(key),'supported':expected})
    if protocol.get('backend')!='isaac' or protocol.get('synchronous') is not True:
        blockers.append({'capability':'backend/timing','required':'isaac synchronous'})
    pose(spec['robot_profile']['initial_pose'],'robot.initial_pose')
    if protocol.get('robot',robot)!=robot:raise ValueError('Protocol robot differs from RobotProfile')
    if robot=='g1_dex1':
        from .g1_dex1 import CANDIDATE_USD_DIRECTORIES
        if spec['robot_profile'].get('experimental_opt_in') is not True or spec['robot_profile'].get('candidate_id') not in CANDIDATE_USD_DIRECTORIES:
            blockers.append({'capability':'experimental_robot_opt_in','reason':'Native Dex1 differs mechanically; whole-body use is not physically validated'})
    if robot=='droid':
        gripper_control=spec['robot_profile'].get('gripper_control','binary')
        if gripper_control not in ('binary','continuous_position') or protocol.get('gripper_control','binary')!=gripper_control:
            raise ValueError('DROID gripper control must be supported and match the protocol')
        hold=vector(spec['robot_profile']['hold_action'],8,'robot.hold_action')
        if abs(sum(x*x for x in hold[3:7])-1)>1e-5:raise ValueError('DROID hold quaternion must have unit norm')
        if spec['robot_profile'].get('body_name','base_link')!='base_link' or spec['robot_profile'].get('tcp_offset_xyz_m',[0,0,0])!=[0,0,0]:
            blockers.append({'capability':'droid_tcp','supported':'base_link with zero body offset'})
    seconds=finite(spec['task']['max_sim_s'],'task.max_sim_s',True)
    stages=spec['task'].get('stages',[])
    if not stages: blockers.append({'capability':'controllers','reason':'No executable stages authored; requested instruction is preserved'})
    ids=set();duration=0
    for stage in stages:
        sid=stage['id']
        if not isinstance(sid,str) or not sid or sid in ids:raise ValueError('Stage IDs must be unique nonempty strings')
        ids.add(sid);duration+=finite(stage['duration_s'],sid+'.duration_s',True)
        control=stage.get('controller')
        if control not in CONTROLLERS.get(robot,[]):
            blockers.append({'stage':sid,'capability':control or 'unspecified_controller','reason':'No registered physical controller; stage not removed'})
        if control=='g1_waypoint':
            vector(stage['target_xy_m'],2,sid+'.target_xy_m')
            finite(stage.get('target_yaw_rad',0),sid+'.target_yaw_rad')
            for k,maximum in [('max_speed_m_s',.2),('max_yaw_rate_rad_s',.3)]:
                if not 0<finite(stage.get(k, .12 if 'speed' in k else .15),sid+'.'+k)<=maximum:raise ValueError('Waypoint exceeds validated conservative command envelope')
        if control=='g1_dex1_tcp':
            pose(stage['target_pose'],sid+'.target_pose')
            if stage.get('frame')!='world':raise ValueError('Dex1 TCP target requires explicit world frame')
            closure=vector(stage.get('closure',[0.,0.]),2,sid+'.closure')
            if any(not 0<=x<=1 for x in closure):raise ValueError('Dex1 closure range is [0,1]')
            if not 0<finite(stage.get('max_joint_rate_rad_s',.3),sid+'.max_joint_rate_rad_s')<=.3:raise ValueError('Dex1 arm joint rate exceeds .3 rad/s candidate limit')
        if control=='droid_cartesian_waypoint':
            target=vector(stage['target_action'],8,sid+'.target_action')
            if abs(sum(x*x for x in target[3:7])-1)>1e-5 or not 0<=target[7]<=1:raise ValueError('Invalid Cartesian quaternion/gripper')
        if control in ('droid_object_pose','droid_gripper','droid_tcp_offset'):
            if not 0<=finite(stage.get('gripper',1.),sid+'.gripper')<=1:raise ValueError('Gripper command must be in [0,1]')
        if control=='droid_gripper' and 'ramp_s' in stage:
            if spec['robot_profile'].get('gripper_control','binary')!='continuous_position':
                raise ValueError('Gripper ramp requires native continuous position control')
            if not 0<finite(stage['ramp_s'],sid+'.ramp_s')<=stage['duration_s']:
                raise ValueError('Gripper ramp must fit inside the stage')
        if control=='droid_object_pose':
            pose(stage['target_pose'],sid+'.target_pose')
            if stage.get('frame')!='world':raise ValueError('Object target requires world frame')
            for key,default,maximum in [('max_speed_m_s',.12,.15),('max_angular_speed_rad_s',.6,.6),('feedback_gain',.3,1.)]:
                if not 0<finite(stage.get(key,default),sid+'.'+key)<=maximum:raise ValueError('Object feedback command exceeds bounded policy envelope')
        if control=='droid_tcp_offset':
            vector(stage['offset_xyz_m'],3,sid+'.offset_xyz_m')
            if stage.get('frame')!='robot_base' or math.sqrt(sum(x*x for x in stage['offset_xyz_m']))>.3:raise ValueError('TCP offset must be <=.3m in robot_base frame')
        if control=='action_sequence':
            samples=stage.get('samples',[])
            if not samples:raise ValueError('Action sequence is empty')
            last=-1
            for sample in samples:
                t=finite(sample['time_s'],sid+'.time_s')
                if not last<t<stage['duration_s'] or t<0:raise ValueError('Action timestamps must increase inside stage')
                last=t;vector(sample['action'],PROFILES[robot]['shape'][0],sid+'.action')
                if robot=='g1_dex1' and any(not 0<=x<=1 for x in sample['action'][19:21]):raise ValueError('Dex1 closure range is [0,1]')
                if robot=='droid' and abs(sum(x*x for x in sample['action'][3:7])-1)>1e-5:raise ValueError('DROID action quaternion must have unit norm')
            if samples[0]['time_s']!=0:raise ValueError('Action sequence must start at zero')
    if duration>seconds+1e-8:raise ValueError('Stages exceed frozen episode budget')
    scene=spec['scene'];entities=scene.get('entities',[]);names={'robot','overview_camera','light'}
    for entity in entities:
        name=entity['id']
        if not re.fullmatch('[A-Za-z][A-Za-z0-9_]*',name) or name in names:raise ValueError('Invalid or duplicate entity ID')
        names.add(name);pose(entity['pose'],'entity '+name)
        kind=entity['kind']
        if kind not in ('ground','static_box','rigid_box','usd_rigid','usd_static','usd_articulation'):
            blockers.append({'entity':name,'capability':'scene.'+kind})
        if kind in ('static_box','rigid_box'):
            size=vector(entity['size_m'],3,name+'.size_m')
            if min(size)<=0:raise ValueError('Box dimensions must be positive')
        if kind=='rigid_box':finite(entity['mass_kg'],name+'.mass_kg',True)
        if kind=='usd_rigid':
            if entity.get('motion')!='fixed' or entity.get('mass_kg') is not None:
                finite(entity['mass_kg'],name+'.mass_kg',True)
            if entity.get('motion') not in ('free','fixed'):raise ValueError('USD rigid object requires explicit free/fixed motion')
        if 'sleep_threshold' in entity:
            if kind not in ('rigid_box','usd_rigid') or finite(entity['sleep_threshold'],name+'.sleep_threshold')<0:
                raise ValueError('Rigid-body sleep threshold must be nonnegative and bound to a rigid entity')
        if kind=='usd_articulation':
            if entity.get('actuation','passive')!='passive':blockers.append({'entity':name,'capability':'active_asset_actuator'})
            for value in entity.get('joint_positions',{}).values():finite(value,name+'.joint_positions')
            damping=entity.get('damping',0)
            for value in (damping.values() if isinstance(damping,dict) else [damping]):
                if finite(value,name+'.damping')<0:raise ValueError('Passive damping cannot be negative')
    camera=scene['camera'];vector(camera['position'],3,'camera.position');vector(camera['look_at'],3,'camera.look_at')
    for stage in stages:
        if stage.get('controller')=='droid_object_pose' and not any(e['id']==stage['object_entity'] and e.get('motion')=='free' and e['kind'] in ('usd_rigid','rigid_box') for e in entities):
            raise ValueError('Object feedback requires a declared free rigid entity')
    if camera.get('optical_convention','OpenGL')!='OpenGL':raise ValueError('Only OpenGL camera convention is supported')
    if scene['light'].get('kind')!='DomeLight':blockers.append({'capability':'light','required':scene['light'].get('kind')})
    finite(scene['light']['intensity'],'light.intensity',True)
    score=spec['score']
    if score.get('implementation') in ('autobench.handle-transfer.v1','autobench.handle-transfer.v2'):
        from .handle_transfer import RULES
        if score.get('rule')!=RULES[score['implementation']]:raise ValueError('Handle-transfer score rule mismatch')
        binding=score['handle_binding']
        if not binding.get('handle_collider_names') or binding.get('cup_entity') not in names or binding.get('support_entity') not in names:raise ValueError('Handle scoring requires exact entities and handle colliders')
        for key in ('support_height','cup_bottom_local_z','floor_z'):finite(binding[key],key)
        for key in ('cup_mass_kg','cup_radius','cup_extent_radius'):finite(binding[key],key,True)
        vector(binding['support_bounds_xy'],4,'support bounds')
        if robot!='droid':blockers.append({'capability':'handle-transfer robot','required':robot})
        if spec['robot_profile'].get('physics_device')!='cpu':blockers.append({'capability':'native collider contact reporting','required':'robot_profile.physics_device=cpu; GPU tensor readback suppresses the required collider reports'})
    elif score.get('implementation')!='robolab.conditionals+strict-events.v1':
        blockers.append({'capability':'score','required':score.get('implementation')})
    else:
        monitor=StrictMonitor(score['rule'],max_gap_s=1/PROFILES.get(robot,PROFILES['g1'])['control_hz']*1.01)
        predicates=score['predicates']
        if monitor._keys(score['rule'])-predicates.keys():raise ValueError('Score rule references unbound predicates')
        for key,binding in predicates.items():
            if binding['function'] not in PREDICATES:blockers.append({'predicate':key,'capability':binding['function']})
            if not isinstance(binding.get('params',{}),dict):raise ValueError('Predicate params must be a JSON object')
            if robot=='g1' and binding['function'] in ('object_grabbed','object_picked_up','object_dropped','gripper_fully_closed'):
                blockers.append({'predicate':key,'capability':'g1_gripper_binding','reason':'Fixed hands do not implement a grasping gripper'})
            for field,value in binding.get('params',{}).items():
                if field in ('object','object1','object2','objects','reference_object','reference_obj1','reference_obj2'):
                    for entity_name in (value if isinstance(value,list) else [value]):
                        if entity_name not in names and not (robot=='droid' and entity_name in ('gripper','table')) and not (robot=='g1_dex1' and entity_name in ('gripper','left_gripper','right_gripper','left_pad_1','left_pad_2','right_pad_1','right_pad_2')):
                            raise ValueError('Predicate references missing scene entity: '+str(entity_name))
    return {'executable':not blockers,'blockers':blockers,'supported_controllers':copy.deepcopy(CONTROLLERS),
            'physical_validation':'isolated_hand_fixture_only_whole_body_unverified' if robot=='g1_dex1' else 'not_run','full_instruction_preserved':True}

def stage_at(stages, t):
    start=0.
    for stage in stages:
        if start<=t<start+stage['duration_s']:return stage,t-start
        start+=stage['duration_s']
    return {'id':'final_hold','controller':'hold'},0.

def waypoint_velocity(stage, xy, yaw):
    """World target to bounded heading-frame WBC velocity (controller, not score)."""
    dx,dy=[a-b for a,b in zip(stage['target_xy_m'],xy)]
    speed=stage.get('max_speed_m_s',.12)
    norm=math.hypot(dx,dy);scale=min(1.,speed/max(norm,1e-12))
    vx,vy=dx*scale,dy*scale;c,s=math.cos(yaw),math.sin(yaw)
    error=(stage.get('target_yaw_rad',0)-yaw+math.pi)%(2*math.pi)-math.pi
    w=stage.get('max_yaw_rate_rad_s',.15)
    return [c*vx+s*vy,-s*vx+c*vy,max(-w,min(w,error))]


def resolve_predicate_bindings(predicates, bindings):
    """Resolve only explicit $entity aliases; literal strings remain native names."""
    aliases=bindings.get('entities',{})
    def resolve(value):
        if isinstance(value,str) and value.startswith('$'):
            if value[1:] not in aliases:raise ValueError('Unbound semantic entity: '+value)
            return aliases[value[1:]]
        if isinstance(value,list):return [resolve(x) for x in value]
        if isinstance(value,dict):return {k:resolve(v) for k,v in value.items()}
        return value
    return resolve(copy.deepcopy(predicates))
