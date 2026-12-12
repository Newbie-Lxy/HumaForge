"""Pinned deployment G1, free pelvis, full gravity, explicit torque PD."""
from pathlib import Path
import json
import isaaclab.sim as sim
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.utils import configclass


USD=Path(__file__).resolve().parent/'robot/g1.usda'
@configclass
class G1Robot:
    robot=ArticulationCfg(prim_path='{ENV_REGEX_NS}/robot',
        spawn=sim.UsdFileCfg(usd_path=str(USD),activate_contact_sensors=True,
            rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=False,max_depenetration_velocity=1.,
                linear_damping=0.,angular_damping=0.),
            articulation_props=sim.ArticulationRootPropertiesCfg(fix_root_link=False,
                enabled_self_collisions=False,solver_position_iteration_count=16,solver_velocity_iteration_count=4)),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0,0,.793),joint_pos={
            '.*_hip_pitch_joint':-.1,'.*_knee_joint':.3,'.*_ankle_pitch_joint':-.2,
            '.*_shoulder_.*':0.,'.*_elbow_joint':0.,'.*_wrist_.*':0.,'waist_.*':0.,
            '.*_hip_roll_joint':0.,'.*_hip_yaw_joint':0.,'.*_ankle_roll_joint':0.},joint_vel={'.*':0.}),
        actuators={'torque':ImplicitActuatorCfg(joint_names_expr=['.*'],stiffness=0.,damping=0.,
            armature=.01,effort_limit_sim={'.*_hip_pitch_joint':88.,'.*_hip_roll_joint':139.,'.*_hip_yaw_joint':88.,
                '.*_knee_joint':139.,'.*_ankle_.*':50.,'waist_yaw_joint':88.,'waist_(roll|pitch)_joint':50.,
                '.*_shoulder_.*':25.,'.*_elbow_joint':25.,'.*_wrist_.*':5.})},
        soft_joint_pos_limit_factor=1.)
G1Robot.ee_recorder_bodies={'left_hand':'left_wrist_yaw_link','right_hand':'right_wrist_yaw_link'}
G1Robot.table_fixture=None

def make_isaac_configs(usd_path,report):
 from isaaclab.envs.mdp.actions.actions_cfg import JointEffortActionCfg
 from autobench.runtime.g1_dex1 import BODY,FINGERS
 rc=G1Robot().robot.copy();rc.spawn.usd_path=str(usd_path)
 rc.actuators['torque'].joint_names_expr=list(BODY)
 rc.actuators['fingers']=ImplicitActuatorCfg(joint_names_expr=list(FINGERS),stiffness=0.,damping=0.,effort_limit_sim=20.,armature=.001)
 rc.init_state.joint_pos.update({name:.0245 for name in FINGERS})
 Robot=configclass(type('HumaDojoRobot',(G1Robot,),{'robot':rc}))
 Actions=configclass(type('HumaDojoActions',(),{'joints':JointEffortActionCfg(asset_name='robot',joint_names=['.*'],scale=1.)}))
 return Robot,Actions,None
