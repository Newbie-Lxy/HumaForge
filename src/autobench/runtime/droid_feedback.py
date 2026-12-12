"""Bounded privileged object-pose reference via native DROID Cartesian actions.

RoboLab supplies the robot, IK, action manager, physics and episode lifecycle.
This small policy adapter closes the missing object-pose feedback loop. It never
writes object state, creates attachments, or participates in scoring.
"""
import math


class ObjectPoseReference:
    def __init__(self, env):
        self.env=env;self.stage_id=None

    def update(self, action, stage, local, dt):
        import torch
        from isaaclab.utils.math import subtract_frame_transforms,combine_frame_transforms,quat_slerp
        robot=self.env.scene['robot'];obj=self.env.scene[stage['object_entity']]
        index=robot.body_names.index('base_link')
        position=obj.data.root_pos_w.clone();quaternion=obj.data.root_quat_w.clone()
        tcp_position=robot.data.body_pos_w[:,index];tcp_quaternion=robot.data.body_quat_w[:,index]
        if self.stage_id!=stage['id']:
            self.stage_id=stage['id'];self.start_position=position.clone();self.start_quaternion=quaternion.clone()
        target=stage['target_pose']
        target_position=torch.tensor([target['xyz']],device=action.device,dtype=action.dtype)
        target_quaternion=torch.tensor([target['quaternion_wxyz']],device=action.device,dtype=action.dtype)
        alpha=min(1.,(local+dt)/max(dt,stage['duration_s']*.75));alpha=alpha*alpha*(3-2*alpha)
        desired_position=self.start_position+(target_position-self.start_position)*alpha
        desired_quaternion=quat_slerp(self.start_quaternion[0].clone(),target_quaternion[0].clone(),alpha).unsqueeze(0)
        relative_position,relative_quaternion=subtract_frame_transforms(position,quaternion,tcp_position,tcp_quaternion)
        ideal_position,ideal_quaternion=combine_frame_transforms(desired_position,desired_quaternion,relative_position,relative_quaternion)
        ideal_position,ideal_quaternion=subtract_frame_transforms(robot.data.root_pos_w,robot.data.root_quat_w,ideal_position,ideal_quaternion)
        actual_position,actual_quaternion=subtract_frame_transforms(robot.data.root_pos_w,robot.data.root_quat_w,tcp_position,tcp_quaternion)
        gain=stage.get('feedback_gain',.3)
        goal_position=actual_position+gain*(ideal_position-actual_position)
        goal_quaternion=quat_slerp(actual_quaternion[0].clone(),ideal_quaternion[0].clone(),gain).unsqueeze(0)
        delta=goal_position-action[:,:3];distance=torch.linalg.vector_norm(delta,dim=1,keepdim=True)
        action[:,:3]+=delta*torch.clamp(stage.get('max_speed_m_s',.12)*dt/distance.clamp(min=1e-9),max=1.)
        angle=2*math.acos(min(1.,abs(float((action[0,3:7]*goal_quaternion[0]).sum()))))
        fraction=min(1.,stage.get('max_angular_speed_rad_s',.6)*dt/max(angle,1e-9))
        action[0,3:7]=quat_slerp(action[0,3:7].clone(),goal_quaternion[0].clone(),fraction)
        action[:,7]=stage.get('gripper',1.)
        return {'policy':'privileged_bounded_object_pose_feedback','object_entity':stage['object_entity'],
                'object_position':position[0].tolist(),'desired_object_position':desired_position[0].tolist(),
                'object_quaternion_wxyz':quaternion[0].tolist(),'desired_object_quaternion_wxyz':desired_quaternion[0].tolist(),
                'position_error_m':float(torch.linalg.vector_norm(desired_position-position)),
                'object_state_writes':False}
