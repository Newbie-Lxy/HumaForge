"""Native Dex1 XML right-arm FK/IK; joint targets only, no physics state writes.

Reuses the bounded least-squares method of RoboLab's ArmKinematics but reads the
actual native Dex1 chain. The deployed fixed-hand chain/TCP is not interchangeable.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

TCP_OFFSET=np.array([.148,0.,0.])  # BiGym native G1._EE_SITE_POS, wrist-yaw frame.
ARM_JOINTS=tuple('right_'+n+'_joint' for n in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw'))
WAIST_JOINTS=('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')

def rotation_wxyz(q):
 q=np.asarray(q,dtype=float)
 if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>1e-5:raise ValueError('Unit finite wxyz quaternion required')
 return Rotation.from_quat(q[[1,2,3,0]]).as_matrix()

class NativeDex1Arm:
 def __init__(self,xml_path):
  root=ET.parse(xml_path).getroot();body=root.find("./worldbody/body[@name='pelvis']");self.chain=[]
  for name in ['waist_yaw_link','waist_roll_link','torso_link']+['right_'+n+'_link' for n in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')]:
   body=body.find("body[@name='"+name+"']")
   if body is None:raise ValueError('Native chain body missing: '+name)
   joint=body.find('joint');axis=np.fromstring(joint.get('axis','0 0 1'),sep=' ');axis/=np.linalg.norm(axis)
   self.chain.append({'name':joint.get('name'),'position':np.fromstring(body.get('pos','0 0 0'),sep=' '),'rotation':rotation_wxyz(np.fromstring(body.get('quat','1 0 0 0'),sep=' ')),'axis':axis,'joint_position':np.fromstring(joint.get('pos','0 0 0'),sep=' '),'range':np.fromstring(joint.get('range'),sep=' ')})
  if tuple(x['name'] for x in self.chain)!=WAIST_JOINTS+ARM_JOINTS:raise ValueError('Native chain joint identity differs')
  self.lower=np.array([x['range'][0] for x in self.chain[3:]])+.005;self.upper=np.array([x['range'][1] for x in self.chain[3:]])-.005
  self.last=None
 def fk(self,arm,base_xyz,base_rotation,waist):
  arm=np.asarray(arm,dtype=float);waist=np.asarray(waist,dtype=float)
  p=np.array(base_xyz,dtype=float,copy=True);R=np.array(base_rotation,dtype=float,copy=True)
  if arm.shape!=(7,) or waist.shape!=(3,) or p.shape!=(3,) or R.shape!=(3,3) or not all(np.isfinite(v).all() for v in (arm,waist,p,R)):raise ValueError('Invalid finite chain state')
  for segment,q in zip(self.chain,np.r_[waist,arm]):
   p+=R@segment['position'];R=R@segment['rotation'];offset=segment['joint_position'];p+=R@offset
   R=R@Rotation.from_rotvec(segment['axis']*q).as_matrix();p-=R@offset
  return p+R@TCP_OFFSET,R
 def solve(self,target_xyz,target_rotation,base_xyz,base_rotation,waist,current):
  target=np.asarray(target_xyz,dtype=float);Rtarget=np.asarray(target_rotation,dtype=float);current=np.asarray(current,dtype=float)
  if target.shape!=(3,) or Rtarget.shape!=(3,3) or current.shape!=(7,) or not all(np.isfinite(v).all() for v in (target,Rtarget,current)):raise ValueError('Finite target pose and measured joints required')
  if not np.allclose(Rtarget.T@Rtarget,np.eye(3),atol=1e-5) or abs(np.linalg.det(Rtarget)-1)>1e-5:raise ValueError('Target rotation must be SO(3)')
  def residual(q):
   p,R=self.fk(q,base_xyz,base_rotation,waist)
   return np.r_[p-target,.25*Rotation.from_matrix(Rtarget@R.T).as_rotvec(),.0002*(q-current)]
  seeds=[current] if self.last is None else [self.last,current]
  candidates=[least_squares(residual,np.clip(seed,self.lower,self.upper),bounds=(self.lower,self.upper),max_nfev=60,ftol=1e-7,xtol=1e-7,gtol=1e-7) for seed in seeds]
  best=min(candidates,key=lambda v:np.linalg.norm(v.fun));p,R=self.fk(best.x,base_xyz,base_rotation,waist)
  position_error=float(np.linalg.norm(p-target));rotation_error=float(np.linalg.norm(Rotation.from_matrix(Rtarget@R.T).as_rotvec()))
  reachable=position_error<=.015 and rotation_error<=.12
  if reachable:self.last=best.x.copy()
  return {'joints':best.x.tolist(),'position_error_m':position_error,'rotation_error_rad':rotation_error,'reachable':reachable,'evaluations':sum(x.nfev for x in candidates)}
 def reset(self):self.last=None

class Dex1TCPController:
 """Private robot-state reference IK. Never reads task score/object state."""
 def __init__(self,env,xml_path):
  self.robot=env.scene['robot'];self.term=env.action_manager.get_term('wbc');self.ik=NativeDex1Arm(xml_path)
  self.arm_ids,_=self.robot.find_joints(list(ARM_JOINTS),preserve_order=True);self.waist_ids,_=self.robot.find_joints(list(WAIST_JOINTS),preserve_order=True)
  self.command=None;self.stage_id=None;self.last_diagnostic=None
 def reset(self):self.ik.reset();self.command=None;self.stage_id=None;self.last_diagnostic=None
 def update(self,action,stage,local_time,dt):
  import torch
  state=self.robot.data;base=state.root_pos_w[0].cpu().numpy();R=rotation_wxyz(state.root_quat_w[0].cpu().numpy());waist=state.joint_pos[0,self.waist_ids].cpu().numpy();current=state.joint_pos[0,self.arm_ids].cpu().numpy()
  if self.command is None:self.command=current.copy()
  if self.stage_id!=stage['id']:self.ik.reset();self.stage_id=stage['id'];self.command=current.copy()
  target=stage['target_pose'];result=self.ik.solve(target['xyz'],rotation_wxyz(target['quaternion_wxyz']),base,R,waist,current);self.last_diagnostic=result
  if result['reachable']:
   max_delta=stage.get('max_joint_rate_rad_s',.3)*dt
   self.command+=np.clip(np.array(result['joints'])-self.command,-max_delta,max_delta)
  action[0,11:18]=torch.tensor(self.command,device=action.device,dtype=action.dtype)
  # Explicit two closure channels. Always rate limited by the native action term.
  action[0,19:21]=torch.tensor(stage.get('closure',[0.,0.]),device=action.device,dtype=action.dtype)
  return result
