"""Passive mounted training controls; no task command or state write."""
import json,numpy as np
from scipy.spatial.transform import Rotation
class Controls:
 def __init__(self,env,assets):
  self.items=[];self.steps=0;self._wrench_buffers={};self.direct_writes=0;self.composed_writes=0
  for name,data in json.loads((assets/'c04_assemblies.json').read_text()).items():
   parent=env.scene[name+'_'+data['parent']];child=env.scene[name+'_'+data['child']]
   self.items.append(dict(name=name,parent=parent,child=child,law=data['law'],axis=np.array(data['axis']),kind=data['kind'],pivot=np.array(data['pivot']),q=0.,dq=0.,peak=0.,COM=np.array(data['child_com']),parent_COM=np.array(data['parent_com'])))
 def _write_wrench(self,ob,force,torque):
  """Submit the same one-step world wrench without redundant composition.

  The fast path is only valid when both composers are inactive. Otherwise use
  the original set/write path, including its permanent-wrench composition and
  instantaneous reset. No body state, joint state or cached pose is written.
  position_data=None deliberately preserves the original PhysX application
  point; the COM moment terms are still computed by the unchanged laws below.
  """
  import torch
  key=id(ob)
  if key not in self._wrench_buffers:
   force_buffer=torch.empty((1,1,3),device=ob.device,dtype=torch.float32)
   torque_buffer=torch.empty_like(force_buffer)
   indices=ob._ALL_INDICES
   self._wrench_buffers[key]=(force_buffer,torque_buffer,force_buffer.view(1,3),torque_buffer.view(1,3),indices,force_buffer.numpy() if force_buffer.device.type=='cpu' else None,torque_buffer.numpy() if torque_buffer.device.type=='cpu' else None)
  f,t,flat_f,flat_t,indices,f_numpy,t_numpy=self._wrench_buffers[key]
  if f_numpy is not None:
   np.copyto(f_numpy,force.reshape(1,1,3),casting='unsafe');np.copyto(t_numpy,torque.reshape(1,1,3),casting='unsafe')
  else:
   f.copy_(torch.from_numpy(force.reshape(1,1,3)));t.copy_(torch.from_numpy(torque.reshape(1,1,3)))
  instantaneous=ob.instantaneous_wrench_composer
  permanent=ob.permanent_wrench_composer
  if not instantaneous.active and not permanent.active:
   ob.root_physx_view.apply_forces_and_torques_at_position(force_data=flat_f,torque_data=flat_t,position_data=None,indices=indices,is_global=True)
   self.direct_writes+=1
  else:
   instantaneous.set_forces_and_torques(forces=f,torques=t,is_global=True);ob.write_data_to_sim();self.composed_writes+=1
 def step(self):
  import torch
  for x in self.items:
   parent=x['parent'];child=x['child'];p=parent.root_physx_view.get_transforms()[0].cpu().numpy();c=child.root_physx_view.get_transforms()[0].cpu().numpy();vp=parent.root_physx_view.get_velocities()[0].cpu().numpy();vc=child.root_physx_view.get_velocities()[0].cpu().numpy();R=Rotation.from_quat(p[3:7]);C=Rotation.from_quat(c[3:7]);axis=R.apply(x['axis'])
   if x['kind']=='revolute':q=float((R.inv()*C).as_rotvec()@x['axis']);dq=float((vc[3:]-vp[3:])@axis)
   else:q=float((R.inv().apply(c[:3]-p[:3])-x['pivot'])@x['axis']);dq=float((vc[:3]-vp[:3])@axis)
   law=x['law'];effort=-law['stiffness']*(q-law['springref'])-law['damping']*dq;x.update(q=q,dq=dq,peak=max(x['peak'],abs(effort)))
   F=axis*effort if x['kind']=='prismatic' else np.zeros(3);T=axis*effort if x['kind']=='revolute' else np.cross(-C.apply(x['COM']),F)
   # Equal/opposite forces act on the same joint axis; express each moment
   # about its own body's COM, including the physically mounted parent.
   parent_T=-T if x['kind']=='revolute' else np.cross(R.apply(x['pivot']-x['parent_COM']),-F)
   for ob,force,torque in [(child,F,T),(parent,-F,parent_T)]:
    self._write_wrench(ob,force,torque)
  self.steps+=1
 def receipt(self):return dict(steps=self.steps,operation_state_writes=0,wrench_submission='inactive_composer_direct_physx_v1',direct_writes=self.direct_writes,composed_writes=self.composed_writes,controls=[dict(name=x['name'],law=x['law'],q=x['q'],dq=x['dq'],peak_effort=x['peak'])for x in self.items],scope='Passive return and real fixed host only; no pedal/button activation controller or task success')
