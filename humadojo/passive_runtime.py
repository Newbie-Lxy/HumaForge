"""Native SI passive laws; suitcase uses its validated implicit PhysX friction."""
import json
import torch
from autobench.runtime.humanoid_cart_brake import ParkingBrake
class PassiveRuntime:
 def __init__(self,env,s,assets):
  self.env=env;self.items=[];self.steps=0;self.dustpan=None;self.ladder=None;self.lamps=[];self.assemblies=None;self.laptop=None;self.c04=None;self.i04door=None
  self.service_screws=None
  if s['task_id']=='P03':
   from p03_support import ServiceScrews
   self.service_screws=ServiceScrews(env)
  if s['task_id']=='I04':
   from u04_support import AssemblyRuntime
   from i04_support import Door
   self.assemblies=AssemblyRuntime(env,s,assets,metadata_file='i04_assemblies.json');self.i04door=Door(env,assets)
  if s['task_id']=='C03':
   from u04_support import AssemblyRuntime
   self.assemblies=AssemblyRuntime(env,s,assets,metadata_file='c03_assemblies.json')
  if s['task_id']=='C04':
   from c04_support import Controls
   self.c04=Controls(env,assets)
  if s['task_id']=='P01':
   from u04_support import AssemblyRuntime
   self.assemblies=AssemblyRuntime(env,s,assets,metadata_file='p01_office_assemblies.json')
  if s['task_id']=='H01':
   from u04_support import AssemblyRuntime
   self.assemblies=AssemblyRuntime(env,s,assets,metadata_file='h01_assemblies.json')
  if s['task_id']=='U04':
   from u04_support import AssemblyRuntime
   self.assemblies=AssemblyRuntime(env,s,assets)
   self.laptop=env.scene['laptop'];law=json.loads((assets/'laptop_gpu_report.json').read_text())['native_effort_law'];self.laptop.root_physx_view.set_dof_friction_properties(torch.tensor([[[law['frictionloss'],law['frictionloss'],0.]]],dtype=torch.float32,device='cpu'),torch.tensor([0],device='cpu',dtype=torch.int32))
  if s['task_id']=='P04':
   import math,numpy as np
   from autobench.runtime.humanoid_ladder_lock import LadderLock
   from autobench.runtime.humanoid_lamp import E27Interface,ScrewSpec
   self.ladder=(env.scene['ladder'],LadderLock())
   self.lamp_origin=np.array([2.6,1.9,2.]);self.lamp_rotation=np.diag([1.,-1.,-1.])
   for name in ['old_bulb','new_bulb']:
    interface=E27Interface(ScrewSpec(mouth_z=0.))
    if name=='old_bulb':interface.engaged=True;interface.angle=4*math.pi;interface.previous_yaw=0.
    self.lamps.append((env.scene[name],interface))
  if s['task_id']=='H02':
   self.dustpan=(env.scene['pan_handle'],env.scene['pan_bucket'],json.loads((assets/'lobby_dustpan_report.json').read_text())['native_effort_law'])
  for o in s['objects']:
   if o['kind']!='articulation':continue
   if o['asset'] in ['display_cord_p01_v1','lamp_cord_p01_v1','display_cord_p01_v2','lamp_cord_p01_v2','display_cord_p01_v3','lamp_cord_p01_v3']:continue # original SI passive implicit spring/damping, no external double application
   if o['asset'] in ['courtyard_door_i04_v1','courtyard_door_i04_push_only_v2']:continue # dedicated original B01 catch/SI law above
   if o['asset'] in ['laptop_gpu','laptop_gpu_visual_v2']:continue
   if o['asset']=='pedal_bin':continue  # native PhysX mimic and source damping retained
   if o['asset']=='ladder':continue  # original implicit native damping and explicit pin lock below
   if o['asset']=='wheelchair':
    ob=env.scene[o['name']];meta=json.loads((assets/'wheelchair_report.json').read_text());mapping={meta['joint_contracts'][v['joint']]['usd_joint_name']:v for v in meta['translated_all_joints']}
    f=torch.tensor([[[mapping[j]['native_coulomb_friction_effort_SI']]*2+[0.] for j in ob.joint_names]],device=ob.device,dtype=torch.float32)
    ob.root_physx_view.set_dof_friction_properties(f,torch.tensor([0],device=ob.device,dtype=torch.int32));ob.set_joint_position_target(torch.zeros_like(ob.data.joint_pos));ob.set_joint_velocity_target(torch.zeros_like(ob.data.joint_vel));continue
   name=o['asset'].replace('_v2','').replace('_loaded','');ob=env.scene[o['name']];r=json.loads((assets/(name+'_report.json')).read_text());laws={}
   if name=='cart':laws=r['joint_effort_mapping']
   if name=='suitcase':laws={'joint_'+k:{**v,'velocity_regularization':.001} for k,v in json.loads((assets/'suitcase_laws.json').read_text()).items()}
   if name=='partition':laws={'joint_'+k:dict(damping=v['native_damping_Nms_per_rad'],frictionloss=v['native_Coulomb_frictionloss_Nm'],velocity_regularization=v['friction_velocity_regularization_rad_s'],stiffness=0,springref=0) for k,v in r['native_passive_generalized_laws'].items()}
   assert set(laws)==set(ob.joint_names),(name,laws.keys(),ob.joint_names)
   implicit=None
   if name=='suitcase' or (name=='cart' and s['task_id']=='U03'):
    friction=torch.tensor([[laws[n]['frictionloss'] for n in ob.joint_names]],device=ob.device,dtype=torch.float32);damping=torch.tensor([[laws[n]['damping'] for n in ob.joint_names]],device=ob.device,dtype=torch.float32)
    stiffness=torch.tensor([[laws[n]['stiffness'] for n in ob.joint_names]],device=ob.device,dtype=torch.float32)
    ob.write_joint_friction_coefficient_to_sim(friction,friction,torch.zeros_like(friction));ob.write_joint_damping_to_sim(damping);ob.write_joint_stiffness_to_sim(stiffness)
    implicit=dict(method='Native SI static/dynamic Coulomb, implicit damping and original spring stiffness; no task targets',actual_friction=ob.root_physx_view.get_dof_friction_properties().cpu().tolist(),actual_damping=ob.root_physx_view.get_dof_dampings().cpu().tolist(),actual_stiffness=ob.root_physx_view.get_dof_stiffnesses().cpu().tolist())
   self.items.append(dict(name=name,ob=ob,laws=laws,report=r,brake=ParkingBrake(),peak=0.,implicit=implicit))
 def step(self,dt):
  if self.i04door:self.i04door.step()
  if self.c04:self.c04.step()
  if self.service_screws:self.service_screws.step()
  if self.assemblies:self.assemblies.step()
  if self.ladder:self.ladder[1].update(self.ladder[0])
  if self.lamps:
   import numpy as np
   from isaaclab.utils.math import quat_apply
   R=self.lamp_rotation
   for ob,law in self.lamps:
    tr=ob.root_physx_view.get_transforms();q=tr[:,[6,3,4,5]];p=tr[0,:3].cpu().numpy();qq=q[0].cpu().numpy();vel=ob.root_physx_view.get_velocities()[0].cpu().numpy()
    offset=quat_apply(q,torch.tensor([[0.,0.,.063]],device=ob.device))[0].cpu().numpy()
    # Body origin is the screw tip; PhysX linear velocity and wrench are COM based.
    tip_velocity=vel[:3]-np.cross(vel[3:],offset)
    w,x,y,z=qq;local_q=np.array([x,-w,z,-y])
    f,t=law.wrench(R.T@(p-self.lamp_origin),local_q,R.T@tip_velocity,R.T@vel[3:]);f=R@f;t=R@t+np.cross(-offset,f)
    ob.instantaneous_wrench_composer.set_forces_and_torques(forces=torch.tensor(f.reshape(1,1,3),device=ob.device,dtype=torch.float32),torques=torch.tensor(t.reshape(1,1,3),device=ob.device,dtype=torch.float32),is_global=True);ob.write_data_to_sim()
  if self.dustpan:
   from isaaclab.utils.math import quat_apply
   h,p,law=self.dustpan
   hs=h.root_physx_view.get_transforms();ps=p.root_physx_view.get_transforms();q=hs[:,[6,3,4,5]]
   axis=quat_apply(q,torch.tensor([[1.,0.,0.]],device=h.device));dq=((p.root_physx_view.get_velocities()[:,3:]-h.root_physx_view.get_velocities()[:,3:])*axis).sum(-1)
   tau=-law['damping']*dq-law['frictionloss']*torch.tanh(dq/law['friction_velocity_regularization_rad_s'])
   for sign,ob in [(-1,h),(1,p)]:
    ob.instantaneous_wrench_composer.set_forces_and_torques(forces=torch.zeros((1,1,3),device=ob.device),torques=(sign*tau[:,None]*axis)[:,None,:],is_global=True);ob.write_data_to_sim()
  for item in self.items:
   if item['implicit'] is not None and item['name']!='cart':continue
   ob=item['ob'];q=ob.root_physx_view.get_dof_positions();dq=ob.root_physx_view.get_dof_velocities();tau=torch.zeros_like(q);ids={n:i for i,n in enumerate(ob.joint_names)}
   for n,law in item['laws'].items():
    if item['implicit'] is not None:continue
    j=ids[n];tau[:,j]=-law['damping']*dq[:,j]-law['frictionloss']*torch.tanh(dq[:,j]/law['velocity_regularization'])-law['stiffness']*(q[:,j]-law['springref'])
   if item['name']=='cart':
    pedals=[ids['joint_brake_pedal_slide'],ids['joint_release_pedal_slide']];wheels=[ids['joint_wheel_roll_2'],ids['joint_wheel_roll_3']];tau[:,pedals]-=item['report']['pedal_preload_N'];br=item['brake'].update(q[0,pedals].cpu().numpy(),q[0,wheels].cpu().numpy(),dq[0,wheels].cpu().numpy(),self.steps*dt);tau[:,wheels]+=torch.tensor(br,device=tau.device,dtype=tau.dtype)
   ob.root_physx_view.set_dof_actuation_forces(tau,torch.arange(ob.num_instances,device=ob.device,dtype=torch.int32));item['peak']=max(item['peak'],float(tau.abs().max()))
  self.steps+=1
 def receipt(self):return dict(physics_steps=self.steps,i04door=self.i04door.receipt() if self.i04door else None,c04=self.c04.receipt() if self.c04 else None,items=[dict(name=x['name'],laws=x['laws'],implicit=x['implicit'],peak_abs_effort=x['peak'],brake_events=x['brake'].events) for x in self.items],task_controls=False,assemblies=self.assemblies.receipt() if self.assemblies else [],ladder_lock=(self.ladder[1].locked if self.ladder else None),lamp_interfaces=[dict(engaged=x[1].engaged,angle_rad=x[1].angle)for x in self.lamps],laptop_native_friction=self.laptop.root_physx_view.get_dof_friction_properties().cpu().tolist() if self.laptop else None)
