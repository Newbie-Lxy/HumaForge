"""Wheelchair evidence: wheel contact/rotation, actual pad engagement and route.
Brake visibility requires the private synchronized robot-camera recorder.
"""
import math
import numpy as np
from native_facts import NativeFacts
from support import ContactPatchSupport
from measurements import rotation,inside,angle_degrees,BindingError

class VehicleFacts(NativeFacts):
 TASKS={'I02','H05'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw);self.brake_initial={s:self.q('wheelchair','joint_brake_turn_'+s)for s in ['left','right']};self.bad_transport=False;self.ramp_phase={b:0 for b in ['rear_wheel_left','rear_wheel_right','front_wheel_left','front_wheel_right']};self.last_goal=False;self.wheel_support={};self.vehicle_diagnostics={}
  if self.scene['task_id']=='I02'and not self.context.get('observations'):raise BindingError('I02 requires real robot-camera observations')
 def vehicle(self):
  w=self.w;n='wheelchair';s=w.state(n);speed=np.linalg.norm(s[7:9]);loads={};roll=[];brakes={};released={}
  for b in self.ramp_phase:
   side=b.rsplit('_',1)[-1];front=b.startswith('front')
   ground=w.ground()+('/access_ramp/',);selector=self.selector(n,b);positions=[]
   for row in w.rows:
    a,c=row['collider0'],row['collider1']
    if (w.contacts.matches(a,selector)and w.contacts.matches(c,ground))or(w.contacts.matches(c,selector)and w.contacts.matches(a,ground)):positions.append(row['position'])
   body=self.state(n,b);force=self.force(n,ground,b,True)
   # A rotated wheel's bounding-box corner is not its bottom contact surface.
   # Track actual impulse patch anchors against the static floor/ramp instead.
   patch=self.wheel_support.setdefault(b,ContactPatchSupport())
   loads[b]=patch.update(w.t,w.dt,force,positions,body[:3],rotation(body[3:7]),np.zeros(3),np.eye(3))
   roll.append(abs(self.q(n,('joint_front_roll_'if front else'joint_rear_roll_')+side,True))*(.10 if front else .30))
  for side in ['left','right']:
   angle=self.q(n,'joint_brake_turn_'+side);compression=self.q(n,'joint_shoe_compression_'+side);pad=self.force(n,self.selector(n,'rear_wheel_'+side),'brake_shoe_'+side)
   brakes[side]=angle>math.radians(100)and compression>1e-5 and self.avg('pad_'+side,pad)>.1
   released[side]=angle<math.radians(10)and compression<.0001 and pad<.1
  rolling=sum(x>.05 for x in loads.values())>=2 and speed>.01 and abs(np.mean(roll)-speed)<.10 and all(released.values())
  controlled=w.ever('wheelchair_robot_interaction',w.robot_contact(n)>.1)
  moving=speed>.04;lift=w.held('lifted',controlled and max(loads.values())<.05 and moving,.15)
  drag=w.held('locked_drag',controlled and moving and (not all(released.values())or abs(np.mean(roll)-speed)>.15),.2)
  self.vehicle_diagnostics={'vehicle_interaction_seen':controlled,'passive_motion_before_interaction':bool(moving and not controlled),**{b+'_support_N':float(v)for b,v in loads.items()},**{side+'_brake_released':bool(v)for side,v in released.items()}}
  if drag or lift:self.bad_transport=True
  return s,loads,brakes,released,rolling,drag or lift
 def read_I02(self):
  w=self.w;s,loads,brakes,released,rolling,bad=self.vehicle();moved=np.linalg.norm(s[:2]-w.initial['wheelchair'][:2])>.15
  # Passive settling drift must neither earn nor consume the push-departure event.
  first=w.rising('departure',moved and rolling and self.vehicle_diagnostics['vehicle_interaction_seen']);ever=w.ever('left_start',moved);goal=w.in_mark('wheelchair','parking');f={}
  for side in ['left','right']:
   observed=self.observed(side+'_brake');changed=w.ever(side+'_changed',abs(self.q('wheelchair','joint_brake_turn_'+side)-self.brake_initial[side])>math.radians(3))
   f.update({side+'_brake_readable_robot_rgb':observed,side+'_frame_saved':observed,side+'_brake_changed_since_reset':changed,side+'_initial_locked':self.brake_initial[side]>math.radians(60),side+'_brake_released':released[side]})
  lo,hi=w.mark_bounds('parking');rp=w.points('robot')[:,:2];outside=rp[:,0].max()<lo[0]or rp[:,0].min()>hi[0]or rp[:,1].max()<lo[1]or rp[:,1].min()>hi[1]
  f.update(vehicle_ever_left_start=ever,all_brakes_released=all(released.values()),vehicle_first_departure=first,wheelchair_rolling=rolling,initial_locked_count=sum(v>math.radians(60)for v in self.brake_initial.values()),wheelchair_continuous_rolling=ever and not self.bad_transport,whole_vehicle_in_goal=goal,both_brakes_effective=all(brakes.values()),robot_outside_goal=outside,wheelchair_robot_contact_N=w.robot_contact('wheelchair'),locked_drag_or_lift=bad,**w.speed('wheelchair'))
  f.update(self.vehicle_diagnostics)
  return f
 def read_H05(self):
  w=self.w;s,loads,brakes,released,rolling,bad=self.vehicle();f={};goal=w.in_mark('wheelchair','parking');entry=goal and not self.last_goal;self.last_goal=goal
  # The open native crate is not approximated by its outer bounding box.
  # Inner cavity follows its actual freely movable base.
  for i in range(2):
   n='debris_'+str(i);p=self.local(w.points(n),'recovery');lo=np.array([-.199,-.124,.012]);hi=np.array([.199,.124,.25])
   # Native col5..8 corner posts, col0..4 floor and col15/18 rim;
   # inscribed free cell excludes all slats and corner posts.
   f[f'waste{i}_in_bin']=inside(p,lo,hi,.002)and w.objcontact(n,'/recovery/',True)>.05 and w.robot_contact(n)<.1 and not w.contacts.penetration('/'+n+'/','/recovery/',.002)
  for b in self.ramp_phase:
   p=self.points('wheelchair',b);ramp=self.force('wheelchair','/access_ramp/',b,True)>.05;upper=self.force('wheelchair','/upper_landing/',b,True)>.05
   phase=self.ramp_phase[b]
   if phase==0 and ramp and rolling:self.ramp_phase[b]=1
   elif phase==1 and upper and p[:,0].min()>9:self.ramp_phase[b]=2
   # Ramp phases are progress evidence, not a final-goal prerequisite.
  whole=w.points('wheelchair')[:,0].min();forward=-w.R('wheelchair')[:,1];force=w.contact(('/wheelchair/','/robot/'),('/barrier_','/wall_'))
  f.update(wheelchair_rolling=rolling,whole_vehicle_pass0=whole>3.45,whole_vehicle_pass1=whole>5.55,all_wheels_traversed_ramp=all(x==2 for x in self.ramp_phase.values()),whole_vehicle_in_goal=goal,handle_out_angle_deg=angle_degrees(forward[:2],[1,0]),all_wheels_supported=min(loads.values())>.05,brakes_effective=all(brakes.values()),wheelchair_robot_contact_N=w.robot_contact('wheelchair'),first_goal_entry=entry,locked_drag_or_lift=bad or self.bad_transport,effective_facility_collision=w.held('architecture',force>=1.,.02)or force*w.dt>.1,**w.speed('wheelchair'))
  f.update(self.vehicle_diagnostics)
  return f
