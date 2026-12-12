"""I04 observation-before-selection and actual cabinet storage."""
import numpy as np
from collections import deque
from native_facts import NativeFacts
from measurements import rotation,inside,BindingError
class SustainedFlagPickup:
 """A brief touch that knocks a flag off its rack is not a pickup."""
 def __init__(self):self.samples=deque();self.gap=0.
 def update(self,t,dt,hand,free,left):
  if not free or not left:
   self.samples.clear();self.gap=0.;return False
  self.gap=0. if hand else self.gap+dt
  if self.gap>.04:self.samples.clear();return False
  self.samples.append((t,dt,bool(hand)))
  while self.samples and self.samples[0][0]<=t-.20+1e-9:self.samples.popleft()
  duration=sum(row[1]for row in self.samples)
  contact=sum(row[1]for row in self.samples if row[2])
  return bool(hand and duration>=.20-1e-8 and contact>=.95*duration)

class FlagFacts(NativeFacts):
 TASKS={'I04'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw)
  if not self.context.get('observations'):raise BindingError('I04 requires actual outdoor robot RGB')
  self.host='flag_cabinet_i04_v1_cabinet';self.tray='flag_cabinet_i04_v1_tray';self.taken=False;self.entry=False;self.previous=None;self.pickup=SustainedFlagPickup()
  from pxr import UsdGeom
  self.reference_path='/World/envs/env_0/reference_flag';self.reference_initial=np.array(UsdGeom.Xformable(self.env.sim.stage.GetPrimAtPath(self.reference_path)).ComputeLocalToWorldTransform(0))
 def read_I04(self):
  from pxr import UsdGeom
  w=self.w;n='blue_flag';s=w.state(n);hand=self.hand(n);local=self.local(w.points(n),self.host);inbay=inside(local,[-.482,-.288,1.049],[.482,.262,1.931],.002)
  joints=self.assembly('i04_assemblies.json','flag_cabinet_i04_v1');closed=all(abs(joints[j]['q'])<.035 and joints[j]['pivot_error_m']<.002 for j in ['door_left_hinge','door_right_hinge'])
  support=w.objcontact(n,(w.selector(self.host),w.selector(self.tray)),True);supported=support>.05 or w.objcontact(n,'/flag_holder/',True)>.05
  carried,bad=self.transport(n,hand,supported);left=np.linalg.norm(s[:3]-w.initial[n][:3])>.04
  external=0.;selector=w.selector(n)
  for row in w.rows:
   a,b=row['collider0'],row['collider1']
   if selector not in a and selector not in b:continue
   other=b if selector in a else a
   if selector not in other and '/robot/'not in other:external+=float(np.linalg.norm(row['impulse']))/w.dt
  held=self.pickup.update(w.t,w.dt,hand,external<.1 and w.original(n),left)
  take=w.rising('blue_taken',held)
  # Entry into the upper bay must cross its open front, not its wall/back.
  front=float(local[:,1].max());p=self.previous
  if p and p['front']>.262 and front<=.262 and (hand or p['hand'])and not closed:self.entry=True
  if local[:,1].min()>.27 or local[:,0].max()<-.482 or local[:,0].min()>.482:self.entry=False
  self.previous=dict(front=front,hand=hand)
  red=w.state('red_flag');redhome=np.linalg.norm(red[:3]-w.initial['red_flag'][:3])<.02 and w.objcontact('red_flag','/flag_holder/',True)>.05
  otherinside=inside(self.local(w.points('red_flag'),self.host),[-.482,-.288,1.049],[.482,.262,1.931],.002)
  xf=np.array(UsdGeom.Xformable(self.env.sim.stage.GetPrimAtPath(self.reference_path)).ComputeLocalToWorldTransform(0));unmoved=bool(np.allclose(xf,self.reference_initial,atol=1e-8,rtol=0))
  door=self.q('courtyard_door','joint_door_hinge');opened=w.ever('opened_door',abs(door)>.6 and w.robot_contact('courtyard_door')>.1);outside=w.bounds('robot')[0][0]>4.88
  if outside and opened and 'outside_time'not in w.first:w.first['outside_time']=w.t
  receipt=self.context['observations'].receipts.get('outdoor_flag',{})
  observed=self.observed('outdoor_flag')and 'outside_time'in w.first and receipt.get('t',-1)>=w.first['outside_time']-1e-8
  return dict(door_physically_opened=opened,robot_crossed_door_to_courtyard=outside,outdoor_flag_color_readable_robot_rgb=observed,outdoor_frame_saved=observed,opposite_color_flag_taken_from_rack=take,selected_flag_carried_or_in_cabinet=carried and not bad and(hand or inbay),selected_flag_original=w.original(n),selected_flag_penetrating=w.contacts.penetration(w.selector(n),'/flag_cabinet_i04_v1/',.002),selected_flag_in_target=inbay and self.entry and not bad,selected_flag_target_support_N=support,selected_is_opposite_color=w.original(n),both_flags_in_cabinet=otherinside and inbay,selected_flag_robot_contact_N=w.robot_contact(n),cabinet_door_opened=any(abs(joints[j]['q'])>.6 and joints[j]['pivot_error_m']<.002 for j in ['door_left_hinge','door_right_hinge']),cabinet_door_closed=closed,other_flag_original_rack=redhome,outdoor_flag_unmoved=unmoved,**w.speed(n,'selected_flag'))
