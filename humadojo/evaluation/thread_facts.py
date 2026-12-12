"""Measured compliant-thread history. A released object near a host is not proof.
Reads the already-running mechanism; never calls wrench() again or advances it.
"""
import math
import numpy as np
from native_facts import NativeFacts
from measurements import rotation,inside,BindingError

class UnthreadHistory:
 def __init__(self,initial_angle,pitch):
  self.start=initial_angle;self.previous=initial_angle;self.pitch=pitch;self.unassisted_rotation=0.;self.bad=False;self.tool_seen=False
 def update(self,angle,engaged,tip_z,target_z,radial,tilt,tool):
  delta=angle-self.previous;self.previous=angle
  if tool:self.tool_seen=True
  if engaged and not tool:self.unassisted_rotation+=abs(delta)
  if engaged and (abs(tip_z-target_z)>.0015 or radial>.002 or tilt>.08):self.bad=True
  return self.tool_seen and not self.bad and self.unassisted_rotation<.1 and self.start-angle>self.start-.1

class ThreadFacts(NativeFacts):
 TASKS={'P03'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw);self.screws=self.mechanism('service_screws');self.hist=[UnthreadHistory(x['law'].angle,x['law'].spec.pitch_m)for x in self.screws.items];self.driver_taken=False
  self.driver_tip_local=np.array([[x,y,.287]for x in [-.004,.004]for y in [-.0006,.0006]])
 def read_P03(self):
  w=self.w;ds=w.state('driver');Rd=w.R('driver');hand=self.hand('driver');self.driver_taken|=hand and self.moved('driver',.03);tips=self.driver_tip_local@Rd.T+ds[:3];f={};bad=False
  for i,item in enumerate(self.screws.items):
   n='screw_'+str(i);law=item['law'];a=law.last
   if not a:raise BindingError('M6 mechanism has no physical sample')
   st=w.state(n);Rs=w.R(n);local=(tips-st[:3])@Rs
   # Native8x1.2mmblade end enters1.6mmhead slot at z21.75..23.25mm.
   geometric=inside(local[:,:2],[-.0098,-.0008],[.0098,.0008],.0002)and local[:,2].min()>=.02155 and local[:,2].max()<=.02345 and np.dot(Rd[:,2],Rs[:,2])<-.995
   contact=self.avg(n+'_driver',w.objcontact('driver',w.selector(n)))>.005
   tool=geometric and contact and hand;angle=float(a['rotation_rad']);good=self.hist[i].update(angle,a['engaged'],a['tip_z_m'],a['coupled_tip_z_m'],a['radial_error_m'],a['axis_angle_rad'],tool)
   separated=not a['engaged']and a['tip_z_m']>.001
   remaining=max(0.,-float(a['tip_z_m']))if a['engaged']else 0.
   p,R=self.fixed_pose('parts_tray');localtray=(w.points(n)-p)@R;intray=inside(localtray,[-.1804469,-.1118421,.005],[.1804469,.1118421,.15],.002)
   prefix=f'screw{i}';f.update({prefix+'_driver_tip_engaged':tool,prefix+'_continuous_correct_pitch_unthread':good,prefix+'_remaining_engagement_m':remaining,prefix+'_physically_separated':separated,prefix+'_original':w.original(n),prefix+'_in_target':intray,prefix+'_target_support_N':w.objcontact(n,'/parts_tray/',True),prefix+'_penetrating':w.contacts.penetration(w.selector(n),('/parts_tray/','/service_cabinet/'),.0005),prefix+'_robot_contact_N':w.robot_contact(n),**w.speed(n,prefix)})
   bad|=self.hist[i].bad
  panel=w.state('service_cover');initial=w.initial['service_cover'];supported=w.objcontact('service_cover','/service_cabinet/',True)>.1
  rack=w.objcontact('driver','/tool_board/',True)>.05 and np.linalg.norm(ds[:3]-w.initial['driver'][:3])<.035
  f.update(original_driver_hand_taken_from_rack=self.driver_taken and w.original('driver'),matching_driver=w.original('driver'),panel_in_support_slots=supported and np.linalg.norm(panel[:3]-initial[:3])<.005,driver_rack_supported=rack,driver_released=w.robot_contact('driver')<.1 and w.stationary('driver'),screw_forced_through_thread=bad,panel_fallen=w.bounds('service_cover')[0][2]<.15,**w.speed('service_cover','panel'))
  return f
