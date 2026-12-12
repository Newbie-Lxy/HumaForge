"""H03: same free chair bears robot load at both native sign hangers."""
import numpy as np
from native_facts import NativeFacts
from measurements import rotation,inside,angle_degrees
from support import ContactPatchSupport
class SignFacts(NativeFacts):
 TASKS={'H03'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw);self.patches={};self.sites=set();self.weight=float(self.env.scene['robot'].root_physx_view.get_masses().sum())*9.81;self.chairweight=float(self.env.scene['shared_chair'].root_physx_view.get_masses().sum())*9.81;self.hangers={}
  for side in ['A','B']:
   n='new_'+side;self.hangers[n]=tuple(p for p in self.w.clouds[n].paths if p.rsplit('/',1)[-1].startswith('col_')and 27<=int(p.rsplit('_',1)[-1])<=43)
 def read_H03(self):
  w=self.w;c='shared_chair';cs=w.state(c);R=w.R(c);loads=[]
  for side in ['left','right']:
   foot=w.body(side+'_ankle_roll_link');rows=list(w.contacts.pairs(side+'_ankle_roll_link',w.selector(c)+'chair_assembly/col_9'));raw=sum(abs(x['impulse'][2])/w.dt for x in rows)
   loads.append(self.patches.setdefault(side,ContactPatchSupport()).update(w.t,w.dt,raw,[x['position']for x in rows],foot[:3],rotation(foot[3:7]),cs[:3],R))
  floor=self.avg('chair_floor',w.objcontact(c,w.ground(),True));supported=sum(loads)>.5*self.weight and min(loads)>.05 and floor>self.chairweight+.5*self.weight and R[2,2]>.98
  f={};thrown=False
  for side,x in [('A',3.1),('B',7.1)]:
   near=abs(cs[0]-x)<.5 and .35<cs[1]<1.4;support=near and supported
   if support:self.sites.add(side)
   old='old_'+side;new='new_'+side;peg='/screw_'+side+'/';p,Rp=self.fixed_pose('screw_'+side);oldhand=self.hand(old);newhand=self.hand(new);removed=oldhand and self.moved(old,.025)and w.objcontact(old,peg)<.05
   nstate=w.state(new);angle=angle_degrees(w.R(new)[:,1],[0,-1,0]);up=w.R(new)[2,2]>.985;close=np.linalg.norm(nstate[:3]-p)<.015
   load=self.avg(new+'_hanger',w.contact(self.hangers[new],peg,True));seated=close and load>.05 and not w.contacts.penetration(w.selector(new),peg,.0005)
   recovered=self.in_fixed(old,'recovery',[-.2031053,-.184,.012],[.2031053,.184,.25])and w.objcontact(old,'/recovery/',True)>.05 and w.robot_contact(old)<.1 and w.stationary(old)
   for n,hand in [(old,oldhand),(new,newhand)]:
    allowed=w.objcontact(n,(peg,'/maintenance_table/','/recovery/'),True)>.05;_,bad=self.transport(n,hand,allowed);thrown|=bad
   f.update({side+'_chair_foot_support':support,side+'_old_original':w.original(old),side+'_old_removed_by_hand':removed,side+'_new_seated_by_hand':seated and newhand,side+'_new_correct_identity':w.original(new),side+'_new_slot_supported':seated,side+'_new_face_error_deg':angle,side+'_new_text_up':up,side+'_new_released':w.robot_contact(new)<.1 and w.stationary(new),side+'_old_in_bin':recovered})
  frameclimb=w.contact(('left_ankle_roll_link','right_ankle_roll_link'),('/door_A/','/door_B/','/sign_mount_'),True)>.1
  f.update(same_chair_used_both_sites=len(self.sites)==2 and w.original(c),chair_home=w.in_mark(c,'chair_storage')and w.stationary(c)and floor>.5*self.chairweight,throw_or_climb_frame=thrown or frameclimb,chair_tipped=w.R(c)[2,2]<.7)
  return f
