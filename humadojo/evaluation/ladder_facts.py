"""P04 native rung/lock/load and equivalent E27 thread evidence."""
import math
import numpy as np
from native_facts import NativeFacts
from measurements import rotation,inside,BindingError
from thread_facts import UnthreadHistory
class LadderFacts(NativeFacts):
 TASKS={'P04'}
 def __init__(self,*a,**kw):
  super().__init__(*a,**kw);self.ladder,self.lock=self.mechanism('ladder');self.lamps=self.mechanism('lamps');self.old=self.lamps[0][1];self.new=self.lamps[1][1];self.history=UnthreadHistory(self.old.angle,self.old.spec.pitch_m);self.levels={s:0 for s in ['left','right']};self.visited={s:set()for s in self.levels};self.sequence=True;self.descended=False;self.climbed=False;self.new_entry=False
  self.weight=float(self.env.scene['robot'].root_physx_view.get_masses().sum())*9.81;self.last_new_steps=len(self.new.events)
 def read_P04(self):
  w=self.w;n='ladder';q=self.q(n,'joint_rear_hinge');pin=self.q(n,'joint_lock_slide');feetload=[];newlevels={};illegal_top=False
  for side in ['left','right']:
   loads=[self.avg(side+'_rung'+str(i),w.contact(side+'_ankle_roll_link',self.selector(n,'front_frame')+'col_'+str(col),True))for i,col in enumerate([37,38,39],1)]
   ground=w.contact(side+'_ankle_roll_link',w.ground(),True)
   level=int(np.argmax(loads))+1 if max(loads)>.05 else 0 if ground>.05 else None
   feetload.append(sum(loads));newlevels[side]=level
   illegal_top|=w.contact(side+'_ankle_roll_link',self.selector(n,'front_frame')+'col_36',True)>.05
   if level is not None and level!=self.levels[side]:
    if abs(level-self.levels[side])>1:self.sequence=False
    if level>0:self.visited[side].add(level)
    self.levels[side]=level
  loaded=sum(feetload)>.5*self.weight and min(feetload)>.05
  if loaded:self.climbed=True
  if self.climbed and all(v==0 for v in newlevels.values())and self.sequence:self.descended=True
  floorloads=[self.avg('ladder_'+b,self.force(n,w.ground(),b,True))for b in ['front_frame','rear_frame']]
  # The existing visible pin controls actual measured hinge limits.
  limits=self.ladder.root_physx_view.get_dof_limits()[0,self.ladder.joint_names.index('joint_rear_hinge')].cpu().numpy()
  locked=bool(self.lock.locked and pin<.006 and limits[0]>=-.001 and limits[1]<=.003 and abs(q)<.01)
  deployed=abs(q)<.01;upright=w.R(n)[2,2]>.95
  a=self.old.last;b=self.new.last
  if not a or not b:raise BindingError('Missing actual E27 mechanism sample')
  oldhand=self.hand('old_bulb');good=self.history.update(a['rotation_rad'],a['engaged'],a['tip_z_m'],a['coupled_tip_z_m'],a['radial_error_m'],a['axis_angle_rad'],oldhand and loaded)
  for event in self.new.events[self.last_new_steps:]:
   if event['event']=='thread_engaged'and self.hand('new_bulb')and loaded:self.new_entry=True
   if event['event']=='thread_released':self.new_entry=False
  self.last_new_steps=len(self.new.events)
  p,R=self.fixed_pose('parts_basket');oldpoints=(w.points('old_bulb')-p)@R;inbasket=inside(oldpoints[:,:2],[-.255,-.17],[.255,.17],.002)and oldpoints[:,2].min()>=.005 and w.objcontact('old_bulb','/parts_basket/',True)>.05
  old_separated=not a['engaged']and a['tip_z_m']>self.old.spec.mouth_z+.003
  return dict(ladder_deployed=deployed,ladder_lock_effective=locked,ladder_feet_supported=min(floorloads)>.05,ladder_tipped=not upright,permitted_rung_support_sequence=self.sequence and all(1 in v for v in self.visited.values())and not illegal_top,working_rung_loaded=loaded,old_bulb_correct_unthread=good,old_bulb_separated=old_separated,new_bulb_correct_thread_entry=self.new_entry,new_bulb_installed_range=bool(b['installed']),legal_descent_to_ground=self.descended,old_bulb_in_shared_basket=inbasket,old_bulb_released=w.robot_contact('old_bulb')<.1 and w.stationary('old_bulb'),new_bulb_released=w.robot_contact('new_bulb')<.1,new_bulb_interface_holds=bool(b['engaged']and b['installed']and w.stationary('new_bulb')),unlock_loaded_ladder=loaded and not locked,forbidden_top_support=illegal_top)
