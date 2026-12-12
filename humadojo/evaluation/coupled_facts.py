"""Read-only native hinge/button and contact evidence for C03/C04.
Thresholds are candidate measurement calibration, pending robot contact
positive/negative witnesses. No mechanism changes or controller commands.
"""
import json,math
import numpy as np
from scipy.spatial.transform import Rotation
from world import World
from measurements import rotation,inside
from support import ImpulseSupport

class CoupledFacts:
 TASKS={'C03','C04'}
 def __init__(self,env,scene,assets):
  self.w=World(env,scene);self.task=scene['task_id'];self.assets=assets;self.epoch=0;self.foot_epoch=None;self.was_closed=True;self.round=0;self.phase=0
  self.contact_windows={}
  if self.task=='C03':
   from native_assembly_math import JointMeter
   meta=json.loads((assets/'c03_assemblies.json').read_text());self.group,self.meta=next(iter(meta.items()));keys=list(self.meta['bodies']);self.bodykeys=keys
   ids={n:i for i,n in enumerate(keys)};joints={n:{**j,'i0':ids[j['body0']],'i1':ids[j['body1']]}for n,j in self.meta['joints'].items()}
   self.meter=JointMeter(joints,np.array([self.meta['bodies'][k]['COM']for k in keys]));self.box='transport_box';self.leaf=self.group+'_door_leaf'
   from transport_facts import UnsupportedTravel
   self.box_travel=UnsupportedTravel()
  else:
   from pedal_sequence import PedalSequence
   self.sequence=PedalSequence(scene['pedal_order'])
   self.meta=json.loads((assets/'c04_assemblies.json').read_text())
   from c04_seat_support import SeatTopSupport
   self.seat_support=SeatTopSupport.from_world(self.w)
 def close(self):self.w.close()
 def read(self,t,rows):
  w=self.w;w.update(t,rows);f=w.common();f.update(getattr(self,'read_'+self.task)());return f
 def avg_contact(self,key,force,near=True):
  w=self.w;window=self.contact_windows.setdefault(key,ImpulseSupport());return window.update(w.t,w.dt,force,0 if near else 1)
 def read_C03(self):
  w=self.w;states=np.array([w.state(self.group+'_'+k.replace('/','_').strip('_'))for k in self.bodykeys]);j=self.meter.measure(states)['door_hinge'];q=j['q'];closed=abs(q)<math.radians(5)
  if self.was_closed and not closed:self.epoch+=1
  self.was_closed=closed
  box=w.points(self.box);robot=w.points('robot');hands=[w.objcontact(self.box,side+'_dex1_finger')for side in ['left','right']];both=min(hands)>.1
  external=0.;box_door=w.objcontact(self.box,w.selector(self.leaf));otherprop=False;foot_torque=0.
  for c in w.rows:
   paths=[c['collider0'],c['collider1']];force=np.linalg.norm(c['impulse'])/w.dt
   if w.selector(self.box)in paths[0]or w.selector(self.box)in paths[1]:
    other=paths[1]if w.selector(self.box)in paths[0]else paths[0]
    if '/robot/'not in other:external+=force
   if w.selector(self.leaf)in paths[0]or w.selector(self.leaf)in paths[1]:
    other=paths[1]if w.selector(self.leaf)in paths[0]else paths[0]
    if 'ankle_roll_link/'in other:
     foot_torque+=abs(float(np.dot(np.cross(np.array(c['position'])-j['p0'],np.array(c['impulse'])/w.dt),j['axis'])))
    elif '/robot/'not in other and '/'+self.group+'/'not in other and '/wall_'not in other and '/service_'not in other and not w.contacts.matches(other,w.ground()) and force>.1:otherprop=True
  before=box[:,0].max()<3.3;past=box[:,0].min()>3.375 and robot[:,0].min()>3.375
  controlled_foot=both and external<.1 and foot_torque>=.2 and q>=.6 and before
  if w.held('qualified_foot',controlled_foot,.5):self.foot_epoch=self.epoch
  same=self.foot_epoch==self.epoch and not closed
  # Success may close the same door after crossing; retain traversal qualification
  # independently of the current door angle, with no new crossing credit.
  if past and same:w.ever('qualified_cross',True)
  hand_controlled=max(hands)>.1
  thrown=self.box_travel.update(w.state(self.box)[:3],hand_controlled,external>.1)
  return dict(box_displacement_m=float(np.linalg.norm(w.state(self.box)[:3]-w.initial[self.box][:3])),box_hand_controlled=hand_controlled,box_thrown=thrown,box_original=w.original(self.box),box_both_hands=both,box_clear_ground=box[:,2].min()>.04,box_no_external_support=external<.1,foot_opening_torque_Nm=float(foot_torque),door_angle_rad=float(q),door_angle_abs_rad=abs(float(q)),box_before_door_plane=before,same_door_opening_epoch=same or w.history.get('qualified_cross',False),box_and_robot_whole_past_door=past,box_original_identity=w.original(self.box),box_in_target=w.in_mark(self.box,'equipment_delivery'),box_target_support_N=w.objcontact(self.box,w.ground(),True),box_penetrating=w.contacts.penetration(w.selector(self.box),w.ground(),.002),box_robot_contact_N=w.robot_contact(self.box),**w.speed(self.box,'box'),robot_past_door=robot[:,0].min()>3.375,box_put_down=external>.1,box_opens_or_wedges_door=box_door>.1,other_door_prop=otherprop,door_pivot_error_m=j['pivot_error_m'])
 def read_C04(self):
  w=self.w;angles=[];foot=[];hand=[];qvalues={}
  for key,meta in self.meta.items():
   a=w.state(key+'_'+meta['parent']);b=w.state(key+'_'+meta['child']);R=rotation(a[3:7]);axis=np.array(meta['axis'])
   q=float(np.dot(Rotation.from_matrix(R.T@rotation(b[3:7])).as_rotvec(),axis))if meta['kind']=='revolute'else float(np.dot(R.T@(b[:3]-a[:3])-meta['pivot'],axis))
   qvalues[key]=q
  for name in ['gas','brake','clutch']:
   n='pedal_'+name+'_foot_cover';angles.append(qvalues['pedal_'+name]);foot.append(w.objcontact(n,('left_ankle_roll_link','right_ankle_roll_link')));hand.append(w.hand_contact(n))
  released=all(abs(q)<.004 for q in angles)
  seat_force=self.seat_support.force(w.rows,w.dt)
  seat=seat_force>.1
  bq=qvalues['confirm_button'];button='confirm_button_green_operator';button_down=bq>=.0036;button_hand=w.hand_contact(button)>.1
  rising=w.rising('button_debounced',w.held('button_press',button_down,.02))
  f=self.sequence.update(angles,foot,hand,seat,rising,button_hand,button_down and w.objcontact(button,('left_ankle_roll_link','right_ankle_roll_link'))>.1)
  f.update(seat_loaded=seat,all_pedals_released=released,button_released=abs(bq)<.0004,button_travel_m=bq,seat_support_raw_N=seat_force)
  for i in range(3):f[f'pedal{i}_angle_rad']=angles[i]
  return f
