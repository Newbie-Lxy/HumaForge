"""Private D1 transport evidence. Numeric tolerances are candidates, not admission.
Reads native collider envelopes, measured impulses, joint frames and history.
No controller command, state write, surrogate mass or inferred camera evidence.
"""
import json
import numpy as np
from world import World
from measurements import rotation, inside
from support import ImpulseSupport,ContactPatchSupport


class UnsupportedTravel:
 """Measure unassisted displacement; a brief solver contact gap is not a throw.
 Temporary supported placement resets a gap, but an earlier violation persists.
 """
 def __init__(self,limit=.02):
  self.limit=limit;self.anchor=None;self.invalid=False;self.started=False
 def update(self,position,held,supported):
  p=np.asarray(position)
  if held:self.started=True
  if held or supported:self.anchor=None
  elif self.started:
   if self.anchor is None:self.anchor=p.copy()
   elif np.linalg.norm(p-self.anchor)>self.limit:self.invalid=True
  return self.invalid


class TransportFacts:
 TASKS={'S02','C01','H01'}
 def __init__(self,env,scene,assets):
  self.w=World(env,scene);self.task=scene['task_id'];self.windows={};self.patches={};self.travel={}
  if self.task=='H01':
   from native_assembly_math import JointMeter
   self.group='desk_drawers_h01';self.meta=json.loads((assets/'h01_assemblies.json').read_text())[self.group]
   self.keys=list(self.meta['bodies']);ids={k:i for i,k in enumerate(self.keys)}
   joints={n:{**j,'i0':ids[j['body0']],'i1':ids[j['body1']]}for n,j in self.meta['joints'].items()}
   self.meter=JointMeter(joints,np.array([self.meta['bodies'][k]['COM']for k in self.keys]))
   self.drawer=self.group+'_upper_drawer'
   from classroom_facts import BallMovement, BookPlacement
   self.ball_movement=BallMovement()
   self.book_placement=BookPlacement()
  if self.task=='C01':
   self.box_touch_time=None
   self.robot_weight=float(env.scene['robot'].root_physx_view.get_masses().sum())*9.81
   self.chair_weight=float(env.scene['chair'].root_physx_view.get_masses().sum())*9.81
 def close(self):self.w.close()
 def read(self,t,rows):
  self.w.update(t,rows);f=self.w.common();f.update(getattr(self,'read_'+self.task)());return f
 def avg(self,key,force,gap=0.):
  w=self.w;return self.windows.setdefault(key,ImpulseSupport()).update(w.t,w.dt,force,gap)
 def hands(self,n):
  w=self.w;obj=w.points(n);lo,hi=obj.min(0),obj.max(0);near=False
  for side in ['left','right']:
   for name in w.env.scene['robot'].body_names:
    if side+'_dex1_' not in name:continue
    p=w.body_points(name)
    if len(p)and np.all(p.max(0)>=lo-.002)and np.all(p.min(0)<=hi+.002):near=True;break
  return self.avg(n+'_hands',w.hand_contact(n),0. if near else 1.)
 def travel_bad(self,n,held,supported):
  return self.travel.setdefault(n,UnsupportedTravel()).update(self.w.state(n)[:3],held,supported)
 def architecture(self):
  w=self.w
  return tuple('/'+b['name']+'/'for b in w.spec['boxes']if b['collision']and b['name']not in {g.strip('/')for g in w.ground()}and b['finish']not in ['floor','vinyl'])
 def read_S02(self):
  w=self.w;p=w.points('board');r=w.points('robot');lo,hi=p.min(0),p.max(0);held=self.hands('board')>.1
  arch=self.architecture();force=w.contact(('/board/','/robot/'),arch)
  # Ordinary contact is a capped score penalty. Gross penetration is a
  # separate invalid physical route (20mm candidate tolerance, not microcontact).
  collision=force>1. or w.contacts.penetration(('/board/','/robot/'),arch,.001)
  support=w.objcontact('board',('/start_support/','/target_support/')+w.ground(),True)>.1
  thrown=self.travel_bad('board',held,support)
  L,V,H=w.spec['room'];room=lo[1]>1.62 and hi[0]<L and lo[0]>0 and hi[1]<V/2 and lo[2]>=-.002 and hi[2]<H
  outside=not inside(p,[0,-V/2,-.002],[L,V/2,H])or not inside(r,[0,-V/2,-.002],[L,V/2,H])
  return dict(board_original=w.original('board'),board_hand_carried=held,board_in_corridor=lo[0]>3.07 and hi[1]<-.999 and lo[1]>-2.30,
   board_tail_past_corner=lo[0]>4.55 and lo[1]>-1.,board_and_robot_past_door=lo[1]>1.62 and r[:,1].min()>1.62,board_in_target_room=room,
   board_in_target=w.in_mark('board','target'),board_target_support_N=w.objcontact('board','/target_support/',True),board_penetrating=w.contacts.penetration('/board/','/target_support/',.002),
   board_robot_contact_N=w.robot_contact('board'),**w.speed('board'),effective_architecture_collision=collision,architecture_penetration=w.contacts.penetration(('/board/','/robot/'),arch,.02),route_bypass=outside,board_thrown=thrown,
   architecture_contact_N=force,board_min_x=float(lo[0]),board_min_y=float(lo[1]),board_max_y=float(hi[1]))
 def read_C01(self):
  w=self.w;R=w.R('chair');cs=w.state('chair');cp=w.points('chair');chair_up=R[2,2]>.98
  # Native chair seat is col_9 at x[-.195,.195], y[-.15003,.24997], z .450.
  # Back-rest/leg contact cannot earn seat support.
  seatloads=[]
  for side in ['left','right']:
   foot=w.body(side+'_ankle_roll_link');local=(w.body_points(side+'_ankle_roll_link')-cs[:3])@R
   contacts=list(w.contacts.pairs(side+'_ankle_roll_link',w.selector('chair')+'chair_assembly/col_9'))
   raw=sum(abs(c['impulse'][2])/w.dt for c in contacts)
   # Real sole-seat contact is authoritative: conservative sphere AABB corners
   # can lie several mm below the actual sole and are not a valid gap sensor.
   patch=self.patches.setdefault(side,ContactPatchSupport())
   seatloads.append(patch.update(w.t,w.dt,raw,[c['position']for c in contacts],foot[:3],rotation(foot[3:7]),cs[:3],R))
  floorN=self.avg('chair_floor',w.objcontact('chair',w.ground(),True),cp[:,2].min())
  loaded=sum(seatloads)>.5*self.robot_weight and floorN>self.chair_weight+.5*self.robot_weight and min(seatloads)>.1
  # Candidate work zone follows the measured 0.37m forward reach example;
  # both chair footprint and box lateral alignment are tested, not root height.
  center=cs[:2];inzone=3.70<center[0]<4.30 and abs(center[1]-.45)<.30
  support_ready=w.held('seat_loaded',loaded and chair_up and w.stationary('chair'),.3)
  if support_ready and w.original('box') and w.hand_contact('box') > .1:
   self.box_touch_time = w.t
  recent = self.box_touch_time is not None and w.t - self.box_touch_time <= 10.
  dropped = w.state('box')[2] < w.initial['box'][2] - .15
  clear = w.objcontact('box', '/shelf/', True) < .1
  removed = w.ever('box_removed', recent and dropped and clear and w.original('box'))
  floor_box=w.objcontact('box',w.ground(),True)
  rack_feet=w.contact(('left_ankle_roll_link','right_ankle_roll_link'),'/shelf/',True)
  return dict(chair_in_support_area=inzone,chair_upright=chair_up,chair_ground_supported=floorN>self.chair_weight*.5,
   feet_chair_N=sum(seatloads)if support_ready else 0.,box_original=w.original('box'),box_removed_after_chair_hand_contact=removed,
   box_in_target=w.in_mark('box','delivery'),box_target_support_N=floor_box,box_penetrating=w.contacts.penetration('/box/',w.ground(),.002),box_robot_contact_N=w.robot_contact('box'),**w.speed('box'),
   chair_tipped=R[2,2]<.7,rack_climbed=rack_feet>.2,seat_left_load_N=seatloads[0],seat_right_load_N=seatloads[1],chair_floor_load_N=floorN,robot_weight_N=self.robot_weight,chair_weight_N=self.chair_weight,seat_load_sum_N=sum(seatloads))
 def read_H01(self):
  from classroom_facts import classroom_facts
  states = np.array([self.w.state(self.group+'_'+k.strip('/').replace('/','_')) for k in self.keys])
  joint = self.meter.measure(states)['upper_drawer_slide']
  return classroom_facts(self.w, self.drawer, joint, self.ball_movement, self.book_placement)
