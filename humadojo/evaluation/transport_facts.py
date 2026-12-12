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
  self.w=World(env,scene);self.task=scene['task_id'];self.windows={};self.patches={};self.travel={};self.previous_book=None;self.book_entry=False
  if self.task=='H01':
   from native_assembly_math import JointMeter
   self.group='desk_drawers_h01';self.meta=json.loads((assets/'h01_assemblies.json').read_text())[self.group]
   self.keys=list(self.meta['bodies']);ids={k:i for i,k in enumerate(self.keys)}
   joints={n:{**j,'i0':ids[j['body0']],'i1':ids[j['body1']]}for n,j in self.meta['joints'].items()}
   self.meter=JointMeter(joints,np.array([self.meta['bodies'][k]['COM']for k in self.keys]))
   self.drawer=self.group+'_upper_drawer'
   self.ball_start=self.w.initial['basketball'][:3].copy();self.ball_first=False;self.ball_bad=False;self.ball_unheld_anchor=None
  if self.task=='C01':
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
  box=w.points('box');hand=self.hands('box')>.1;shelfN=w.objcontact('box','/shelf/',True)
  cleared=box[:,0].max()<4.22 and shelfN<.1
  floor_box=w.objcontact('box',w.ground(),True);bad=self.travel_bad('box',hand,shelfN>.1 or floor_box>.1)
  rack_feet=w.contact(('left_ankle_roll_link','right_ankle_roll_link'),'/shelf/',True)
  return dict(chair_in_support_area=inzone,chair_upright=chair_up,chair_ground_supported=floorN>self.chair_weight*.5,
   feet_chair_N=sum(seatloads)if support_ready else 0.,box_original=w.original('box'),box_cleared_high_shelf=cleared,box_hand_controlled=hand,
   box_in_target=w.in_mark('box','delivery'),box_target_support_N=floor_box,box_penetrating=w.contacts.penetration('/box/',w.ground(),.002),box_robot_contact_N=w.robot_contact('box'),**w.speed('box'),
   chair_tipped=R[2,2]<.7,box_thrown_or_dropped=bad,rack_climbed=rack_feet>.2,seat_left_load_N=seatloads[0],seat_right_load_N=seatloads[1],chair_floor_load_N=floorN,robot_weight_N=self.robot_weight,chair_weight_N=self.chair_weight,seat_load_sum_N=sum(seatloads))
 def read_H01(self):
  w=self.w;states=np.array([w.state(self.group+'_'+k.strip('/').replace('/','_'))for k in self.keys]);joint=self.meter.measure(states)['upper_drawer_slide'];q=joint['q']
  ds=w.state(self.drawer);local=(w.points('book')-ds[:3])@w.R(self.drawer)
  # Interior measured from native col_11..14, transformed into the moving
  # upper-drawer body frame. No target check against a fixed world box.
  dlo=np.array([.0225,-.146,-.066]);dhi=np.array([.3945,.150,.090]);inside_now=inside(local,dlo,dhi,.001)
  minz=local[:,2].min();hand=self.hands('book')>.1
  if self.previous_book is not None:
   prev=self.previous_book
   if prev['minz']>=dhi[2] and minz<dhi[2] and q>.10 and inside(local[:,:2],dlo[:2],dhi[:2])and(hand or prev['hand']):self.book_entry=True
  self.previous_book=dict(minz=minz,hand=hand)
  if local[:,2].min()>dhi[2]+.005 or local[:,0].max()<dlo[0]or local[:,0].min()>dhi[0]or local[:,1].max()<dlo[1]or local[:,1].min()>dhi[1]:self.book_entry=False
  book_support=w.objcontact('book',w.selector(self.drawer),True)
  bookbad=self.travel_bad('book',hand,book_support>.1 or w.objcontact('book','/target_desk/',True)>.1)
  ball=w.state('basketball');bpoints=w.points('basketball');bh=self.hands('basketball')>.1
  taken=bh and np.linalg.norm(ball[:3]-self.ball_start)>.03
  first=bool(taken and not self.ball_first)
  if first:self.ball_first=True
  if self.ball_first:
   if bh:self.ball_unheld_anchor=None
   else:
    if self.ball_unheld_anchor is None:self.ball_unheld_anchor=ball[:3].copy()
    elif np.linalg.norm(ball[:3]-self.ball_unheld_anchor)>.02:self.ball_bad=True
  kick=w.contact('/basketball/',('left_ankle_roll_link','right_ankle_roll_link'))>.2
  furniture=('/target_chair/','/target_desk/','/desk_drawers_h01/','/wall_','/exit_partition_')
  penetrating=w.contacts.penetration(('/book/','/basketball/'),furniture,.002)
  gl,gh=w.mark_bounds('outside_assembly')
  return dict(book_original=w.original('book'),book_in_target=inside_now and self.book_entry,book_target_support_N=book_support,book_penetrating=penetrating,drawer_closed=abs(q)<.003 and joint['pivot_error_m']<.002,
   ball_first_take_from_under_chair=first,ball_hand_controlled=bh and bpoints[:,2].min()>.02,ball_continuous_hand_transport=self.ball_first and not self.ball_bad,
   body_in_goal=inside(w.points('robot')[:,:2],gl,gh),throw_or_kick=bookbad or self.ball_bad or kick,furniture_penetration=penetrating,
   book_current_mouth_entry=self.book_entry,upper_drawer_q_m=float(q),upper_drawer_pivot_error_m=float(joint['pivot_error_m']))
