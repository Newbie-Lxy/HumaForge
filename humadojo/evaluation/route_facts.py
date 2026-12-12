"""Locomotion and shelf/cart transport, measured at each physics tick.
Legacy frozen judges are references only; this reader never imports their state.
"""
import math
import numpy as np
from native_facts import NativeFacts
from measurements import inside,BindingError

class RouteFacts(NativeFacts):
 TASKS={'M02','M03','S01','S03'}
 def __init__(self,*args,**kw):
  super().__init__(*args,**kw);self.initial_supported=None;self.place_root=None
  if self.scene['task_id']=='M03':
   self.facilities=self.scene.get('obstacle_aabbs_xy')
   if not self.facilities or len(self.facilities)!=5:raise BindingError('M03 requires the five actual scene obstacle bounds')
  if self.scene['task_id']=='S03':
   a=self.env.scene['cart'];self.wheels=[b for b in a.body_names if 'wheel'in b]
   if len(self.wheels)!=4:raise BindingError('S03 four native wheel bodies required')
   self.handle_paths=tuple(p for p in self.w.clouds['cart'].paths if p.rsplit('/',1)[-1]in ['col_57','col_61'])
   if len(self.handle_paths)!=2:raise BindingError('S03 native handle colliders missing')
 def feet(self):
  w=self.w
  return [self.avg('foot_'+s,w.contact(s+'_ankle_roll_link',w.ground(),True),w.body_points(s+'_ankle_roll_link')[:,2].min())for s in ['left','right']]
 def read_M02(self):
  w=self.w;feet=self.feet();p=w.points('robot');f={}
  if self.initial_supported is None:self.initial_supported=min(feet)>.05
  for i in range(4):
   b=next(b for b in self.scene['boxes']if b['name']=='trench_bottom_'+str(i));edge=b['pos'][0]+b['size'][0]/2
   transferred=all(w.body_points(s+'_ankle_roll_link')[:,0].min()>edge and self.avg('landing'+str(i)+s,w.contact(s+'_ankle_roll_link','/landing_'+str(i+1)+'/',True))>.05 for s in ['left','right'])
   f.update({f'gap{i}_both_feet_transfer':transferred,f'gap{i}_body_passed':p[:,0].min()>edge})
  L,V,H=self.scene['room'];air=w.held('both_air',max(feet)<.05,.08)
  f.update(initial_ground_support=self.initial_supported,body_in_goal=w.in_mark('robot','finish'),ditch_bottom_support=w.contact('/robot/','/trench_bottom_',True)>.05,route_bypass=not inside(p[:,1:2],[-V/2-.002],[V/2+.002]),jump=air,left_foot_ground_N=feet[0],right_foot_ground_N=feet[1])
  return f
 def read_M03(self):
  w=self.w;feet=self.feet();p=w.points('robot');r=w.state('robot');L,V,H=self.scene['room']
  if self.initial_supported is None:self.initial_supported=min(feet)>1.
  force=w.contact('/robot/',('/wall_','/column_','/cabinet/','/rail_'))
  fall=r[2]<.45 or w.R('robot')[2,2]<.5
  f={f'facility{i}_whole_body_passed':p[:,0].min()>b[1]for i,b in enumerate(self.facilities)}
  f.update(initial_ground_support=self.initial_supported,body_in_goal=w.in_mark('robot','finish'),root_out_of_corridor=not(-.02<=r[0]<=L+.02 and abs(r[1])<=V/2+.02),robot_up_z=float(w.R('robot')[2,2]),foot_speed_max_m_s=max(np.linalg.norm(w.body(s+'_ankle_roll_link')[7:10])for s in ['left','right']),left_foot_ground_N=feet[0],right_foot_ground_N=feet[1],facility_contact_N=force,contact_terminates=False,fall_terminates=False,currently_fallen=fall)
  return f
 def read_S01(self):
  w=self.w;n='target_box';p=w.points(n);hand=self.avg('box_hand',w.hand_contact(n))>2.;low=w.objcontact(n,'/low_shelf/',True);high=w.objcontact(n,'/high_shelf/',True);floor=w.objcontact(n,w.ground(),True)
  controlled=w.held('box_control',hand and max(low,high,floor)<.2,.5)
  continuous,bad=self.transport(n,hand,max(low,high,floor)>.1)
  # The target marker is part of the scene contract and moves with a bounded
  # seeded layout. Read it instead of baking one seed's coordinates into the
  # judge, while retaining the authored high-slot height tolerance.
  target=next((m for m in self.scene.get('marks',[]) if m.get('name')=='target_box'),None)
  if target:
   tx,ty=target['xy'];sx,sy=target['size'];lo=[tx-sx/2,ty-sy/2];hi=[tx+sx/2,ty+sy/2]
  else:
   lo,hi=[3.98,.735],[4.42,1.065]
  placed=inside(p[:,:2],lo,hi)and abs(p[:,2].min()-float(target.get('z',1.18) if target else 1.18))<.012 and high>4
  if placed and self.place_root is None:self.place_root=w.state('robot')[:2].copy()
  cleared=p[:,0].max()<.61 or p[:,0].min()>1.39 or p[:,1].max()<.65 or p[:,1].min()>1.15
  return dict(box_original=w.original(n),box_cleared_low_shelf=cleared and low<.1,box_hand_controlled=controlled,box_crossed_to_high_shelf=w.state(n)[0]>3.5 and w.state('robot')[0]>3.2,box_continuous_hand_transport=continuous and not bad,box_in_high_work_area=w.state(n)[0]>3.3,box_in_target=placed,box_target_support_N=high,box_upright=w.R(n)[2,2]>.98,box_penetrating=w.contacts.penetration('/target_box/',('/high_shelf/','/low_shelf/'),.002),box_robot_contact_N=w.robot_contact(n),robot_stepped_back=self.place_root is not None and np.linalg.norm(w.state('robot')[:2]-self.place_root)>.25,box_thrown=bad,**w.speed(n,'box'))
 def read_S03(self):
  w=self.w;n='cart';s=w.state(n);R=w.R(n);speed=np.linalg.norm(s[7:9]);supports=[];roll=[]
  for b in self.wheels:
   supports.append(self.avg(b,self.force(n,w.ground(),b,True),self.points(n,b)[:,2].min()))
   # Angular velocity of the actual wheel relative to its carrier, projected
   # onto the wheel axle; free caster swivel cannot substitute for wheel roll.
   i=int(b.rsplit('_',1)[-1]);roll.append(abs(self.q(n,'joint_wheel_roll_'+str(i),True))*.0625)
  rolling=sum(x>.05 for x in supports)>=2 and speed>.015 and abs(np.mean(roll)-speed)<.08
  handle=w.contact(self.handle_paths,('left_dex1_finger','right_dex1_finger'))
  # Use actual authored paths; missing selectors must not silently credit push.
  forward=-R[:,1];behind=np.dot(w.state('robot')[:3]-s[:3],forward)<-.35
  transmitted=w.held('rear_push',handle>.1 and behind and rolling,.2)
  arch=('/projection/','/column/','/wall_');force=w.contact(('/robot/','/cart/'),arch)
  localv=R.T@s[7:10];localw=R.T@s[10:13];bothp=min(w.points('cart')[:,0].min(),w.points('robot')[:,0].min())
  return dict(cart_left_start=s[0]-w.initial[n][0]>.05,rear_handle_force_transmitted=transmitted,cart_rolling=rolling,cart_robot_pass0=bothp>3.5,cart_robot_pass1=bothp>5.7,cart_full_in_goal=w.in_mark(n,'parking'),cart_heading_ok=abs(math.atan2(forward[1],forward[0]))<math.radians(10),all_wheels_supported=min(supports)>.05,cart_robot_contact_N=w.robot_contact(n),cart_lifted=w.held('cart_lift',max(supports)<.05 and w.bounds(n)[0][2]>.02,.1),cart_lateral_drag=w.held('cart_side',abs(localv[0]+.32*localw[2])>.10,.3),effective_facility_collision=w.held('cart_collision',force>=1.,.02)or force*w.dt>.1,**w.speed(n))
