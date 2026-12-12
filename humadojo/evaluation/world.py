"""Read-only PhysX state and exact collider-envelope tracking for private judges."""
import numpy as np
from measurements import CollisionCloud,Contacts,rotation,inside,StateWriteGuard

class World:
 def __init__(self,env,spec):
  self.env=env;self.spec=spec;self.t=0.;self.dt=env.physics_dt;self.rows=[];self.clouds={};self.initial={};self.timer={};self.history={};self.first={};self.previous={}
  self.names=['robot']+[o['name']for o in spec['objects']if o['kind']!='fixed'];self.names=list(dict.fromkeys(self.names))
  for n in self.names:
   self.clouds[n]=CollisionCloud(env,n);self.initial[n]=self.state(n).copy()
  self.guard=StateWriteGuard(env,self.names)
  from topology import TopologyWatch
  self.topology=TopologyWatch(env.sim.stage,['/World/envs/env_0'])
 def state(self,n):return self.env.scene[n].data.root_state_w[0].cpu().numpy()
 def R(self,n):return rotation(self.state(n)[3:7])
 def bounds(self,n):return self.clouds[n].bounds()
 def points(self,n):return self.clouds[n].world()
 def body(self,name):
  r=self.env.scene['robot'];return r.data.body_state_w[0,r.body_names.index(name)].cpu().numpy()
 def body_points(self,name):
  cloud=self.clouds['robot'];i=self.env.scene['robot'].body_names.index(name);p=cloud.world();return p[cloud.ids==i]
 def update(self,t,rows):self.t=t;self.contacts=Contacts(rows,self.dt);self.rows=rows
 def contact(self,a,b,vertical=False):return self.contacts.force(a,b,vertical)
 def selector(self,n):return self.env.scene[n].cfg.prim_path.replace('env_.*','env_0').rstrip('/')+'/'
 def objcontact(self,a,b,vertical=False):return self.contact(self.selector(a),b,vertical)
 def robot_contact(self,n):return self.objcontact(n,'/robot/')
 def hand_contact(self,n):return self.objcontact(n,('left_dex1_finger','right_dex1_finger'))
 def ground(self):
  names={'floor','floor_west','floor_east','lower_landing','upper_landing'}
  names.update(x['name']for x in self.spec['boxes']if x['collision']and ('floor'in x['name']or x['name'].startswith('landing_')))
  return tuple('/'+n+'/'for n in sorted(names))
 def stationary(self,n):
  s=self.state(n);return np.linalg.norm(s[7:10])<.03 and np.linalg.norm(s[10:13])<.1
 def speed(self,n,prefix=None):
  s=self.state(n);return {(prefix or n)+'_speed_m_s':float(np.linalg.norm(s[7:10])),(prefix or n)+'_angular_rad_s':float(np.linalg.norm(s[10:13]))}
 def mark_bounds(self,name):
  m=next(m for m in self.spec['marks']if m['name']==name);c=np.array(m['xy']);s=np.array(m['size']);return c-s/2,c+s/2
 def in_mark(self,obj,mark):
  lo,hi=self.mark_bounds(mark);return inside(self.points(obj)[:,:2],lo,hi)
 def held(self,key,condition,seconds):
  self.timer[key]=(self.t if self.timer.get(key)is None else self.timer[key]) if condition else None
  return condition and self.t-self.timer[key]>=seconds-1e-9
 def ever(self,key,condition):
  if condition:self.history[key]=True
  return self.history.get(key,False)
 def rising(self,key,condition):
  old=self.previous.get(key,False);self.previous[key]=condition;return bool(condition and not old)
 def original(self,n):return self.env.scene[n] is self.clouds[n].ob
 def common(self):
  r=self.state('robot');R=rotation(r[3:7]);lying=self.spec['task_id']in ['M04','M05']
  fall=(r[2]<.45 or R[2,2]<.5)and not lying
  feet=[self.contact(side+'_ankle_roll_link',self.ground(),True)for side in ['left','right']]
  return dict(t=self.t,evidence_source='physx_facts_v1',state_writes=len(self.guard.writes),topology_intact=self.topology.intact()and all(self.original(n)for n in self.names),robot_controlled=not fall,uncontrolled_fall=fall,left_foot_ground_N=feet[0],right_foot_ground_N=feet[1],**self.speed('robot'))
 def close(self):self.guard.close();self.topology.close()
