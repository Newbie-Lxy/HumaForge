"""Bind U03's gate to actual PhysX body contacts and measured poses."""
import numpy as np
from u03_monitor import U03Monitor,WHEELS
def sensor_members(resource):
 from isaaclab.sensors import ContactSensorCfg
 root='{ENV_REGEX_NS}';out={}
 for w in WHEELS:out['u03_'+w]=ContactSensorCfg(prim_path=root+'/cart/'+w,filter_prim_paths_expr=[root+'/floor/geometry/mesh',root+'/bridge_0',root+'/raised_platform/geometry/mesh',root+'/bridge_1'],update_period=0.,max_contact_data_count_per_prim=256,track_contact_points=True)
 for i in range(2):out['u03_board_'+str(i)]=ContactSensorCfg(prim_path=root+'/bridge_'+str(i),filter_prim_paths_expr=[root+'/floor/geometry/mesh',root+'/raised_platform/geometry/mesh'],update_period=0.,max_contact_data_count_per_prim=256,track_contact_points=True)
 for side in ['left','right']:
  for i in [1,2]:
   suffix=resource['report']['body_paths'][f'{side}_dex1_finger_link_{i}'].split('/',2)[2]
   out[f'u03_{side}_{i}']=ContactSensorCfg(prim_path=root+'/robot/'+suffix,filter_prim_paths_expr=[root+'/cart/'+n for n in ['cart_body','secured_load','release_pedal','brake_pedal','caster_fork_0','caster_fork_1',*WHEELS]],update_period=0.,max_contact_data_count_per_prim=256)
 return out
def rotate(q,v):
 q=np.asarray(q);v=np.asarray(v);cross=np.cross(q[1:],v);return v+2*(q[0]*cross+np.cross(q[1:],cross))
class U03RuntimeGuard:
 def __init__(self,env):
  self.env=env;self.cart=env.scene['cart'];self.monitor=U03Monitor();self.writes=[];self.frames=[];self.roles=[0,1];self.air_since=None
  # Attach after reset. Future operational object state writes invalidate the episode.
  for n in ['cart','bridge_0','bridge_1']:
   ob=env.scene[n]
   for meth in ['write_root_state_to_sim','write_root_pose_to_sim','write_root_velocity_to_sim','write_joint_state_to_sim']:
    if not hasattr(ob,meth):continue
    old=getattr(ob,meth)
    def wrapper(*a,_name=n,_method=meth,_old=old,**kw):self.writes.append((_name,_method));return _old(*a,**kw)
    setattr(ob,meth,wrapper)
 def update(self,t):
  scene=self.env.scene;c=self.cart;state=c.data.root_state_w[0].cpu().numpy();xyz=state[:3];q=state[3:7];ids={n:i for i,n in enumerate(c.body_names)};body=c.data.body_pos_w[0].cpu().numpy()
  valid={};role_candidates={}
  for i in range(2):
   sensor=scene['u03_board_'+str(i)];forces=np.linalg.norm(sensor.data.force_matrix_w[0,0].cpu().numpy(),axis=-1);points=sensor.data.contact_pos_w[0,0].cpu().numpy();pos=scene['bridge_'+str(i)].data.root_pos_w[0].cpu().numpy()
   supported=bool(np.all(forces>.1) and np.isfinite(points).all() and abs(points[0,2])<.025 and abs(points[1,2]-.25)<.025)
   valid[i]=supported
   if supported:role_candidates[0 if pos[0]<4.45 else 1]=i
  if not any(self.monitor.phase.values()):
   if 0 in role_candidates:self.roles=[role_candidates[0],1-role_candidates[0]]
   elif 1 in role_candidates:self.roles=[1-role_candidates[1],role_candidates[1]]
  support=[valid[self.roles[0]] and role_candidates.get(0)==self.roles[0],valid[self.roles[1]] and role_candidates.get(1)==self.roles[1]]
  contacts={}
  for w in WHEELS:
   force=np.linalg.norm(scene['u03_'+w].data.force_matrix_w[0,0].cpu().numpy(),axis=-1);contacts[w]={'ground':float(force[0]),'platform':float(force[2]),'entrance':float(force[1 if self.roles[0]==0 else 3]),'exit':float(force[1 if self.roles[1]==0 else 3])}
  air=all(sum(v.values())<.05 for v in contacts.values());self.air_since=(t if self.air_since is None else self.air_since) if air else None
  corners=np.array([(x,y,z) for x in [-.30,.30] for y in [-.45,.455] for z in [0,.861]]);world=xyz+rotate(q,corners)
  goal=bool(np.all((world[:,0]>=7.4)&(world[:,0]<=8.8)&(world[:,1]>=-.55)&(world[:,1]<=.55)))
  cargo_delta=body[ids['secured_load']]-xyz;cargo_local=rotate(np.r_[q[0],-q[1:]],cargo_delta)
  released=all(float(scene[f'u03_{side}_{i}'].data.force_matrix_w.norm())<.1 for side in ['left','right'] for i in [1,2])
  up=float(1-2*(q[1]**2+q[2]**2));illegal=bool(up<.65 or (self.air_since is not None and t-self.air_since>.15 and xyz[2]>.30))
  f=dict(t=float(t),wheel_contacts=contacts,wheel_x={w:float(body[ids[w],0]) for w in WHEELS},board_supported=[bool(x) for x in support],board_ids=['bridge_'+str(i) for i in self.roles],cargo_retained=bool(np.linalg.norm(cargo_local-[0,-.1,.204])<.03),cart_in_goal=goal,cart_upright=up>.95,cart_speed=float(np.linalg.norm(state[7:10])),hands_released=released,illegal_lift=illegal,state_writes=bool(self.writes),free_cart=not c.is_fixed_base,evidence_source='physx_contact_sensor_v1')
  result=self.monitor.update(f);self.frames.append({'measurements':f,'verdict':result});return result
