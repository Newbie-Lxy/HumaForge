"""U02 revised task: free, unfolded partition supported inside the marked area.
Uses native per-substep contact reports and collision footprints. No route or
placement-line requirement. The old independent U02 sensor guard is retained
as a validation oracle, not modified or imported into this reader.
"""
import numpy as np
from measurements import rotation,BindingError
from world import World

class PartitionFacts:
 def __init__(self,env,scene):
  from pxr import UsdPhysics
  self.w=World(env,scene);self.ob=env.scene['partition'];self.root=self.ob.cfg.prim_path.replace('env_.*','env_0');self.joints=[]
  from support import ImpulseSupport
  self.support=ImpulseSupport()
  for p in env.sim.stage.Traverse():
   if str(p.GetPath()).startswith(self.root+'/')and p.IsA(UsdPhysics.RevoluteJoint):
    j=UsdPhysics.RevoluteJoint(p);a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets()
    if len(a)!=1 or len(b)!=1:raise BindingError('Invalid partition hinge body mapping')
    self.joints.append((j,str(a[0]).split('/')[-1],str(b[0]).split('/')[-1],np.array(j.GetLocalPos0Attr().Get()),np.array(j.GetLocalPos1Attr().Get())))
  if len(self.joints)!=3:raise BindingError('Three physical hinges required')
  cloud=self.w.clouds['partition'];self.feet={}
  for i in range(4):
   name='panel_'+str(i);bid=self.ob.body_names.index(name);p=cloud.points[cloud.ids==bid]
   if len(p)==0:raise BindingError('Missing physical panel footprint')
   lo,hi=p.min(0),p.max(0);self.feet[name]=np.array([[x,y,lo[2]]for x in [lo[0],hi[0]]for y in [lo[1],hi[1]]])
 def read(self,t,rows):
  w=self.w;w.update(t,rows);f=w.common();s=self.ob.data.body_state_w[0].cpu().numpy();ids={n:i for i,n in enumerate(self.ob.body_names)}
  feet=[];up=[];speed=[];ang=[];heights=[]
  for n,p in self.feet.items():
   state=s[ids[n]];r=rotation(state[3:7]);world=p@r.T+state[:3];feet.extend(world[:,:2]);heights.extend(world[:,2]);up.append(r[2,2]);speed.append(np.linalg.norm(state[7:10]));ang.append(np.linalg.norm(state[10:13]))
  feet=np.array(feet);pivot=[];enabled=[]
  for j,a,b,pa,pb in self.joints:
   x,y=s[ids[a]],s[ids[b]];pivot.append(np.linalg.norm(x[:3]+rotation(x[3:7])@pa-y[:3]-rotation(y[3:7])@pb));enabled.append(j.GetJointEnabledAttr().Get()is not False)
  external=0.
  for c in rows:
   pair=[c['collider0'],c['collider1']];p=[x for x in pair if '/partition/'in x]
   if len(p)!=1:continue
   other=pair[1]if pair[0]==p[0]else pair[0]
   if not w.contacts.matches(other,w.ground()):external+=float(np.linalg.norm(c['impulse'])/w.dt)
  raw_force=w.objcontact('partition',w.ground(),True)
  force=self.support.update(t,w.dt,raw_force,min(heights))
  f.update(all_partition_feet_in_region=bool(np.all((feet[:,0]>=2.9)&(feet[:,0]<=5.1)&(feet[:,1]>=-.6)&(feet[:,1]<=1.2))),partition_span_m=float(np.linalg.norm(feet[:,None]-feet[None,:],axis=-1).max()),minimum_panel_up_z=float(min(up)),partition_floor_N=force,partition_floor_raw_N=raw_force,partition_minimum_floor_gap_m=float(min(heights)),partition_support_window_s=.02,partition_external_support_N=external,maximum_hinge_pivot_error_m=float(max(pivot)),three_hinges_enabled=all(enabled),partition_free=not self.ob.is_fixed_base,partition_speed_m_s=float(max(speed)),partition_angular_rad_s=float(max(ang)))
  return f
 def close(self):self.w.close()
