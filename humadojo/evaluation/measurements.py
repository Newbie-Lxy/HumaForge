"""Geometry/contact primitives shared by task-specific PhysX fact readers.
Simulation-only imports are lazy so replay and contract tests run on CPU.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation

class BindingError(RuntimeError):pass

def rotation(q):return Rotation.from_quat(np.asarray(q)[[1,2,3,0]]).as_matrix()
def inside(points,lo,hi,tolerance=0.):
 p=np.asarray(points);return bool(np.all(p>=np.asarray(lo)-tolerance) and np.all(p<=np.asarray(hi)+tolerance))
def angle_degrees(a,b):
 a=np.asarray(a);b=np.asarray(b);return math.degrees(math.acos(float(np.clip(np.dot(a,b)/max(np.linalg.norm(a)*np.linalg.norm(b),1e-15),-1,1))))

class CollisionCloud:
 def __init__(self,env,name):
  from pxr import Usd,UsdGeom,UsdPhysics
  self.ob=env.scene[name];self.name=name;names=self.ob.body_names;self.points=[];self.ids=[];self.paths=[]
  xf=UsdGeom.XformCache();bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy,UsdGeom.Tokens.guide])
  # Rigid assemblies use a shared root with body-specific prim paths.
  root=self.ob.root_physx_view.prim_paths[0] if hasattr(self.ob.root_physx_view,'prim_paths') else self.ob.cfg.prim_path.replace('env_.*','env_0')
  if isinstance(root,bytes):root=root.decode()
  roots=set()
  for p in env.sim.stage.Traverse():
   path=str(p.GetPath())
   if path==root or path.startswith(root+'/') or ('/'+name+'/'in path):roots.add(path)
  for p in env.sim.stage.Traverse():
   if str(p.GetPath())not in roots or not p.HasAPI(UsdPhysics.CollisionAPI) or p.GetAttribute('physics:collisionEnabled').Get()is False:continue
   parent=p
   while parent.IsValid() and not parent.HasAPI(UsdPhysics.RigidBodyAPI):parent=parent.GetParent()
   if not parent.IsValid() or parent.GetName()not in names:continue
   i=names.index(parent.GetName());box=bounds.ComputeUntransformedBound(p).ComputeAlignedRange();X=xf.GetLocalToWorldTransform(p)*xf.GetLocalToWorldTransform(parent).GetInverse()
   self.points.extend([list(X.Transform(box.GetCorner(k)))for k in range(8)]);self.ids.extend([i]*8);self.paths.append(str(p.GetPath()))
  if not self.ids:raise BindingError('No collision geometry for '+name)
  self.points=np.asarray(self.points);self.ids=np.asarray(self.ids)
 def world(self):
  s=self.ob.data.body_state_w[0].cpu().numpy();R=Rotation.from_quat(s[:,[4,5,6,3]]).as_matrix()
  return np.einsum('nij,nj->ni',R[self.ids],self.points)+s[self.ids,:3]
 def bounds(self):
  p=self.world();return p.min(0),p.max(0)

class Contacts:
 def __init__(self,rows,dt):self.rows=rows;self.dt=dt
 @staticmethod
 def matches(path,selector):
  if isinstance(selector,(tuple,list)):return any(Contacts.matches(path,x)for x in selector)
  return selector in path
 def pairs(self,a,b):
  for c in self.rows:
   x,y=c['collider0'],c['collider1']
   if (self.matches(x,a)and self.matches(y,b))or(self.matches(y,a)and self.matches(x,b)):yield c
 def force(self,a,b,vertical=False):
  return sum(float(abs(c['impulse'][2]) if vertical else np.linalg.norm(c['impulse']))/self.dt for c in self.pairs(a,b))
 def penetration(self,a,b,tolerance=.002):return any(c['separation']<-tolerance for c in self.pairs(a,b))
 def maximum_penetration(self,a,b):return max((-c['separation']for c in self.pairs(a,b)),default=0.)

class StateWriteGuard:
 """Install after reset; initialization is never misreported as manipulation."""
 def __init__(self,env,names):
  self.writes=[];self.wrapped=[]
  for name in names:
   ob=env.scene[name]
   for method in ['write_root_state_to_sim','write_root_pose_to_sim','write_root_velocity_to_sim','write_joint_state_to_sim','write_joint_position_to_sim','write_joint_velocity_to_sim']:
    if not hasattr(ob,method):continue
    old=getattr(ob,method)
    def wrapper(*a,_n=name,_m=method,_old=old,**kw):
     self.writes.append((_n,_m));return _old(*a,**kw)
    setattr(ob,method,wrapper);self.wrapped.append((ob,method,old))
 def close(self):
  for ob,method,old in self.wrapped:setattr(ob,method,old)

class P01Facts:
 """Actual two-pin cavity traversal; active force fixtures cannot earn hold.
 Socket identities and cavity dimensions are frozen with the native assets.
 """
 def __init__(self,env,assets):
  import json
  self.env=env;meta=json.loads((assets/'p01_office_assemblies.json').read_text());self.items={};self.write_guard=StateWriteGuard(env,['robot','display_plug','lamp_plug','display_cord','lamp_cord'])
  for side,obname,socket in [('floor','display_plug','floor_socket_office_p01'),('wall','lamp_plug','wall_socket_office_p01')]:
   m=meta[socket];self.items[side]=dict(ob=env.scene[obname],obname=obname,origin=np.asarray(m['pos']),R=rotation(m['rot']),previous_tip=None,entry=False,path_clear=True,fixture_force=0.,fixture_torque=0.)
  self.topology=[str(p.GetPath())for p in env.sim.stage.Traverse()if 'plug_connection/joint'in str(p.GetPath())]
  if len(self.topology)!=2:raise BindingError('Two physical cable endpoints required')
  from pin_geometry import native_pin_hulls
  self.pin_hulls=native_pin_hulls(assets/'plug_a_p01.usda')
  from pin_geometry import EntryTracker
  for item in self.items.values():item['tracker']=EntryTracker(self.pin_hulls)
  from topology import TopologyWatch
  self.topology_watch=TopologyWatch(env.sim.stage,['/World/envs/env_0'])
 def read(self,t,contacts):
  r=self.env.scene['robot'].data.root_state_w[0].cpu().numpy();controlled=bool(rotation(r[3:7])[2,2]>.5 and r[2]>.45)
  f=dict(t=t,evidence_source='physx_facts_v1',robot_controlled=controlled,state_writes=len(self.write_guard.writes),topology_intact=self.topology_watch.intact(),uncontrolled_fall=not controlled)
  for side,item in self.items.items():
   ob=item['ob'];s=ob.data.root_state_w[0].cpu().numpy();R=item['R'];rel=R.T@(s[:3]-item['origin']);qr=R.T@rotation(s[3:7])
   metrics=item['tracker'].update(qr,rel);f.update({side+'_'+k:v for k,v in metrics.items()})
   for i in range(3):
    f[side+'_relative_position_'+str(i)]=float(rel[i])
    for k in range(3):f[side+'_relative_rotation_'+str(i)+str(k)]=float(qr[i,k])
   path='/'+item['obname']+'/'
   f.update({side+'_correct_plug_identity':True,side+'_shell_penetration':contacts.penetration(path,'/'+('floor_socket_office_p01'if side=='floor'else'wall_socket_office_p01')+'/',.0003),side+'_plug_robot_N':contacts.force(path,'/robot/'),side+'_plug_speed_m_s':float(np.linalg.norm(s[7:10])),side+'_plug_angular_rad_s':float(np.linalg.norm(s[10:13])),side+'_fixture_force_N':item['fixture_force'],side+'_fixture_torque_Nm':item['fixture_torque']})
  return f
 def close(self):self.write_guard.close();self.topology_watch.close()
