"""Read actual free partition poses and contacts; never move it for scoring."""
import numpy as np
from native_assembly_math import R
from u02_monitor import U02Monitor

def sensor_members(resource):
 from isaaclab.sensors import ContactSensorCfg
 root='{ENV_REGEX_NS}';out={}
 fixtures=[root+'/'+n+'/geometry/mesh' for n in ['wall_north','wall_south','wall_east','wall_west','ceiling']]
 # Static cabinet has mesh colliders below its root; include all its prims.
 for i in range(4):
  out['u02_panel_'+str(i)]=ContactSensorCfg(prim_path=root+'/partition/panel_'+str(i),
   filter_prim_paths_expr=[root+'/floor/geometry/mesh',*fixtures,root+'/cabinet/.*'],
   update_period=0.,track_contact_points=True,max_contact_data_count_per_prim=256)
 out['u02_robot']=ContactSensorCfg(prim_path=root+'/robot/pelvis/.*',
  filter_prim_paths_expr=[root+'/partition/panel_'+str(i) for i in range(4)],update_period=0.,max_contact_data_count_per_prim=512)
 return out

class U02RuntimeGuard:
 def __init__(self,env):
  from pxr import Usd,UsdGeom,UsdPhysics
  from isaacsim.core.utils.stage import get_current_stage
  self.env=env;self.ob=env.scene['partition'];self.monitor=U02Monitor();self.frames=[];self.writes=[]
  stage=get_current_stage();root='/World/envs/env_0/partition';self.bounds={};self.joints=[]
  cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
  for name in self.ob.body_names:
   p=stage.GetPrimAtPath(root+'/'+name);b=cache.ComputeRelativeBound(p,p).ComputeAlignedRange();lo=np.array(b.GetMin());hi=np.array(b.GetMax())
   self.bounds[name]=np.array([[x,y,lo[2]]for x in [lo[0],hi[0]]for y in [lo[1],hi[1]]])
  for p in stage.GetPrimAtPath(root).GetChildren():
   for child in p.GetChildren():
    if child.IsA(UsdPhysics.RevoluteJoint):
     j=UsdPhysics.RevoluteJoint(child)
     self.joints.append((j,str(j.GetBody0Rel().GetTargets()[0]).split('/')[-1],str(j.GetBody1Rel().GetTargets()[0]).split('/')[-1],np.array(j.GetLocalPos0Attr().Get()),np.array(j.GetLocalPos1Attr().Get())))
  for method in ['write_root_state_to_sim','write_root_pose_to_sim','write_root_velocity_to_sim','write_joint_state_to_sim']:
   old=getattr(self.ob,method)
   def wrapped(*a,_old=old,_method=method,**kw):self.writes.append(_method);return _old(*a,**kw)
   setattr(self.ob,method,wrapped)
 def update(self,t):
  ob=self.ob;states=ob.data.body_state_w[0].cpu().numpy();ids={n:i for i,n in enumerate(ob.body_names)}
  footprints=[];ups=[];ground=[];external=[];speeds=[];angular=[];pivots=[];enabled=[]
  for i in range(4):
   name='panel_'+str(i);s=states[ids[name]];r=R(s[3:7]);footprints.extend((s[:3]+self.bounds[name]@r.T)[:,:2].tolist());ups.append(float(r[2,2]))
   sensor=self.env.scene['u02_panel_'+str(i)];force=np.linalg.norm(sensor.data.force_matrix_w[0,0].cpu().numpy(),axis=-1);ground.append(float(force[0]));external.append(float(force[1:].sum()))
   speeds.append(float(np.linalg.norm(s[7:10])));angular.append(float(np.linalg.norm(s[10:13])))
  external.append(float(self.env.scene['u02_robot'].data.force_matrix_w.norm()))
  for joint,n0,n1,p0,p1 in self.joints:
   a,b=states[ids[n0]],states[ids[n1]];pivots.append(float(np.linalg.norm(a[:3]+R(a[3:7])@p0-b[:3]-R(b[3:7])@p1)))
   enabled.append(joint.GetJointEnabledAttr().Get() is not False)
  f=dict(t=float(t),weight_N=float(ob.root_physx_view.get_masses().sum())*9.81,footprint_xy=footprints,up_z=ups,ground_N=ground,external_support_N=external,speed=speeds,angular_speed=angular,joint_pivot_error_m=pivots,joints_enabled=all(enabled),state_writes=bool(self.writes),free_partition=not ob.is_fixed_base,evidence_source='physx_contact_sensor_v2')
  r=self.monitor.update(f);self.frames.append(dict(measurements=f,verdict=r));return r
