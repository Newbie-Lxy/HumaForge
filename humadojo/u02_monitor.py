"""User's simplified final-state gate; no path, panel-line or yaw targets."""
import numpy as np

class U02Monitor:
 def __init__(self):self.reset()
 def reset(self):self.last_t=None;self.since=None;self.last=None
 def update(self,f):
  try:
   t=float(f['t']);xy=np.asarray(f['footprint_xy'],float)
   values=np.r_[t,xy.ravel(),f['up_z'],f['ground_N'],f['external_support_N'],f['speed'],f['angular_speed'],f['joint_pivot_error_m'],f['weight_N']]
   if not np.isfinite(values).all() or xy.ndim!=2 or xy.shape[1]!=2 or len(xy)<16:raise ValueError('incomplete physical measurements')
   if any(len(f[k])!=4 for k in ['up_z','ground_N','speed','angular_speed']):raise ValueError('four panels required')
   if len(f['joint_pivot_error_m'])!=3:raise ValueError('three connected hinges required')
   gap=self.last_t is not None and not 0<t-self.last_t<=.02500001
   inside=bool(np.all((xy[:,0]>=2.9)&(xy[:,0]<=5.1)&(xy[:,1]>=-.6)&(xy[:,1]<=1.2)))
   span=float(np.linalg.norm(xy[:,None,:]-xy[None,:,:],axis=-1).max())
   gates=dict(inside=inside,unfolded=span>=1.3,upright=min(f['up_z'])>.98,
              feet_supported=sum(f['ground_N'])>.05,released=max(f['external_support_N'])<.1,
              stable=max(f['speed'])<.03 and max(f['angular_speed'])<.1,
              connected=max(f['joint_pivot_error_m'])<.002 and f['joints_enabled'],
              physical=not f['state_writes'] and f['free_partition'])
   if gap:self.since=None
   valid=all(gates.values())
   self.since=(t if self.since is None else self.since) if valid else None
   held=0. if self.since is None else t-self.since
   self.last=dict(success=held>=2.-1e-8,score=100 if held>=2.-1e-8 else 0,stable_s=held,gates=gates,span_m=span,
                  scope=f['evidence_source'],protocol='U02-region-unfold-stand-v2')
   self.last_t=t
  except (ValueError,TypeError,KeyError,IndexError) as e:
   self.since=None;self.last_t=None;self.last=dict(success=False,score=0,error=str(e),protocol='U02-region-unfold-stand-v2')
  return self.last.copy()
