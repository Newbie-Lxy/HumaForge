"""Current-state cloth containment: exact rest-area-weighted triangle clipping.

Affine map from each deformed triangle to its reference simplex makes the clipped
barycentric area fraction invariant to retriangulation of affine patches. No
vertex counts or centre-of-mass proxy. Bounds describe free space, excluding walls.
"""
import numpy as np

def clipped_fraction(triangle,lo,hi):
 poly=[(triangle[i],np.eye(3)[i]) for i in range(3)]
 for axis in range(3):
  for bound,sign in ((lo[axis],1),(hi[axis],-1)):
   old=poly;poly=[]
   if not old:return 0.
   for i,(p,bary) in enumerate(old):
    q,bq=old[(i+1)%len(old)];dp=(p[axis]-bound)*sign;dq=(q[axis]-bound)*sign
    if dp>=0:poly.append((p,bary))
    if (dp>=0)!=(dq>=0):
     t=dp/(dp-dq);poly.append((p+t*(q-p),bary+t*(bq-bary)))
 if len(poly)<3:return 0.
 b=np.asarray([bary[1:] for _,bary in poly])
 return float(abs(np.sum(b[:,0]*np.roll(b[:,1],-1)-b[:,1]*np.roll(b[:,0],-1))))

class Evaluator:
 def __init__(self,config,faces,rest_areas):
  self.config=config;self.faces=np.asarray(faces);self.areas=np.asarray(rest_areas);self.reset()
 def reset(self):self.stable_since=None;self.ever_success=False;self.last_time=None
 def update(self,frame):
  try:
   if frame.get('read_error'):raise ValueError('cloth state read failed: '+str(frame['read_error']))
   t=float(frame['time_s']);p=np.asarray(frame['positions'],dtype=float);v=np.asarray(frame['velocities'],dtype=float)
   if not frame['present']:raise ValueError('cloth object missing')
   if not np.isfinite(t) or t<0:raise ValueError('invalid time')
   if p.ndim!=2 or p.shape[1]!=3 or v.shape!=p.shape or len(p)!=self.faces.max()+1:raise ValueError('vertex/velocity topology mismatch')
   if not np.array_equal(np.asarray(frame['faces']),self.faces):raise ValueError('triangle topology mismatch')
   if not np.array_equal(np.asarray(frame['rest_areas']),self.areas):raise ValueError('reference area mismatch')
   if not np.isfinite(p).all() or not np.isfinite(v).all():raise ValueError('nonfinite cloth state')
   if not isinstance(frame['attachments'],list):raise ValueError('missing attachment state')
   if self.last_time is not None and t<self.last_time:raise ValueError('time reversed: reset evaluator')
   c=self.config;center=np.asarray(c['container']['center']);R=np.asarray(c['container'].get('rotation',np.eye(3)))
   local=(p-center)@R;lo=np.asarray(c['container']['interior_min']);hi=np.asarray(c['container']['interior_max'])
   # Only allow numeric tolerance smaller than the inset into the free cavity.
   tol=float(c.get('boundary_tolerance_m',.001));lo=lo-tol;hi=hi+tol
   triangles=local[self.faces]
   fully_inside=np.all((triangles>=lo)&(triangles<=hi),axis=(1,2))
   fully_outside=np.any((triangles.max(1)<lo)|(triangles.min(1)>hi),axis=1)
   boundary=~fully_inside&~fully_outside
   contained=self.areas[fully_inside].sum()
   contained+=sum(a*clipped_fraction(tri,lo,hi) for a,tri in zip(self.areas[boundary],triangles[boundary]))
   fraction=contained/self.areas.sum()
   # Conservative stability: maximum actual particle speed, independent of sampling density.
   speed=float(np.linalg.norm(v,axis=1).max());released=len(frame['attachments'])==0
   if c.get('require_hand_clearance',False):
    if type(frame.get('hand_clear')) is not bool:raise ValueError('missing live hand clearance')
    released=released and frame['hand_clear']
   eligible=bool(fraction>=c['area_threshold'] and released and speed<=c['max_speed_m_s'])
   if eligible:
    if self.stable_since is None:self.stable_since=t
   else:self.stable_since=None
   duration=0. if self.stable_since is None else t-self.stable_since
   success=eligible and duration+1e-9>=c['hold_s'];self.ever_success|=success;self.last_time=t
   return {'valid_evaluation':True,'success':bool(success),'historical_success':self.ever_success,'process_score':float(fraction),'contained_rest_area_fraction':float(fraction),'released':released,'max_speed_m_s':speed,'stable_duration_s':duration,'timeout':t>=c['time_limit_s'],'reason':None}
  except (KeyError,ValueError,TypeError,IndexError) as e:
   self.stable_since=None
   return {'valid_evaluation':False,'success':False,'historical_success':self.ever_success,'process_score':0.,'timeout':False,'reason':str(e)}
