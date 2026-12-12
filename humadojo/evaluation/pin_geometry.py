"""Exact native convex pin hull versus the 32-sided socket bore domain.
Includes the rounded 0.55mm tip instead of extending a full-radius cylinder to
its endpoint. Intersections with both bore planes are included: testing only
mesh vertices can miss a triangle/edge crossing the bore rim.
"""
import numpy as np
from scipy.spatial import ConvexHull

class PinHull:
 def __init__(self,points):
  points=np.unique(np.asarray(points,dtype=float),axis=0);h=ConvexHull(points)
  active=np.unique(h.simplices);mapping={v:i for i,v in enumerate(active)}
  self.points=points[active];self.edges=np.array(sorted({tuple(sorted((mapping[a],mapping[b])))for tri in h.simplices for a,b in zip(tri,np.roll(tri,-1))}))
  lo,hi=self.points.min(0),self.points.max(0)
  center=(lo[[0,2]]+hi[[0,2]])/2
  self.axis_ends=np.array([[center[0],y,center[1]]for y in [lo[1],hi[1]]]);self.radius=float(np.linalg.norm(self.points[:,[0,2]]-center,axis=1).max())
  angles=(np.arange(32)+.5)*2*np.pi/32;self.normals=np.array([np.cos(angles),np.sin(angles)]).T
 def bore_excess(self,relative_rotation,relative_position,center_x):
  # A complete enclosing cylinder inside the tolerated bore proves clearance;
  # use the full clipped native hull only for the narrow rim/contact cases.
  axis=self.axis_ends@np.asarray(relative_rotation).T+relative_position
  bound=float(np.max((axis[:,[0,2]]-[center_x,.038])@self.normals.T+self.radius-.0028))
  if bound<=.0003:return bound
  p=self.points@np.asarray(relative_rotation).T+relative_position
  inside=(p[:,1]>=-.035)&(p[:,1]<=-.014);pieces=[p[inside]]
  a,b=p[self.edges[:,0]],p[self.edges[:,1]]
  for plane in [-.035,-.014]:
   mask=(a[:,1]<plane)&(b[:,1]>plane)|(b[:,1]<plane)&(a[:,1]>plane)
   aa,bb=a[mask],b[mask]
   if len(aa):pieces.append(aa+(bb-aa)*((plane-aa[:,1])/(bb[:,1]-aa[:,1]))[:,None])
  clipped=np.concatenate(pieces)
  if not len(clipped):return 0.
  xz=clipped[:,[0,2]]-np.array([center_x,.038])
  return float(np.max(xz@self.normals.T-.0028))

def native_pin_hulls(path):
 from pxr import Usd,UsdGeom,UsdPhysics
 stage=Usd.Stage.Open(str(path));xf=UsdGeom.XformCache();found=[]
 for pr in stage.Traverse():
  if not pr.HasAPI(UsdPhysics.CollisionAPI)or not pr.IsA(UsdGeom.Mesh):continue
  points=np.asarray(UsdGeom.Mesh(pr).GetPointsAttr().Get());M=np.array(xf.GetLocalToWorldTransform(pr));points=points@M[:3,:3]+M[3,:3]
  lo,hi=points.min(0),points.max(0)
  if hi[1]<-.012 and lo[1]<-.032 and hi[2]-lo[2]<.005:
   found.append((float((hi[0]+lo[0])/2),PinHull(points)))
 if len(found)!=2:raise ValueError('Expected exactly two native convex pin colliders')
 return sorted(found,key=lambda x:x[0])

class EntryTracker:
 """Per-attempt mouth traversal, including bounded swept geometry checks."""
 def __init__(self,hulls):
  self.hulls=hulls;self.previous=None;self.entry=False;self.clear=True
 def update(self,R,p):
  from scipy.spatial.transform import Rotation
  R=np.asarray(R);p=np.asarray(p)
  centers=np.array([[x,y,.038]for x in [-.0095,.0095]for y in np.linspace(-.033,-.014,21)])
  points=centers@R.T+p;mask=(points[:,1]>=-.035)&(points[:,1]<=-.014)
  radial=np.linalg.norm((points-centers)[:,[0,2]],axis=1)
  tips=np.array([[x,-.033,.038]for x in [-.0095,.0095]])@R.T+p;front=float(tips[:,1].min());back=float(tips[:,1].max())
  if front>-.013:self.entry=False;self.clear=True
  if self.previous is not None and self.previous[2]>=-.014 and front<-.014:self.entry=True
  excess=0.;subdivisions=1
  if front<-.014:
   poses=[(R,p)]
   if self.previous is not None:
    r0,p0,_=self.previous;rotvec=Rotation.from_matrix(r0.T@R).as_rotvec()
    maximum_motion=np.linalg.norm(p-p0)+.07*np.linalg.norm(rotvec)
    subdivisions=max(1,int(np.ceil(maximum_motion/.0003)))
    if subdivisions>128:raise ValueError('Insertion traversal unobservable at this physical sample rate')
    poses=[(r0@Rotation.from_rotvec(rotvec*(i/subdivisions)).as_matrix(),p0+(p-p0)*(i/subdivisions))for i in range(1,subdivisions+1)]
   for ri,pi in poses:
    excess=max(excess,max(h.bore_excess(ri,pi,x)for x,h in self.hulls))
    ti=np.array([[x,-.033,.038]for x in [-.0095,.0095]])@ri.T+pi
    if ti[:,1].min()<-.0353:self.clear=False
   if excess>.0003:self.clear=False
  self.previous=(R.copy(),p.copy(),front)
  face=p+R@np.array([0,-.014,.038])
  return dict(pins_crossed_mouth_from_outside=self.entry,entry_path_clear=self.clear,pin_solid_overlap_m=excess,
   minimum_pin_depth_m=-.014-back,maximum_pin_depth_m=-.014-front,
   radial_pin_error_m=float(radial[mask].max())if mask.any()else 0.,face_error_m=abs(float(face[1]+.014)),
   axis_error_rad=float(np.arccos(np.clip(R[1,1],-1,1))),swept_subdivisions=subdivisions)
