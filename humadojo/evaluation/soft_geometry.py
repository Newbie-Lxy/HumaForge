"""Whole native cloth geometry, never centroid-based containment.
The drum is represented by a verified convex inner cell and convex aperture.
A triangle lies in a convex cell iff all its vertices do. Mouth intersections
include edges whose vertices are on opposite sides; sparse interior samples
cannot replace this check. Sweeps are bounded piecewise-linear interpolation
between actual physics frames, not a continuous collision proof.
"""
import numpy as np
from measurements import BindingError

def validate_mesh(points,faces):
 p=np.asarray(points,dtype=float);f=np.asarray(faces)
 if p.ndim!=2 or p.shape[1]!=3 or not len(p) or not np.isfinite(p).all():raise BindingError('Invalid native cloth positions')
 if f.ndim!=2 or f.shape[1]!=3 or not len(f)or not np.issubdtype(f.dtype,np.integer)or f.min()<0 or f.max()>=len(p):raise BindingError('Invalid native cloth faces')
 if len(np.unique(f))!=len(p):raise BindingError('Unrepresented/isolated cloth nodes')
 return p,f

def whole_mesh_inside(points,faces,planes,clearance=0.):
 p,f=validate_mesh(points,faces);planes=np.asarray(planes)
 if planes.ndim!=2 or planes.shape[1]!=4 or len(planes)<4 or not np.isfinite(planes).all():raise BindingError('Missing validated drum inner planes')
 return bool(np.all(p@planes[:,:3].T+planes[:,3]>=clearance))

def plane_triangle_sections(points,faces,axis,offset):
 p,f=validate_mesh(points,faces);tri=p[f];d=tri[:,:,axis]-offset;out=[]
 near=np.abs(d)<1e-10
 if near.any():out.append(tri[near])
 for a,b in [(0,1),(1,2),(2,0)]:
  mask=d[:,a]*d[:,b]<0
  if mask.any():
   alpha=d[mask,a]/(d[mask,a]-d[mask,b]);out.append(tri[mask,a]+alpha[:,None]*(tri[mask,b]-tri[mask,a]))
 return np.concatenate(out)if out else np.empty((0,3))

class MouthTraversal:
 def __init__(self,initial,faces,axis,offset,inward_sign,aperture_planes,*,resolution=.002,max_substeps=128):
  self.previous,self.faces=validate_mesh(initial,faces);self.previous=self.previous.copy();self.faces=self.faces.copy();self.axis=axis;self.offset=offset;self.sign=inward_sign;self.planes=np.asarray(aperture_planes,dtype=float);self.resolution=resolution;self.max_substeps=max_substeps
  if axis not in [0,1,2]or inward_sign not in [-1,1]or resolution<=0:raise ValueError('Invalid mouth frame')
  if self.planes.ndim!=2 or self.planes.shape[1]!=4 or len(self.planes)<3:raise BindingError('Native aperture planes required')
  self.crossed=np.zeros(len(initial),dtype=bool);self.tainted=False;self.started_outside=bool(np.all(self.depth(initial)<0))
 def depth(self,p):return self.sign*(np.asarray(p)[:,self.axis]-self.offset)
 def clear(self,points):return bool(np.all(points@self.planes[:,:3].T+self.planes[:,3]>=-1e-6))
 def update(self,current,faces,door_open):
  current,faces=validate_mesh(current,faces)
  if current.shape!=self.previous.shape or not np.array_equal(faces,self.faces):raise BindingError('Cloth identity/topology changed')
  n=max(1,int(np.ceil(np.linalg.norm(current-self.previous,axis=1).max()/self.resolution)))
  if n>self.max_substeps:raise BindingError('Cloth motion exceeds mouth sweep resolution budget')
  before=self.previous
  for i in range(1,n+1):
   after=self.previous+(current-self.previous)*(i/n);a=self.depth(before);b=self.depth(after)
   sections=plane_triangle_sections(after,self.faces,self.axis,self.offset)
   if len(sections)and (not door_open or not self.clear(sections)):self.tainted=True
   entered=(a<0)&(b>=0)
   if entered.any():
    alpha=-a[entered]/(b[entered]-a[entered]);cross=before[entered]+alpha[:,None]*(after[entered]-before[entered])
    if not door_open or not self.clear(cross):self.tainted=True
    self.crossed[entered]=True
   self.crossed[b<0]=False;before=after
  self.previous=current.copy()
  if np.all(self.depth(current)<0):self.crossed[:]=False;self.tainted=False;self.started_outside=True
  return bool(self.started_outside and self.crossed.all()and not self.tainted)
