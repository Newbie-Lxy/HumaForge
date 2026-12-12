"""Convex inner cell derived from actual authored collision pieces.
Not an outer AABB. The selected native wall pieces must bound a convex cavity;
source hash and every supporting plane are retained for review.
"""
import hashlib
import numpy as np
from scipy.spatial import ConvexHull
from measurements import BindingError
class NativeCavity:
 def __init__(self,path,body_name,select,seed,ceiling=None):
  from pxr import Usd,UsdGeom,UsdPhysics
  stage=Usd.Stage.Open(str(path));xf=UsdGeom.XformCache();self.planes=[];self.paths=[];seed=np.array(seed)
  for p in stage.Traverse():
   if not p.HasAPI(UsdPhysics.CollisionAPI)or not select(str(p.GetPath())):continue
   b=p
   while b.IsValid()and not b.HasAPI(UsdPhysics.RigidBodyAPI):b=b.GetParent()
   if not b.IsValid()or b.GetName()!=body_name:continue
   X=xf.GetLocalToWorldTransform(p)*xf.GetLocalToWorldTransform(b).GetInverse()
   if p.IsA(UsdGeom.Mesh):pts=np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
   elif p.IsA(UsdGeom.Cube):pts=np.array([[i,j,k]for i in [-1,1]for j in [-1,1]for k in [-1,1]])*float(UsdGeom.Cube(p).GetSizeAttr().Get())/2
   else:raise BindingError('Unsupported cavity primitive '+str(p.GetPath()))
   pts=np.array([list(X.Transform(v.tolist()))for v in pts]);eq=ConvexHull(pts).equations;v=eq[:,:3]@seed+eq[:,3];i=v.argmax()
   if v[i]<=0:raise BindingError('Cavity seed intersects a solid wall')
   self.planes.append(eq[i]);self.paths.append(str(p.GetPath()))
  if len(self.planes)<4:raise BindingError('Cavity lacks measured enclosing pieces')
  if ceiling is not None:self.planes.append(np.array([0.,0.,-1.,ceiling]))
  self.planes=np.array(self.planes);self.source_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
 def contains(self,points,tolerance=.002):return bool(np.all(np.asarray(points)@self.planes[:,:3].T+self.planes[:,3]>=-tolerance))
