"""Read flat native USD box support faces; geometry check, no physics or reach claim."""
import argparse,json,math
from pxr import Usd,UsdGeom,Gf
p=argparse.ArgumentParser();p.add_argument('--source',required=True);a=p.parse_args();s=Usd.Stage.Open(a.source);cache=UsdGeom.XformCache();faces=[]
for prim in s.Traverse(Usd.TraverseInstanceProxies()):
 if not prim.IsA(UsdGeom.Cube):continue
 cube=UsdGeom.Cube(prim);r=cube.GetSizeAttr().Get()/2;t=cache.GetLocalToWorldTransform(prim)
 points=[t.Transform(Gf.Vec3d(x*r,y*r,r)) for x,y in [(-1,-1),(1,-1),(1,1),(-1,1)]]
 if max(p[2] for p in points)-min(p[2] for p in points)>1e-6:continue
 bounds=[min(p[0] for p in points),max(p[0] for p in points),min(p[1] for p in points),max(p[1] for p in points)]
 area=(bounds[1]-bounds[0])*(bounds[3]-bounds[2]);faces.append({'prim':str(prim.GetPath()),'height':float(points[0][2]),'bounds_xy':bounds,'area':area})
if not faces:raise ValueError('No supported native flat box face; explicit measured support binding required')
face=max(faces,key=lambda f:(f['area'],f['height']));print(json.dumps(face))
