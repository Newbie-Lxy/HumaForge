"""Read authored USD geometry through OpenUSD; no simulator or generated proxies."""
import argparse,json,hashlib,math
from pathlib import Path
from pxr import Usd,UsdGeom,Gf
p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--out',required=True);a=p.parse_args()
stage=Usd.Stage.Open(a.source);cache=UsdGeom.XformCache();meshes=[];count=0
for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
 imageable=UsdGeom.Imageable(prim)
 if imageable and (imageable.ComputeVisibility()=='invisible' or (imageable.GetPurposeAttr().Get() in ('guide','proxy') and not prim.GetName().startswith('vis_'))):continue
 if ('coll' in prim.GetName().lower() or prim.GetName().startswith('col_')) and not prim.IsA(UsdGeom.Cube):continue
 if prim.IsA(UsdGeom.Mesh):
  m=UsdGeom.Mesh(prim);points=m.GetPointsAttr().Get();counts=m.GetFaceVertexCountsAttr().Get();indices=m.GetFaceVertexIndicesAttr().Get()
  if points is None or counts is None:continue
  faces=[];offset=0
  for n in counts:
   f=indices[offset:offset+n];offset+=n;faces.extend([[f[0],f[i],f[i+1]] for i in range(1,n-1)])
 elif prim.IsA(UsdGeom.Cube):
  size=UsdGeom.Cube(prim).GetSizeAttr().Get()/2;points=[Gf.Vec3f(x*size,y*size,z*size) for x,y,z in [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]]
  faces=[[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]]
 elif prim.IsA(UsdGeom.Cylinder):
  cylinder=UsdGeom.Cylinder(prim);radius=cylinder.GetRadiusAttr().Get();height=cylinder.GetHeightAttr().Get();axis=cylinder.GetAxisAttr().Get();n=48
  points=[]
  for z in (-height/2,height/2):
   for i in range(n):
    x,y=radius*math.cos(2*math.pi*i/n),radius*math.sin(2*math.pi*i/n)
    points.append(Gf.Vec3f(z,x,y) if axis=='X' else Gf.Vec3f(x,z,y) if axis=='Y' else Gf.Vec3f(x,y,z))
  faces=[]
  for i in range(n):
   j=(i+1)%n;faces.extend([[i,j,n+j],[i,n+j,n+i]])
  faces.extend([[0,i+1,i] for i in range(1,n-1)]);faces.extend([[n,n+i,n+i+1] for i in range(1,n-1)])
 elif prim.IsA(UsdGeom.Gprim):raise ValueError('当前查看器尚不支持真实几何类型 '+prim.GetTypeName()+'；未显示不完整替代物体')
 else:continue
 # Huge ground planes overwhelm inspection framing; floor is disclosed separately.
 if str(prim.GetPath())=='/World/floor':continue
 count+=len(faces)
 if count>1200000:raise ValueError('静态查看超过120万三角面限制，请选中单个物体')
 transform=cache.GetLocalToWorldTransform(prim);vertices=[list(transform.Transform(Gf.Vec3d(*v))) for v in points]
 color=UsdGeom.Gprim(prim).GetDisplayColorAttr().Get();rgba=list(color[0])+[1] if color else [.55,.59,.61,1]
 meshes.append({'link':'root','name':str(prim.GetPath()),'origin':{'xyz':[0,0,0],'rpy':[0,0,0]},'scale':[1,1,1],'vertices':vertices,'faces':faces,'color':rgba})
if not meshes:raise ValueError('USD没有当前查看器支持的可见Mesh/Cube，未用替代形状')
hashes={str(Path(layer.realPath).resolve()):hashlib.sha256(Path(layer.realPath).read_bytes()).hexdigest() for layer in stage.GetUsedLayers() if layer.realPath and Path(layer.realPath).is_file()}
Path(a.out).write_text(json.dumps({'meshes':meshes,'joints':[],'triangles':count,'source_hashes':hashes}))
