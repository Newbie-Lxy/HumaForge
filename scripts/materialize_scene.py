"""USD composition adapter for already-bound native assets; no layout algorithm."""
import argparse,json
from pathlib import Path
from pxr import Usd,UsdGeom,UsdPhysics,Gf,Sdf
p=argparse.ArgumentParser();p.add_argument('--spec',required=True);p.add_argument('--out',required=True);a=p.parse_args()
spec=json.loads(Path(a.spec).read_text());out=Path(a.out).resolve()
if out.exists():raise FileExistsError(out)
s=Usd.Stage.CreateNew(str(out));UsdGeom.SetStageMetersPerUnit(s,1);UsdGeom.SetStageUpAxis(s,'Z')
root=UsdGeom.Xform.Define(s,'/World');s.SetDefaultPrim(root.GetPrim())
for e in spec['entities']:
 path='/World/'+e['id'];kind=e['kind']
 if kind=='ground':
  mesh=UsdGeom.Mesh.Define(s,path);mesh.CreatePointsAttr([(-10,-10,0),(10,-10,0),(10,10,0),(-10,10,0)]);mesh.CreateFaceVertexCountsAttr([4]);mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);prim=mesh.GetPrim();UsdPhysics.CollisionAPI.Apply(prim)
 elif kind in ('static_box','rigid_box'):
  shape=UsdGeom.Cube.Define(s,path);shape.CreateSizeAttr(1);prim=shape.GetPrim();UsdPhysics.CollisionAPI.Apply(prim)
 else:
  prim=s.DefinePrim(path,'Xform')
  source=Usd.Stage.Open(e['usd_path'])
  if not source:raise ValueError('Cannot open asset: '+e['usd_path'])
  frame=UsdGeom.Xform.Define(s,path+'/AssetFrame')
  if UsdGeom.GetStageUpAxis(source)=='Y':frame.AddRotateXOp().Set(90.)
  frame.AddScaleOp(opSuffix='units').Set(Gf.Vec3f(UsdGeom.GetStageMetersPerUnit(source)))
  # Preserve authored source-root transforms under the placement frame.
  payload=s.DefinePrim(path+'/AssetFrame/Asset','Xform')
  payload.GetReferences().AddReference(e['usd_path'])
 x=UsdGeom.Xformable(prim);x.ClearXformOpOrder();x.AddTranslateOp().Set(Gf.Vec3d(*e['pose']['xyz']))
 q=e['pose']['quaternion_wxyz'];x.AddOrientOp().Set(Gf.Quatf(q[0],Gf.Vec3f(*q[1:])))
 if kind in ('static_box','rigid_box'):x.AddScaleOp().Set(Gf.Vec3f(*e['size_m']))
 if kind in ('rigid_box','usd_rigid'):
  bodies=[p for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
  body=bodies[0] if len(bodies)==1 else prim
  UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(e.get('motion')=='fixed')
  if 'sleep_threshold' in e:
   body.AddAppliedSchema('PhysxRigidBodyAPI')
   body.CreateAttribute('physxRigidBody:sleepThreshold',Sdf.ValueTypeNames.Float).Set(e['sleep_threshold'])
s.GetRootLayer().Save()
print(json.dumps({'scene_usd':str(out),'entities':[e['id'] for e in spec['entities']],'scope':'Actual composed scene, no physics step or robot success'}))
