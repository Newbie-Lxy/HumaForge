"""CPU USD postprocessing/audit of retained native Dex1 importer output.

Preserves failed conversion output; output copy has explicit native pad friction.
PhysX cannot reproduce MuJoCo solimp/solref/contact dimensions exactly.
"""
import json,shutil,sys
from pathlib import Path
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Gf
from autobench.runtime.g1_dex1 import sha,FINGERS,CLOSED,OPEN

def audit_fixture(source,out,prepared):
 source=Path(source);out=Path(out);prepared=Path(prepared)
 if out.exists():raise FileExistsError(out)
 shutil.copytree(source,out)
 stage=Usd.Stage.Open(str(out/'fixture.usd'));default=stage.GetDefaultPrim();root=str(default.GetPath())
 world=stage.GetPrimAtPath(root+'/worldBody')
 if world.IsValid():world.RemoveAPI(UsdPhysics.ArticulationRootAPI);world.SetActive(False)
 for p in list(stage.Traverse()):
  if p.IsInstance():p.SetInstanceable(False)
 material=UsdShade.Material.Define(stage,root+'/Looks/native_pad_physics')
 api=UsdPhysics.MaterialAPI.Apply(material.GetPrim());api.CreateStaticFrictionAttr(1.5);api.CreateDynamicFrictionAttr(1.5);api.CreateRestitutionAttr(0.)
 bodies={};joints={};colliders=[];pads={};errors=[]
 for p in stage.Traverse():
  if p.HasAPI(UsdPhysics.RigidBodyAPI):bodies[p.GetName()]={'path':str(p.GetPath()),'mass_kg':UsdPhysics.MassAPI(p).GetMassAttr().Get()}
  if p.IsA(UsdPhysics.PrismaticJoint):
   drive=UsdPhysics.DriveAPI.Apply(p,'linear')
   is_lift=p.GetName()=='fixture_lift'
   drive.CreateTypeAttr('force');drive.CreateStiffnessAttr(1000. if is_lift else 2000.);drive.CreateDampingAttr(50. if is_lift else 30.);drive.CreateMaxForceAttr(1000. if is_lift else 20.)
   j=UsdPhysics.PrismaticJoint(p);joints[p.GetName()]={'lower':j.GetLowerLimitAttr().Get(),'upper':j.GetUpperLimitAttr().Get(),'type':'slide'}
  if p.HasAPI(UsdPhysics.CollisionAPI):
   colliders.append(str(p.GetPath()))
   if p.GetName().startswith('right_dex1_pad_'):
    UsdShade.MaterialBindingAPI.Apply(p).Bind(material,materialPurpose='physics')
    parent=p.GetParent();scale=parent.GetAttribute('xformOp:scale').Get();xyz=parent.GetAttribute('xformOp:translate').Get()
    pads[p.GetName()]={'path':str(p.GetPath()),'half_size_m':list(scale),'local_xyz_m':list(xyz),'static_friction':1.5,'dynamic_friction':1.5}
    if any(abs(a-b)>1e-6 for a,b in zip(scale,[.033,.0015,.013])):errors.append('Pad shape differs from native XML')
 for i in (1,2):
  name=f'right_dex1_finger_link_{i}'
  if name not in bodies or abs(bodies[name]['mass_kg']-.086783)>1e-6:errors.append('Native finger inertia mass mismatch')
  if f'right_dex1_pad_{i}' not in pads:errors.append('Missing native box pad')
 for name in FINGERS[2:]:
  j=joints.get(name,{})
  if abs(j.get('lower',99)-CLOSED)>1e-6 or abs(j.get('upper',99)-OPEN)>1e-6:errors.append('Slide range mismatch')
 if set(joints)!={'fixture_lift',*FINGERS[2:]}:errors.append('Unexpected fixture joint set')
 stage.GetRootLayer().Save()
 result={'status':'fixture_mapping_checked' if not errors else 'failed','errors':errors,'usd_sha256':sha(out/'fixture.usd'),
  'body_paths':{k:v['path'] for k,v in bodies.items()},'bodies':bodies,'joints':joints,'pads':pads,'colliders':colliders,
  'source_failed_report_sha256':sha(source/'fixture_conversion.json'),'source_fixture_xml_sha256':sha(prepared/'dex1_fixture.xml'),
  'source_spec_sha256':sha(prepared/'fixture_spec.json'),'audit_source_sha256':sha(__file__),
  'changes':['deactivate empty importer worldBody','expand collision/visual instances for complete audit','bind native pad Coulomb friction 1.5 explicitly','restore linear DriveAPI required for implicit position actuators; preserve source kp,kd,effort'],
  'physics_differences':['PhysX contact solver differs from native MuJoCo solimp/solref','MuJoCo torsional/rolling friction not asserted equivalent'],
  'physical_acceptance':False,'simulation_steps':0}
 (out/'fixture_conversion.json').write_text(json.dumps(result,indent=2))
 if errors:raise ValueError(str(errors))
 return result

if __name__=='__main__':
 print(json.dumps(audit_fixture(*sys.argv[1:])))
