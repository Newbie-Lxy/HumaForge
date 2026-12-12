"""Physical endpoint connections and measured-pose cable visualization."""
from pathlib import Path
import json,numpy as np

def endpoint_factory(meta):
 def spawn(path,cfg,translation=None,orientation=None):
  from pxr import UsdPhysics,UsdGeom,Gf
  from isaacsim.core.utils.stage import get_current_stage
  # This diagnostic scene has exactly one environment; custom joint spawns
  # do not use Isaac's regex-aware clone decorator.
  path=path.replace('env_.*','env_0')
  stage=get_current_stage();env=path.rsplit('/',1)[0]
  parent=UsdGeom.Xform.Define(stage,path)
  parent.AddTranslateOp().Set(Gf.Vec3d(0));parent.AddOrientOp().Set(Gf.Quatf(1));parent.AddScaleOp().Set(Gf.Vec3f(1))
  joint=UsdPhysics.SphericalJoint.Define(stage,path+'/joint')
  joint.CreateBody0Rel().SetTargets([env+'/'+meta['name']+'/'+meta['bodies']['section_89']])
  joint.CreateBody1Rel().SetTargets([env+'/'+meta['plug_name']])
  joint.CreateLocalPos0Attr(Gf.Vec3f(*meta['cord_end_local']));joint.CreateLocalPos1Attr(Gf.Vec3f(*meta['plug_entry_local']))
  joint.CreateLocalRot0Attr(Gf.Quatf(1));joint.CreateLocalRot1Attr(Gf.Quatf(1));joint.CreateExcludeFromArticulationAttr(True);joint.CreateCollisionEnabledAttr(True)
  return parent.GetPrim()
 return spawn

class Cords:
 def __init__(self,env,assets,mode="implicit",damping=.00002):
  self.damping=damping;self.mode=mode;self.steps=0;self.max_torque=0.;self.max_dissipation_residual=0.;self.env=env;self.meta=json.loads((assets/'p01_cords.json').read_text());self.items=[]
  for asset,m in self.meta.items():
   ob=env.scene[m['name']];assert len(ob.joint_names)==89 and len(ob.body_names)==90
   assert set(ob.joint_names)==set(m['joints'])
   import torch
   ob.set_joint_position_target(torch.zeros_like(ob.data.joint_pos));ob.set_joint_velocity_target(torch.zeros_like(ob.data.joint_vel))
   actual_k=ob.root_physx_view.get_dof_stiffnesses().cpu().numpy();actual_d=ob.root_physx_view.get_dof_dampings().cpu().numpy()
   assert np.allclose(actual_k,.005 if mode=='implicit' else 0.) and np.allclose(actual_d,self.damping if mode=='implicit' else 0.),(actual_k,actual_d)
   print('CORD_DRIVE_READBACK',m['name'],ob.root_physx_view.get_dof_max_forces().cpu().tolist(),flush=True)
   self.items.append(dict(meta=m,ob=ob,indices=[ob.body_names.index('section_'+str(i).zfill(2))for i in range(90)],endpoint_errors=[],k=actual_k.tolist(),d=actual_d.tolist()))
 def step(self):
  if self.mode!='explicit':return
  import torch
  for item in self.items:
   view=item['ob'].root_physx_view;q=view.get_dof_positions();v=view.get_dof_velocities()
   force=-.005*q-self.damping*v
   # Same native SI law, finite original effort limit. No position/velocity writes.
   assert bool(torch.isfinite(force).all())
   residual=(force*v+.005*q*v).sum().item();self.max_dissipation_residual=max(self.max_dissipation_residual,residual)
   self.max_torque=max(self.max_torque,float(force.abs().max()))
   view.set_dof_actuation_forces(force.clamp(-.02,.02),torch.tensor([0],dtype=torch.int32,device=q.device))
  self.steps+=1
 def sample(self):
  from native_assembly_math import R
  for item in self.items:
   m=item['meta'];ob=item['ob'];s=ob.data.body_state_w[0,item['indices']].cpu().numpy();plug=self.env.scene[m['plug_name']].data.root_state_w[0].cpu().numpy()
   p=s[-1,:3]+R(s[-1,3:7])@m['cord_end_local'];e=plug[:3]+R(plug[3:7])@m['plug_entry_local'];item['endpoint_errors'].append(float(np.linalg.norm(p-e)))
 def prepare_render(self):
  from pxr import UsdGeom,UsdShade,Sdf,Gf,Vt
  from native_assembly_math import R
  stage=self.env.sim.stage
  for item in self.items:
   m=item['meta'];ob=item['ob'];s=ob.data.body_state_w[0,item['indices']].cpu().numpy();points=[]
   # Linear centerline is an actual link-origin/axis measurement, no curve fit
   # and no physical state writes. Its sheath spans sub-mm capsule end gaps.
   points.append(s[0,:3])
   for i,row in enumerate(s):
    points.append(row[:3]+R(row[3:7])@np.array([0,0,.010]))
    tip=row[:3]+R(row[3:7])@np.array([0,0,.020]);points.append((tip+s[i+1,:3])/2 if i<89 else tip)
   base='/World/envs/env_0/'+m['name']
   for pr in stage.Traverse():
    if str(pr.GetPath()).startswith(base+'/') and pr.IsA(UsdGeom.Gprim) and not pr.HasAPI(__import__('pxr.UsdPhysics',fromlist=['CollisionAPI']).CollisionAPI):UsdGeom.Imageable(pr).CreatePurposeAttr('guide')
   curve=UsdGeom.BasisCurves.Define(stage,'/World/'+m['name']+'_measured_sheath');curve.CreateTypeAttr('linear');curve.CreateWrapAttr('nonperiodic');curve.CreateCurveVertexCountsAttr([len(points)]);curve.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(points,dtype=np.float32)));curve.CreateWidthsAttr([.005]);curve.SetWidthsInterpolation('constant')
   mat=UsdShade.Material.Define(stage,str(curve.GetPath())+'/Looks/PVC');sh=UsdShade.Shader.Define(stage,str(mat.GetPath())+'/Surface');sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.018,.021,.020));sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.58);mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(curve.GetPrim()).Bind(mat)
   item['skin_points']=np.array(points).tolist()
 def receipt(self):
  return [dict(name=x['meta']['name'],command_write_stats=x.get('command_write_stats'),engineering_damping_Nms_rad=self.damping,source_law_equivalent=(self.damping==.00002),passive_mode=self.mode,passive_substeps=self.steps,max_requested_torque_Nm=self.max_torque,max_dissipation_residual=self.max_dissipation_residual,max_endpoint_error_m=max(x['endpoint_errors'],default=float('inf')),last_s_max_endpoint_error_m=max(x['endpoint_errors'][-50:],default=float('inf')),actual_stiffness_SI=x['k'],actual_damping_SI=x['d'],operation_state_writes=0,device_endpoint_fixed=True,plug_endpoint='physical spherical joint; free native plug',sheath='Measured settled link centers/axis only, 5mm diameter; intended<=2mm discretization error, visual review required',skin_points=x.get('skin_points',[]))for x in self.items]


def spawn_with_passive_drives(path,cfg,translation=None,orientation=None):
 import isaaclab.sim as sim
 from pxr import Usd,UsdPhysics
 root=sim.spawn_from_usd(path,cfg,translation=translation,orientation=orientation)
 for prim in Usd.PrimRange(root):
  if prim.IsA(UsdPhysics.RevoluteJoint):
   drive=UsdPhysics.DriveAPI.Apply(prim,'angular');drive.CreateTypeAttr('force');drive.CreateStiffnessAttr(0.);drive.CreateDampingAttr(0.);drive.CreateMaxForceAttr(.02)
 return root


def enable_unchanged_passive_targets(cords):
 """Avoid waking passive articulations with identical zero targets every step.
 Uses original Isaac writer whenever commands OR finite external wrench change.
 Physics contacts and native sleeping/waking remain entirely engine-owned.
 """
 import torch
 assert cords.mode=='implicit'
 for item in cords.items:
  ob=item['ob'];original=ob.write_data_to_sim;cache=[];stats={'sent':0,'unchanged_skipped':0}
  item['command_write_stats']=stats
  def write(ob=ob,original=original,cache=cache,stats=stats):
   targets=(ob.data.joint_pos_target,ob.data.joint_vel_target,ob.data.joint_effort_target)
   external=ob._instantaneous_wrench_composer.active or ob._permanent_wrench_composer.active
   if not external and cache and all(torch.equal(a,b) for a,b in zip(targets,cache)):
    stats['unchanged_skipped']+=1;return
   original();cache[:]=[t.clone() for t in targets];stats['sent']+=1
  ob.write_data_to_sim=write


def spawn_with_mesh_inertia(path,cfg,translation=None,orientation=None):
 from pxr import Usd,UsdPhysics,Gf
 root=spawn_with_passive_drives(path,cfg,translation=translation,orientation=orientation)
 audit=json.loads((Path(__file__).parent/'assets/p01_exact_mesh_inertia_audit.json').read_text())
 I=np.asarray(audit['actual_mesh_inertia']);assert np.max(np.abs(I-np.diag(np.diag(I))))<1e-20
 count=0
 for prim in Usd.PrimRange(root):
  if prim.HasAPI(UsdPhysics.RigidBodyAPI):
   mass=UsdPhysics.MassAPI(prim);assert abs(mass.GetMassAttr().Get()-.0012)<1e-9
   mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float,np.diag(I))));mass.CreatePrincipalAxesAttr(Gf.Quatf(1));count+=1
 assert count==90
 return root
