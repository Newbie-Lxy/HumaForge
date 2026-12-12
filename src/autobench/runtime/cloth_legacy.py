"""Isaac Sim 5.1 / PhysX 107.3 GPU particle cloth. Import after AppLauncher.

USD geometry is not a live state source with GPU readback suppressed. A separate
identity-mapped visual mesh is updated from the same tensor used by evaluation.
All transforms are baked once to world metres; mesh prim transforms stay identity.
"""
from pathlib import Path
import json
import numpy as np

def springs(rest,faces,physics,metric=None):
 adjacent={}
 for tri in faces:
  for i,j,k in ((tri[0],tri[1],tri[2]),(tri[1],tri[2],tri[0]),(tri[2],tri[0],tri[1])):
   adjacent.setdefault(tuple(sorted((int(i),int(j)))),[]).append(int(k))
 edges=list(adjacent);stiff=[physics['stretch']]*len(edges)
 def length(i,j):return metric[tuple(sorted((i,j)))] if metric else float(np.linalg.norm(rest[i]-rest[j]))
 lengths=[length(i,j) for i,j in edges]
 for (i,j),opposite in adjacent.items():
  if len(opposite)==2 and opposite[0]!=opposite[1]:
   a,b=opposite;edges.append((a,b));stiff.append(physics['bend'])
   if metric:
    L=length(i,j);x=(length(i,a)**2+L**2-length(j,a)**2)/(2*L);y=(length(i,b)**2+L**2-length(j,b)**2)/(2*L)
    h=np.sqrt(max(0.,length(i,a)**2-x*x));k=np.sqrt(max(0.,length(i,b)**2-y*y));lengths.append(float(np.hypot(x-y,h+k)))
   else:lengths.append(float(np.linalg.norm(rest[a]-rest[b])))
 return np.asarray(edges,dtype=np.int32),np.asarray(stiff),np.asarray(lengths)

class ClothAdapter:
 def __init__(self,simulation,asset,path='/World/Cloth',position=(0,0,1),rotation=None):
  import torch
  from pxr import UsdGeom,UsdPhysics,Vt,PhysxSchema
  from omni.physx.scripts import particleUtils,physicsUtils
  self.sim=simulation;self.stage=simulation.stage;self.path=path;self.asset=Path(asset);self.device=simulation.device
  self.manifest=json.loads((self.asset/'manifest.json').read_text());self.physics=self.manifest['physics']
  data=np.load(self.asset/'mesh.npz');self.rest=data['rest'];self.faces=data['faces'];self.areas=data['rest_areas']
  R=np.eye(3) if rotation is None else np.asarray(rotation);self.initial=(data['initial']@R.T+position).astype(np.float32)
  p=self.physics;system_path=path+'System'
  self.system=particleUtils.add_physx_particle_system(self.stage,system_path,simulation_owner=simulation.get_physics_context().prim_path,contact_offset=p['contact_offset_m'],rest_offset=p['rest_offset_m'],particle_contact_offset=max(p['contact_offset_m'],1.1*p.get('particle_rest_offset_m',p['rest_offset_m'])),solid_rest_offset=p.get('particle_rest_offset_m',p['rest_offset_m']),solver_position_iterations=p['solver_iterations'],non_particle_collision_enabled=True,global_self_collision_enabled=p['self_collision'],enable_ccd=True)
  particleUtils.add_pbd_particle_material(self.stage,path+'Material',friction=p['friction'],damping=.05)
  physicsUtils.add_physics_material_to_prim(self.stage,self.system.GetPrim(),path+'Material')
  metric=None
  if (self.asset/'pattern_metric.npz').exists():
   intrinsic=np.load(self.asset/'pattern_metric.npz');metric={tuple(e):float(l) for e,l in zip(intrinsic['edges'],intrinsic['lengths'])}
  edges,stiff,lengths=springs(self.rest,self.faces,p,metric)
  particleUtils.add_physx_particle_cloth_with_constraints(self.stage,path,system_path,Vt.Vec3fArray.FromNumpy(self.initial),[],Vt.Vec3fArray.FromNumpy(self.rest.astype(np.float32)),Vt.Vec3fArray.FromNumpy(np.zeros_like(self.initial)),self.faces.ravel().tolist(),edges.tolist(),stiff.tolist(),[p['damping']]*len(edges),lengths.tolist(),self_collision=p['self_collision'],self_collision_filter=True)
  self.mesh=UsdGeom.Mesh.Get(self.stage,path);self.mesh.CreateVisibilityAttr('invisible');self.mesh.CreateSubdivisionSchemeAttr('none')
  UsdPhysics.MassAPI.Apply(self.mesh.GetPrim()).CreateMassAttr(p['mass_kg'])
  self.visual=UsdGeom.Mesh.Define(self.stage,path+'Visual');self.visual.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(self.initial));self.visual.CreateFaceVertexIndicesAttr(self.faces.ravel().tolist());self.visual.CreateFaceVertexCountsAttr([3]*len(self.faces));self.visual.CreateDoubleSidedAttr(True);self.visual.CreateSubdivisionSchemeAttr('none')
  self.visual.CreateDisplayColorAttr([tuple(self.manifest['parameters'].get('color',[.12,.42,.65]))])
  from pxr import Sdf
  UsdGeom.PrimvarsAPI(self.visual).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex).Set(data['uv'].tolist())
  self.edges=edges;self.lengths=lengths;self.view=None
 def initialize(self):
  import omni.physics.tensors as tensors
  self.tensor_sim=tensors.create_simulation_view('torch');self.tensor_sim.set_subspace_roots('/')
  self.view=self.tensor_sim.create_particle_cloth_view(self.path)
  if self.view.count!=1 or self.view.max_particles_per_cloth!=len(self.rest):raise RuntimeError('cloth tensor topology mismatch')
  self.default_masses=self.view.get_masses().clone()
 def attachments(self):
  # Query actual stage attachment APIs rather than returning a guessed release flag.
  found=[]
  for prim in self.stage.Traverse():
   if 'Attachment' in prim.GetTypeName() or any('Attachment' in s for s in prim.GetAppliedSchemas()):
    enabled=[attr for attr in prim.GetAttributes() if attr.GetName().split(':')[-1]=='attachmentEnabled']
    if any(attr.Get() is False for attr in enabled):continue
    if any(self.path in str(t) for rel in prim.GetRelationships() for t in rel.GetTargets()):found.append(str(prim.GetPath()))
  if self.view is not None:
   masses=self.view.get_masses()
   # PhysX reads back a zero-inverse-mass (fixed) particle as +infinity.
   pinned=int(((masses<=0)|masses.isinf()).sum().item())
   if pinned:found.append('pinned_particles:'+str(pinned))
  return found
 def read(self,sync_visual=True):
  from pxr import Vt
  if self.view is None:raise RuntimeError('cloth not initialized')
  xyz=self.view.get_positions().reshape(-1,3).detach().cpu().numpy().copy();vel=self.view.get_velocities().reshape(-1,3).detach().cpu().numpy().copy()
  if xyz.shape!=self.rest.shape or vel.shape!=xyz.shape or not np.isfinite(xyz).all() or not np.isfinite(vel).all():raise RuntimeError('invalid live cloth tensor')
  if sync_visual:self.visual.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(xyz))
  return {'positions':xyz,'velocities':vel,'faces':self.faces,'rest_areas':self.areas,'attachments':self.attachments(),'present':bool(self.stage.GetPrimAtPath(self.path))}
 def set_state(self,positions,velocities=None):
  """Reset/test fixture only, never a robot controller."""
  import torch
  xyz=np.asarray(positions,dtype=np.float32)
  if xyz.shape!=self.initial.shape or not np.isfinite(xyz).all():raise ValueError('invalid reset geometry')
  ids=torch.tensor([0],device=self.device,dtype=torch.int32)
  self.view.set_positions(torch.as_tensor(xyz.reshape(1,-1),device=self.device),ids)
  vel=np.zeros_like(xyz) if velocities is None else np.asarray(velocities,dtype=np.float32)
  if vel.shape!=xyz.shape or not np.isfinite(vel).all():raise ValueError('invalid reset velocity')
  self.view.set_velocities(torch.as_tensor(vel.reshape(1,-1),device=self.device),ids);self.read()
 def reset(self):
  import torch
  for path in self.attachments():
   if path.startswith('/'):self.stage.RemovePrim(path)
  self.view.set_masses(self.default_masses,torch.tensor([0],device=self.device,dtype=torch.int32))
  self.set_state(self.initial)
