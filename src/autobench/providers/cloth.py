"""Deterministic, metre-scale cloth AssetBundle builder, independent of Isaac imports."""
from pathlib import Path
import hashlib,json,time,subprocess,shutil,os
import numpy as np

VERSION='cloth.v2'
PRESETS={
 'cotton':dict(areal_density_kg_m2=.25,stretch=1000.,bend=.1,damping=.1,friction=.5),
 'terry':dict(areal_density_kg_m2=.45,stretch=1500.,bend=.2,damping=.15,friction=.7),
 'linen':dict(areal_density_kg_m2=.18,stretch=1800.,bend=.15,damping=.1,friction=.45)}
def digest(x):return hashlib.sha256(json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def write(p,x):Path(p).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def topology(v,f):
 if v.ndim!=2 or v.shape[1]!=3 or f.ndim!=2 or f.shape[1]!=3 or not np.isfinite(v).all():raise ValueError('invalid geometry arrays')
 if f.min()<0 or f.max()>=len(v):raise ValueError('face index out of range')
 tri=v[f];areas=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)/2
 if np.any(areas<1e-12):raise ValueError('degenerate triangles')
 edges=np.sort(np.concatenate([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]]),axis=1)
 edges,counts=np.unique(edges,axis=0,return_counts=True)
 if counts.max()>2:raise ValueError('nonmanifold edge')
 parent=list(range(len(v)))
 def root(i):
  while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
  return i
 for i,j in edges:parent[root(int(i))]=root(int(j))
 boundary=edges[counts==1];adj={}
 for i,j in boundary:adj.setdefault(int(i),[]).append(int(j));adj.setdefault(int(j),[]).append(int(i))
 loops=[];seen=set()
 for i in adj:
  if i in seen:continue
  stack=[i];loop=[]
  while stack:
   j=stack.pop()
   if j in seen:continue
   seen.add(j);loop.append(j);stack.extend(adj[j])
  loops.append(loop)
 return areas,{'vertices':len(v),'triangles':len(f),'components':len({root(i) for i in range(len(v))}),'boundary_loops':loops,'boundary_edges':len(boundary),'nonmanifold_edges':0,'area_m2':float(areas.sum()),'dimensions_m':np.ptp(v,axis=0).tolist()}
def rectangle(spec):
 length=float(spec['length_m']);width=float(spec['width_m']);spacing=float(spec.get('spacing_m',.025))
 if not (.05<=length<=3 and .05<=width<=3 and .008<=spacing<=.1):raise ValueError('dimensions/spacing outside supported range')
 nx=int(np.ceil(length/spacing));ny=int(np.ceil(width/spacing))
 u,v=np.meshgrid(np.linspace(0,1,nx+1),np.linspace(0,1,ny+1));uv=np.column_stack([u.ravel(),v.ravel()])
 pts=np.column_stack([(uv[:,0]-.5)*length,(uv[:,1]-.5)*width,np.zeros(len(uv))]);faces=[]
 for j in range(ny):
  for i in range(nx):
   k=j*(nx+1)+i;faces.extend([[k,k+1,k+nx+2],[k,k+nx+2,k+nx+1]])
 return pts,np.asarray(faces),uv,{'corners':[0,nx,ny*(nx+1),len(uv)-1],'manipulation_region':'all surface vertices'}
def usd_mesh(path,v,f,uv,color):
 # Plain USDA keeps the CPU builder independent of Kit and pxr.
 def vecs(a):return ', '.join('('+', '.join(format(float(x),'.9g') for x in row)+')' for row in a)
 path.write_text('#usda 1.0\n(defaultPrim = "Cloth"\nmetersPerUnit = 1\nupAxis = "Z")\ndef Mesh "Cloth" {\n'
  +'point3f[] points = ['+vecs(v)+']\nint[] faceVertexCounts = ['+', '.join(['3']*len(f))+']\n'
  +'int[] faceVertexIndices = ['+', '.join(map(str,f.ravel()))+']\nbool doubleSided = true\nuniform token subdivisionScheme = "none"\n'
  +'color3f[] primvars:displayColor = ['+vecs([color])+']\ntexCoord2f[] primvars:st = ['+vecs(uv)+'] (interpolation = "vertex")\n}\n')
def _build_legacy(spec,cache,*,garment_python=None,garment_root=None):
 spec=json.loads(json.dumps(spec));backend=spec.get('backend','parametric');category=spec['category']
 allowed={'backend','category','name','length_m','width_m','spacing_m','material','physics','mass_kg','color','initial_state','outline','seed','self_collision','design','mesh_path','unit_scale_m','source_url','source_version','source_license','offline_prepare'}
 if set(spec)-allowed:raise ValueError('unknown cloth parameters: '+str(set(spec)-allowed))
 if backend=='garmentcode' and category not in ('shirt','skirt'):raise ValueError('GarmentCode entry currently covers Shirt and Skirt2')
 if backend not in ('parametric','garmentcode','import'):raise ValueError('unsupported backend (future model backend is not implemented)')
 if backend=='parametric' and category not in ('towel','tablecloth','sheet','blanket'):raise ValueError('parametric backend covers rectangular towels, tablecloths, sheets and single-layer blankets; not filled quilts')
 if spec.get('outline','rectangle')!='rectangle':raise ValueError('only rectangular outline currently supported')
 defaults={**PRESETS[spec.get('material','cotton')],'rest_offset_m':.003,'contact_offset_m':.006,'solver_iterations':16,'particle_rest_offset_m':float(spec.get('spacing_m',.025))*.5}
 if set(spec.get('physics',{}))-set(defaults):raise ValueError('unsupported physics parameter')
 physics={**defaults,**spec.get('physics',{}),'self_collision':bool(spec.get('self_collision',True))}
 if any(not np.isfinite(v) or v<=0 for k,v in physics.items() if k!='self_collision'):raise ValueError('physics parameters must be finite and positive')
 if physics['contact_offset_m']<=physics['rest_offset_m']:raise ValueError('contact offset must exceed rest offset')
 color=np.asarray(spec.get('color',[.12,.42,.65]))
 if color.shape!=(3,) or not np.isfinite(color).all() or np.any((color<0)|(color>1)):raise ValueError('color must be RGB in [0,1]')
 source={'url':None,'version':VERSION,'license':'project-generated geometry'}
 if backend=='garmentcode':
  garment_root=Path(garment_root).resolve();source={'url':'https://github.com/maria-korosteleva/GarmentCode','version':(garment_root/'SOURCE_REVISION').read_text().strip() if (garment_root/'SOURCE_REVISION').exists() else subprocess.check_output(['git','-C',str(garment_root),'rev-parse','HEAD'],text=True).strip(),'license':'MIT (GarmentCode/LICENSE); body measurement inputs from same repository'}
 if backend=='import':
  source={'url':spec['source_url'],'version':spec.get('source_version'),'license':spec['source_license'],'sha256':sha(spec['mesh_path'])}
 builder_files=[Path(__file__),Path(__file__).resolve().parents[3]/'scripts/garmentcode_build.py',Path(__file__).resolve().parents[3]/'scripts/garmentcode_offline.py']
 builder_hash=digest({p.name:sha(p) for p in builder_files})
 key=digest({'spec':spec,'physics':physics,'source':source,'builder':VERSION,'implementation':builder_hash});out=Path(cache)/key[:20]
 if (out/'manifest.json').exists():
  m=json.loads((out/'manifest.json').read_text())
  for file,h in m['file_hashes'].items():
   if sha(out/file)!=h:raise ValueError('cached dependency changed: '+file)
  return out
 out.mkdir(parents=True,exist_ok=True);start=time.monotonic();write(out/'spec.json',spec)
 if backend=='parametric':v,f,uv,semantic=rectangle(spec)
 elif backend=='garmentcode':
  command=[str(garment_python),str(Path(__file__).resolve().parents[3]/'scripts/garmentcode_build.py'),'--source',str(garment_root),'--spec',str((out/'spec.json').resolve()),'--out',str(out.resolve())]
  with (out/'generation.log').open('w') as log:subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,check=True,cwd=garment_root,env={**os.environ,'PYTHONHASHSEED':str(int(spec.get('seed',0))%4294967296)})
  data=np.load(out/'garment.npz');v=data['vertices'];f=data['faces'];uv=data['uv'];semantic=json.loads((out/'garment_semantics.json').read_text())
 else:
  # OBJ exchange only: requires triangulated faces. No silent polygon fan or welding.
  verts=[];faces=[]
  for line in Path(spec['mesh_path']).read_text().splitlines():
   fields=line.split()
   if not fields:continue
   if fields[0]=='v':verts.append([float(x) for x in fields[1:4]])
   if fields[0]=='f':
    if len(fields)!=4:raise ValueError('import requires triangular OBJ')
    faces.append([int(x.split('/')[0])-1 for x in fields[1:]])
  v=np.asarray(verts)*float(spec['unit_scale_m']);f=np.asarray(faces);uv=np.zeros((len(v),2));semantic={'imported':True};shutil.copyfile(spec['mesh_path'],out/'source.obj')
 areas,top=topology(v,f)
 if backend=='garmentcode':
  areas=np.load(out/'pattern_metric.npz')['rest_areas']
  top['embedded_box_area_m2']=top['area_m2'];top['area_m2']=float(areas.sum())
 if top['components']!=1:raise ValueError('cloth must be connected')
 mass=float(spec.get('mass_kg',areas.sum()*physics['areal_density_kg_m2']));physics['mass_kg']=mass;physics['effective_areal_density_kg_m2']=mass/areas.sum()
 if mass<=0 or not np.isfinite(mass):raise ValueError('invalid mass')
 initial=np.load(out/'prepared_initial.npy') if (out/'prepared_initial.npy').exists() else v.copy()
 placement=spec.get('initial_state',{'mode':'rest'})
 if placement['mode']=='fold':
  # A bend of the rest surface, not a redefinition of spring natural lengths.
  x=v[:,0];mask=x>0;initial[mask,0]=-x[mask];initial[mask,2]+=.012
 elif placement['mode']!='rest':raise ValueError('unsupported initial state')
 np.savez(out/'mesh.npz',rest=v,initial=initial,faces=f,uv=uv,rest_areas=areas)
 color=spec.get('color',[.12,.42,.65]);usd_mesh(out/'visual.usda',v,f,uv,color)
 semantic['boundary_loops']=top['boundary_loops'];write(out/'semantics.json',semantic);write(out/'physics.json',physics)
 write(out/'appearance.json',{'color':color,'texture':None,'uv':'vertex','dynamics_separate':True})
 m={'schema':VERSION,'asset_kind':'cloth','provider':backend,'name':spec.get('name',category),'category':category,'content_hash':key,'parameters':spec,'seed':spec.get('seed',0),'source':source,'units':'m','up_axis':'Z','dimensions_m':top['dimensions_m'],'topology':top,'physics':physics,'material_provenance':'engineering estimates, not measured or resolution-calibrated fabric constants','runtime_asset':{'format':'native_cloth','manifest':'manifest.json','mesh':'mesh.npz','usd':'visual.usda','motion':'deformable'},'mesh_correspondence':'identity: rest/initial/render/physics share vertex and triangle indices','rest_model':'explicit rest edge/bending chord lengths from rest mesh; initial fold never changes constraints','semantic_regions':'semantics.json','validated_capabilities':['deterministic_geometry','connected_manifold_edges'],'validation':{'self_intersections':'not yet checked','normals':'triangle winding; double sided rendering'},'generation_seconds':time.monotonic()-start,'licenses':{'builder':'project code','geometry':source['license'],'model':'none','warp':'not used: upstream BoxMesh stitches without offline simulation'}}
 m['file_hashes']={str(p.relative_to(out)):sha(p) for p in out.rglob('*') if p.is_file() and p.name!='manifest.json'};write(out/'manifest.json',m)
 m['builder_source_hash']=builder_hash
 m['physics']['spring_model']='triangle-edge distance springs and opposite-vertex bending chords; shear stiffness is not an independently controlled parameter'
 if backend=='garmentcode':m['rest_model']='2D panel rest areas and original seam edge rest lengths in pattern_metric.npz; 3D rest array is upstream BoxMesh embedding, not intrinsic natural lengths. Bending chords use unfolded adjacent triangle metric.'
 if (out/'prepared_initial.npy').exists():
  m['initial_state_preparation']='Official GarmentCode Cloth + isolated CPU Warp fork body draping, 600 frames; body and offline attachments removed in Isaac'
  m['licenses']['warp']='NVIDIA Source Code License for Warp, fork 63baf6855efdd89b2834b74640f84b3bb0d86b50'
  m['validation']['self_intersections']='upstream offline final count 0; independent triangle audit separate'
 write(out/'manifest.json',m)
 return out

def build(spec,cache,*,garment_python=None,garment_root=None):
 """Default to native surface; legacy springs require an explicit engine choice."""
 request=json.loads(json.dumps(spec))
 geometry=dict(request)
 engine=geometry.pop('physics_engine','native_surface')
 material=geometry.pop('surface_material',None)
 appearance=geometry.pop('appearance',None)
 refinement=geometry.pop('refinement',0)
 profile=geometry.pop('fabric_profile',None)
 if engine=='particle_cloth_legacy':
  return _build_legacy(geometry,cache,garment_python=garment_python,garment_root=garment_root)
 if engine!='native_surface':raise ValueError('Unknown cloth physics engine')
 if geometry.get('physics'):raise ValueError('Legacy spring/particle fields require physics_engine=particle_cloth_legacy; use surface_material for native surfaces')
 # Reuse verified geometry rather than regenerating cached GarmentCode patterns.
 source=None
 for candidate in sorted(Path(cache).glob('*/manifest.json')):
  old=json.loads(candidate.read_text())
  if old.get('schema')=='cloth.v2' and old.get('parameters')==geometry:
   if all((candidate.parent/f).is_file() and sha(candidate.parent/f)==h for f,h in old['file_hashes'].items()):
    source=candidate.parent;break
 if source is None:source=_build_legacy(geometry,cache,garment_python=garment_python,garment_root=garment_root)
 from .native_soft import surface_bundle
 if appearance is None and geometry.get('material','cotton')=='cotton' and geometry.get('backend','parametric')!='import':
  appearance='cotton_jersey'
 if appearance:
  if appearance!='cotton_jersey':raise ValueError('Unknown scanned fabric preset')
  appearance=Path(__file__).resolve().parents[3]/'assets/materials'/appearance
  if not (appearance/'provenance.json').is_file():raise ValueError('Scanned fabric package is missing; restore assets/materials/cotton_jersey')
 destination=Path(cache).with_name('native_surface_assets') if Path(cache).name=='cloth_assets' else Path(cache)/'native_surface'
 return surface_bundle(source,destination,material=material,request=request,appearance=appearance,
                       refinement=refinement,tint=geometry.get('color'),fabric_profile=profile)
