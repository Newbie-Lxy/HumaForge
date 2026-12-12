"""Isolated GarmentCode: official Shirt/Skirt2 -> BoxMesh seam collapse."""
import argparse,json,sys,random,subprocess
from pathlib import Path
import numpy as np,yaml
p=argparse.ArgumentParser();p.add_argument('--source',type=Path,required=True);p.add_argument('--spec',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
sys.path.insert(0,str(a.source))
from assets.bodies.body_params import BodyParameters
from assets.garment_programs.bodice import Shirt
from assets.garment_programs.skirt_paneled import Skirt2
from pygarment.meshgen.boxmeshgen import BoxMesh, Edge
# Pinned upstream warning references an unset Edge.name for short pattern edges.
# Supply a diagnostic label; geometry and seam construction remain upstream code.
Edge.name='pattern_edge'
spec=json.loads(a.spec.read_text());random.seed(spec.get('seed',0));np.random.seed(spec.get('seed',0))
design=yaml.safe_load((a.source/'assets/design_params/t-shirt.yaml').read_text())['design']
for dotted,value in spec.get('design',{}).items():
 section,key=dotted.split('.')
 allowed={'shirt.length','shirt.width','shirt.flare','sleeve.length','sleeve.end_width',
          'sleeve.sleeve_angle','collar.width','collar.fc_depth','collar.bc_depth',
          'skirt.length','skirt.rise','skirt.ruffle','skirt.flare'}
 if dotted not in allowed:raise ValueError('unsupported garment parameter '+dotted)
 parameter=design[section][key]
 low,high=parameter['range']
 if not low<=float(value)<=high:raise ValueError('garment parameter outside component range: '+dotted)
 parameter['v']=int(value) if parameter['type']=='int' else float(value)
body=BodyParameters(str(a.source/'assets/bodies/mean_all.yaml'))
component={'shirt':Shirt,'skirt':Skirt2}[spec.get('category','shirt')](body,design)
pattern=component.assembly()
# Upstream Component._get_subcomponents uses set(object), whose order depends
# on memory addresses even with PYTHONHASHSEED. Canonicalize the exchange pattern
# before official BoxMesh seam processing; preserve each stitch's endpoint order.
pattern.pattern['panels']=dict(sorted(pattern.pattern['panels'].items()))
pattern.pattern['stitches']=sorted(pattern.pattern['stitches'],key=lambda x:json.dumps(x,sort_keys=True))
(a.out/'pattern.json').write_text(json.dumps(pattern.spec,indent=2))
(a.out/'design.yaml').write_text(yaml.safe_dump(design));(a.out/'body_measurements.yaml').write_bytes((a.source/'assets/bodies/mean_all.yaml').read_bytes())
box=BoxMesh(str(a.out/'pattern.json'),res=float(spec.get('spacing_m',.025))*100);box.load()
v=np.asarray(box.vertices,dtype=float)*.01;v=v[:,[0,2,1]];v[:,1]*=-1;v-=v.mean(0)
f=np.asarray(box.faces,dtype=int)
# Preserve official panel UV at seams as separate face-varying data; vertex UV
# below is a display fallback. Keep per-panel intrinsic rest metrics as evidence.
uv=np.asarray(box.vertex_texture);ft=np.asarray(box.faces_with_texture)[:,[1,3,5]]
vertex_uv=np.zeros((len(v),2));vertex_uv[f.ravel()]=uv[ft.ravel()];vertex_uv-=vertex_uv.min(0);vertex_uv/=np.maximum(vertex_uv.max(0),1)
np.savez(a.out/'garment.npz',vertices=v,faces=f,uv=vertex_uv,face_uv=uv[ft],orig_lens=np.array(list(box.orig_lens.values()),dtype=object))
metric={}
for face,coords in zip(f,uv[ft]*.01):
 for i,j in ((0,1),(1,2),(2,0)):
  metric.setdefault(tuple(sorted((int(face[i]),int(face[j])))),[]).append(float(np.linalg.norm(coords[i]-coords[j])))
for edge,value in box.orig_lens.items():metric[tuple(sorted(edge))]=[float(value)*.01]
face_uv=uv[ft]*.01
natural_areas=np.abs(np.cross(face_uv[:,1]-face_uv[:,0],face_uv[:,2]-face_uv[:,0]))/2
np.savez(a.out/'pattern_metric.npz',edges=np.array(list(metric)),lengths=np.array([np.mean(x) for x in metric.values()]),rest_areas=natural_areas)
(a.out/'sewing.json').write_text(json.dumps({'stitches':pattern.pattern['stitches'],'original_lengths_cm':{str(k):val for k,val in box.orig_lens.items()},'vertex_panel_mapping':box.stitch_segmentation},indent=2))
(a.out/'garment_semantics.json').write_text(json.dumps({'labels':box.vertex_labels,'seam_count':len(box.stitches),'panels':list(box.panels),'natural_shape_approximation':'Official sewn BoxMesh rest geometry. Seam collapse can strain panel-local rest lengths; original lengths retained in sewing.json. No body drape or Warp simulation claimed.'},indent=2))
print(json.dumps({'vertices':len(v),'faces':len(f),'panels':len(box.panels),'seams':len(box.stitches)}))
if spec.get('offline_prepare',True):
 root=Path(__file__).resolve().parents[1]
 command=[sys.executable,str(root/'scripts/garmentcode_offline.py'),'--asset',str(a.out),'--out',str(a.out/'offline'),'--frames','600']
 subprocess.run(command,check=True)
 prepared=np.load(a.out/'offline/prepared.npz')
 if not np.array_equal(prepared['faces'],f):raise ValueError('offline simulation changed mesh indexing')
 np.save(a.out/'prepared_initial.npy',prepared['positions'])
 report=json.loads((a.out/'offline/result.json').read_text())
 if report['self_intersections_upstream']!=0:raise ValueError('offline garment still self-intersects; inspect offline/result.json')
