"""Freeze cloth assets, seeds and task semantics into a reloadable native Task package."""
import json,shutil,hashlib
from pathlib import Path
import numpy as np
from autobench.providers.cloth import build,write,sha

def verify_package(package):
 package=Path(package);manifest=json.loads((package/'package_manifest.json').read_text())
 for relative,expected in manifest['files'].items():
  if sha(package/relative)!=expected:raise ValueError('package dependency changed: '+relative)
 for name,expected in manifest.get('runtime_source_hashes',{}).items():
  actual=sha(Path(__file__).with_name(name))
  # Exact archived implementation remains the dispatch target for old manifests.
  legacy=Path(__file__).with_name({'cloth.py':'cloth_legacy.py','cloth_task.py':'cloth_task_legacy.py'}.get(name,'__no_archive__'))
  archived=name in ('cloth.py','cloth_task.py') and legacy.exists() and sha(legacy)==expected and read_engine(package)!='native_surface'
  if actual!=expected and not archived:raise ValueError('runtime implementation changed since packaging: '+name)
 for name,expected in manifest.get('provider_source_hashes',{}).items():
  if sha(Path(__file__).parents[1]/'providers'/name)!=expected:
   raise ValueError('provider implementation changed since packaging: '+name)
 return manifest

def read_engine(package):
 return json.loads((Path(package)/'asset/manifest.json').read_text()).get('physics_engine','particle_cloth_legacy')

def build_package(spec,out,cache,**kwargs):
 out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
 asset=build(spec['asset'],cache,**kwargs);shutil.copytree(asset,out/'asset')
 req={'instruction':spec['instruction'],'seeds':spec.get('seeds',[19,41,73]),'basket_size_m':spec.get('basket_size_m',[.65,.5,.35]),'grasp_mechanism':'G1 Dex1 physical contact only; no attachment assistance','policy_status':'not evaluated','evaluation':{'container':{'center':[0,0,0],'interior_min':[-.323,-.248,.027],'interior_max':[.323,.248,.35]},'require_hand_clearance':True,'release_definition':'No enabled USD attachment or zero-inverse-mass pin (mass getter +infinity); cloth separated from actual hand/wrist collision bounds expanded 8mm. Conservative geometric separation, not a contact-force measurement.','area_threshold':.95,'boundary_tolerance_m':.001,'max_speed_m_s':.05,'hold_s':.5,'time_limit_s':30.,'area_method':'exact barycentric clipping of piecewise affine triangles weighted by immutable rest area; no sampling error'}}
 sx,sy,sz=req['basket_size_m'];req['evaluation']['container']['interior_min']=[-sx/2+.002,-sy/2+.002,.027];req['evaluation']['container']['interior_max']=[sx/2-.002,sy/2-.002,sz-.002]
 write(out/'requirements.json',req);write(out/'input.json',spec)
 for seed in req['seeds']:
  rng=np.random.default_rng(seed);yaw=float(rng.uniform(-.15,.15));R=[[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]]
  write(out/f'seed_{seed}.json',{'seed':seed,'position':[-.9+float(rng.uniform(-.03,.03)),float(rng.uniform(-.03,.03)),.9],'rotation':R})
 (out/'Task.py').write_text('''from pathlib import Path
import json
from robolab.core.task.task import Task
from autobench.runtime.cloth_task import factory,task_scene,Terminations
PACKAGE=Path(__file__).resolve().parent
req=json.loads((PACKAGE/'requirements.json').read_text())
class ClothStorage(Task):
 package=str(PACKAGE)
 instruction=req['instruction']
 scene=task_scene(PACKAGE,req['seeds'][0])
 terminations=Terminations
 contact_object_list=[]
 subtasks=None
 episode_length_s: float=30.
 attributes=['cloth','storage','humanoid']
 environment_factory=staticmethod(factory)
''')
 write(out/'package_manifest.json',{'format':'RoboLab native Task + native_cloth','files':{str(p.relative_to(out)):sha(p) for p in out.rglob('*') if p.is_file()},'runtime_source_hashes':{name:sha(Path(__file__).with_name(name)) for name in ['cloth_task.py','cloth_task_legacy.py','cloth.py','cloth_legacy.py','surface.py','surface_shell.py','fabric_appearance.py','cloth_evaluation.py']},'external_dependencies':{'robolab_commit':'ad45d4f974725d020f82c2b0d77d78533aeba2b3','robot':'bigym_g1_dex1_v2 from existing candidate_resources','isaac_sim':'5.1.0.0','isaac_lab':'2.3.2.post1','python':'3.11','project_modules':['autobench.runtime.cloth_task','autobench.runtime.cloth','autobench.runtime.cloth_evaluation']}})
 manifest=json.loads((out/'package_manifest.json').read_text())
 manifest['provider_source_hashes']={'surface_geometry.py':sha(Path(__file__).parents[1]/'providers/surface_geometry.py')}
 write(out/'package_manifest.json',manifest)
 return out
