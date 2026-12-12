"""Cloth builder registered alongside existing asset providers; no paid model calls."""
import json,subprocess
from pathlib import Path
from autobench.store import ProjectStore
from autobench.jobs import Conflict

def register_cloth_tools(registry,paths):
 def construct(args,context,kind='cloth'):
  store=ProjectStore(registry.root);snapshot=store.get(context['project'])
  if snapshot['revision']!=context['revision']:raise Conflict('Stale cloth build request')
  root=Path(__file__).resolve().parents[3];cache=Path(registry.root)/(kind+'_assets')
  from autobench.jobs import digest
  spec=args['spec'];spec_path=cache/('request_'+digest(spec)+'.json');cache.mkdir(parents=True,exist_ok=True)
  spec_path.write_text(json.dumps(spec,ensure_ascii=False))
  python=paths.get('cloth_python',str(root/'.venvs/cloth/bin/python'))
  cmd=[python,str(root/'scripts/cloth_assets.py'),'--spec',str(spec_path),'--cache',str(cache),'--garment-python',python]
  if kind=='fluid':cmd=[python,str(root/'scripts/native_soft_build.py'),'--kind','fluid','--spec',str(spec_path),'--out',str(cache)]
  run=subprocess.run(cmd,text=True,capture_output=True,timeout=300)
  if run.returncode:raise RuntimeError('cloth build failed: '+run.stderr[-3000:])
  asset=Path(run.stdout.strip().splitlines()[-1]);content=json.loads((asset/'manifest.json').read_text());content['runtime_asset']['manifest']=str(asset/'manifest.json')
  saved=store.commit(context['project'],snapshot['revision'],[{'id':args['asset_id'],'type':'AssetBundle','content':content}],{'kind':'tool','name':kind+'.build'},reason='Deterministic native '+kind+' asset; task physics acceptance separate')
  return {'project_revision':saved['revision'],'manifest':str(asset/'manifest.json'),'asset_id':args['asset_id'],'task_success':False}
 schema={'type':'object','additionalProperties':False,'required':['asset_id','spec'],
  'properties':{'asset_id':{'type':'string'},'spec':{'type':'object','required':['category'],
   'properties':{'category':{'type':'string'},'backend':{'enum':['parametric','garmentcode','import']}}}}}
 registry.register('cloth.build',schema,construct,
  'Build native Surface cloth: rectangular towel/tablecloth/sheet/single-layer blanket, GarmentCode Shirt or Skirt2 (category skirt), or triangular OBJ import. Optional fabric_profile cotton_jersey/cotton_woven/terry_towel/bedding_sheet; profiles are engineering candidates, not measured calibration. Filled quilts are not modeled.',context_aware=True)
 registry.register('fluid.build',{'type':'object','additionalProperties':False,'required':['asset_id','spec'],
  'properties':{'asset_id':{'type':'string'},'spec':{'type':'object','properties':{
   'samples':{'type':'array','items':{'type':'integer'}},'spacing_m':{'type':'number'},'density_kg_m3':{'type':'number'}}}}},
  lambda args,context:construct(args,context,'fluid'),
  'Build finite native PhysX water and open compound-collider cup/receiver; runtime validation is separate.',context_aware=True)
