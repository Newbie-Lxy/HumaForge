"""Materialize editable scene placements using original USD compositions."""
import json
from pathlib import Path
import subprocess
from autobench.jobs import atomic_json, digest
from .assembly import assemble_scene,sha


def prepare_scene(store, snapshot, paths, scene_id='scene.layout'):
    project=snapshot['id'];entry=snapshot['artifacts'][scene_id]
    authored=store.read_blob(entry['content_hash'])
    scene,deps,actions,refs=assemble_scene(store,snapshot,authored,{'runtime_scene':{'entities':[]}})
    if actions:raise ValueError('Scene has unconverted assets: '+json.dumps(actions))
    out=store.root/'scene_builds'/digest({'project':project,'scene':entry,'assets':refs})
    out.mkdir(parents=True,exist_ok=True)
    spec=out/'composition.json';atomic_json(spec,scene)
    target=out/'scene.usda'
    if not target.exists():
        cmd=[(paths.get('usd_python') or paths['scenesmith_python']),str(Path(__file__).resolve().parents[3]/'scripts/materialize_scene.py'),'--spec',str(spec),'--out',str(target)]
        result=subprocess.run(cmd,text=True,capture_output=True,timeout=120)
        (out/'process.log').write_text(result.stdout+result.stderr)
        if result.returncode:raise RuntimeError('USD composition failed: '+result.stderr[-1500:])
    inputs=[{k:entry[k] for k in ('id','version','content_hash')}]+refs
    deps[str(target)]=sha(target)
    content={'runtime_scene':{'entities':[],'dependency_hashes':deps},'scene_usd':str(target),
             'scene_usd_sha256':sha(target),'composed_entities':scene['entities'],'scope':'Native assets composed at model-authored placements; not physical acceptance'}
    bindings={'entities':{entity['id']:entity['id'] for entity in scene['entities']},
              'source_scene':{k:entry[k] for k in ('id','version','content_hash')},
              'scope':'Exact composed entity identities; no inferred manipulation or success semantics'}
    return [
                        {'id':('scene.instance' if scene_id=='scene.layout' else scene_id+'.instance'),'type':'SceneInstance','content':content,'inputs':inputs},
                        {'id':('scene.bindings' if scene_id=='scene.layout' else scene_id+'.bindings'),'type':'BindingMap','content':bindings,'inputs':inputs}]


def materialize(store, project, paths, scene_id='scene.layout'):
    snapshot=store.get(project)
    return store.commit(project,snapshot['revision'],prepare_scene(store,snapshot,paths,scene_id),
                        {'kind':'tool','tool':'scene.materialize'},reason='Materialize selected native scene composition')


def packaged_asset_content(resource, artifact_id, paths, workspace):
    source=Path(resource['source']).resolve();source_hash=sha(source)
    if source_hash!=resource['source_hash']:raise ValueError('Packaged source changed')
    out=Path(workspace)/'native_assets'/(source_hash[:20]+'_packaged_v1')
    report_path=out/'inspection.json'
    if not report_path.exists():
        command=[paths.get('usd_python') or paths['scenesmith_python'],str(Path(__file__).with_name('native_usd.py')),
                 '--source',str(source),'--out',str(out),'--packaged']
        result=subprocess.run(command,text=True,capture_output=True,timeout=180)
        if result.returncode:raise RuntimeError(result.stderr[-1500:])
    report=json.loads(report_path.read_text())
    if report['source_sha256']!=source_hash:raise ValueError('Packaged source changed')
    for path,expected in report['dependency_sha256'].items():
        if sha(path)!=expected:raise ValueError('Packaged dependency changed')
    target=out/'object.usda'
    return {'id':artifact_id,'name':resource.get('label',artifact_id),'provider':'humaforge',
        'source':{'path':str(source),'sha256':source_hash,'format':source.suffix.lstrip('.')},
        'resource_provenance':resource,'inspection':report,
        'dimensions_m':[b-a for a,b in zip(report['bounds_min_m'],report['bounds_max_m'])],
        'runtime_asset':{'format':'native_usd','packaged_library':True,'runtime_kind':report['runtime_kind'],
            'usd_path':str(target),'usd_sha256':sha(target),'motion':'fixed',
            'dependency_sha256':{**report['dependency_sha256'],str(report_path):sha(report_path)}}}


def import_native_asset(store, project, paths, resource_id, artifact_id):
    from autobench.registry import ResourceRegistry
    from autobench.store import identifier
    identifier(artifact_id)
    candidates=[r for r in ResourceRegistry(paths).inventory() if r['id']==resource_id and r.get('source_available')]
    if len(candidates)!=1:raise ValueError('Select exactly one locally available native resource')
    resource=candidates[0];source=Path(resource['source']).resolve()
    if resource['provider']=='humaforge':
        content=packaged_asset_content(resource,artifact_id,paths,store.root)
        snapshot=store.get(project)
        return store.commit(project,snapshot['revision'],[{'id':artifact_id,'type':'AssetBundle','content':content,'inputs':[]}],
            {'kind':'tool','tool':'assets.import_native'},reason='Import a packaged asset and its normalized composition')
    if resource['provider']!='robolab':raise ValueError('Use the original asset provider for this resource')
    source_hash=sha(source);out=store.root/'native_assets'/(source_hash[:20]+'_local_material_v2')
    report_path=out/'inspection.json'
    if not report_path.exists():
        command=[(paths.get('usd_python') or paths['scenesmith_python']),str(Path(__file__).with_name('native_usd.py')),'--source',str(source),'--out',str(out),
                 '--native-scene',str(Path(paths['robolab'])/'assets/scenes/base_empty.usda')]
        result=subprocess.run(command,text=True,capture_output=True,timeout=120)
        if result.returncode:raise RuntimeError(result.stderr[-1500:])
    report=json.loads(report_path.read_text())
    if report['source_sha256']!=source_hash:raise ValueError('Native source changed')
    target=out/'object.usda';snapshot=store.get(project)
    content={'id':artifact_id,'name':resource.get('label','已有物体'),'provider':'robolab','source':{'path':str(source),'sha256':source_hash,'format':'usd'},
             'resource_provenance':resource,'inspection':report,'dimensions_m':[b-a for a,b in zip(report['bounds_min_m'],report['bounds_max_m'])],
             'runtime_asset':{'format':'native_usd','usd_path':str(target),'usd_sha256':sha(target),'motion':'fixed','dependency_sha256':{**report['dependency_sha256'],str(report_path):sha(report_path)}}}
    return store.commit(project,snapshot['revision'],[{'id':artifact_id,'type':'AssetBundle','content':content,'inputs':[]}],
                        {'kind':'tool','tool':'assets.import_native'},reason='Import a locally available native object; preserve source identity and geometry')
