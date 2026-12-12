"""Local test-release runtime bundles with relocated USD dependencies.

Simulation still uses an explicitly configured, identity-checked external
RoboLab environment. Export and reload do not invoke a model or simulator.
"""
from __future__ import annotations
import hashlib
import json
import math
import os
import shutil
import signal
import sqlite3
import subprocess
import time
from pathlib import Path

# Isaac supplies this shader module via its MDL search path. It is not a mesh,
# texture, USD layer, URL, or machine-absolute path; standalone usd-core does not
# load the renderer's MDL resolver. Every other unresolved dependency is fatal.
BUILTIN_ASSETS = {'OmniPBR.mdl'}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, body):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(body,indent=2,ensure_ascii=False,allow_nan=False))


def inside(path,root):
    resolved=Path(path).resolve();resolved.relative_to(Path(root).resolve())
    return resolved


def relocate_usd(source,destination):
    """Copy all composed layers/assets and rewrite every authored asset path."""
    from pxr import Sdf, UsdUtils
    source=Path(source).resolve();destination=Path(destination).resolve()
    destination.parent.mkdir(parents=True,exist_ok=True)
    layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(source)))
    unresolved=set(missing)-BUILTIN_ASSETS
    if unresolved:raise ValueError('Unresolved USD source dependencies: '+repr(sorted(unresolved)))
    mapping={str(source):destination};source_hashes={}
    for layer in layers:
        src=Path(layer.realPath).resolve()
        if src!=source:
            mapping[str(src)]=destination.parent/'layers'/(sha(src)[:12]+'_'+src.name)
    for asset in assets:
        src=Path(asset).resolve()
        if not src.is_file():raise FileNotFoundError(src)
        mapping.setdefault(str(src),destination.parent/'files'/(sha(src)+src.suffix.lower()))
    layer_paths={str(Path(layer.realPath).resolve()) for layer in layers}
    for src,dst in mapping.items():
        source_hashes[dst.relative_to(destination.parent).as_posix()]=sha(src)
        dst.parent.mkdir(parents=True,exist_ok=True)
        if src not in layer_paths:shutil.copy2(src,dst)
    for layer in layers:
        src=Path(layer.realPath).resolve();dst=mapping[str(src)]
        copied=Sdf.Layer.CreateNew(str(dst));copied.TransferContent(layer)
        def remap(asset_path):
            if not asset_path:return asset_path
            if asset_path in BUILTIN_ASSETS:return asset_path
            resolved=str(Path(Sdf.ComputeAssetPathRelativeToLayer(layer,asset_path)).resolve())
            if resolved not in mapping:
                raise ValueError('Uncollected USD dependency: '+asset_path)
            return os.path.relpath(mapping[resolved],dst.parent).replace(os.sep,'/')
        UsdUtils.ModifyAssetPaths(copied,remap)
        copied.Save()
    return {'root':destination.name,'files':len(mapping),'source_hashes':source_hashes,
            'external_builtin_shader_modules':sorted(set(missing)&BUILTIN_ASSETS)}


def _scrub(value,mappings):
    if isinstance(value,str):
        for source,target in mappings:
            value=value.replace(str(source),target)
        # Evidence may retain unrelated historical paths. Preserve a queryable
        # external identity rather than leaking a host directory.
        if value.startswith(('/home/','/tmp/','/var/tmp/','/mnt/')):
            return 'external-unresolved://'+Path(value).name
        return value
    if isinstance(value,dict):return {_scrub(k,mappings):_scrub(v,mappings) for k,v in value.items()}
    if isinstance(value,list):return [_scrub(v,mappings) for v in value]
    return value


def export_runtime_bundle(spec_file,destination,*,robolab,simulation_evidence,
                          project_root=None,test_release=True,acceptance_file=None):
    if not test_release:raise ValueError('Only explicitly labeled local test_release is authorized')
    root=Path(project_root or Path(__file__).resolve().parents[2]).resolve()
    source_spec=Path(spec_file).resolve();spec=json.loads(source_spec.read_text())
    cabinet=Path(spec['asset']['usd_dir']).resolve();candidate=Path(spec['asset']['source_exports']).resolve()
    room=Path(spec['scene']['room_usd']).resolve();robolab=Path(robolab).resolve()
    evidence=Path(simulation_evidence).resolve()
    summary=json.loads((evidence/'summary.json').read_text())
    if not summary.get('positive_pass') or not summary.get('negative_pass'):
        raise ValueError('Runtime acceptance test bundle requires actual positive and negative-control evidence')
    if summary.get('spec_sha256')!=sha(source_spec):
        raise ValueError('Robot evidence does not match the frozen task specification')
    if summary.get('project_revision')!=spec.get('project_revision'):
        raise ValueError('Robot evidence revision does not match the frozen specification')
    dest=Path(destination).resolve();dest.mkdir(parents=True,exist_ok=False)
    mappings=[(cabinet,'assets/cabinet'),(candidate,'source/artisan'),
              (room.parent,'assets/room'),(evidence,'evidence/robot'),
              (robolab,'external://robolab'),(root,'source://auto_benchmark')]
    dependencies={
        'cabinet':relocate_usd(cabinet/'object.usd',dest/'assets/cabinet/object.usd'),
        'room':relocate_usd(room,dest/'assets/room/room.usda')}
    conversion=_scrub(json.loads((cabinet/'conversion.json').read_text()),mappings)
    write_json(dest/'assets/cabinet/conversion.json',conversion)
    # Canonical source generation exports, not caches/virtualenvs/alternative previews.
    for src in candidate.rglob('*'):
        if src.is_file() and src.suffix.lower() in {'.urdf','.obj','.mtl','.json','.png','.jpg','.jpeg'}:
            target=dest/'source/artisan'/src.relative_to(candidate);target.parent.mkdir(parents=True,exist_ok=True)
            if src.suffix=='.json':write_json(target,_scrub(json.loads(src.read_text()),mappings))
            else:shutil.copy2(src,target)
    for name in ('model.py','blueprint.json','generation_provenance.json','acceptance.json','review_result.json'):
        src=candidate.parent/name
        if src.is_file():
            target=dest/'source/artisan'/name
            if src.suffix=='.json':write_json(target,_scrub(json.loads(src.read_text()),mappings))
            else:shutil.copy2(src,target)
    for name in ('SceneSpec.json','SceneInstance.json','BindingMap.json'):
        src=room.parent/name
        if src.is_file():write_json(dest/'specs'/name,_scrub(json.loads(src.read_text()),mappings))
    room_acceptance=room.parent.parent/'acceptance.json'
    latest_scene_checks=None
    if room_acceptance.is_file():
        acceptance=json.loads(room_acceptance.read_text())
        write_json(dest/'evidence/scene/acceptance.json',_scrub(acceptance,mappings))
        if acceptance.get('isaac_latest_physics_evidence'):
            latest_scene_checks=inside(room.parent.parent/acceptance['isaac_latest_physics_evidence'],room.parent.parent).parent
    for src in latest_scene_checks.glob('*.json') if latest_scene_checks else []:
        write_json(dest/'evidence/scene'/src.name,_scrub(json.loads(src.read_text()),mappings))
    spec=_scrub(spec,mappings)
    spec['asset']['usd_dir']='../assets/cabinet'
    spec['asset']['source_exports']='../source/artisan'
    spec['scene']['room_usd']='../assets/room/room.usda'
    spec['portable_source_spec_sha256']=sha(source_spec)
    write_json(dest/'specs/task.json',spec)
    for src in evidence.rglob('*'):
        if not src.is_file() or src.suffix.lower() not in {'.json','.mp4'}:continue
        target=dest/'evidence/robot'/src.relative_to(evidence);target.parent.mkdir(parents=True,exist_ok=True)
        if src.suffix=='.json':write_json(target,_scrub(json.loads(src.read_text()),mappings))
        else:shutil.copy2(src,target)
    source_evidence_hashes={}
    ancillary=list((evidence.parent/'artifacts').glob('*.json'))
    ancillary += [evidence.parent/name for name in ('launch_manifest.json','run_manifest.json','request.json')]
    ancillary += [source_spec.parent/'compile_manifest.json']
    if acceptance_file:ancillary += [Path(acceptance_file).resolve()]
    for src in ancillary:
        if not src.is_file():continue
        relative=('artifacts/' if src.parent.name=='artifacts' else '')+src.name
        write_json(dest/'evidence/source_run'/relative,_scrub(json.loads(src.read_text()),mappings))
        source_evidence_hashes[relative]=sha(src)
    for relative in ('scripts/isaac_task_run.py','src/autobench/portable.py','scripts/portable_reload.py'):
        src=root/relative;target=dest/'runtime'/Path(relative).name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,target)
    integration=['integration/task_support.py','integration/reference_close.py','integration/tasks/close_cabinet.py','integration/launch.py','integration/vulkan_compat.py','run.sh']
    robot_source=spec.get('robot_profile',{}).get('robot_config_source','')
    if robot_source.startswith('external://robolab/'):
        relative=robot_source.removeprefix('external://robolab/')
        robot_path=inside(robolab/relative,robolab)
        if sha(robot_path)!=spec['robot_profile']['robot_config_sha256']:
            raise ValueError('External robot configuration changed since the accepted run')
        integration.append(relative)
    required={}
    for relative in integration:
        src=robolab/relative
        if not src.is_file():raise FileNotFoundError('Required external runner source: '+relative)
        required[relative]=sha(src)
        target=dest/'source/robolab_local'/relative;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,target)
    remote=subprocess.check_output(['git','remote','get-url','origin'],cwd=robolab,text=True).strip()
    commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=robolab,text=True).strip()
    # A local commit alone is not a portable source. Include its Git history as
    # an offline bundle; resource weights/assets and venv stay external.
    git_bundle=dest/'source/robolab.git.bundle'
    subprocess.run(['git','bundle','create',str(git_bundle),'HEAD'],cwd=robolab,check=True,capture_output=True)
    for owner,src in [('robolab',robolab/'LICENSE'),('scenesmith',root/'third_party/scenesmith/LICENSE'),
                      ('artisan',root.parent/'artisan_repro/upstream/LICENSE')]:
        if src.exists():
            target=dest/'licenses'/owner;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,target)
    external={'component':'robolab','origin':remote,'commit':commit,'required_source_hashes':required,
              'source_bundle':'source/robolab.git.bundle','local_sources':'source/robolab_local',
              'runtime_required':'Existing compatible RoboLab + IsaacLab environment and robot assets',
              'full_new_machine_rebuild_verified':False}
    simulation_seconds=2*float(spec['task']['max_sim_s'])
    if not math.isfinite(simulation_seconds) or simulation_seconds<=0:
        raise ValueError('Finite positive frozen episode duration required')
    manifest={'type':'ReleaseManifest','schema_version':'1','test_release':True,
        'user_final_scientific_release':False,'project_id':spec['project_id'],
        'project_revision':spec['project_revision'],'snapshot_hash':spec['snapshot_hash'],
        'task_spec':'specs/task.json','runtime_entry':'runtime/isaac_task_run.py',
        'source_spec_sha256':sha(source_spec),'external_runtime':external,
        'source_evidence_hashes':source_evidence_hashes,
        'replay_budget':{'quota_policy':'metering_only',
            'seconds_reserved_per_run':simulation_seconds,'episodes_per_run':2,
            'wall_timeout_seconds':1800,
            'scope':'Independent local replay usage ledger; no aggregate ceiling'},
        'dependencies':dependencies,'model_needed_to_run':False,
        'evidence_scope':'One development positive robot execution and matching negative control, not policy generalization'}
    (dest/'README.md').write_text(
        '# Local test release\n\n'
        'This package freezes one generated Artisan asset, a generated SceneSmith room, '
        'the compiled task/scoring/robot/protocol, and actual positive/negative robot evidence. '
        'It is a development test_release, not a researcher-approved public benchmark.\n\n'
        'Use a Python environment with usd-core to validate and print a run plan:\n\n'
        '```sh\npython runtime/portable_reload.py --bundle . --robolab /configured/RoboLab --out /new/output\n```\n\n'
        'Add `--run` only to execute the frozen task. No model is called. The external '
        'RoboLab + IsaacLab installation, GPU support and robot assets must already exist; '
        'its source identity is verified. This is relocation, not a clean-machine install.\n\n'
        'Three local replays are transactionally bounded in `.runtime/replay_budget.sqlite3`, '
        'with complete two-episode duration reserved before each launch. This independent '
        'local test-package allowance does not amend the formal project budget. '
        'A process exit is not task success; inspect the new run summary and physical traces.\n\n'
        'USD references are relative; OmniPBR.mdl is supplied by the external Isaac runtime. '
        'release.json lists file hashes, exact source evidence hashes, dependencies, and limitations.\n')
    manifest['files']={p.relative_to(dest).as_posix():sha(p) for p in sorted(dest.rglob('*')) if p.is_file()}
    write_json(dest/'release.json',manifest)
    return manifest


def validate_bundle(bundle):
    from pxr import Sdf, Usd, UsdUtils
    bundle=Path(bundle).resolve();manifest=json.loads((bundle/'release.json').read_text())
    for relative,expected in manifest['files'].items():
        path=inside(bundle/relative,bundle)
        if sha(path)!=expected:raise ValueError('Bundle integrity mismatch: '+relative)
    stages={}
    for root in ('assets/cabinet/object.usd','assets/room/room.usda'):
        source=bundle/root;layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(source)))
        unresolved=set(missing)-BUILTIN_ASSETS
        if unresolved:raise ValueError('Unresolved relocated asset: '+repr(sorted(unresolved)))
        for layer in layers:
            inside(layer.realPath,bundle)
            def audit(path):
                if Path(path).is_absolute() or '://' in path:raise ValueError('Nonportable authored USD asset path: '+path)
                return path
            UsdUtils.ModifyAssetPaths(layer,audit)
        for asset in assets:inside(asset,bundle)
        stage=Usd.Stage.Open(str(source))
        if not stage or not stage.GetDefaultPrim():raise ValueError('USD has no default prim: '+root)
        stages[root]={'prims':len(list(stage.Traverse())),'layers':len(layers),'assets':len(assets),
                      'external_builtin_shader_modules':sorted(set(missing)&BUILTIN_ASSETS)}
    spec=json.loads((bundle/manifest['task_spec']).read_text())
    specdir=(bundle/manifest['task_spec']).parent
    for relative in (spec['asset']['usd_dir'],spec['asset']['source_exports'],spec['scene']['room_usd']):
        if Path(relative).is_absolute() or '://' in relative:raise ValueError('Nonportable active task path: '+relative)
        path=inside(specdir/relative,bundle)
        if not path.exists():raise FileNotFoundError(path)
    return {'status':'pass','scope':'integrity + actual USD composition in relocated directory; no physics rerun',
            'stages':stages,'model_calls':0}


def reload_plan(bundle,robolab,out):
    bundle=Path(bundle).resolve();robolab=Path(robolab).resolve()
    manifest=json.loads((bundle/'release.json').read_text())
    for relative,expected in manifest['external_runtime']['required_source_hashes'].items():
        if sha(robolab/relative)!=expected:raise ValueError('External runtime source changed: '+relative)
    commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=robolab,text=True).strip()
    if commit!=manifest['external_runtime']['commit']:raise ValueError('External RoboLab commit changed')
    return {'command':['bash',str(robolab/'run.sh'),str(bundle/manifest['runtime_entry']),
                       '--spec',str(bundle/manifest['task_spec']),'--out',str(Path(out).resolve())],
            'cwd':str(robolab),'model_calls':0,'test_release':manifest['test_release'],
            'replay_budget':manifest.get('replay_budget'),
            'runtime_identity_verified':True,'requires_external_environment':True}


def reserve_replay(bundle):
    """Transactionally reserve an entire bounded two-episode replay before launch."""
    bundle=Path(bundle).resolve();manifest=json.loads((bundle/'release.json').read_text())
    budget=manifest['replay_budget'];identity=sha(bundle/'release.json')
    runtime=bundle/'.runtime';runtime.mkdir(exist_ok=True)
    db=sqlite3.connect(runtime/'replay_budget.sqlite3',timeout=30)
    try:
        db.execute('BEGIN IMMEDIATE')
        db.execute('CREATE TABLE IF NOT EXISTS budget(id TEXT PRIMARY KEY,runs INTEGER,seconds REAL)')
        db.execute('CREATE TABLE IF NOT EXISTS reservations(seq INTEGER PRIMARY KEY,time REAL,seconds REAL)')
        existing=db.execute('SELECT id,runs,seconds FROM budget').fetchone()
        if existing and existing[0]!=identity:raise ValueError('Frozen release changed since replay budget was initialized')
        runs,seconds=(existing[1],existing[2]) if existing else (0,0)
        amount=budget['seconds_reserved_per_run']
        db.execute('INSERT INTO budget VALUES(?,?,?) ON CONFLICT(id) DO UPDATE SET runs=excluded.runs,seconds=excluded.seconds',
                   (identity,runs+1,seconds+amount))
        row=db.execute('INSERT INTO reservations(time,seconds) VALUES(?,?)',(time.time(),amount))
        reservation={'reservation_id':row.lastrowid,'simulation_runs_used':runs+1,
                     'simulation_seconds_reserved':seconds+amount,'budget':budget}
        db.commit();return reservation
    except BaseException:
        db.rollback();raise
    finally:db.close()


def execute_replay(bundle,robolab,out):
    validation=validate_bundle(bundle);plan=reload_plan(bundle,robolab,out)
    reservation=reserve_replay(bundle)
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
    started=time.monotonic();timed_out=False
    with (out/'portable_process.log').open('wb') as log:
        proc=subprocess.Popen(plan['command'],cwd=plan['cwd'],stdin=subprocess.DEVNULL,
                              stdout=log,stderr=log,start_new_session=True)
        try:code=proc.wait(timeout=reservation['budget']['wall_timeout_seconds'])
        except subprocess.TimeoutExpired:
            timed_out=True
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            code=124
    report={'validation':validation,'run_plan':plan,'reservation':reservation,
            'exit_code':code,'timed_out':timed_out,'wall_seconds':time.monotonic()-started,
            'model_calls':0,'task_success':'Inspect the native summary.json; process exit is not task success'}
    write_json(out/'portable_run.json',report)
    return report
