"""Compile versioned projects using registered Isaac task capabilities.

The original cabinet adapter remains available. Declarative tasks preserve
unsupported stages as explicit blockers rather than changing their objective.
"""
from __future__ import annotations
import copy
import hashlib
import math
import json
from pathlib import Path
from .jobs import atomic_json, digest

REQUIRED = {'scene':'SceneSpec', 'task':'TaskSpec', 'score':'ScoreSpec',
            'protocol':'ProtocolSpec', 'cabinet_blueprint':'AssetBlueprint',
            'asset_bundle':'AssetBundle', 'binding':'BindingMap',
            'robot_profile':'RobotProfile', 'scene_instance':'SceneInstance'}
THRESHOLDS = {'door_tolerance_rad':.08,'door_speed_tolerance_rad_s':.08,
              'release_force_N':1,'withdrawal_distance_m':.08,
              'stable_hold_s':1,'contact_required_N':.1}

def _sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def _equal(actual, expected, name):
    if actual != expected: raise ValueError(f'Unsupported {name}: {actual!r}; expected {expected!r}')

def compile_bound_cabinet(store, snapshot: dict, out: Path) -> dict:
    """Read exact snapshot blobs and emit spec/request/manifest without simulation.

    Tool AssetBundle must expose runtime_asset; SceneInstance runtime_scene.
    All paths derive from those frozen tool artifacts. Budget is reserved later
    by BackendAdapter, not by this pure compilation step.
    """
    if digest(store.get(snapshot['id'],snapshot['revision'])) != digest(snapshot):
        raise ValueError('Snapshot differs from immutable stored revision')
    content={}; refs=[]
    for aid,kind in REQUIRED.items():
        actual_id=aid
        if aid=='scene' and 'scene.layout' in snapshot['artifacts']:actual_id='scene.layout'
        if actual_id not in snapshot['artifacts']:
            if aid=='cabinet_blueprint':continue  # Source URDF, not a descriptive blueprint, drives this runtime.
            if aid=='scene_instance':actual_id='scene.instance'
            elif aid=='asset_bundle':
                assets=[k for k,e in snapshot['artifacts'].items() if e['type']=='AssetBundle' and e.get('freshness')!='stale']
                if len(assets)!=1:raise ValueError('Bound single-door runtime requires one unambiguous current AssetBundle')
                actual_id=assets[0]
        entry=snapshot['artifacts'][actual_id]
        _equal(entry['type'],kind,aid+' type')
        if kind in {'AssetBundle','SceneInstance'} and entry.get('producer',{}).get('kind')!='tool':
            raise ValueError('Runtime source must be tool-owned: '+actual_id)
        if entry.get('freshness') == 'stale': raise ValueError('Stale artifact: '+aid)
        for ref in entry.get('inputs',[]):
            current=snapshot['artifacts'][ref['id']]
            if any(current[k] != ref[k] for k in ('version','content_hash')):
                raise ValueError('Stale dependency: '+aid+' -> '+ref['id'])
        content[aid]=store.read_blob(entry['content_hash'])
        refs.append({k:entry[k] for k in ('id','version','content_hash')})
    protocol=copy.deepcopy(content['protocol']);score=copy.deepcopy(content['score']);task=content['task']
    for key,expected in {'backend':'isaac','robot':'droid','shape':[8],
                         'pose_order':'xyz+quaternion_wxyz','action_frame':'robot_base',
                         'control_hz':15,'control_decimation':8,'physics_dt':1/120,
                         'synchronous':True}.items(): _equal(protocol.get(key),expected,'protocol.'+key)
    if protocol.get('action_mode') not in ('absolute_tcp_pose_gripper','absolute_tcp_wxyz_gripper'):
        raise ValueError('Unsupported action mode')
    _equal(score.get('implementation'),'integration.task_support:ClosedReleasedStable','score implementation')
    _equal(score.get('semantic_version'),'robolab-artisan-close-v1','score semantic version')
    _equal(score.get('thresholds'),THRESHOLDS,'score thresholds')
    _equal(score.get('sampling',{}).get('score_hz'),15,'score sampling')
    _equal(score.get('sampling',{}).get('contact_hz'),120,'contact sampling')
    _equal(protocol.get('tcp'),{'body_name':'base_link','xyz':[0,0,0],
        'quaternion_wxyz':[1,0,0,0],'parent_frame':'robot_base'},'protocol TCP')
    authored_scene=content['scene']
    _equal(authored_scene.get('camera'),{'position':[-1,-1.6,.8],'look_at':[.45,0,-.1],
        'optical_convention':'OpenGL'},'runtime camera')
    _equal(authored_scene.get('light'),{'kind':'DomeLight','intensity':2000},'runtime light')
    asset=copy.deepcopy(content['asset_bundle']['runtime_asset'])
    scene=copy.deepcopy(content['scene_instance']['runtime_scene'])
    binding=copy.deepcopy(content['binding'].get('bindings',content['binding']))
    robot=content['robot_profile']
    for key,expected in {'robot':'droid','body_name':'base_link','tcp_offset_xyz_m':[0,0,0],
                         'tcp_offset_quaternion_wxyz':[1,0,0,0]}.items():_equal(robot.get(key),expected,'robot.'+key)
    for key in ('door_joint','door_link','hinge_asset_xyz_m','contact_radius_m','contact_height_asset_m','panel_front_offset_m'):
        if key not in binding: raise ValueError('Missing binding: '+key)
    for key in ('asset_id','source_exports','usd_dir','candidate_id','source_urdf_sha256'):
        if key not in asset: raise ValueError('Missing runtime asset: '+key)
    for key in ('asset_xyz_m','asset_yaw_rad','room_usd','room_translation_xyz_m','room_source_sha256'):
        if key not in scene: raise ValueError('Missing runtime scene: '+key)
    pose=next(x['pose'] for x in authored_scene['instances'] if x['asset_id']==asset['asset_id'])
    _equal(pose['xyz'],scene['asset_xyz_m'],'authored asset position')
    expected_q=[math.cos(scene['asset_yaw_rad']/2),0,0,math.sin(scene['asset_yaw_rad']/2)]
    if any(abs(a-b)>1e-9 for a,b in zip(pose['quaternion_wxyz'],expected_q)):
        raise ValueError('Authored asset orientation differs from runtime scene')
    _equal(authored_scene['room']['source_world_transform']['xyz'],scene['room_translation_xyz_m'],'room transform')
    _equal(authored_scene['room']['size'],content['scene_instance']['source_room_size_xyz_m'],'room dimensions')
    # Input bytes are checked before compilation rather than trusting path presence.
    source=Path(asset['source_exports'])/'object.urdf'
    _equal(_sha(source),asset['source_urdf_sha256'],'source URDF hash')
    if not (Path(asset['usd_dir'])/'object.usd').is_file():raise ValueError('Converted USD missing')
    if not Path(scene['room_usd']).is_file():raise ValueError('Scene USD missing')
    _equal(_sha(scene['room_usd']),scene['room_usd_sha256'],'room USD bytes')
    conversion_path=Path(asset['usd_dir'])/'conversion.json'
    conversion=json.loads(conversion_path.read_text())
    _equal(conversion.get('pass'),True,'conversion acceptance')
    dependency_hashes={str(conversion_path):_sha(conversion_path)}
    for relative,expected in conversion['source_hashes'].items():
        path=Path(asset['source_exports'])/relative
        _equal(_sha(path),expected,'converted source '+relative)
        dependency_hashes[str(path)]=expected
    for directory in (Path(asset['usd_dir']),Path(scene['room_usd']).parent):
        for path in directory.rglob('*'):
            if path.is_file():dependency_hashes[str(path)]=_sha(path)
    seconds=protocol['episode_seconds'];angle=task['initial_state']['door_joint_rad'];seed=task['randomization']['seed']
    if not isinstance(seconds,(int,float)) or not math.isfinite(seconds) or seconds <= 1:raise ValueError('Finite positive task duration required')
    if not isinstance(angle,(int,float)) or not math.isfinite(angle) or not .08 < angle <= 1.5:raise ValueError('Initial door angle must be valid and goal false')
    _equal(task['initial_state'].get('door_speed_rad_s'),0,'initial door speed')
    spec={'schema_version':1,'project_id':snapshot['id'],'project_revision':snapshot['revision'],
          'snapshot_hash':digest(snapshot),'snapshot_hash_method':'autobench.jobs.digest canonical revision JSON',
          'artifact_inputs':refs,'asset':asset,'bindings':binding,'scene':scene,
          'task':{'initial_angle_rad':angle,'max_sim_s':seconds,'seed':seed,'instruction':task['instruction']},
          'score':score,'protocol':protocol,'robot_profile':robot,
          'development_assistance':'Explicit geometry mapping and privileged reference; no visual-policy claim'}
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
    atomic_json(out/'runtime_spec.json',spec)
    request={'backend':'isaac','robot':'droid','task':'bound_cabinet_close','assets':asset,
             'task_file':str(out/'runtime_spec.json'),'episodes':2,'wall_timeout_s':1200,
             'project_id':snapshot['id'],'project_revision':snapshot['revision'],'snapshot_hash':digest(snapshot),
             'budget_workspace':str(store.root),'budget_group':protocol.get('budget_group',snapshot['id']),
             'reserved_simulation_seconds':seconds*2,
             'protocol':{'timing':'synchronous','action_mode':'absolute_tcp_wxyz_gripper',
                         'policy':'privileged_reference','control_hz':15,'physics_hz':120}}
    atomic_json(out/'request.json',request)
    manifest={'kind':'deterministic_project_compile_not_simulation','project_id':snapshot['id'],
              'project_revision':snapshot['revision'],'snapshot_hash':digest(snapshot),'artifact_inputs':refs,
              'compiler_sha256':_sha(__file__),'spec_sha256':_sha(out/'runtime_spec.json'),
              'request_sha256':_sha(out/'request.json'),'dependency_sha256':dependency_hashes,
              'spec_file':str(out/'runtime_spec.json'),'request_file':str(out/'request.json')}
    atomic_json(out/'compile_manifest.json',manifest)
    _save_local_draft(store,snapshot,out,manifest)
    return {'spec':spec,'request':request,'manifest':manifest}


def _save_local_draft(store, snapshot, out, manifest):
    """Keep editable source specifications beside executable inputs, without publishing."""
    out=Path(out)
    atomic_json(out/'project_snapshot.json',snapshot)
    seen=set()
    def save(ref):
        key=(ref['id'],ref['version'],ref['content_hash'])
        if key in seen:return
        seen.add(key)
        atomic_json(out/'artifacts'/ref['content_hash'],store.read_blob(ref['content_hash']))
        for parent in snapshot['artifacts'][ref['id']].get('inputs',[]):save(parent)
    for ref in manifest['artifact_inputs']:save(ref)
    atomic_json(out/'draft.json',{'kind':'local_editable_benchmark_draft','published':False,'portable':False,
        'project_id':snapshot['id'],'revision':snapshot['revision'],'snapshot_hash':digest(snapshot),
        'workspace':str(store.root),'project_snapshot':'project_snapshot.json','artifact_blobs':'artifacts',
        'runtime_spec':'runtime_spec.json','run_request':'request.json','dependencies':'compile_manifest.json',
        'scope':'Selected runtime artifacts and their transitive source specifications are copied; complete history stays in the workspace. Reload with autobench.cli run; native environments and pinned local asset paths remain required. Changes create new project revisions.'})


def compile_project(store, snapshot: dict, out: Path, task_family='auto', case_id=None) -> dict:
    """Compile frozen artifacts independently of controller availability.

    Unknown task semantics are preserved as a preparation plan with request=None.
    No unsupported multi-stage task is converted into the legacy cabinet task.
    """
    if task_family not in ('auto','bound_cabinet_close','declarative'):
        raise ValueError('Unknown task family: '+task_family)
    if digest(store.get(snapshot['id'],snapshot['revision']))!=digest(snapshot):
        raise ValueError('Snapshot differs from immutable stored revision')
    content={};refs=[];declared_ids={};overrides={}
    if case_id:
        entry=snapshot['artifacts'].get(case_id)
        if not entry or entry['type']!='TaskSpec':raise ValueError('Selected case must be an existing TaskSpec')
        overrides=copy.deepcopy(store.read_blob(entry['content_hash']).get('run_bindings',{}))
        if set(overrides)-{'scene','score','protocol','robot_profile','scene_instance','binding'}:raise ValueError('Unsupported case binding')
        overrides['task']=case_id
    required={'scene':'SceneSpec','task':'TaskSpec','score':'ScoreSpec','protocol':'ProtocolSpec',
              'robot_profile':'RobotProfile','scene_instance':'SceneInstance','binding':'BindingMap'}
    for aid,kind in required.items():
        actual_id='scene.layout' if aid=='scene' and 'scene.layout' in snapshot['artifacts'] else (aid if aid in snapshot['artifacts'] else {'scene_instance':'scene.instance','binding':'scene.bindings'}.get(aid,aid))
        actual_id=overrides.get(aid,actual_id);declared_ids[aid]=actual_id
        if actual_id not in snapshot['artifacts']:raise ValueError('Missing artifact: '+aid)
        entry=snapshot['artifacts'][actual_id]
        _equal(entry['type'],kind,aid+' type')
        if entry.get('freshness')=='stale':raise ValueError('Stale artifact: '+aid)
        for ref in entry.get('inputs',[]):
            current=snapshot['artifacts'][ref['id']]
            if any(current[k]!=ref[k] for k in ('version','content_hash')):raise ValueError('Stale dependency: '+aid)
        content[aid]=store.read_blob(entry['content_hash'])
        refs.append({k:entry[k] for k in ('id','version','content_hash')})
    legacy=content['score'].get('implementation')=='integration.task_support:ClosedReleasedStable'
    if task_family=='bound_cabinet_close' or (task_family=='auto' and legacy and content['robot_profile'].get('robot')=='droid' and not content['task'].get('stages')):
        if case_id not in (None,'task') or any(k!='task' for k in overrides):raise ValueError('Legacy cabinet runtime only supports its original bound case')
        result=compile_bound_cabinet(store,snapshot,out)
        result['readiness']={'executable':True,'blockers':[],'physical_validation':'existing_family_not_this_snapshot'}
        return result
    from .runtime.declarative import VERSION, analyze, resolve_predicate_bindings
    source_scene_id=declared_ids['scene_instance']
    if snapshot['artifacts'][source_scene_id].get('producer',{}).get('kind')!='tool':
        raise ValueError('Runtime SceneInstance must be a tool-owned source; author placements in SceneSpec')
    from .runtime.assembly import assemble_scene
    actual_scene,source_dependencies,prepare_actions,asset_refs=assemble_scene(store,snapshot,content['scene'],content['scene_instance'])
    refs.extend(asset_refs)
    task=copy.deepcopy(content['task']);protocol=copy.deepcopy(content['protocol'])
    task.setdefault('max_sim_s',protocol.get('episode_seconds',60))
    spec={'schema_version':VERSION,'project_id':snapshot['id'],'project_revision':snapshot['revision'],
          'snapshot_hash':digest(snapshot),'selected_case':declared_ids['task'],'artifact_inputs':refs,'task':task,'score':content['score'],
          'protocol':protocol,'robot_profile':content['robot_profile'],'bindings':content['binding'],
          'scene':actual_scene,
          'authored_scene':content['scene'],'development_assistance':'Disclosed privileged reference controllers; no visual-policy claim',
          'acceptance':{'episodes':['reference','stopped_actions'],'same_environment_reset':True}}
    if spec['score'].get('implementation')=='robolab.conditionals+strict-events.v1':
        spec['score']=copy.deepcopy(spec['score'])
        spec['score']['predicates']=resolve_predicate_bindings(spec['score']['predicates'],spec['bindings'])
    if content['scene'].get('entities') is not None:
        _equal(content['scene']['entities'],spec['scene']['entities'],'authored scene entities')
    # Check the transitive source DAG, including tool-imported asset provenance.
    seen=set()
    def verify_source(ref):
        if ref['id'] in seen:return
        entry=snapshot['artifacts'][ref['id']]
        if any(entry[k]!=ref[k] for k in ('version','content_hash')) or entry.get('freshness')=='stale':
            raise ValueError('Stale transitive source: '+ref['id'])
        seen.add(ref['id'])
        store.read_blob(entry['content_hash'])
        for dependency in entry.get('inputs',[]):verify_source(dependency)
    for ref in refs:verify_source(ref)
    readiness=analyze(spec)
    if spec['score'].get('implementation') in ('autobench.handle-transfer.v1','autobench.handle-transfer.v2') and not prepare_actions:
        import yaml
        from .runtime.scene_checks import check_handle_scene
        paths=yaml.safe_load((Path(__file__).resolve().parents[2]/'configs/local_paths.yaml').read_text())
        readiness['scene_task_consistency']=check_handle_scene(spec,store.root,paths)
    dependencies=source_dependencies
    if spec['robot_profile']['robot']=='g1_dex1' and not any(x.get('capability')=='experimental_robot_opt_in' for x in readiness['blockers']):
        from .runtime.g1_dex1 import candidate_resources
        try:dependencies.update(candidate_resources(spec['robot_profile'])['dependency_sha256'])
        except (ValueError,OSError,KeyError) as exc:readiness['blockers'].append({'capability':'g1_dex1_candidate','reason':str(exc)})
    readiness['prepare_actions']=prepare_actions
    for entity in spec['scene'].get('entities',[]):
        if entity['kind'].startswith('usd_'):
            path=Path(entity['usd_path']).resolve()
            if not path.is_file():
                readiness['blockers'].append({'entity':entity['id'],'capability':'asset_file','path':str(path)})
                continue
            if entity.get('sha256')!=_sha(path):raise ValueError('USD content hash mismatch: '+entity['id'])
            entity['usd_path']=str(path)
            # Freeze the asset's complete sibling tree (textures and referenced layers).
            for dep in path.parent.rglob('*'):
                if dep.is_file():dependencies[str(dep.resolve())]=_sha(dep)
    readiness['executable']=not readiness['blockers']
    spec['readiness']=readiness;spec['dependency_sha256']=dependencies
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
    atomic_json(out/'runtime_spec.json',spec)
    request=None
    if readiness['executable']:
        request={'backend':'isaac','robot':spec['robot_profile']['robot'],'task':'declarative',
            'assets':{'entities':[e['id'] for e in spec['scene']['entities']]},'task_file':str(out/'runtime_spec.json'),
            'episodes':2,'wall_timeout_s':1200,'project_id':snapshot['id'],'project_revision':snapshot['revision'],
            'snapshot_hash':digest(snapshot),'spec_sha256':_sha(out/'runtime_spec.json'),
            'budget_workspace':str(store.root),'budget_group':protocol.get('budget_group',snapshot['id']),
            'reserved_simulation_seconds':task['max_sim_s']*2,
            'protocol':{'timing':'synchronous','action_mode':protocol['action_mode'],'policy':'privileged_reference',
                        'control_hz':protocol['control_hz'],'physics_hz':1/protocol['physics_dt']}}
    atomic_json(out/'request.json',request)
    manifest={'kind':'deterministic_project_compile_not_simulation','task_family':'declarative',
        'project_id':snapshot['id'],'project_revision':snapshot['revision'],'snapshot_hash':digest(snapshot),
        'artifact_inputs':refs,'readiness':readiness,'dependency_sha256':dependencies,
        'compiler_sha256':_sha(__file__),'spec_sha256':_sha(out/'runtime_spec.json'),
        'request_sha256':_sha(out/'request.json'),'spec_file':str(out/'runtime_spec.json'),'request_file':str(out/'request.json')}
    atomic_json(out/'compile_manifest.json',manifest)
    _save_local_draft(store,snapshot,out,manifest)
    return {'spec':spec,'request':request,'manifest':manifest,'readiness':readiness}
