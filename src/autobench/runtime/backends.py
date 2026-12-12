"""Reuse installed simulation entrypoints and their resource locks, in isolation."""
from __future__ import annotations
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import time

CAPABILITIES = {
 'isaac': {'robots': ['droid', 'g1', 'g1_dex1'], 'tasks': ['cabinet_close', 'g1_walk_close', 'bound_cabinet_close', 'declarative'],
           'droid_action': 'absolute_tcp_wxyz_gripper', 'g1_action': 'base_reference_and_arm_joints_19',
           'launcher': 'run.sh', 'primary': True},
 'bigym2': {'robots': ['g1'], 'tasks': ['native_task_json', 'cabinet_close', 'g1_walk_close'],
            'action': 'native_normalized (task-specific dimensions; cabinet 21, move_plate 20)', 'launcher': 'eval_migration/run.sh or artisan_bridge/run.sh',
            'primary': False}}


class BackendAdapter:
    def __init__(self, paths: dict):
        self.paths = {k: Path(v).resolve() for k,v in paths.items()}

    def describe_capabilities(self):
        from .declarative import VERSION, CONTROLLERS, PROFILES
        from .authoring import describe_authoring
        capabilities=json.loads(json.dumps(CAPABILITIES))
        capabilities['isaac']['declarative']={'schema_version':VERSION,'controllers':CONTROLLERS,'profiles':PROFILES,
            'validation':'implementation available; each compiled task requires its own physical acceptance',
            'unsupported':['g1_grasp','g1_open_door','g1_place'],
            'experimental_variants':{'g1_dex1':'33-joint native mechanical candidate; 21-channel action and bounded native TCP IK. Isolated hand fixture and a 6-second stationary whole-body balance/right-finger closure preflight passed. New user-object grasp, walking and complete task remain unverified. Explicit opt-in required; never substitute for original g1.'},
            'score':'Original RoboLab conditionals + autobench.strict-events.v1','authoring':describe_authoring()}
        from autobench.robot_catalog import RobotCatalog
        capabilities["robot_models"] = RobotCatalog().list()
        return capabilities

    def prepare(self, request: dict, out: Path):
        """Validate and return argv/cwd without launching a simulator."""
        for field in ('backend','robot','task','assets','protocol'):
            if field not in request: raise ValueError(f'Missing explicit request field: {field}')
        backend,robot,task = (request[x] for x in ('backend','robot','task'))
        if backend not in CAPABILITIES: raise ValueError(f'Unsupported backend {backend}; no fallback')
        if robot not in CAPABILITIES[backend]['robots']: raise ValueError('Unsupported robot/backend combination')
        if task not in CAPABILITIES[backend]['tasks']: raise ValueError('Unsupported task; requires a registered adapter')
        root = self.paths['robolab' if backend=='isaac' else 'bigym2']
        episodes = request.get('episodes',1)
        if type(episodes) is not int or not 1 <= episodes <= 10: raise ValueError('episodes must be 1..10')
        protocol=request['protocol']
        if protocol.get('timing') != 'synchronous': raise ValueError('Only frozen synchronous protocol supported')
        expected = 'absolute_tcp_wxyz_gripper' if robot=='droid' else ('base_reference_and_arm_joints_19' if backend=='isaac' else 'native_normalized_21')
        if robot=='g1_dex1':
            if task!='declarative':raise ValueError('Experimental Dex1 is available only through an explicit declarative profile')
            expected='base_reference_arm_joints_and_dex1_closure_21'
        if task == 'native_task_json': expected = 'native_normalized'
        if protocol.get('action_mode') != expected: raise ValueError('Action protocol mismatch: expected '+expected)
        if protocol.get('policy') not in ('privileged_reference','hold','configured_native'):
            raise ValueError('Explicit supported policy required')
        if task != 'native_task_json' and protocol['policy'] != 'privileged_reference':
            raise ValueError('Existing cabinet runner supports disclosed privileged_reference only')
        expected_hz = 15 if robot=='droid' else 50
        if protocol.get('control_hz',expected_hz)!=expected_hz:
            raise ValueError('Control frequency does not match registered runner')
        output = str(Path(out).resolve()/'simulation')
        if task == 'native_task_json':
            shape=protocol.get('action_shape')
            if not isinstance(shape,list) or len(shape)!=1 or type(shape[0]) is not int or shape[0]<=0:
                raise ValueError('Native task requires explicit positive action_shape')
            cfg = Path(request['task_file']).resolve()
            data = json.loads(cfg.read_text())
            for camera in data.get('cameras',[]):
                if set(camera.get('data_types',['rgb']))-{'rgb'}:raise ValueError('Camera outputs outside RGB whitelist')
            allowed_groups={'image_obs': {'image_safe'}, 'proprio_obs': {'joint_pos','joint_vel'}}
            for group, cfg_obs in data.get('observations',{}).items():
                if group not in allowed_groups: raise ValueError('Observation group outside public whitelist: '+group)
                for term in cfg_obs.get('terms',{}).values():
                    if term.get('function') not in allowed_groups[group]:
                        raise ValueError('Observation function outside public whitelist')
                    if term.get('params',{}).get('data_type','rgb') != 'rgb':
                        raise ValueError('Default public protocol allows RGB, not privileged depth')
            if data.get('policy',{}).get('gt_export') or data.get('policy',{}).get('enable_gt_state'):
                raise ValueError('GT must not be exposed to the public policy')
            if protocol['policy']=='hold' and data.get('policy',{}).get('kind')!='hold':
                raise ValueError('Frozen hold protocol does not match task policy')
            cmd=['bash',str(root/'eval_migration/run.sh'),'--task',str(cfg),'--episodes',str(episodes),
                 '--seed',str(request.get('seed',620000)),'--out',output]
        elif task in ('bound_cabinet_close','declarative'):
            if task=='bound_cabinet_close' and robot!='droid': raise ValueError('Bound single-door runner currently requires DROID')
            frozen=Path(request['task_file']).resolve()
            details=json.loads(frozen.read_text())
            for field in ('project_id','project_revision','snapshot_hash'):
                if not request.get(field) or request[field]!=details.get(field): raise ValueError('Frozen project identity mismatch: '+field)
            if task=='declarative':
                from .declarative import analyze
                readiness=analyze(details)
                if not readiness['executable']:raise ValueError('Unsupported capabilities: '+json.dumps(readiness['blockers']))
                if request.get('spec_sha256')!=hashlib.sha256(frozen.read_bytes()).hexdigest():raise ValueError('Frozen runtime spec hash mismatch')
                if robot!=details['robot_profile']['robot']:raise ValueError('Robot does not match frozen runtime')
                for path,expected_hash in details.get('dependency_sha256',{}).items():
                    if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=expected_hash:raise ValueError('Frozen dependency changed: '+path)
            episode_modes=request.get('episode_modes',['reference','stopped_actions'])
            if not isinstance(episode_modes,list) or len(episode_modes)!=episodes or any(m not in ('reference','stopped_actions') for m in episode_modes):
                raise ValueError('Explicit episode modes must match the reserved count')
            record_video=request.get('record_video',False)
            if type(record_video) is not bool:raise ValueError('record_video must be boolean')
            if not request.get('budget_workspace') or not request.get('budget_group'):raise ValueError('New asset requires frozen simulation budget')
            script=Path(__file__).resolve().parents[3]/'scripts/isaac_task_run.py'
            execution={'episode_modes':episode_modes,'video_mode':'viewport' if record_video else 'none',
                'budget_workspace':request['budget_workspace'],'budget_group':request['budget_group']}
            if 'seed' in request:
                if type(request['seed']) is not int or not 0<=request['seed']<2**31:raise ValueError('seed must be a nonnegative 31-bit integer')
                execution['seed']=request['seed']
            cmd=['bash',str(root/'run.sh'),str(script),'--spec',str(frozen),'--out',output,
                 '--execution-json',json.dumps(execution)]
        elif backend == 'isaac':
            usd=Path(request['assets']['usd_dir']).resolve()
            if not usd.is_dir(): raise ValueError('Converted USD directory missing')
            if robot=='droid':
                if task!='cabinet_close': raise ValueError('DROID has no walking mode')
                cmd=['bash',str(root/'run.sh'),'integration/run_close_task.py','--usd-dir',str(usd),
                     '--angles',*[str(x) for x in request.get('initial_angles',[.55]*episodes)],'--out',output]
            else:
                cmd=['bash',str(root/'run.sh'),'integration/run_g1_close.py','--cabinet','--usd-dir',str(usd),
                     '--episodes',str(episodes),'--out',output]
                if task=='g1_walk_close':cmd.append('--walk')
        else:
            if request['assets'].get('asset_id')!='text_cabinet':
                raise ValueError('BiGym2 cabinet reference is bound to historical text_cabinet only')
            cmd=['bash',str(root/'artisan_bridge/run.sh'),'close','--episodes',str(episodes),'--out',output]
            if task=='g1_walk_close':cmd.append('--walk')
        return cmd,root

    def freeze_budget(self, request: dict) -> dict:
        """Derive reservation from the actual executable protocol, never caller credit."""
        request=json.loads(json.dumps(request))
        episodes=request.get('episodes',1)
        if type(episodes) is not int or not 1<=episodes<=10:raise ValueError('episodes must be 1..10')
        task=request['task']
        if task=='native_task_json':
            duration=json.loads(Path(request['task_file']).read_text()).get('timeout_s',600.)
        elif task in ('bound_cabinet_close','declarative'):
            duration=json.loads(Path(request['task_file']).read_text())['task']['max_sim_s']
        elif request['backend']=='bigym2':duration=90.
        else:duration=60. if task=='g1_walk_close' else 40.
        if type(duration) not in (int,float) or not math.isfinite(duration) or duration<=0:
            raise ValueError('Actual episode duration must be finite and positive')
        minimum=duration*episodes
        claimed=request.get('reserved_simulation_seconds',minimum)
        if type(claimed) not in (int,float) or not math.isfinite(claimed) or claimed<minimum:
            raise ValueError('Reservation below actual protocol duration')
        if request.get('initial_angles') is not None and len(request['initial_angles'])!=episodes:
            raise ValueError('Initial-angle count differs from reserved episodes')
        request['reserved_simulation_seconds']=minimum
        request['budget_workspace']=request.get('budget_workspace') or str(Path(__file__).resolve().parents[3]/'workspace')
        request['budget_group']=request.get('budget_group') or 'robot_wiring'
        return request

    def run(self, request: dict, out: Path) -> dict:
        request=self.freeze_budget(request)
        out=Path(out).resolve()
        cmd,root=self.prepare(request,out)
        timeout=request.get('wall_timeout_s',900)
        if not isinstance(timeout,(int,float)) or not 0<timeout<=7200:raise ValueError('wall_timeout_s must be finite, 0..7200')
        if out.exists(): raise FileExistsError('Output already exists: '+str(out))
        from autobench.jobs import JobStore,canonical,budget_limits_for_group
        store=JobStore(request['budget_workspace'])
        with store.db() as db:
            db.execute('INSERT OR IGNORE INTO budget_groups VALUES(?,?,?)',(request['budget_group'],canonical(budget_limits_for_group(request['budget_group'])), '{}'))
            store._charge(db,request['budget_group'],'simulation_runs',request.get('episodes',1))
            store._charge(db,request['budget_group'],'simulation_seconds',request['reserved_simulation_seconds'])
        out.mkdir(parents=True,exist_ok=False)
        raw=json.dumps(request,sort_keys=True,ensure_ascii=False).encode()
        (out/'request.json').write_bytes(raw)
        manifest={'schema_version':1,'backend':request['backend'],'request_sha256':hashlib.sha256(raw).hexdigest(),
                  'command':cmd,'cwd':str(root),'timeout_s':timeout,'evidence_kind':'actual_new_entrypoint',
                  'policy':request['protocol']['policy'],'generation_model_called':False,
                  'project_id':request.get('project_id'),'project_revision':request.get('project_revision'),'snapshot_hash':request.get('snapshot_hash'),
                  'budget_group':request.get('budget_group'),'reserved_simulation_seconds':request.get('reserved_simulation_seconds')}
        if request.get('task_file') and request['task'] in ('declarative','bound_cabinet_close'):
            frozen_spec=json.loads(Path(request['task_file']).read_text())
            manifest['artifact_inputs']=frozen_spec.get('artifact_inputs',[])
            manifest['selected_case']=frozen_spec.get('selected_case','task')
        source_files=[Path(__file__), root/('integration/run_g1_close.py' if request['robot'] in ('g1','g1_dex1') else 'integration/run_close_task.py')] if request['backend']=='isaac' else [Path(__file__),root/'robolab_mujoco/runner.py',root/'robolab_mujoco/task_config.py']
        if request.get('task_file'): source_files.append(Path(request['task_file']))
        if request['task']=='declarative':source_files += [Path(__file__).with_name('declarative.py'),Path(__file__).with_name('isaac_declarative.py'),Path(__file__).with_name('native_resources.py'),Path(__file__).with_name('handle_transfer.py'),Path(__file__).with_name('droid_feedback.py'),Path(__file__).parents[1]/'scoring.py']
        if request['task']=='declarative':
            source_files += [root/p for p in ('robolab/eval/episode.py','robolab/eval/base_client.py',
                'robolab/core/task/task.py','robolab/core/environments/config.py','robolab/core/environments/runtime.py')]
        if request.get('robot')=='g1_dex1':source_files += [Path(__file__).with_name('g1_dex1.py'),Path(__file__).with_name('g1_dex1_kinematics.py')]
        source_files += [Path(x) for x in cmd if x.endswith('.py') and Path(x).is_absolute()]
        if request['backend']=='isaac':source_files += [root/'integration/task_support.py',root/'integration/reference_close.py']
        if request['backend']=='isaac' and request['robot']=='droid':
            source_files.append(root/'robolab/robots/droid.py')
            robot_usd=root/'assets/robots/franka_robotiq_2f_85_flattened.usd'
            manifest['native_runtime_dependency_sha256']={str(robot_usd):hashlib.sha256(robot_usd.read_bytes()).hexdigest()}
        if request['task']=='declarative' and request['robot'] in ('g1','g1_dex1'):
            source_files += [root/'integration/wbc/robot.py',root/'integration/wbc/controller.py',root/'integration/wbc/manipulation.py']
            source_files += list((root/'integration/wbc/runtime').glob('*.py'))+list((root/'integration/wbc/runtime').glob('*.yaml'))
            dependencies=list((root/'converted/g1_gear').rglob('*.usd'))
            weights=root.parent/'bigym2_repro/bigym/loco/assets'
            dependencies += [weights/('GR00T-WholeBodyControl-'+kind+'.onnx') for kind in ('Balance','Walk')]
            manifest['native_runtime_dependency_sha256']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in dependencies if p.is_file()}
        manifest['input_source_sha256']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files if p.is_file()}
        source_dir=out/'source';source_dir.mkdir()
        manifest['source_snapshots']={}
        for source_file in source_files:
            if source_file.is_file():
                name=hashlib.sha256(str(source_file).encode()).hexdigest()[:12]+'_'+source_file.name
                shutil.copy2(source_file,source_dir/name)
                manifest['source_snapshots'][str(source_file)]='source/'+name
        manifest['component_commit']=subprocess.run(['git','rev-parse','HEAD'],cwd=root,text=True,capture_output=True).stdout.strip()
        manifest['component_status']=subprocess.run(['git','status','--porcelain','--untracked-files=normal'],cwd=root,text=True,capture_output=True).stdout.splitlines()
        (out/'launch_manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
        start=time.monotonic()
        with (out/'process.log').open('wb') as log:
            proc=subprocess.Popen(cmd,cwd=root,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                code=proc.wait(timeout=timeout)
                manifest.update(exit_code=code,job_status='completed' if code==0 else 'failed')
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                try:proc.wait(timeout=15)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                manifest.update(exit_code=proc.returncode,job_status='timeout',diagnostic='infrastructure_wall_timeout')
        manifest['wall_elapsed_s']=time.monotonic()-start
        results=[]
        sim=out/'simulation'
        if (sim/'episode_results.jsonl').is_file():
            results=[json.loads(line) for line in (sim/'episode_results.jsonl').read_text().splitlines() if line.strip()]
        summary=sim/'summary.json'
        if summary.is_file():manifest['native_summary']=json.loads(summary.read_text())
        manifest['episodes']=results
        if request['task']=='declarative' and not (sim/'summary.json').is_file():manifest.update(job_status='failed',diagnostic='missing_required_declarative_summary')
        if request['task']=='native_task_json' and results:
            actual_shapes=[x.get('action_contract',{}).get('target',{}).get('shape') for x in results]
            manifest['actual_action_shapes']=actual_shapes
            if any(x != request['protocol'].get('action_shape') for x in actual_shapes):
                manifest.update(job_status='failed',diagnostic='frozen_action_shape_mismatch')
        manifest['task_success']=None
        if results:manifest['task_success']=all(x.get('success') is True for x in results)
        elif 'native_summary' in manifest:
            data=manifest['native_summary']
            if request['task'] in ('bound_cabinet_close','declarative'):
                manifest['task_success']=data.get('positive_pass') is True
                manifest['negative_control_pass']=data.get('negative_pass') is True
            elif 'successes' in data:manifest['task_success']=data['successes']==request.get('episodes',1)
            elif 'task_score' in data:manifest['task_success']=data['task_score']==1
        if manifest['job_status']!='completed':manifest['task_success']=False
        manifest['physical_success_claim']=manifest['task_success'] is True
        (out/'run_manifest.json').write_text(json.dumps(manifest,indent=2,ensure_ascii=False))
        return manifest
