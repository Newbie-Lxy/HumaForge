#!/usr/bin/env python3
"""Audit actual new-asset records and replay the original score, never dynamics."""
import argparse,ast,hashlib,json,sys,re
from pathlib import Path
from types import SimpleNamespace
import torch
p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--robolab',required=True);p.add_argument('--out',required=True);p.add_argument('--expect-reference-failure',action='store_true');a=p.parse_args()
root=Path(a.run);summary=json.loads((root/'simulation/summary.json').read_text());spec=json.loads((root/'simulation/frozen_spec.json').read_text())
launch=json.loads((root/'launch_manifest.json').read_text());run=json.loads((root/'run_manifest.json').read_text())
assert run['exit_code']==0 and run['job_status']=='completed'
request=json.loads((root/'request.json').read_text())
spec_source=root/launch['source_snapshots'][request['task_file']]
assert summary['spec_sha256']==hashlib.sha256(spec_source.read_bytes()).hexdigest()
assert json.loads(spec_source.read_text())==spec
assert spec['snapshot_hash']==launch['snapshot_hash'] and spec['project_id']==launch['project_id'] and spec['project_revision']==launch['project_revision']
assert summary['same_environment_reset'] is True
actual_seed=summary.get('actual_seed')
if actual_seed is None:
 match=re.search(r'Environment seed\s*:\s*(\d+)',(root/'process.log').read_text(errors='replace'))
 actual_seed=int(match.group(1)) if match else None
assert actual_seed==spec['task']['seed'], f"actual_seed_mismatch: requested={spec['task']['seed']}, observed={actual_seed}"
for original,relative in launch['source_snapshots'].items():
 assert hashlib.sha256((root/relative).read_bytes()).hexdigest()==launch['input_source_sha256'][original]
source_key=next(k for k in launch['source_snapshots'] if k.endswith('/integration/task_support.py'))
source=root/launch['source_snapshots'][source_key]
assert hashlib.sha256(source.read_bytes()).hexdigest()==summary['score_source_sha256']
tree=ast.parse(source.read_text())
node=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='ClosedReleasedStable')
protocol=next(ast.literal_eval(x.value) for x in tree.body if isinstance(x,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='PROTOCOL' for t in x.targets))
class Base:
 def __init__(self,*args):pass
current={}
def measure(env):return tuple(torch.tensor([current[k]],dtype=torch.float32) for k in ('door_rad','door_vel_rad_s','robot_contact_N','hand_plane_distance_m'))
ns={'torch':torch,'ManagerTermBase':Base,'measurements':measure,'PROTOCOL':protocol}
exec(compile(ast.Module(body=[node],type_ignores=[]),str(source),'exec'),ns)
results=[]
assert len(summary['episodes'])==request.get('episodes',2)
for episode,recorded in enumerate(summary['episodes']):
 kind=recorded['kind']
 assert kind in ('reference','stopped_action_failure') and recorded['episode']==episode
 directory=root/'simulation'/f'episode_{episode}_{kind}'
 states=json.loads((directory/'states.json').read_text());physics=json.loads((directory/'physics_substeps.json').read_text());resets=json.loads((directory/'resets.json').read_text());result=json.loads((directory/'summary.json').read_text())
 assert len(physics)==8*len(states)>0
 assert all(abs(x['door_rad']-spec['task']['initial_angle_rad'])<1e-6 and x['held_s']==0 and not x['touched'] for x in resets)
 assert len(resets)>=2, 'original runner actual resets must be retained'
 assert all(len(x['action'])==8 for x in states)
 assert abs(states[-1]['time_s']-len(states)/15)<1e-6
 env=SimpleNamespace(num_envs=1,device='cpu',step_dt=1/15);score=ns['ClosedReleasedStable'](None,env);trace=[]
 for row in states:
  current.update(row);passed=bool(score(env)[0])
  trace.append({'time_s':row['time_s'],'success':passed,'hold_s':float(score.held[0]),'contact_seen':bool(score.touched[0]),'implementation':'integration.task_support:ClosedReleasedStable','evidence_kind':'deterministic_original_score_replay_of_actual_recorded_states'})
 assert trace[-1]['success']==result['success']
 assert abs(trace[-1]['hold_s']-result['held_s'])<1e-6
 assert result['success']==(kind=='reference' and not a.expect_reference_failure)
 if kind=='stopped_action_failure':
  assert len(states)==round(spec['task']['max_sim_s']*15) and not any(x['success'] for x in trace)
 elif not a.expect_reference_failure:
  assert any(x['robot_contact_N']>.1 for x in physics)
  assert abs(states[-1]['door_rad'])<=.08
  assert states[-1]['hand_plane_distance_m']>=.08
 (directory/'scoring_trace.json').write_text(json.dumps(trace,indent=2))
 contact_bodies=sorted({k for x in physics for k in x['robot_body_forces_N']})
 results.append({'episode':episode,'kind':kind,'success':result['success'],'steps':len(states),'sim_seconds':len(states)/15,'physical_samples':len(physics),'final':result['final'],'held_s':result['held_s'],'score_replay_matches':True,'reset_count':len(resets),'peak_substep_contact_N':max(x['robot_contact_N'] for x in physics),'contact_bodies':contact_bodies,'videos':[str(x) for x in directory.glob('*.mp4')]})
positives=[r for r in results if r['kind']=='reference'];negatives=[r for r in results if r['kind']=='stopped_action_failure']
report={'pass':True,'evidence_consistent':True,'audit_source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'positive_robot_success':all(r['success'] for r in positives) if positives else None,'negative_control_pass':all(not r['success'] for r in negatives) if negatives else None,'acceptance_pass':bool(positives and negatives and all(r['success'] for r in positives) and all(not r['success'] for r in negatives)),'source_snapshots_verified':True,'same_environment_reset':True,'actual_seed':actual_seed,'kind':'actual_new_asset_robot_execution_and_independent_readback','candidate_id':spec['asset']['candidate_id'],'project_id':spec['project_id'],'project_revision':spec['project_revision'],'snapshot_hash':spec['snapshot_hash'],'source_score_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'room_source_sha256':spec['scene']['room_source_sha256'],'episodes':results,'limitations':['Development case, privileged reference, not autonomous visual policy or held-out generalization','Original score AST executed on recorded measured states, no physical state injection','Initial state set only by normal reset; passive joint stiffness zero; source scripts and conversion evidence separately preserved']}
Path(a.out).write_text(json.dumps(report,indent=2));print(json.dumps({'pass':True,'episodes':[(x['kind'],x['success']) for x in results]}))
