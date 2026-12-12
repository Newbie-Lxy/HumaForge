"""Offline verification of recorded native Dex1 fixture evidence; no new score."""
import json,math,sys
from pathlib import Path
from autobench.scoring import StrictMonitor
from autobench.runtime.g1_dex1 import sha

def audit(run):
 run=Path(run);spec=json.loads((run/'frozen_spec.json').read_text());reports=[];resets=[]
 for episode in (0,1):
  directory=run/f'episode_{episode}';rows=[json.loads(l) for l in (directory/'control.jsonl').open()];physics=[json.loads(l) for l in (directory/'physics.jsonl').open()]
  resets.append(json.loads((directory/'reset.json').read_text()))
  monitor=StrictMonitor(spec['score']['rule'],max_gap_s=.02001);success=[]
  for row in rows:
   result=monitor.update(row['time_s'],row['predicates'])
   if 'score' in row:assert result==row['score'],'Recorded strict score disagrees with independent replay'
   if result['success']:success.append(row['time_s'])
  assert len(rows)==271 and len(physics)==1080
  for i,row in enumerate(physics,1):assert row['sample']==i and abs(row['time_s']-i*.005)<1e-9
  hold_forces=[]
  for row in physics:
   if 2.84<=row['time_s']<=3.8:
    a=row['forces_N']['right_pad_1__test_object'][0][0];b=row['forces_N']['right_pad_2__test_object'][0][0]
    hold_forces.append({'left_normal_N':math.sqrt(sum(v*v for v in a)),'right_normal_N':math.sqrt(sum(v*v for v in b)),'opposing_dot':sum(x*y for x,y in zip(a,b))})
  z=[r['object_state'][2] for r in rows if not r.get('initial')]
  observed_release=[r['time_s'] for r in rows if r['time_s']>3.8 and not r['predicates']['pad1'] and not r['predicates']['pad2'] and r.get('object_state',[0,0,99])[2]<.54]
  reports.append({'episode':episode,'score_success_interval_s':[success[0],success[-1]] if success else None,'max_height_m':max(z),'release_after_hold':bool(success and observed_release and min(observed_release)>max(success)),'actual_hold_bilateral_normal_contacts':all(x['left_normal_N']>.1 and x['right_normal_N']>.1 and x['opposing_dot']<0 for x in hold_forces),'control_steps':270,'physics_steps':1080})
 assert resets[0]==resets[1],'Reset states differ'
 assert reports[0]['score_success_interval_s'] and reports[0]['release_after_hold'] and reports[0]['actual_hold_bilateral_normal_contacts']
 assert reports[1]['score_success_interval_s'] is None and reports[1]['max_height_m']<.54
 result={'status':'passed_offline_replay_of_actual_physics','scope':spec['scope'],'same_reset_exact':True,'reports':reports,'full_g1_acceptance':False,'user_asset_acceptance':False,'input_sha256':{str(p.relative_to(run)):sha(p) for p in run.rglob('*') if p.is_file()},'audit_source_sha256':sha(__file__)}
 return result

if __name__=='__main__':
 result=audit(sys.argv[1]);Path(sys.argv[2]).write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k!='input_sha256'}))
