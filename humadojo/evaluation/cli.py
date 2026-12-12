"""Offline HumaDojo evaluation; never launches policy/model/simulation."""
import argparse,gzip,json,hashlib,sys
from pathlib import Path
from engine import Judge
from rules import SPECS
from episodes import Store,atomic_json,file_sha
from aggregate_report import summarize_episode_records

ROOT=Path(__file__).resolve().parent
OFFICIAL_SEEDS=(1001,1002,1003)

def contract(task):
 s=SPECS[task];j=Judge(s)
 return dict(task_id=task,score_policy='goal-first: success base100; otherwise component progress capped99; explicit penalties still subtract',development_budget_s=s.budget_s,stable_s=s.hold_s,formal_budget_frozen=False,
  seed_policy={'official_seeds':list(OFFICIAL_SEEDS),'instance_ids':['E1','E2','E3'],'selector_revision':'seed-instances-20261107-r1','same_seed_reproducible':True},
  result_fields=['success','final_progress','peak_progress','components','events','termination_reason'],
  components=[dict(name=n,weight=w,expression=e)for n,w,e in s.components],events=s.events,goal=s.goal,
  invalid=s.invalid,penalties={k:dict(points=v[0],expression=v[1])for k,v in s.penalties.items()},penalty_cap=s.penalty_cap,required_private_measurements=sorted(j.required),notes=s.notes,
  status='process scoring contract')

def replay(trace,task,max_gap,purpose):
 j=Judge(SPECS[task],max_gap=max_gap);count=0;first=None;errors=[];last=None
 opener=gzip.open if str(trace).endswith('.gz')else open
 with opener(trace,'rt')as stream:
  for line in stream:
   row=json.loads(line);f=row.get('measurements',row);last=j.update(f);count+=1
   if last.get('scoring_error'):errors.append(dict(line=count,error=last['scoring_error']));break
   if first is None and last['terminated']:first=last.copy()
 if count<2:errors.append(dict(error='missing trajectory'))
 return dict(task_id=task,purpose=purpose,source_trace=str(Path(trace).resolve()),source_sha256=file_sha(trace),
  judge_hash=hashlib.sha256((ROOT/'engine.py').read_bytes()+json.dumps(contract(task),sort_keys=True).encode()).hexdigest(),
  max_gap_s=max_gap,records=count,first_terminal=first,last=last,errors=errors,
  formal_admitted=False,model_calls_added=0,simulation_steps_added=0,
  interpretation='Fixture verdict only; not robot/model task success'if purpose=='fixture'else'Candidate offline judgment; admission audit still required')

def status():
 registry=ROOT/'task_registry.json'
 if registry.exists():
  result=json.loads(registry.read_text());result['inventory_source']=str(registry);return result
 return dict(rule_count=len(SPECS),official_seeds=list(OFFICIAL_SEEDS),
             tasks=[dict(task_id=t,budget_s=SPECS[t].budget_s) for t in sorted(SPECS)])

def main():
 p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
 sub.add_parser('status');c=sub.add_parser('contract');c.add_argument('--task',choices=sorted(SPECS),required=True)
 r=sub.add_parser('replay');r.add_argument('--task',choices=sorted(SPECS),required=True);r.add_argument('--trace',required=True);r.add_argument('--max-gap',type=float,required=True);r.add_argument('--purpose',choices=['fixture','development'],required=True);r.add_argument('--out',required=True)
 aagg=sub.add_parser('aggregate');aagg.add_argument('--records',required=True,help='JSON list of terminal episode records');aagg.add_argument('--task');aagg.add_argument('--out')
 plan=sub.add_parser('plan');plan.add_argument('--identities',required=True);plan.add_argument('--store',required=True);plan.add_argument('--force-rerun',action='store_true')
 a=p.parse_args()
 if a.command=='status':result=status()
 elif a.command=='contract':result=contract(a.task)
 elif a.command=='replay':
  result=replay(a.trace,a.task,a.max_gap,a.purpose);atomic_json(a.out,result)
 elif a.command=='aggregate':
  payload=json.loads(Path(a.records).read_text())
  records=payload.get('episodes',payload) if isinstance(payload,dict) else payload
  result=summarize_episode_records(records,task_id=a.task)
  if a.out: atomic_json(a.out,result)
 elif a.command=='plan':
  s=Store(a.store)
  try:result=s.plan(json.loads(Path(a.identities).read_text()),a.force_rerun)
  finally:s.close()
 print(json.dumps(result,ensure_ascii=False,indent=2))
 if a.command=='replay'and result['errors']:return 2
 return 0
if __name__=='__main__':sys.exit(main())
