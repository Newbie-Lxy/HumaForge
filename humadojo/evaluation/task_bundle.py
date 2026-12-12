"""Content-addressed, task-local execution inputs; no repository-wide hash.
A bundle describes dependencies, not physical admission. Admission must cite
actual checks of the identical initial state and simulation/measurement inputs.
"""
from pathlib import Path
from dataclasses import asdict
from episodes import digest,file_sha,FIELDS,atomic_json
from rules import SPECS

REQUIRED_GROUPS={'assets','executor','observation_action_protocol','simulation','measurement'}

def files(entries):
 if not entries:raise ValueError('An execution dependency group cannot be empty')
 rows=[]
 for name,path in sorted(entries.items()):
  p=Path(path).resolve(strict=True)
  if not p.is_file():raise ValueError('Expected dependency file: '+str(p))
  rows.append(dict(name=name,sha256=file_sha(p),bytes=p.stat().st_size,path=str(p)))
 return rows

def content(rows):return [{k:r[k]for k in ['name','sha256','bytes']}for r in rows]

def build(task_id,instance_id,scene,initial_state,dependencies,*,public_instruction,action_protocol,simulation_settings):
 if task_id not in SPECS or scene.get('task_id')!=task_id:raise ValueError('Task and scene mismatch')
 if set(dependencies)!=REQUIRED_GROUPS:raise ValueError('Explicit task-local asset/executor/protocol/simulation/measurement closures required')
 if instance_id not in ['D1','D2','D3','E1','E2','E3']:raise ValueError('Unknown instance')
 deps={g:files(entries)for g,entries in dependencies.items()}
 spec=asdict(SPECS[task_id]);engine=Path(__file__).with_name('engine.py')
 rules=digest(dict(rule=spec,engine_sha256=file_sha(engine),measurement=content(deps['measurement'])))
 initial=digest(initial_state)
 execution=digest(dict(task_id=task_id,scene=scene,public_instruction=public_instruction,assets=content(deps['assets'])))
 protocol=digest(dict(action_protocol=action_protocol,dependencies=content(deps['observation_action_protocol'])))
 sim=digest(dict(settings=simulation_settings,dependencies=content(deps['simulation'])))
 core=dict(task_id=task_id,task_execution_fingerprint=execution,instance_id=instance_id,instance_initial_state_hash=initial,executor_fingerprint=digest(content(deps['executor'])),observation_action_protocol_fingerprint=protocol,relevant_simulation_fingerprint=sim,evaluation_execution_rules_fingerprint=rules)
 return dict(schema_version=2,identity_without_model=core,dependencies=deps,scene=scene,initial_state=initial_state,public_instruction=public_instruction,action_protocol=action_protocol,simulation_settings=simulation_settings,rule=spec,formal_admitted=False,admission_status='requires matching physical receipts; file presence is insufficient')

def identity(bundle,model_descriptor):
 if not model_descriptor:raise ValueError('Model identity/configuration required')
 result=dict(bundle['identity_without_model'],model_fingerprint=digest(model_descriptor))
 if set(result)!=set(FIELDS):raise ValueError('Invalid v2 identity')
 return result

def verify(bundle):
 for rows in bundle['dependencies'].values():
  for r in rows:
   p=Path(r['path'])
   if not p.is_file()or p.stat().st_size!=r['bytes']or file_sha(p)!=r['sha256']:raise ValueError('Execution dependency changed: '+str(p))
 # Reconstruct with current selected rule, including task rules.
 actual=build(bundle['identity_without_model']['task_id'],bundle['identity_without_model']['instance_id'],bundle['scene'],bundle['initial_state'],{g:{r['name']:r['path']for r in rows}for g,rows in bundle['dependencies'].items()},public_instruction=bundle['public_instruction'],action_protocol=bundle['action_protocol'],simulation_settings=bundle['simulation_settings'])
 if actual['identity_without_model']!=bundle['identity_without_model']:raise ValueError('Task rule/initial-state/protocol fingerprint changed')
 return True

def save(bundle,path):verify(bundle);atomic_json(path,bundle)
