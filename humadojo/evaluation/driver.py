"""One model-task-instance execution, using the existing RoboLab factory.
Factories settle/reset before attachment. Policy receives an explicit public
observation copy; all geometric facts, labels and judge history remain private.
This is development execution infrastructure; formal admission stays gated.
"""
from pathlib import Path
import json,gzip,base64,io,traceback
import numpy as np
from episodes import Store,atomic_json,digest,FIELDS,episode_key
from measurements import BindingError
from prerequisites import TaskPrerequisiteError
from rules import SPECS
class InvalidTask(RuntimeError):pass
class PolicyFailure(RuntimeError):pass

PUBLIC_KEYS={'instruction','rgb_png_base64','joint_names','joint_positions','joint_velocities','base_orientation_wxyz','base_linear_velocity_body','base_angular_velocity_body','elapsed_sim_s','remaining_sim_s','action_protocol'}

def public_observation(env,instruction,t,budget,action_protocol):
 from PIL import Image
 camera=env.scene['robot_camera']
 if '/robot/'not in camera.cfg.prim_path:raise BindingError('Policy camera is not mounted on the robot')
 rgb=camera.data.output['rgb'][0].detach().cpu().numpy()[...,:3]
 buf=io.BytesIO();Image.fromarray(rgb.astype(np.uint8)).save(buf,format='PNG')
 r=env.scene['robot'];d=r.data
 out=dict(instruction=instruction,rgb_png_base64=base64.b64encode(buf.getvalue()).decode(),joint_names=list(r.joint_names),joint_positions=d.joint_pos[0].cpu().tolist(),joint_velocities=d.joint_vel[0].cpu().tolist(),base_orientation_wxyz=d.root_quat_w[0].cpu().tolist(),base_linear_velocity_body=d.root_lin_vel_b[0].cpu().tolist(),base_angular_velocity_body=d.root_ang_vel_b[0].cpu().tolist(),elapsed_sim_s=t,remaining_sim_s=max(0.,budget-t),action_protocol=action_protocol)
 assert set(out)==PUBLIC_KEYS
 return out

def run_development(store_root,identity,factory,policy,instruction,action_protocol,*,force_rerun=False):
 """factory(out)->(env,scene,assets,context), with a fresh settled environment.
 context must carry verified initial identity, admission and controller reset.
 policy.reset(public_protocol), policy.act(public_observation)->21numeric values.
 No model is called for invalid/missing prerequisites or a valid cache hit.
 """
 from runtime import PrivateEvaluator
 episode_key(identity)
 store=Store(store_root);claim=None;env=None;evaluator=None;trace=None;policy_calls=0;count=0;artifacts=[];status='infra-failure';reason='incomplete_initialization';complete=False;final=None
 try:
  claim=store.claim(identity,force_rerun)
  if claim['status']!='claimed':return claim
  out=store.root/'episodes'/claim['episode_key']/'attempts'/claim['attempt_id'];out.mkdir(parents=True,exist_ok=True)
  task=identity['task_id'];spec=SPECS[task]
  if spec.budget_s is None:raise InvalidTask('No frozen development budget for '+task)
  env,scene,assets,context=factory(out/'environment')
  admission=context.get('admission',{})
  if not admission.get('initial_state_validated')or not admission.get('controller_reset')or not admission.get('physical_measurement_validated'):raise InvalidTask('TaskBundle lacks validated initial state, controller reset or physical measurement binding')
  if context.get('instance_initial_state_hash')!=identity['instance_initial_state_hash']:raise InvalidTask('Actual factory initial-state identity differs from requested episode')
  # RoboLab auto-reset must never happen before our physics-boundary verdict.
  if env.cfg.episode_length_s<=spec.budget_s:raise InvalidTask('Factory auto-reset horizon must exceed private budget')
  evaluator=PrivateEvaluator(env,task,scene,assets,out/'evaluation',experimental=True,purpose='development',context=context)
  if evaluator.last.get('invalid')or evaluator.last.get('success'):raise InvalidTask('Settled initial state is invalid or already successful')
  policy.reset(dict(instruction=instruction,action_protocol=action_protocol))
  trace=gzip.open(out/'public_io.jsonl.gz','xt',compresslevel=1)
  while evaluator.first_terminal is None:
   # A visual update advances rendering only, not simulation time.
   observer=context.get('observations')
   if observer:
    if observer.last_t is None or evaluator.t>observer.last_t+1e-9:observer.capture(evaluator.t)
   else:env.sim.render();env.scene['robot_camera'].update(env.step_dt,force_recompute=True)
   observation=public_observation(env,instruction,evaluator.t,spec.budget_s,action_protocol)
   action=policy.act(observation);policy_calls+=1
   trace.write(json.dumps(dict(t=evaluator.t,observation=observation,response_repr=repr(action)),ensure_ascii=False,allow_nan=False)+'\n');trace.flush();count+=1
   try:values=np.asarray(action,dtype=float)
   except (TypeError,ValueError) as e:raise PolicyFailure('Non-numeric action')from e
   if values.shape!=(21,)or not np.isfinite(values).all()or np.any(values[19:21]<0)or np.any(values[19:21]>1):raise PolicyFailure('Malformed21-channel action or finger closure outside[0,1]')
   import torch
   _,final=evaluator.step(torch.tensor(values[None],dtype=torch.float32,device=env.device))
  final=evaluator.first_terminal;reason=final['termination_reason'];status='completed-valid'if final['success']else'policy-failure';complete=True
 except (InvalidTask,TaskPrerequisiteError) as e:status='invalid-task';reason=str(e)
 except PolicyFailure as e:status='policy-failure';reason=str(e);complete=evaluator is not None and evaluator.count>=1 and count>=1
 except BindingError as e:status='scoring-error';reason=str(e)
 except KeyboardInterrupt:status='interrupted';reason='user_interrupt'
 except Exception:status='infra-failure';reason=traceback.format_exc()
 finally:
  cleanup_errors=[]
  for resource in [trace,evaluator,env]:
   if resource is not None:
    try:resource.close()
    except Exception as e:cleanup_errors.append(type(resource).__name__+': '+str(e))
  if cleanup_errors:
   status='infra-failure';complete=False;reason+='; cleanup: '+'; '.join(cleanup_errors)
  if claim and claim.get('status')=='claimed':
   if status=='policy-failure'and not complete:status='scoring-error';reason='Insufficient trace for policy failure: '+reason
   receipt=out/'execution.json';atomic_json(receipt,dict(identity=identity,status=status,reason=reason,final=final,policy_calls=policy_calls,formal_result=False))
   artifacts=[receipt]+[p for p in out.rglob('*')if p.is_file()and p!=receipt and p.suffix in ['.gz','.json','.png','.npz']]
   # Invalid action on first call is a complete policy failure with an initial
   # frame and action/error record, not an infrastructure retry opportunity.
   records=(evaluator.count if evaluator else 0)+count
   finished=store.finish(claim,status,artifacts,reason,trajectory_complete=complete,record_count=records)
  store.close()
 return finished
