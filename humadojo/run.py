"""Run a HumaDojo task with a user-supplied joint-effort controller."""
import argparse,json,sys,importlib.util
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
for path in [ROOT/'src',ROOT/'third_party/robolab',ROOT/'humadojo',ROOT/'humadojo/evaluation']:
 sys.path.insert(0,str(path))
def main():
 from isaaclab.app import AppLauncher
 p=argparse.ArgumentParser();p.add_argument('--task',required=True);p.add_argument('--scene-seed',type=int,default=1001);p.add_argument('--out',required=True);p.add_argument('--draft',action='store_true');p.add_argument('--all-preview-views',action='store_true');p.add_argument('--u04-long-cache',action='store_true');p.add_argument('--p01-passive',choices=['implicit','explicit'],default='implicit');p.add_argument('--p01-activate-drives',action='store_true',default=True);p.add_argument('--p01-candidate-damping',type=float,default=.00002);p.add_argument('--p01-default-sleep',action='store_true');p.add_argument('--p01-passive-target-cache',action='store_true');p.add_argument('--p01-reset-pose-v2',action='store_true');p.add_argument('--p01-analytic-capsules',action='store_true');p.add_argument('--p01-exact-inertia',action='store_true');p.add_argument('--p01-dt',type=float,default=.0004);p.add_argument('--p01-solver',choices=['pgs','tgs'],default='pgs');p.add_argument('--settle-seconds',type=float);p.add_argument('--chair-support-probe',action='store_true');
 p.add_argument('--steps',type=int,default=10)
 p.add_argument('--controller',help='Python module exposing act(observation): native joint efforts')
 p.add_argument('--skip-scoring',action='store_true')
 AppLauncher.add_app_launcher_args(p);args,_=p.parse_known_args();args.enable_cameras=True
 
 if args.steps < 1: p.error("--steps must be positive")
 app=AppLauncher(args).app
 env=evaluator=None
 try:
  import torch,numpy as np
  from environment import build
  env,scene,assets,context=build(args)
  if args.controller:
   spec=importlib.util.spec_from_file_location('user_controller',args.controller);policy=importlib.util.module_from_spec(spec);spec.loader.exec_module(policy)
  else:policy=None
  if not args.skip_scoring:
   from runtime import PrivateEvaluator
   evaluator=PrivateEvaluator(env,args.task,scene,assets,Path(args.out)/'scoring',experimental=True,context=context)
  history=[]
  for step in range(args.steps):
   robot=env.scene['robot']
   if step and context.get('observations'):context['observations'].capture(step*env.step_dt)
   observation={'instruction':scene['design']['public_instruction'],'joint_names':list(robot.joint_names),'joint_positions':robot.data.joint_pos[0].cpu().numpy(),'joint_velocities':robot.data.joint_vel[0].cpu().numpy(),'base_position':robot.data.root_pos_w[0].cpu().numpy(),'base_orientation':robot.data.root_quat_w[0].cpu().numpy(), 'rgb':env.scene['robot_camera'].data.output['rgb'][0].cpu().numpy()[...,:3]}
   control=policy.act(observation)if policy else np.zeros(robot.num_joints)
   control=np.asarray(control,dtype=np.float32)
   if control.shape!=(robot.num_joints,)or not np.isfinite(control).all():raise ValueError('Expected one finite effort per native joint')
   action=torch.as_tensor(control[None],device=env.device)
   if evaluator:
    _,judgment=evaluator.step(action);history.append(judgment)
    if judgment.get('terminated'):break
   else:env.step(action)
  result={'task':args.task,'scene_seed':args.scene_seed,'steps':step+1,'physics_dt':env.physics_dt,'action':'native joint efforts','joint_names':list(robot.joint_names),'finite':bool(torch.isfinite(robot.data.joint_pos).all()),'score':history[-1]if history else None,'controller':str(args.controller)if args.controller else 'zero effort smoke only'}
  (Path(args.out)/'run_result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False));print('HUMADOJO_RESULT',json.dumps(result),flush=True)
 except BaseException:
  import traceback
  failure=traceback.format_exc()
  Path(args.out).mkdir(parents=True,exist_ok=True)
  (Path(args.out)/'run_error.txt').write_text(failure)
  print(failure, file=sys.stderr, flush=True)
  raise
 finally:
  if evaluator:evaluator.close()
  if env:env.close()
  app.close()

if __name__ == '__main__':
 import multiprocessing
 if multiprocessing.current_process().name == 'MainProcess':
  main()
