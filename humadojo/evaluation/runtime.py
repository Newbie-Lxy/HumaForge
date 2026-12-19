"""Bind a private scorer after physical reset/settling, before policy execution.
A candidate with missing bindings is refused before any policy/model call.
"""
from pathlib import Path
import json,hashlib,gzip
from engine import Judge
from rules import SPECS
from measurements import P01Facts,Contacts,BindingError

class PhysicsBoundary(Exception):
 pass

class PrivateEvaluator:
 def __init__(self,env,task_id,scene,assets,out,*,source='physx_facts_v1',experimental=False,purpose='fixture',context=None):
  if not experimental:raise BindingError('Candidate evaluator: explicit experimental=True required; formal admission is incomplete')
  if purpose not in ['fixture','development']:raise BindingError('Not admitted for formal evaluation')
  if purpose=='development' and SPECS[task_id].budget_s is None:raise BindingError('Task has no declared development time budget')
  from prerequisites import require
  require(task_id,assets)
  if str(env.device).startswith('cuda') and not (task_id=='U04' and (context or {}).get('contact_reports') is not None):raise BindingError('Native pair contact reports are empty on the installed GPU backend; use validated CPU rigid physics or a separately validated GPU contact adapter')
  from robot_deployment import check_free_robot
  check_free_robot(env.sim.stage)
  self.purpose=purpose;self.first_terminal=None;self.closed=False;self.stop_at_boundary=False
  self.env=env;self.task=task_id;self.scene_spec=scene;self.out=Path(out);self.out.mkdir(exist_ok=True,parents=True);self.t=0.;self.enabled=True
  if task_id=='P01':self.reader=P01Facts(env,assets)
  elif task_id in ['M02','M03','S01','S03']:
   from route_facts import RouteFacts
   self.reader=RouteFacts(env,scene,assets,context)
  elif task_id in ['C02','H02']:
   from waste_facts import WasteFacts
   self.reader=WasteFacts(env,scene,assets,context)
  elif task_id in ['I02','H05']:
   from vehicle_facts import VehicleFacts
   self.reader=VehicleFacts(env,scene,assets,context)
  elif task_id=='U01':
   from suitcase_facts import SuitcaseFacts
   self.reader=SuitcaseFacts(env,scene,assets,context)
  elif task_id=='P03':
   from thread_facts import ThreadFacts
   self.reader=ThreadFacts(env,scene,assets,context)
  elif task_id=='I01':
   from panel_facts import PanelFacts
   self.reader=PanelFacts(env,scene,assets,context)
  elif task_id=='I04':
   from flag_facts import FlagFacts
   self.reader=FlagFacts(env,scene,assets,context)
  elif task_id=='P04':
   from ladder_facts import LadderFacts
   self.reader=LadderFacts(env,scene,assets,context)
  elif task_id=='H03':
   from cleanup_facts import HighCleanupFacts
   self.reader=HighCleanupFacts(env,scene,assets,context)
  elif task_id=='U03':
   from ramp_facts import RampFacts
   self.reader=RampFacts(env,scene)
  elif task_id=='U02':
   from partition_facts import PartitionFacts
   self.reader=PartitionFacts(env,scene)
  elif task_id=='U04':
   from u04_facts import U04Facts
   self.reader=U04Facts(env,scene,assets,context)
  elif task_id in ['S02','C01','H01']:
   from transport_facts import TransportFacts
   self.reader=TransportFacts(env,scene,assets)
  elif task_id in ['C03','C04']:
   from coupled_facts import CoupledFacts
   self.reader=CoupledFacts(env,scene,assets)
  else:
   from geometric_facts import GeometricFacts
   if task_id not in GeometricFacts.TASKS:raise BindingError(task_id+': numeric score exists; complete online fact binding not yet admitted')
   self.reader=GeometricFacts(env,scene,context)
  self.judge=Judge(SPECS[task_id],source=source,max_gap=env.physics_dt*1.01)
  from autobench.runtime.handle_transfer import ContactReports
  self.reports=(context or {}).get('contact_reports') or ContactReports();self.log=gzip.open(self.out/'physical_facts.jsonl.gz','xt',compresslevel=1);self.count=0;self.last={}
  self.original_update=env.scene.update
  def update(dt):
   self.original_update(dt)
   if self.enabled:self.sample(dt)
  env.scene.update=update
  try:self.sample(0.)
  except BaseException:self.close();raise
 def sample(self,dt):
  self.t+=dt
  try:
   rows=self.reports.take();f=self.reader.read(self.t,Contacts(rows,self.env.physics_dt)if self.task=='P01'else rows)
   f={k:(v.item()if hasattr(v,'item')else v)for k,v in f.items()};r=self.judge.update(f)
  except Exception as error:
   self.enabled=False;self.last=dict(task_id=self.task,t=self.t,success=False,final_progress=None,scoring_error=str(error),termination_reason='scoring_error',terminated=True)
   self.log.write(json.dumps({'measurement_error':self.last},ensure_ascii=False)+'\n');self.log.flush();raise
  self.last=r;self.count+=1
  if r.get('terminated') and self.first_terminal is None:self.first_terminal=dict(r)
  self.log.write(json.dumps({'measurements':f,'judgment':r},ensure_ascii=False,allow_nan=False)+'\n')
  if self.count%100==0:self.log.flush()
  if r.get('scoring_error'):self.log.flush();raise BindingError(r['scoring_error'])
  if self.stop_at_boundary and self.first_terminal is not None:
   self.log.flush();raise PhysicsBoundary()
  return r
 def step(self,action):
  """Episode drivers use this method and honor the returned terminal record.
  Fixture probes may explicitly continue via env.step to test withdrawal.
  """
  if self.closed or self.first_terminal:raise BindingError('Episode ended; persist it, reset environment, create a new evaluator/output directory')
  self.stop_at_boundary=True
  try:output=self.env.step(action)
  except PhysicsBoundary:output=None
  finally:self.stop_at_boundary=False
  return output,(self.first_terminal or self.last).copy()
 def close(self):
  if self.closed:return
  self.closed=True
  self.enabled=False;self.env.scene.update=self.original_update;self.reader.close();self.log.close()
  (self.out/'evaluation_result.json').write_text(json.dumps(dict(task_id=self.task,instance_id=self.scene_spec.get('instance_id'),seed=self.scene_spec.get('seed'),instance_parameters=self.scene_spec.get('instance_parameters'),physics_samples=self.count,final=self.last,first_terminal=self.first_terminal,purpose=self.purpose,formal_admitted=False,scope='Experimental private physical evaluator; fixture success is not a G1/model result'),ensure_ascii=False,indent=2))
