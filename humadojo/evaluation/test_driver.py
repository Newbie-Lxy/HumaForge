import unittest,tempfile,json,gzip
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from episodes import FIELDS,Store
from driver import run_development
class FakeEvaluator:
 def __init__(self,env,task,scene,assets,out,**kw):
  self.env=env;self.out=out;out.mkdir(parents=True);self.last={'invalid':None,'success':False};self.first_terminal=None;self.t=0.;self.count=1
 def step(self,action):
  self.count+=1;self.t=.02;self.first_terminal=dict(success=False,termination_reason='timeout',terminated=True);return None,self.first_terminal
 def close(self):(self.out/'trace.json').write_text(json.dumps({'count':self.count}))
class Driver(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
  self.identity={k:k+'-v1' for k in FIELDS};self.identity['task_id']='M03';self.calls=0
  self.env=SimpleNamespace(device='cpu',cfg=SimpleNamespace(episode_length_s=10000),close=lambda:None)
  self.observer=SimpleNamespace(last_t=None,capture=lambda t:None)
  self.admission=dict(initial_state_validated=True,controller_reset=True,physical_measurement_validated=True)
  self.action=[0.]*21;self.policy=SimpleNamespace(reset=lambda x:None,act=lambda x:self.action)
 def tearDown(self):self.tmp.cleanup()
 def factory(self,out):
  self.calls+=1;return self.env,{},self.root,dict(admission=self.admission,instance_initial_state_hash=self.identity['instance_initial_state_hash'],observations=self.observer)
 def runit(self):
  with patch('runtime.PrivateEvaluator',FakeEvaluator),patch('driver.public_observation',return_value={'instruction':'public only'}):
   return run_development(self.root/'store',self.identity,self.factory,self.policy,'public','21 channels')
 def test_malformed_first_response_is_cached_policy_failure(self):
  self.action=[float('nan')];a=self.runit();self.assertEqual(a['status'],'policy-failure');self.assertTrue(a['trajectory_complete'])
  b=self.runit();self.assertEqual(b['status'],'cached');self.assertEqual(self.calls,1)
  p=next((self.root/'store').rglob('public_io.jsonl.gz'))
  with gzip.open(p,'rt')as f:r=json.loads(next(f))
  self.assertEqual(r['response_repr'],'[nan]')
 def test_missing_admission_calls_no_policy(self):
  self.admission['physical_measurement_validated']=False;self.policy.act=lambda x:self.fail('policy called')
  self.assertEqual(self.runit()['status'],'invalid-task')
 def test_u04_frozen_budget_reaches_factory(self):
  self.identity['task_id']='U04'
  result=self.runit()
  self.assertEqual(self.calls,1)
  self.assertIn(result['status'],('policy-failure','completed-valid'))
 def test_cleanup_failure_not_valid_cache(self):
  self.action=['invalid']
  def bad():raise RuntimeError('cleanup broke')
  self.env.close=bad;r=self.runit();self.assertEqual(r['status'],'infra-failure')
  s=Store(self.root/'store');self.assertIsNone(s.lookup(self.identity));s.close()
 def test_policy_never_receives_private_facts(self):
  def act(ob):self.assertEqual(ob,{'instruction':'public only'});return ['invalid']
  self.policy.act=act;self.assertEqual(self.runit()['status'],'policy-failure')
if __name__=='__main__':unittest.main()
