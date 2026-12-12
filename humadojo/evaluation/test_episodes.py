import json,tempfile,unittest,socket
from pathlib import Path
from episodes import Store,FIELDS,episode_key,atomic_json

class EpisodeTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory()
  self.root=Path(self.tmp.name);self.s=Store(self.root/'store');self.identity={k:k+'-v1'for k in FIELDS};self.identity['task_id']='P01'
 def tearDown(self):self.s.close();self.tmp.cleanup()
 def artifact(self,name='trace'):
  p=self.root/name;p.write_text('{"t":0}\n{"t":1}\n');return p
 def finish(self,claim,name='trace',status='policy-failure'):
  return self.s.finish(claim,status,[self.artifact(name)],'timeout',trajectory_complete=True,record_count=2)
 def test_cached_failure_and_independent_identity(self):
  c=self.s.claim(self.identity);self.finish(c)
  self.assertEqual(self.s.claim(self.identity)['status'],'cached')
  self.assertEqual(self.s.plan([self.identity,self.identity])[0]['action'],'skip-valid-completed')
  for k in FIELDS:
   identity=dict(self.identity,**{k:'changed'});self.assertIsNone(self.s.lookup(identity))
 def test_busy_not_second_writer_and_force_not_best_of(self):
  c=self.s.claim(self.identity);other=Store(self.root/'store')
  try:self.assertEqual(other.claim(self.identity,True)['status'],'busy')
  finally:other.close()
  self.finish(c);c2=self.s.claim(self.identity,True);self.finish(c2,'trace2','completed-valid')
  self.assertEqual(self.s.lookup(self.identity)['attempt_id'],c['attempt_id'])
  self.assertEqual(c2['number'],2)
 def test_corrupt_first_attempt_uses_intact_next(self):
  c=self.s.claim(self.identity);self.finish(c)
  c2=self.s.claim(self.identity,True);self.finish(c2,'trace2');(self.root/'trace').write_text('changed')
  self.assertEqual(self.s.lookup(self.identity)['attempt_id'],c2['attempt_id'])
 def test_incomplete_or_infrastructure_not_cached(self):
  c=self.s.claim(self.identity)
  with self.assertRaises(ValueError):self.s.finish(c,'completed-valid',[self.artifact()],'success')
  self.s.finish(c,'infra-failure',[],'gpu_initialization')
  self.assertIsNone(self.s.lookup(self.identity));self.assertEqual(self.s.claim(self.identity)['number'],2)
 def test_wrong_owner_and_completed_are_immutable(self):
  c=self.s.claim(self.identity)
  with self.assertRaises(ValueError):self.finish(dict(c,token='not-owner'))
  self.finish(c)
  with self.assertRaises(ValueError):self.finish(c)
 def test_live_owner_cannot_be_recovered(self):
  c=self.s.claim(self.identity)
  with self.assertRaisesRegex(ValueError,'alive'):self.s.recover_dead_local_owner(c['attempt_id'])
 def test_dead_owner_recovered_without_killing(self):
  c=self.s.claim(self.identity)
  self.s.db.execute('UPDATE attempts SET owner=? WHERE id=?',(json.dumps(dict(host=socket.gethostname(),pid=999999999,process_start_ticks='0')),c['attempt_id']))
  r=self.s.recover_dead_local_owner(c['attempt_id']);self.assertEqual(r['status'],'interrupted')
  self.assertEqual(self.s.claim(self.identity)['number'],2)
 def test_immutable_and_idempotent_judgment(self):
  c=self.s.claim(self.identity);self.finish(c)
  args=(c['attempt_id'],'judge1','metrics1',{},dict(success=False),{'t'},{'t'})
  a=self.s.judgment(*args);b=self.s.judgment(*args);self.assertEqual(a,b)
  self.assertEqual(a['model_calls_added'],0);self.assertEqual(a['simulation_steps_added'],0)
  with self.assertRaises(ValueError):self.s.judgment(*args[:4],dict(success=True),*args[5:])
  with self.assertRaises(ValueError):self.s.judgment(*args[:5],{'new_field'},{'t'})
  changed=self.s.judgment(c['attempt_id'],'judge2','metrics1',{},dict(success=False),{'t'},{'t'})
  self.assertNotEqual(a['key'],changed['key'])
 def test_file_before_db_commit_recovery(self):
  c=self.s.claim(self.identity);receipt=self.finish(c)
  # Emulate the durable-file/SQLite rollback boundary.
  self.s.db.execute("UPDATE attempts SET status='running',receipt=NULL,finished=NULL WHERE id=?",(c['attempt_id'],))
  self.assertEqual(receipt,self.finish(c))
 def test_immutable_atomic_json(self):
  p=self.root/'immutable.json';atomic_json(p,{'x':1});atomic_json(p,{'x':1})
  with self.assertRaises(ValueError):atomic_json(p,{'x':2})
  self.assertEqual(json.loads(p.read_text()),{'x':1})

if __name__=='__main__':unittest.main(verbosity=2)
