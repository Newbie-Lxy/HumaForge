import unittest,tempfile
from pathlib import Path
from task_bundle import build,identity,verify,REQUIRED_GROUPS
class Bundles(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)
  self.p=self.root/'asset';self.p.write_text('native');self.deps={g:{g:self.p}for g in REQUIRED_GROUPS}
 def tearDown(self):self.tmp.cleanup()
 def bundle(self,task='M03'):
  return build(task,'D1',{'task_id':task},{'seed':1001,'poses':[1,2,3]},self.deps,public_instruction='walk',action_protocol={'size':21},simulation_settings={'dt':.001})
 def test_unrelated_files_do_not_invalidate_task(self):
  a=self.bundle();(self.root/'unrelated_task').write_text('changed');self.assertEqual(a,self.bundle());self.assertTrue(verify(a))
 def test_dependency_changes_invalidate(self):
  a=self.bundle();self.p.write_text('different')
  with self.assertRaises(ValueError):verify(a)
  self.assertNotEqual(identity(a,{'model':'a'}),identity(self.bundle(),{'model':'a'}))
 def test_model_changes_only_model_fingerprint(self):
  a=identity(self.bundle(),{'model':'a'});b=identity(self.bundle(),{'model':'b'})
  self.assertEqual([k for k in a if a[k]!=b[k]],['model_fingerprint'])
 def test_rule_and_initial_hash_protected(self):
  a=self.bundle();a['initial_state']['poses'][0]=9
  with self.assertRaises(ValueError):verify(a)
if __name__=='__main__':unittest.main()
