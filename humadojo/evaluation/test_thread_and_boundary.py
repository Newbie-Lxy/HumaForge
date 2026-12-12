import unittest
from thread_facts import UnthreadHistory
from runtime import PrivateEvaluator,PhysicsBoundary
class Threads(unittest.TestCase):
 def test_pullout_without_rotation_is_not_unthread(self):
  h=UnthreadHistory(20,.001);self.assertFalse(h.update(20,True,.01,-.003,0,0,True));self.assertTrue(h.bad)
 def test_turning_without_tool_not_credited(self):
  h=UnthreadHistory(20,.001)
  for a in range(20,-1,-1):r=h.update(a,True,0,0,0,0,False)
  self.assertFalse(r)
 def test_legal_rotation_then_release(self):
  h=UnthreadHistory(20,.001)
  for a in range(20,-1,-1):r=h.update(a,True,0,0,0,0,True)
  self.assertTrue(r)
 def test_reinserted_screw_is_not_currently_removed(self):
  h=UnthreadHistory(20,.001)
  for a in range(20,-1,-1):h.update(a,True,0,0,0,0,True)
  self.assertFalse(h.update(15,True,0,0,0,0,True))
class Boundary(unittest.TestCase):
 def test_chunk_stops_at_physics_terminal_not_end_of_chunk(self):
  e=PrivateEvaluator.__new__(PrivateEvaluator);e.closed=False;e.first_terminal=None;e.last={};e.stop_at_boundary=False
  class Env:
   ticks=0
   def step(self,action):
    for _ in range(20):
     self.ticks+=1
     if self.ticks==3:
      e.first_terminal={'terminated':True,'termination_reason':'success'}
      if e.stop_at_boundary:raise PhysicsBoundary()
  e.env=Env();output,result=e.step(None)
  self.assertIsNone(output);self.assertEqual(e.env.ticks,3);self.assertEqual(result['termination_reason'],'success')
  with self.assertRaises(RuntimeError):e.step(None)
if __name__=='__main__':unittest.main()
