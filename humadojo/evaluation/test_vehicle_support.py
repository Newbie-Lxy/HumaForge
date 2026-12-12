import unittest,types,numpy as np
from vehicle_facts import VehicleFacts
from measurements import Contacts
from support import ImpulseSupport
class VehicleSupport(unittest.TestCase):
 def fixture(self,contact=False,interaction=False):
  v=VehicleFacts.__new__(VehicleFacts);v.ramp_phase={b:0 for b in ['rear_wheel_left','rear_wheel_right','front_wheel_left','front_wheel_right']};v.bad_transport=False;v.wheel_support={};v.windows={};v.vehicle_diagnostics={}
  hist={};timers={};w=types.SimpleNamespace(t=0.,dt=.01)
  def held(k,c,s):
   timers[k]=(w.t if timers.get(k)is None else timers[k])if c else None
   return c and w.t-timers[k]>=s-1e-9
  def ever(k,c):hist[k]=hist.get(k,False)or c;return hist[k]
  w.held=held;w.ever=ever;w.ground=lambda:('/floor/',);w.robot_contact=lambda n:1. if interaction else 0.
  w.state=lambda n:np.array([0,0,0,1,0,0,0,.06,0,0,0,0,0.]);w.rows=[dict(collider0='/wheelchair/'+b+'/col',collider1='/floor/col',position=[0,0,0],impulse=[0,0,.5])for b in v.ramp_phase]if contact else [];w.contacts=Contacts(w.rows,w.dt);v.w=w
  v.selector=lambda n,b:'/wheelchair/'+b+'/'
  v.state=lambda n,b:np.array([0,0,.3,np.cos(.4),0,np.sin(.4),0,0,0,0,0,0,0])
  v.q=lambda n,j,velocity=False:(.6 if 'front'in j else .2)if velocity else 0.
  v.force=lambda n,other,b,vertical=False:50. if contact and 'wheel'in b and vertical else 0.
  v.points=lambda *a:(_ for _ in ()).throw(AssertionError('wheel AABB must not determine support'))
  return v
 def test_rotating_wheel_support_uses_actual_patches(self):
  v=self.fixture(contact=True);_,loads,_,released,rolling,bad=v.vehicle();self.assertTrue(all(x==50 for x in loads.values()));self.assertTrue(rolling);self.assertFalse(bad)
 def test_no_robot_action_passive_drift_not_model_lift(self):
  v=self.fixture()
  for i in range(50):v.w.t=i*.01;result=v.vehicle()
  self.assertFalse(result[-1]);self.assertFalse(v.bad_transport);self.assertTrue(v.vehicle_diagnostics['passive_motion_before_interaction'])
 def test_real_robot_lifting_still_rejected(self):
  v=self.fixture(interaction=True)
  for i in range(50):v.w.t=i*.01;v.vehicle()
  self.assertTrue(v.bad_transport)
if __name__=='__main__':unittest.main()
