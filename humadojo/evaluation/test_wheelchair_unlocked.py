import unittest,sys,json
from pathlib import Path
from engine import Judge
from rules import SPECS
from test_rules import frame,advance
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from scenes import scene
class WheelchairUnlocked(unittest.TestCase):
 def test_inventory_and_every_instance(self):
  found={t for t in SPECS if any(o['asset']=='wheelchair'for o in scene(t)['objects'])}
  self.assertEqual(found,{'H05','I02'})
  for t in found:
   for seed in [1001,1002,1003,101,202,303]:
    s=scene(t,seed=seed)
    self.assertEqual(next(o for o in s['objects']if o['asset']=='wheelchair')['joints'],{'.*':0.})
    self.assertFalse(s['design']['wheelchair_brake_policy']['unlock_action_required'])
 def test_no_unlock_credit_or_zero_division(self):
  j=Judge(SPECS['I02'],source='synthetic_protocol_test')
  self.assertNotIn('initial_locked_count',j.required)
  f=frame(j,initial_locked_count=0,all_brakes_released=True,left_brake_released=True,right_brake_released=True)
  r=j.update(f);self.assertEqual(r['final_progress'],0);self.assertFalse(r['terminated'])
  f.update(vehicle_first_departure=True,wheelchair_rolling=True)
  r=advance(j,f,.02,.2);self.assertEqual(r['final_progress'],20)
 def test_final_unlocked_keeps_transport_credit_but_no_success(self):
  j=Judge(SPECS['I02'],source='synthetic_protocol_test')
  f=frame(j,all_brakes_released=True,vehicle_first_departure=True,wheelchair_rolling=True,wheelchair_continuous_rolling=True,whole_vehicle_in_goal=True,robot_outside_goal=True,left_foot_ground_N=100,right_foot_ground_N=100)
  r=advance(j,f,0,2.1);self.assertFalse(r['success']);self.assertEqual(r['final_progress'],55);self.assertFalse(r['terminated'])
  f.update(vehicle_first_departure=False,all_brakes_released=False,wheelchair_rolling=False,both_brakes_effective=True)
  r=advance(j,f,2.12,4.3);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100)
 def test_h05_final_lock_still_required(self):
  j=Judge(SPECS['H05'],source='synthetic_protocol_test')
  f=frame(j,waste0_in_bin=True,waste1_in_bin=True,whole_vehicle_in_goal=True,all_wheels_supported=True,brakes_effective=False)
  r=advance(j,f,0,2.1);self.assertFalse(r['success']);self.assertEqual(r['final_progress'],25);self.assertFalse(r['terminated'])
  f['brakes_effective']=True;r=advance(j,f,2.12,4.3);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100)
 def test_passive_drift_does_not_consume_or_earn_departure(self):
  import numpy as np
  from types import SimpleNamespace
  from vehicle_facts import VehicleFacts
  r=VehicleFacts.__new__(VehicleFacts);seen={}
  def rising(k,v):
   old=seen.get(k,False);seen[k]=v;return v and not old
  r.w=SimpleNamespace(initial={'wheelchair':np.zeros(13)},rising=rising,ever=lambda k,v:v,in_mark=lambda *a:False,mark_bounds=lambda *a:(np.array([4.,-1.]),np.array([6.,1.])),points=lambda *a:np.zeros((2,3)),robot_contact=lambda *a:0,speed=lambda *a:{})
  state=np.zeros(13);state[0]=.3
  r.vehicle=lambda:(state,{},dict(left=False,right=False),dict(left=True,right=True),True,False)
  r.observed=lambda *a:False;r.q=lambda *a:0;r.brake_initial=dict(left=0,right=0);r.bad_transport=False
  r.vehicle_diagnostics={'vehicle_interaction_seen':False}
  self.assertFalse(r.read_I02()['vehicle_first_departure'])
  r.vehicle_diagnostics['vehicle_interaction_seen']=True
  self.assertTrue(r.read_I02()['vehicle_first_departure'])
  self.assertFalse(r.read_I02()['vehicle_first_departure'])
if __name__=='__main__':unittest.main()
