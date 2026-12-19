import unittest,itertools,sys
from pathlib import Path
from engine import Judge
from rules import SPECS
from test_rules import frame,advance
from pedal_sequence import PedalSequence
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from scenes import scene

class SimplificationTest(unittest.TestCase):
 def j(self,t):return Judge(SPECS[t],source='synthetic_protocol_test')
 def test_c02_scene_and_contract_exactly_two(self):
  s=scene('C02');self.assertEqual(s['waste_names'],['carton','bottle']);self.assertNotIn('can',[o['name']for o in s['objects']]);self.assertFalse(any(k.startswith('waste2')for k in self.j('C02').required));self.assertIn('两件',s['design']['public_instruction'])
 def test_c02_pickup_and_foot_operated_deposit_per_item(self):
  j = self.j('C02')
  f = frame(j, bin_upright=True, waste0_original=True, waste0_picked_by_hand=True,
            waste0_inside_bin=True)
  self.assertEqual(advance(j, f, 0, 2.2)['final_progress'], 15)
  f.update(waste0_pedal_entry=True)
  self.assertEqual(advance(j, f, 2.22, 4.22)['final_progress'], 50)
  f.update(waste1_original=True, waste1_picked_by_hand=True, waste1_pedal_entry=True,
           waste1_inside_bin=True, waste1_robot_contact_N=1)
  self.assertEqual(advance(j, f, 4.24, 6.4)['final_progress'], 65)
  f['waste1_robot_contact_N'] = 0
  self.assertTrue(advance(j, f, 6.42, 8.42)['success'])
  self.assertEqual(j.update(dict(f,t=8.44,waste1_inside_bin=False))['final_progress'], 65)
 def test_c02_pedal_must_be_active_during_current_mouth_crossing(self):
  from types import SimpleNamespace
  import numpy as np
  from waste_facts import WasteFacts
  from world import World
  w = World.__new__(World)
  w.history, w.timer = {}, {}
  w.R = lambda name: np.eye(3)
  w.original = lambda name: True
  w.contacts = SimpleNamespace(penetration=lambda *args: False)
  w.ground = lambda: ('floor',)
  w.objcontact = lambda *args: 0.
  w.robot_contact = lambda name: 0.
  w.hand_contact = lambda name: 1.
  w.selector = lambda name: name
  reader = WasteFacts.__new__(WasteFacts)
  reader.w, reader.names = w, ['carton']
  reader.initial_bottom, reader.prev, reader.entered = {'carton': 0.}, {}, {}
  reader.bin = SimpleNamespace(contains=lambda points: points[0,2] < .6)
  reader.exact = {'carton': SimpleNamespace(world=lambda: np.array([[0.,0.,height]]))}
  reader.local = lambda points,*args: points
  reader.q = lambda obj,joint: .2 if joint=='pedal_hinge' else -.8
  reader.force = lambda *args: foot
  for step, (height,foot,expected) in enumerate([
      (.8,0,False), (.8,0,False), (.5,0,False), (.5,1,False),
      (.8,1,False), (.5,1,True), (.5,0,True), (.8,0,False), (.5,0,False)]):
   w.t = step*.1
   self.assertEqual(reader.read_C02()['waste0_pedal_entry'], expected)
 def test_c03_free_method_temporary_placement_and_open_door(self):
  j=self.j('C03');self.assertFalse(any(k.startswith('foot_')or k in ['box_both_hands','same_door_opening_epoch']for k in j.required))
  f=frame(j,box_original=True,box_hand_controlled=True,box_clear_ground=True,left_foot_ground_N=100,right_foot_ground_N=100,door_angle_abs_rad=1.4)
  advance(j,f,0,.04);f.update(box_hand_controlled=False,box_put_down=True,box_opens_or_wedges_door=True);self.assertFalse(advance(j,f,.06,.1)['terminated'])
  f.update(box_hand_controlled=True,box_and_robot_whole_past_door=True,robot_past_door=True);advance(j,f,.12,.16)
  f.update(box_hand_controlled=False,box_in_target=True,box_target_support_N=10);r=advance(j,f,.18,2.22);self.assertTrue(r['success'],r);self.assertEqual(r['final_progress'],100)
 def test_c04_all_six_orders_one_final_confirmation(self):
  for order in itertools.permutations(['gas','brake','clutch']):
   tracker=PedalSequence(order);j=self.j('C04');t=0.
   def tick(angles=None,foot=None,rising=False):
    nonlocal t
    facts=tracker.update(angles or [0]*3,foot or [0]*3,[0]*3,True,rising,rising)
    f=frame(j,t=round(t,4),seat_loaded=True,all_pedals_released=not any(angles or []),button_released=not rising,**facts);r=j.update(f);t+=.02;return r
   tick()
   for name in order:
    idx=['gas','brake','clutch'].index(name);a=[0]*3;contact=[0]*3;a[idx]=.06;contact[idx]=1
    tick(a,contact);tick(a,contact);tick();tick()
   self.assertFalse(j.last['success']);tick(rising=True)
   for _ in range(103):r=tick()
   self.assertTrue(r['success'],(order,r));self.assertEqual(r['final_progress'],100)
 def test_c04_wrong_order_hand_only_and_early_button_fail(self):
  s=PedalSequence(['clutch','gas','brake']);self.assertTrue(s.update([.06,0,0],[1,0,0],[0]*3,True,False,False)['wrong_pedal'])
  s=PedalSequence(['gas','brake','clutch']);f=s.update([.06,0,0],[0]*3,[1,0,0],True,False,False);self.assertTrue(f['wrong_effector']);self.assertFalse(f['sequence_step0_pressed'])
  s=PedalSequence(['gas','brake','clutch']);self.assertTrue(s.update([0]*3,[0]*3,[0]*3,True,True,True)['out_of_order_confirmation'])
 def test_seed_public_sign_and_instruction_match(self):
  seen=set()
  for seed in range(40):
   s=scene('C04',seed=seed);order=s['pedal_order'];seen.add(tuple(order));self.assertEqual(order,scene('C04',seed=seed)['pedal_order']);self.assertEqual(s['seed'],seed)
   self.assertIn('  >  '.join(n.upper()for n in order),[l['text']for l in s['labels']]);self.assertEqual(order,s['design']['pedal_order'])
  self.assertEqual(len(seen),6)
if __name__=='__main__':unittest.main()
