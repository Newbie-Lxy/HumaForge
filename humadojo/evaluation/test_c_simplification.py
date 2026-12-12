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
 def test_c02_both_items_and_carrier_path_required(self):
  j=self.j('C02');f=frame(j,carrier_hand_held=True,carrier_loaded=True,foot_holds_bin_open=True,left_foot_ground_N=100,right_foot_ground_N=100)
  for i in range(2):f.update({f'waste{i}_original':True,f'waste{i}_inside_tray':True,f'waste{i}_tray_N':1,f'waste{i}_hand_transport':True})
  advance(j,f,0,.1)
  for i in range(2):f.update({f'waste{i}_inside_tray':False,f'waste{i}_current_load_to_bin_mouth_crossing':True,f'waste{i}_current_bin_entry_from_carrier':True,f'waste{i}_inside_bin':True})
  advance(j,f,.12,.2);f.update(carrier_hand_held=False,carrier_loaded=False,foot_holds_bin_open=False,bin_upright=True,bin_lid_closed=True,tools_home=True,carrier_empty=True,hands_released=True)
  self.assertTrue(advance(j,f,.22,2.3)['success'])
  f['waste1_inside_bin']=False;self.assertFalse(j.update(dict(f,t=2.32))['success'])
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
