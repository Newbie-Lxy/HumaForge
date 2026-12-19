import unittest,sys
from pathlib import Path
from engine import Judge,TaskSpec,F
from rules import SPECS
from test_rules import frame,advance
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from scenes import scene
class GoalFirst(unittest.TestCase):
 def j(self,t):return Judge(SPECS[t],source='synthetic_protocol_test')
 def test_goal_success_full_without_process_points(self):
  j=Judge(TaskSpec('fixture',{},[('auxiliary',100,F('aux'))],F('goal')),source='synthetic_protocol_test')
  r=advance(j,frame(j,goal=True,aux=False),0,2);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100);self.assertEqual(r['component_progress'],0);self.assertEqual(r['completion_bonus'],100)
  j.reset();r=advance(j,frame(j,goal=False,aux=True),0,2);self.assertFalse(r['success']);self.assertEqual(r['final_progress'],99)
 def test_all_wheelchair_tasks_start_unlocked(self):
  h=next(o for o in scene('H05')['objects']if o['name']=='wheelchair');i=next(o for o in scene('I02')['objects']if o['name']=='wheelchair')
  self.assertEqual(h['joints'],{'.*':0.});self.assertEqual(i['joints'],{'.*':0.})
 def test_h05_park_then_clean_no_route_credit_full_success(self):
  j=self.j('H05');f=frame(j,first_goal_entry=True,whole_vehicle_in_goal=True,all_wheels_supported=True,brakes_effective=True)
  self.assertFalse(advance(j,f,0,.1)['terminated'])
  f.update(waste0_in_bin=True,waste1_in_bin=True);r=advance(j,f,.12,2.2);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100);self.assertGreater(r['completion_bonus'],0)
  j.reset();f.update(brakes_effective=False);self.assertFalse(advance(j,f,0,3)['success'])
 def test_i01_observation_not_required_or_scored(self):
  j=self.j('I01');self.assertFalse(any('readable'in k or 'frame_saved'in k for k in j.required))
  f=frame(j,selected_is_correct=True,other_panels_on_source=True)
  for i in range(3):f.update({f'pin{i}_narrow_slot_seated':True,f'pin{i}_slot_support_N':2})
  r=advance(j,f,0,2);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100);self.assertEqual(r['completion_bonus'],30)
  j.reset();f['pin2_narrow_slot_seated']=False;self.assertFalse(advance(j,f,0,3)['success'])
 def test_i03_full_goal_no_observation(self):
  j=self.j('I03');f=frame(j)
  for i in range(3):
   for key,val in [('original',True),('in_any_numbered_target',True),('in_target',True),('target_support_N',5),('correct_number_slot',True),('level',True),('supported_feet',4)]:f[f'table{i}_{key}']=val
  r=advance(j,f,0,2);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100);self.assertEqual(r['completion_bonus'],25)
  j.reset();f['table2_correct_number_slot']=False;self.assertFalse(advance(j,f,0,3)['success'])
 def test_i03_any_target_credit_tracks_current_occupancy(self):
  j = self.j('I03')
  f = frame(j, table0_in_any_numbered_target=True)
  self.assertAlmostEqual(j.update(f)['final_progress'], 35/3)
  self.assertEqual(j.update(dict(f, t=.02, table0_in_any_numbered_target=False))['final_progress'], 0)
 def test_i03_each_observation_one_third_no_double_credit(self):
  j=self.j('I03');f=frame(j,table0_label_readable_robot_rgb=True,table0_frame_saved=True)
  r=advance(j,f,0,.2);self.assertAlmostEqual(r['final_progress'],25/3);self.assertFalse(r['success'])
  f.update(table1_label_readable_robot_rgb=True,table1_frame_saved=True);r=advance(j,f,.22,.5);self.assertAlmostEqual(r['final_progress'],50/3)
  f.update(table2_label_readable_robot_rgb=True,table2_frame_saved=True);r=advance(j,f,.52,1);self.assertEqual(r['final_progress'],25)
 def test_i02_and_i04_missing_clear_frame_not_final_veto(self):
  j=self.j('I02');f=frame(j,initial_locked_count=0,left_initial_locked=False,all_brakes_released=True,vehicle_first_departure=True,wheelchair_rolling=True,wheelchair_continuous_rolling=True,whole_vehicle_in_goal=True,both_brakes_effective=True,robot_outside_goal=True,left_foot_ground_N=100,right_foot_ground_N=100)
  r=advance(j,f,0,2.1);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100)
  j=self.j('I04');f=frame(j,door_physically_opened=True,robot_crossed_door_to_courtyard=True,opposite_color_flag_taken_from_rack=True,selected_flag_carried_or_in_cabinet=True,selected_flag_original=True,selected_flag_in_target=True,selected_flag_target_support_N=2,selected_is_opposite_color=True,cabinet_door_closed=True,other_flag_original_rack=True,outdoor_flag_unmoved=True,left_foot_ground_N=100,right_foot_ground_N=100)
  r=advance(j,f,0,2.12);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100)
 def test_explicit_penalty_survives_completion_bonus(self):
  j=self.j('H05');f=frame(j,waste0_in_bin=True,waste1_in_bin=True,whole_vehicle_in_goal=True,all_wheels_supported=True,brakes_effective=True,effective_facility_collision=True)
  r=advance(j,f,0,2);self.assertTrue(r['success']);self.assertEqual(r['base_progress'],100);self.assertEqual(r['final_progress'],90)
if __name__=='__main__':unittest.main()
