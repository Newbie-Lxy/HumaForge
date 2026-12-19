"""Independent counterexamples from r3 prose/task rules, not simulation proofs."""
import json,unittest
from pathlib import Path
from engine import Judge,TaskSpec,F
from rules import SPECS
from test_rules import frame,advance

class ContractEdges(unittest.TestCase):
 def judge(self,t):return Judge(SPECS[t],source='synthetic_protocol_test')
 def test_m03_working_public_instruction_matches_recovery_rule(self):
  d=json.loads((Path(__file__).resolve().parent.parent/'tasks/M03.json').read_text())
  self.assertIn('接触本身不会结束回合',d['public_instruction'])
  self.assertIn('摔倒本身不会结束回合',d['public_instruction'])
  self.assertNotIn('fall',SPECS['M03'].invalid)
 def test_source_weights_budgets_and_single_stability_window(self):
  for t,s in SPECS.items():
   d=json.loads((Path(__file__).resolve().parent.parent/'tasks'/(t+'.json')).read_text())
   weights=[x['weight']for x in d['scoring']['items']]
   self.assertEqual([x[1]for x in s.components],weights,t)
   self.assertEqual(s.budget_s,d['evaluation_contract']['development_budget_s'],t)
   self.assertEqual(s.hold_s, 0. if t in {'C02', 'H03', 'P02'} else 2.)
 def test_success_at_budget_but_not_after(self):
  s=TaskSpec('budget',{},[('stable',100,'__terminal')],F('placed'),budget_s=2.)
  j=Judge(s,source='synthetic_protocol_test');f=frame(j,placed=True)
  self.assertTrue(advance(j,f,0,2)['success'])
  j.reset();j.update(dict(f,t=0,placed=False))
  r=advance(j,f,.02,2);self.assertFalse(r['success']);self.assertEqual(r['termination_reason'],'timeout')
  self.assertFalse(j.update(dict(f,t=2.02))['success'])
 def test_p01_invalid_second_insertion_cannot_reuse_past_entry(self):
  j=self.judge('P01');f=frame(j)
  for s in ['floor','wall']:
   f.update({s+'_correct_plug_identity':True,s+'_minimum_pin_depth_m':.018,s+'_maximum_pin_depth_m':.019,s+'_radial_pin_error_m':.0005,s+'_face_error_m':.001,s+'_pins_crossed_mouth_from_outside':True,s+'_entry_path_clear':True})
  self.assertTrue(advance(j,f,0,2.04)['success'])
  j.update(dict(f,t=2.06,floor_minimum_pin_depth_m=0,floor_pins_crossed_mouth_from_outside=False))
  r=advance(j,dict(f,floor_entry_path_clear=False),2.08,4.2)
  self.assertFalse(r['success']);self.assertEqual(r['final_progress'],50.)
 def test_p01_velocity_noise_does_not_replace_interface_geometry(self):
  j=self.judge('P01');f=frame(j)
  for s in ['floor','wall']:
   f.update({s+'_correct_plug_identity':True,s+'_minimum_pin_depth_m':.018,s+'_maximum_pin_depth_m':.019,s+'_radial_pin_error_m':.0005,s+'_face_error_m':.001,s+'_pins_crossed_mouth_from_outside':True,s+'_entry_path_clear':True,s+'_plug_angular_rad_s':.28})
  self.assertTrue(advance(j,f,0,2.04)['success'])
  self.assertFalse(j.update(dict(f,t=2.06,wall_face_error_m=.003))['success'])
 def test_c01_ground_reach_does_not_replace_chair_support(self):
  j=self.judge('C01');f=frame(j,box_original=True,box_removed_after_chair_hand_contact=True)
  advance(j,f,0,3);self.assertNotIn('take',j.events)
 def test_c01_can_deliver_after_dropping_from_chair(self):
  j = self.judge('C01')
  f = frame(j, chair_in_support_area=True, chair_upright=True, chair_ground_supported=True,
            feet_chair_N=300, box_original=True)
  advance(j, f, 0, .1)
  f.update(feet_chair_N=0, box_removed_after_chair_hand_contact=True)
  self.assertEqual(advance(j, f, .12, .2)['final_progress'], 70)
  f.update(box_in_target=True, box_target_support_N=2, left_foot_ground_N=100, right_foot_ground_N=100)
  self.assertTrue(advance(j, f, .22, 2.22)['success'])
 def test_c02_requires_pickup_before_deposit(self):
  j=self.judge('C02');f=frame(j,foot_holds_bin_open=True)
  for i in range(2):f.update({f'waste{i}_inside_bin':True,f'waste{i}_original':True})
  advance(j,f,0,3);self.assertEqual(j.last['final_progress'],0)
 def test_c04_invalid_sequence_cannot_earn_later_prefix(self):
  j=self.judge('C04');f=frame(j,seat_loaded=True,wrong_pedal=True)
  r=j.update(f);self.assertEqual(r['invalid'],'wrong_pedal')
  r=advance(j,dict(f,wrong_pedal=False,pedal0_foot_full=True,only_expected_pedal_active=True),.02,2)
  self.assertNotIn('press0',r['events'])
 def test_h01_ball_before_drawer_allowed(self):
  j = self.judge('H01')
  f = frame(j, ball_original=True, ball_actual_robot_movement=True)
  self.assertEqual(advance(j, f, 0, .04)['final_progress'], 25)
  f.update(book_original=True, book_in_target=True, book_target_support_N=5,
           drawer_closed=True, body_in_goal=True)
  self.assertFalse(advance(j, f, .06, 2.1)['success'])
  f['ball_in_goal'] = True
  self.assertTrue(advance(j, f, 2.12, 4.12)['success'])
 def test_h02_swept_waste_requires_foot_operated_bin_entry(self):
  j=self.judge('H02');f=frame(j,waste0_original=True,waste0_inside_dustpan=True,waste0_dustpan_N=1,waste0_brush_impulse_to_carrier=True)
  j.update(f);advance(j,dict(f,waste0_current_load_to_bin_mouth_crossing=True,waste0_inside_bin=True),.02,3)
  self.assertIn('collected0',j.events);self.assertNotIn('dumped0',j.events)
 def test_h03_needs_both_sites_and_ground_finish(self):
  j = self.judge('H03')
  f = frame(j, A_chair_in_zone=True, A_feet_chair_supported=True, A_hand_cleared=True)
  self.assertEqual(advance(j, f, 0, .2)['final_progress'], 45)
  f.update(A_chair_in_zone=False, A_feet_chair_supported=False, B_chair_in_zone=True,
           B_feet_chair_supported=True, B_hand_cleared=True)
  self.assertEqual(advance(j, f, .22, .5)['final_progress'], 90)
  f.update(B_feet_chair_supported=False, ground_standing=True)
  self.assertFalse(advance(j, f, .52, 2.5)['success'])
  self.assertTrue(j.update(dict(f, t=2.52))['success'])
 def test_p02_release_is_timed_per_tile(self):
  j = self.judge('P02')
  f = frame(j)
  for i in range(3):
   for field in ['original', 'crouched_hand_operation', 'inside', 'upright', 'tray_N', 'slow']:
    f[f'tray_domino{i}_{field}'] = True
  f.update(tray_domino1_robot_N=1, tray_domino2_inside=False)
  self.assertEqual(advance(j, f, 0, 1.98)['final_progress'], 0)
  self.assertAlmostEqual(j.update(dict(f, t=2))['final_progress'], 100/3)
  f.update(tray_domino1_robot_N=0, tray_domino2_inside=True)
  self.assertTrue(advance(j, f, 2.02, 4.02)['success'])
  self.assertAlmostEqual(j.update(dict(f, t=4.04, tray_domino0_upright=False))['final_progress'], 200/3)
 def test_h04_label_orientation_is_current_state(self):
  j=self.judge('H04');f=frame(j,large_in_target=True,large_target_support_N=50,large_supports_medium=True,medium_supports_small=True,strict_decreasing_base_area=True)
  for n in ['large','medium','small']:f.update({n+'_original':True,n+'_upright':True,n+'_wall_gap_m':.01})
  self.assertTrue(advance(j,f,0,2)['success'])
  r=j.update(dict(f,t=2.02,small_face_angle_deg=90));self.assertFalse(r['success']);self.assertLess(r['final_progress'],75)
 def test_h05_parking_before_clearing_is_recoverable(self):
  j=self.judge('H05');r=j.update(frame(j,first_goal_entry=True))
  self.assertIsNone(r['invalid']);self.assertFalse(r['terminated'])
 def test_i01_incomplete_final_state_not_success(self):
  j=self.judge('I01');f=frame(j,selected_is_correct=True,selected_panel_index=0,correct_panel_index=0)
  for i in range(3):f.update({f'pin{i}_narrow_slot_seated':True,f'pin{i}_slot_support_N':1})
  self.assertFalse(advance(j,f,0,3)['success']);self.assertNotIn('back0',j.events)
 def test_i02_after_departure_observation_does_not_count(self):
  j=self.judge('I02');f=frame(j,initial_locked_count=0,left_initial_locked=False,vehicle_ever_left_start=True,left_brake_readable_robot_rgb=True,left_frame_saved=True,right_brake_readable_robot_rgb=True,right_frame_saved=True)
  advance(j,f,0,3);self.assertNotIn('observe_left',j.events);self.assertNotIn('observe_right',j.events)
 def test_i03_saved_external_frame_is_not_robot_observation(self):
  j=self.judge('I03');f=frame(j,table0_frame_saved=True,table1_frame_saved=True,table2_frame_saved=True)
  advance(j,f,0,3);self.assertFalse(j.events)
 def test_i04_flag_taken_before_outdoor_visit_not_valid_selection(self):
  j=self.judge('I04');f=frame(j,outdoor_flag_unmoved=True,opposite_color_flag_taken_from_rack=True)
  advance(j,f,0,3);self.assertNotIn('select',j.events)
 def test_p03_screws_in_tray_without_unthread_history_not_scored(self):
  j=self.judge('P03');f=frame(j)
  for i in range(4):f.update({f'screw{i}_original':True,f'screw{i}_physically_separated':True,f'screw{i}_in_target':True,f'screw{i}_target_support_N':1})
  r=advance(j,f,0,3);self.assertFalse(r['success']);self.assertEqual(r['final_progress'],0)
 def test_p04_new_bulb_without_old_removal_not_installation_event(self):
  j=self.judge('P04');f=frame(j,ladder_deployed=True,ladder_lock_effective=True,ladder_feet_supported=True,permitted_rung_support_sequence=True,working_rung_loaded=True,new_bulb_correct_thread_entry=True,new_bulb_installed_range=True)
  advance(j,f,0,3);self.assertIn('climb',j.events);self.assertNotIn('new_in',j.events)
 def test_s02_final_room_without_carrying_corner_and_door_not_success(self):
  j=self.judge('S02');f=frame(j,board_original=True,board_in_target=True,board_in_target_room=True,board_target_support_N=1)
  self.assertFalse(advance(j,f,0,3)['success']);self.assertNotIn('door',j.events)
 def test_s03_parked_without_handle_force_and_rolling_not_success(self):
  j=self.judge('S03');f=frame(j,cart_full_in_goal=True,cart_heading_ok=True,all_wheels_supported=True)
  self.assertFalse(advance(j,f,0,3)['success']);self.assertNotIn('push',j.events)
 def test_u01_air_carry_is_recoverable_but_not_rolling_progress(self):
  # U01's contract keeps air motion diagnostic only.
  j=self.judge('U01')
  f=frame(j,handle_pulled_up=True,continuous_air_carry=True,
          suitcase_crossed_midplane=True,suitcase_full_in_goal=True,
          suitcase_rolling_by_handle=False)
  r=advance(j,f,0,1.)
  self.assertIsNone(r['invalid']);self.assertFalse(r['terminated'])
  self.assertFalse(r['success']);self.assertEqual(r['final_progress'],20.)
  self.assertNotIn('mid',r['events']);self.assertNotIn('arrived',r['events'])
  # The same episode can later earn transport credit from real rolling facts.
  r=advance(j,dict(f,continuous_air_carry=False,suitcase_rolling_by_handle=True),1.02,1.20)
  self.assertIn('mid',r['events']);self.assertIn('arrived',r['events'])
  self.assertEqual(r['final_progress'],60.);self.assertFalse(r['success'])
 def test_u03_platform_contact_without_board_not_up_transition(self):
  j=self.judge('U03');f=frame(j,cargo_retained=True)
  for i in range(4):f[f'wheel{i}_entry_low_ground']=True
  j.update(f)
  for i in range(4):f[f'wheel{i}_on_platform']=True
  advance(j,f,.02,3);self.assertFalse(any(k.endswith('_up')for k in j.events))
 def test_u04_clothes_before_laptop_storage_invalid(self):
  j=self.judge('U04');r=j.update(frame(j,first_garment_take=True));self.assertEqual(r['invalid'],'clothes_taken_before_computer_stored')

if __name__=='__main__':unittest.main(verbosity=2)


class M03Recovery(unittest.TestCase):
 def test_fall_does_not_end_episode_and_timeout_still_applies(self):
  j=Judge(SPECS['M03'],source='synthetic_protocol_test');f=frame(j,uncontrolled_fall=True,robot_controlled=False)
  r=advance(j,f,0,3);self.assertFalse(r['terminated']);self.assertIsNone(r['invalid'])
  self.assertFalse(r['success'])
 def test_physics_write_is_still_invalid(self):
  j=Judge(SPECS['M03'],source='synthetic_protocol_test');self.assertEqual(j.update(frame(j,state_writes=1))['invalid'],'operation_state_write')
