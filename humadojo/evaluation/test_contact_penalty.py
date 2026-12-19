import unittest
from engine import Judge
from rules import SPECS
from test_rules import frame,advance

class ContactPenaltyTest(unittest.TestCase):
 def judge(self,t):return Judge(SPECS[t],source='synthetic_protocol_test')
 def test_all_thirty_have_no_ordinary_contact_disqualification(self):
  prohibited={'effective_architecture_collision','effective_facility_collision','facility_collision'}
  for t,s in SPECS.items():self.assertFalse(prohibited.intersection(s.invalid),t)
 def test_contacts_do_not_terminate_and_repetition_is_capped(self):
  for t,key in [('M03','facility_contact_N'),('S02','effective_architecture_collision'),('S03','effective_facility_collision'),('H05','effective_facility_collision')]:
   j=self.judge(t);f=frame(j,**{key:2});r=advance(j,f,0,3)
   self.assertFalse(r['terminated'],(t,r));self.assertIsNone(r['invalid']);self.assertEqual(r['penalty_points'],10);self.assertEqual(r['final_progress'],0)
   j.reset();r=j.update(frame(j));self.assertEqual(r['penalty_points'],0)
 def test_m03_contact_fall_recovery_then_success_ninety(self):
  j=self.judge('M03');f=frame(j,facility_contact_N=5,currently_fallen=True,robot_controlled=False)
  self.assertFalse(advance(j,f,0,.1)['terminated'])
  f.update(facility_contact_N=0,currently_fallen=False,robot_controlled=True,initial_ground_support=True,body_in_goal=True,left_foot_ground_N=100,right_foot_ground_N=100,robot_up_z=1)
  f.update({f'facility{i}_whole_body_passed':True for i in range(5)})
  r=advance(j,f,.12,2.5)
  self.assertTrue(r['success'],r);self.assertEqual(r['base_progress'],100);self.assertEqual(r['final_progress'],90)
 def test_s02_releases_after_wall_contact_and_succeeds(self):
  j=self.judge('S02');f=frame(j,effective_architecture_collision=True)
  self.assertFalse(j.update(f)['terminated'])
  f.update(effective_architecture_collision=False,board_original=True,board_hand_carried=True,board_in_corridor=True,board_tail_past_corner=True,board_and_robot_past_door=True,board_in_target_room=True,board_in_target=True,board_target_support_N=15)
  r=advance(j,f,.02,2.2)
  self.assertTrue(r['success'],r);self.assertEqual(r['final_progress'],90)
 def test_bounds_are_diagnostic_but_physical_violations_remain_invalid(self):
  for task, field in [('M02', 'route_bypass'), ('M03', 'root_out_of_corridor'), ('S02', 'route_bypass')]:
   j = self.judge(task)
   self.assertFalse(j.update(frame(j, **{field:True}))['terminated'])
  j = self.judge('U03')
  self.assertEqual(j.update(frame(j,cargo_retained=True,wheel_task_bypass_or_fixed_base=True))['invalid'],'bypass')
  j=self.judge('S02');self.assertEqual(j.update(frame(j,architecture_penetration=True))['invalid'],'wall_penetration')
  j=self.judge('M03');f=frame(j);del f['facility_contact_N'];self.assertIsNotNone(j.update(f)['scoring_error'])
if __name__=='__main__':unittest.main()
