import unittest
from engine import Judge
from rules import SPECS
from test_rules import frame,advance
class SimpleDelivery(unittest.TestCase):
 def test_independent_open_outside_and_delivery(self):
  j=Judge(SPECS['C03'],source='synthetic_protocol_test');f=frame(j,box_original=True)
  def tick(duration=.06):
   start=0 if j.t is None else j.t+.02
   return advance(j,f,start,start+duration)
  f['door_angle_abs_rad']=.7
  self.assertEqual(tick()['final_progress'],35)
  f.update(door_angle_abs_rad=0,box_and_robot_whole_past_door=True,box_hand_controlled=False)
  self.assertEqual(tick()['final_progress'],85)
  f.update(box_in_target=True,box_target_support_N=8,box_robot_contact_N=26,box_speed_m_s=.001,box_angular_rad_s=.01)
  self.assertFalse(tick()['success'])
  f.update(box_hand_controlled=False,box_clear_ground=False,box_thrown=True)
  self.assertTrue(tick(2.1)['success'])
  f['box_and_robot_whole_past_door']=False
  self.assertFalse(tick()['success'])
 def test_any_method_move_without_hand_or_lift(self):
  j=Judge(SPECS['C03'],source='synthetic_protocol_test')
  self.assertFalse({'box_thrown','box_hand_controlled','box_clear_ground'} & set(j.required))
  f=frame(j,box_original=True,box_displacement_m=.08,box_thrown=True,box_hand_controlled=False,box_clear_ground=False)
  r=advance(j,f,0,.1);self.assertEqual(r['final_progress'],15);self.assertFalse(r['terminated'])
  f.update(door_angle_abs_rad=.7,box_and_robot_whole_past_door=True,box_in_target=True,box_target_support_N=8)
  r=advance(j,f,.12,2.3);self.assertTrue(r['success']);self.assertEqual(r['final_progress'],100)
 def test_motion_threshold_and_original_identity(self):
  for displacement,original,points in [(.049,True,0),(.05,True,15),(.2,False,0)]:
   j=Judge(SPECS['C03'],source='synthetic_protocol_test');f=frame(j,box_original=original,box_displacement_m=displacement)
   self.assertEqual(advance(j,f,0,.1)['final_progress'],points)
 def test_floating_box_and_tiny_door_gap_do_not_count(self):
  j=Judge(SPECS['C03'],source='synthetic_protocol_test')
  f=frame(j,box_original=True,door_angle_abs_rad=.02,box_in_target=True,box_target_support_N=0)
  self.assertEqual(advance(j,f,0,.1)['final_progress'],0)
if __name__=='__main__':unittest.main()
