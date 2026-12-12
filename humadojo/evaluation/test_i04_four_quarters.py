"""process contract; synthetic facts, not physical acceptance."""
import unittest
from engine import Judge
from rules import SPECS
from test_rules import frame,advance
class I04FourQuarters(unittest.TestCase):
 def test_independent_milestones_and_current_storage(self):
  j=Judge(SPECS['I04'],source='synthetic_protocol_test')
  f=frame(j,outdoor_flag_unmoved=True)
  def tick():
   start=0 if j.t is None else j.t+.02
   return advance(j,f,start,start+.04)
  f.update(door_physically_opened=True)
  self.assertEqual(tick()['final_progress'],0)
  f.update(robot_crossed_door_to_courtyard=True,t=.02)
  self.assertEqual(tick()['final_progress'],25)
  f.update(opposite_color_flag_taken_from_rack=True,t=.04)
  self.assertEqual(tick()['final_progress'],50)
  f.update(cabinet_door_opened=True,t=.06)
  self.assertEqual(tick()['final_progress'],75)
  f.update(opposite_color_flag_taken_from_rack=False,cabinet_door_opened=False,robot_crossed_door_to_courtyard=False,t=.08)
  self.assertEqual(tick()['final_progress'],75)
  f.update(selected_flag_original=True,selected_flag_in_target=True,selected_flag_target_support_N=2,selected_is_opposite_color=True,cabinet_door_closed=True,t=.10)
  r=tick();self.assertEqual([c['points'] for c in r['components']],[25]*4);self.assertFalse(r['success'])
  f.update(cabinet_door_closed=False,t=.12);self.assertEqual(tick()['final_progress'],75)
 def test_wrong_flag_and_closed_cabinet_no_credit(self):
  j=Judge(SPECS['I04'],source='synthetic_protocol_test')
  r=j.update(frame(j,outdoor_flag_unmoved=True,cabinet_door_closed=True))
  self.assertEqual(r['final_progress'],0)
if __name__=='__main__':unittest.main()
