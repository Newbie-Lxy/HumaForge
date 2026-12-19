import unittest
from transport_facts import UnsupportedTravel
from engine import Judge
from rules import SPECS
from test_rules import frame,advance

class TransportCounterexamples(unittest.TestCase):
 def test_normal_short_release_to_support_not_a_throw(self):
  t=UnsupportedTravel()
  for p,h,s in [([0,0,1],True,False),([0,0,.999],False,False),([0,0,.997],False,True)]:self.assertFalse(t.update(p,h,s))
 def test_large_air_travel_latches_despite_later_recapture(self):
  t=UnsupportedTravel();t.update([0,0,1],True,False);t.update([0,0,1],False,False)
  self.assertTrue(t.update([.03,0,.95],False,False));self.assertTrue(t.update([.03,0,.95],True,True))
 def test_supported_temporary_placement_can_be_regrasped(self):
  t=UnsupportedTravel();t.update([0,0,1],True,False);t.update([0,0,.999],False,True)
  self.assertFalse(t.update([0,0,.5],False,True));self.assertFalse(t.update([0,0,.55],True,False))
 def test_s02_throw_invalid_even_if_door_events_previously_complete(self):
  j=Judge(SPECS['S02'],source='synthetic_protocol_test');f=frame(j,board_original=True,board_hand_carried=True,board_in_corridor=True,board_tail_past_corner=True,board_and_robot_past_door=True,board_in_target_room=True)
  advance(j,f,0,.06);r=j.update(dict(f,t=.08,board_thrown=True));self.assertEqual(r['invalid'],'board_thrown')
 def test_c01_rack_climb_is_publicly_forbidden(self):
  j=Judge(SPECS['C01'],source='synthetic_protocol_test');r=j.update(frame(j,rack_climbed=True));self.assertEqual(r['invalid'],'rack_climbed')
 def test_h01_initial_drift_is_excluded_from_ball_travel(self):
  from classroom_facts import BallMovement
  tracker = BallMovement()
  for i, (x, force, expected) in enumerate([(0.,0.,False), (.08,0.,False),
                                            (.09,2.,False), (.12,0.,True)]):
   facts = tracker.update(i*.01, .01, [x,0.,0.], .1, .1, force)
   self.assertEqual(facts['ball_actual_robot_movement'], expected)
 def test_h01_reopening_drawer_rolls_back_current_points(self):
  j=Judge(SPECS['H01'],source='synthetic_protocol_test');f=frame(j,book_original=True,book_in_target=True,book_target_support_N=2,drawer_closed=True)
  r=advance(j,f,0,.04);self.assertEqual(r['final_progress'],35)
  r=j.update(dict(f,t=.06,drawer_closed=False));self.assertEqual(r['final_progress'],20)


class PatchSupportCounterexamples(unittest.TestCase):
 def test_stationary_patch_preserves_impulse_average_but_separation_clears(self):
  import numpy as np
  from support import ContactPatchSupport
  p=ContactPatchSupport();I=np.eye(3);zero=np.zeros(3)
  force=p.update(0,.001,100,[zero],zero,I,zero,I);self.assertEqual(force,100)
  self.assertEqual(p.update(.001,.001,0,[],zero,I,zero,I),50)
  self.assertEqual(p.update(.002,.001,0,[],np.array([0,0,.003]),I,zero,I),0)
 def test_shared_translation_keeps_actual_patch_near(self):
  import numpy as np
  from support import ContactPatchSupport
  p=ContactPatchSupport();I=np.eye(3);zero=np.zeros(3);v=np.ones(3)
  p.update(0,.001,100,[zero],zero,I,zero,I)
  self.assertEqual(p.update(.001,.001,0,[],v,I,v,I),50)

if __name__=='__main__':unittest.main()
