import unittest
from engine import Judge
from rules import SPECS
from test_rules import frame,advance
class UserShellOverride(unittest.TestCase):
 def test_shell_drag_is_diagnostic_not_terminal(self):
  j=Judge(SPECS['U01'],source='synthetic_protocol_test');f=frame(j,shell_drag=True,continuous_air_carry=False,uncontrolled_fall=False)
  result=advance(j,f,0,1.)
  self.assertIsNone(result['invalid']);self.assertFalse(result['terminated']);self.assertFalse(result['success'])
 def test_air_motion_is_diagnostic_not_terminal(self):
  j=Judge(SPECS['U01'],source='synthetic_protocol_test');f=frame(j,shell_drag=True,continuous_air_carry=True,uncontrolled_fall=False)
  result=advance(j,f,0,1.)
  self.assertIsNone(result['invalid']);self.assertFalse(result['terminated']);self.assertFalse(result['success'])
 def test_fall_is_recoverable_under_u01_posture_policy(self):
  j=Judge(SPECS['U01'],source='synthetic_protocol_test');f=frame(j,uncontrolled_fall=True)
  result=advance(j,f,0,1.)
  # U01.json robot_posture_policy explicitly disables fall termination.
  self.assertIsNone(result['invalid']);self.assertFalse(result['terminated'])
  self.assertFalse(result['success']);self.assertEqual(result['final_progress'],0.)
if __name__=='__main__':unittest.main()
