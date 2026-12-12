import unittest
from flag_facts import SustainedFlagPickup
class ActualPickupWindow(unittest.TestCase):
 def test_knock_and_second_impact_are_not_pickup(self):
  p=SustainedFlagPickup()
  for i in range(1000):
   # 67.5ms rack-supported initial hit, then 4ms unsupported second hit.
   hand=i<135 or 600<=i<608
   self.assertFalse(p.update(i*.0005,.0005,hand,i>=135,True))
 def test_sustained_free_hand_hold_counts(self):
  p=SustainedFlagPickup();results=[p.update(i*.0005,.0005,True,True,True) for i in range(420)]
  self.assertFalse(any(results[:399]));self.assertTrue(results[-1])
 def test_support_or_rack_position_never_counts(self):
  for free,left in [(False,True),(True,False)]:
   p=SustainedFlagPickup()
   self.assertFalse(any(p.update(i*.001,.001,True,free,left) for i in range(500)))
 def test_small_solver_gaps_are_tolerated(self):
  p=SustainedFlagPickup()
  results=[p.update(i*.001,.001,i%50!=0,True,True) for i in range(250)]
  self.assertTrue(results[-1])
if __name__=='__main__':unittest.main()
