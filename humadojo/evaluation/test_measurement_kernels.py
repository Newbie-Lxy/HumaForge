import unittest
import numpy as np
from support import ImpulseSupport
from pin_geometry import PinHull

class MeasurementKernelTests(unittest.TestCase):
 def test_contact_impulses_average_without_inventing_weight(self):
  m=ImpulseSupport();values=[m.update(i*.001,.001,200. if i%2 else 0.,0.)for i in range(40)]
  self.assertAlmostEqual(values[-1],100.)
  self.assertEqual(m.update(.040,.001,0.,.005),0.)
  self.assertEqual(m.update(.041,.001,0.,0.),0.)
 def test_no_stale_support_across_gap_or_reset(self):
  m=ImpulseSupport();m.update(0,.001,200.,0.)
  self.assertEqual(m.update(.1,.001,0.,0.),0.)
  m.update(.101,.001,200.,0.);m.reset();self.assertEqual(m.update(0,.001,0.,0.),0.)
 def test_clipped_hull_catches_crossing_without_interior_vertices(self):
  # All prism vertices outside both slab planes, but material crosses its wall.
  points=np.array([[x,y,z]for x in [.008,.013]for y in [-.05,0]for z in [.037,.039]])
  h=PinHull(points);self.assertGreater(h.bore_excess(np.eye(3),np.zeros(3),.0095),0.)
 def test_center_in_cavity_does_not_allow_overwide_pin(self):
  points=np.array([[x,y,z]for x in [.006,.013]for y in [-.033,-.014]for z in [.037,.039]])
  h=PinHull(points);self.assertGreater(h.bore_excess(np.eye(3),np.zeros(3),.0095),.0003)
 def test_withdrawn_hull_does_not_intersect_bore(self):
  points=np.array([[x,y,z]for x in [.0071,.0119]for y in [-.033,-.014]for z in [.0356,.0404]])
  h=PinHull(points);self.assertLessEqual(h.bore_excess(np.eye(3),np.array([0,.1,0]),.0095),0.)


class EntryHistoryTests(unittest.TestCase):
 def tracker(self):
  from pin_geometry import EntryTracker
  hulls=[]
  for x in [-.0095,.0095]:
   points=np.array([[x+.0024*np.cos(a),y,.038+.0024*np.sin(a)]for a in np.linspace(0,2*np.pi,32,endpoint=False)for y in [-.033,-.0135]])
   hulls.append((x,PinHull(points)))
  return EntryTracker(hulls)
 def test_initially_inside_never_claims_an_insertion(self):
  m=self.tracker();r=m.update(np.eye(3),np.zeros(3))
  self.assertFalse(r['pins_crossed_mouth_from_outside'])
 def test_penetrating_attempt_stays_invalid_until_withdrawal(self):
  m=self.tracker()
  for y in np.linspace(.08,0,81):r=m.update(np.eye(3),np.array([0,y,0]))
  self.assertTrue(r['pins_crossed_mouth_from_outside']);self.assertTrue(r['entry_path_clear'])
  r=m.update(np.eye(3),np.array([.002,0,0]));self.assertFalse(r['entry_path_clear'])
  r=m.update(np.eye(3),np.zeros(3));self.assertFalse(r['entry_path_clear'])
  for y in np.linspace(.001,.08,80):r=m.update(np.eye(3),np.array([0,y,0]))
  self.assertFalse(r['pins_crossed_mouth_from_outside'])
  for y in np.linspace(.079,0,80):r=m.update(np.eye(3),np.array([0,y,0]))
  self.assertTrue(r['pins_crossed_mouth_from_outside']);self.assertTrue(r['entry_path_clear'])
 def test_back_wall_traversal_invalid_even_after_return_to_seat(self):
  m=self.tracker()
  for y in np.linspace(.08,-.006,87):r=m.update(np.eye(3),np.array([0,y,0]))
  self.assertFalse(r['entry_path_clear'])
  self.assertFalse(m.update(np.eye(3),np.zeros(3))['entry_path_clear'])

if __name__=='__main__':unittest.main(verbosity=2)
