import unittest,numpy as np
from soft_geometry import MouthTraversal,whole_mesh_inside,plane_triangle_sections
from measurements import BindingError
class SoftGeometry(unittest.TestCase):
 def setUp(self):
  self.p=np.array([[-.1,1.,-.1],[.1,1.,-.1],[0.,1.,.1]]);self.f=np.array([[0,1,2]])
  self.ap=np.array([[1,0,0,.2],[-1,0,0,.2],[0,0,1,.2],[0,0,-1,.2]])
  self.cell=np.r_[self.ap,[[0,1,0,1],[0,-1,0,0]]]
 def tracker(self):return MouthTraversal(self.p,self.f,1,0,-1,self.ap,resolution=.02)
 def test_centroid_inside_with_vertex_outside_rejected(self):
  p=self.p.copy();p[:,1]=-.5;p[0,0]=-.5
  self.assertLess(abs(p.mean(0)[0]),.2);self.assertFalse(whole_mesh_inside(p,self.f,self.cell))
 def test_whole_surface_inside_and_open_mouth_history(self):
  p=self.p.copy();p[:,1]=-.5;t=self.tracker();self.assertTrue(t.update(p,self.f,True));self.assertTrue(whole_mesh_inside(p,self.f,self.cell))
 def test_closed_door_cannot_pass(self):
  p=self.p.copy();p[:,1]=-.5;self.assertFalse(self.tracker().update(p,self.f,False))
 def test_outside_aperture_cannot_pass_even_if_later_inside(self):
  t=self.tracker();p=self.p.copy();p[:,0]+=.4;p[:,1]=-.5;self.assertFalse(t.update(p,self.f,True))
  p[:,0]-=.4;self.assertFalse(t.update(p,self.f,True))
  self.assertFalse(t.update(self.p,self.f,True));self.assertTrue(t.update(p,self.f,True))
 def test_triangle_cross_section_checks_edges(self):
  p=self.p.copy();p[0,1]=-1;s=plane_triangle_sections(p,self.f,1,0);self.assertEqual(s.shape,(2,3));self.assertTrue(np.allclose(s[:,1],0))
 def test_topology_or_large_unrecorded_motion_errors(self):
  t=self.tracker()
  with self.assertRaises(BindingError):t.update(self.p,np.array([[0,2,1]]),True)
  with self.assertRaises(BindingError):t.update(self.p+100,self.f,True)
if __name__=='__main__':unittest.main()
