import unittest
import numpy as np
from robot_observations import visible_patch,planar_grid
class Visibility(unittest.TestCase):
 def setUp(self):
  self.p=planar_grid([[-.2,-.2,2],[.2,-.2,2],[.2,.2,2],[-.2,.2,2]],[0,0,-1]);self.K=np.array([[100,0,50],[0,100,50],[0,0,1]]);self.rgb=np.zeros((100,100,3),np.uint8);self.rgb[:]=100;self.rgb[45:55,45:55]=220;self.depth=np.full((100,100),2.)
 def check(self,**kw):
  a=dict(points=self.p['points'],normal=self.p['normal'],camera_position=[0,0,0],camera_rotation=np.eye(3),K=self.K,rgb=self.rgb,depth=self.depth);a.update(kw);return visible_patch(**a)
 def test_visible_actual_frame(self):self.assertTrue(self.check())
 def test_occluded_depth(self):self.assertFalse(self.check(depth=self.depth*.5))
 def test_back_face(self):self.assertFalse(self.check(normal=[0,0,1]))
 def test_blank_or_black_rgb(self):self.assertFalse(self.check(rgb=np.zeros_like(self.rgb)))
 def test_too_small_to_read(self):self.assertFalse(self.check(points=self.p['points']*np.array([.1,.1,1.])))
 def test_offscreen(self):self.assertFalse(self.check(camera_position=[10,0,0]))
if __name__=='__main__':unittest.main()
