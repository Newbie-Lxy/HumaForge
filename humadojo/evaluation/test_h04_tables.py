"""H04 table support regressions; synthetic scoring tests, not robot acceptance."""
import unittest
from types import SimpleNamespace
import numpy as np
from geometric_facts import GeometricFacts
from measurements import Contacts
from engine import Judge
from rules import SPECS
from test_rules import frame,advance

class TableSupport(unittest.TestCase):
 def reader(self,z=.65,revision=True,contacts=()):
  r=object.__new__(GeometricFacts)
  r.w=SimpleNamespace(spec={'h04_table_revision':'v1'} if revision else {},bounds=lambda n:(np.array([0,0,z]),np.array([1,1,z+.3])),objcontact=lambda n,p,vertical:12. if p=='/target_table/' else 50.,ground=lambda:('/floor/',),rows=list(contacts),dt=.01,contacts=Contacts([], .01))
  return r
 def test_ground_at_target_xy_cannot_substitute_table(self):
  self.assertEqual(self.reader(0.)._h04_base_support('parcel_0'),0.)
  self.assertEqual(self.reader()._h04_base_support('parcel_0'),12.)
  self.assertEqual(self.reader(0.,False)._h04_base_support('parcel_0'),50.)
 def test_only_authored_tables_are_allowed_support(self):
  for table,invalid in [('source_table',False),('target_table',False),('extra_table',True)]:
   row=dict(collider0='/World/envs/env_0/parcel_0/mesh',collider1='/World/envs/env_0/'+table+'/top',impulse=[0,0,1])
   self.assertEqual(self.reader(contacts=[row])._external_parcel_support(['parcel_0','parcel_1','parcel_2']),invalid)
 def test_user_ground_revision_and_relaxed_facing(self):
  r=self.reader(0.);r.w.spec={'h04_table_revision':'h04_source_table_ground_stack_20261112_v3'}
  self.assertEqual(r._h04_base_support('parcel_0'),50.)
  j=Judge(SPECS['H04'],source='synthetic_protocol_test');f=frame(j,large_in_target=True,large_target_support_N=50,large_supports_medium=True,medium_supports_small=True,strict_decreasing_base_area=True)
  for n in ['large','medium','small']:f.update({n+'_original':True,n+'_upright':True,n+'_wall_gap_m':.15,n+'_face_angle_deg':29.})
  self.assertTrue(advance(j,f,0,2.02)['success'])
  for change in [dict(small_face_angle_deg=31),dict(large_target_support_N=0),dict(small_robot_contact_N=5),dict(small_penetrating=True)]:
   j=Judge(SPECS['H04'],source='synthetic_protocol_test');self.assertFalse(advance(j,dict(f,**change),0,2.02)['success'])
 def test_source_edge_revision_keeps_ground_destination(self):
  r=self.reader(0.);r.w.spec={'h04_table_revision':'h04_source_table_ground_stack_20261113_v4'}
  self.assertEqual(r._h04_base_support('parcel_0'),50.)
 def test_complete_stack_needs_target_support_and_release(self):
  j=Judge(SPECS['H04'],source='synthetic_protocol_test');f=frame(j,large_in_target=True,large_target_support_N=12,large_supports_medium=True,medium_supports_small=True,strict_decreasing_base_area=True)
  for n in ['large','medium','small']:f.update({n+'_original':True,n+'_upright':True,n+'_wall_gap_m':.01})
  self.assertTrue(advance(j,f,0,2.02)['success'])
  for change in [dict(large_target_support_N=0),dict(large_supports_medium=False),dict(small_face_angle_deg=90),dict(small_robot_contact_N=5)]:
   j=Judge(SPECS['H04'],source='synthetic_protocol_test');self.assertFalse(advance(j,dict(f,**change),0,2.02)['success'])


 def test_any_method_recovery_then_final_stack(self):
  j=Judge(SPECS['H04'],source='synthetic_protocol_test')
  f=frame(j,large_in_target=True,large_target_support_N=12,large_supports_medium=True,medium_supports_small=True,strict_decreasing_base_area=True)
  for n in ['large','medium','small']:f.update({n+'_original':True,n+'_upright':False,n+'_face_angle_deg':20.})
  # A dropped, foot-contacted box is unfinished, not an invalid episode.
  transitional=dict(f,medium_supports_small=False,small_robot_contact_N=25.,small_speed_m_s=.5)
  state=advance(j,transitional,0,1.)
  self.assertFalse(state['success']);self.assertIsNone(state['invalid'])
  self.assertTrue(advance(j,f,1.02,3.1)['success'])
  for change in [dict(small_face_angle_deg=31.),dict(medium_supports_small=False),dict(small_robot_contact_N=5.)]:
   other=Judge(SPECS['H04'],source='synthetic_protocol_test')
   self.assertFalse(advance(other,dict(f,**change),0,2.02)['success'])

if __name__=='__main__':unittest.main()
