import unittest,math
from engine import Judge,TaskSpec,F,E,A,H
from rules import SPECS

def frame(j,t=0,**values):
 d={k:0 for k in j.required};d.update(t=t,evidence_source='synthetic_protocol_test',robot_controlled=True,topology_intact=True,state_writes=0);d.update(values);return d

def advance(j,f,start,end):
 for i in range(round(start*50),round(end*50)+1):
  f=dict(f,t=i/50);r=j.update(f)
 return r

class RulesTest(unittest.TestCase):
 def test_complete_task_ids_and_weight_contract(self):
  expected={p+f'{i:02}'for p,n in [('M',5),('S',4),('I',4),('C',4),('P',4),('U',4),('H',5)]for i in range(1,n+1)}
  self.assertEqual(set(SPECS),expected)
  for spec in SPECS.values():self.assertEqual(sum(x[1]for x in spec.components),100)
 def test_every_task_rejects_missing_physical_facts(self):
  for spec in SPECS.values():
   j=Judge(spec,source='synthetic_protocol_test');r=j.update({'t':0,'evidence_source':'synthetic_protocol_test'})
   self.assertFalse(r['success']);self.assertIsNone(r['final_progress']);self.assertEqual(r['termination_reason'],'scoring_error')
 def test_missing_one_field_never_defaults_to_false(self):
  for spec in SPECS.values():
   j=Judge(spec,source='synthetic_protocol_test');f=frame(j);del f[next(iter(j.required))]
   self.assertIsNotNone(j.update(f)['scoring_error'])
 def test_reset_clears_latches_peak_errors_and_time(self):
  spec=TaskSpec('fixture',{'moved':F('moved')},[('move',40,E('moved')),('end',60,'__terminal')],A(E('moved'),F('goal')))
  j=Judge(spec,source='synthetic_protocol_test');f=frame(j,moved=True,goal=True)
  self.assertTrue(advance(j,f,0,2.04)['success']);self.assertEqual(j.peak,100)
  j.reset();r=j.update(frame(j,moved=False,goal=True));self.assertEqual(r['final_progress'],0);self.assertFalse(r['success'])
 def test_stability_loss_and_current_state_rollback(self):
  s=TaskSpec('fixture',{},[('place',70,F('placed')),('stable',30,'__terminal')],F('placed'))
  j=Judge(s,source='synthetic_protocol_test');f=frame(j,placed=True)
  self.assertFalse(advance(j,f,0,1.98)['success']);r=j.update(dict(f,t=2.,placed=False));self.assertEqual(r['final_progress'],0)
  self.assertFalse(advance(j,f,2.02,4.)['success']);self.assertTrue(j.update(dict(f,t=4.02))['success'])
  r=j.update(dict(f,t=4.04,placed=False));self.assertEqual(r['final_progress'],0);self.assertEqual(r['peak_progress'],100)
 def test_frame_gap_is_scoring_error_not_model_failure(self):
  j=Judge(SPECS['P01'],source='synthetic_protocol_test');f=frame(j);j.update(f)
  r=j.update(dict(f,t=.1));self.assertEqual(r['termination_reason'],'scoring_error');self.assertIsNone(r['final_progress'])
 def test_nonfinite_and_untrusted_claim_rejected(self):
  for v in [float('nan'),float('inf'),'success']:
   j=Judge(SPECS['P01'],source='synthetic_protocol_test');f=frame(j);f['floor_radial_pin_error_m']=v;self.assertIsNotNone(j.update(f)['scoring_error'])
  j=Judge(SPECS['P01']);self.assertIsNotNone(j.update(frame(j))['scoring_error'])
 def test_p01_simultaneous_hold_withdrawal_and_wrong_socket(self):
  j=Judge(SPECS['P01'],source='synthetic_protocol_test');f=frame(j)
  for side in ['floor','wall']:
   f.update({side+'_correct_plug_identity':True,side+'_minimum_pin_depth_m':.018,side+'_maximum_pin_depth_m':.019,side+'_radial_pin_error_m':.0005,side+'_face_error_m':.001,side+'_pins_crossed_mouth_from_outside':True,side+'_entry_path_clear':True})
  self.assertTrue(advance(j,f,0,2.04)['success'])
  r=j.update(dict(f,t=2.06,wall_minimum_pin_depth_m=0));self.assertFalse(r['success']);self.assertEqual(r['final_progress'],50)
  j.reset();f['floor_correct_plug_identity']=False;r=advance(j,f,0,3);self.assertFalse(r['success']);self.assertEqual(r['final_progress'],50)
 def test_p01_fixture_force_or_bad_geometry_prevents_hold(self):
  for key,value in [('wall_fixture_force_N',.01),('wall_radial_pin_error_m',.002),('wall_shell_penetration',True)]:
   j=Judge(SPECS['P01'],source='synthetic_protocol_test');f=frame(j)
   for side in ['floor','wall']:
    f.update({side+'_correct_plug_identity':True,side+'_minimum_pin_depth_m':.018,side+'_maximum_pin_depth_m':.019,side+'_radial_pin_error_m':.0005,side+'_face_error_m':.001,side+'_pins_crossed_mouth_from_outside':True,side+'_entry_path_clear':True})
   f[key]=value;self.assertFalse(advance(j,f,0,3)['success'])
 def test_u02_user_simplification(self):
  j=Judge(SPECS['U02'],source='synthetic_protocol_test');f=frame(j,all_partition_feet_in_region=True,partition_span_m=1.4,minimum_panel_up_z=1.,partition_floor_N=20,maximum_hinge_pivot_error_m=.0002,three_hinges_enabled=True,partition_free=True)
  self.assertTrue(advance(j,f,0,2)['success'])
  # No route/line/heading fields appear in the required contract.
  self.assertFalse(any('route'in k or 'heading'in k or 'line'in k for k in j.required))
  for key,value in [('partition_span_m',.8),('partition_external_support_N',4),('all_partition_feet_in_region',False),('minimum_panel_up_z',.2)]:
   j.reset();bad=dict(f,**{key:value});self.assertFalse(advance(j,bad,0,3)['success'])
 def test_u02_retains_phase_progress_before_final_hold(self):
  j=Judge(SPECS['U02'],source='synthetic_protocol_test')
  f=frame(j,all_partition_feet_in_region=True,partition_span_m=1.4,minimum_panel_up_z=1.,partition_floor_N=20,partition_external_support_N=0,maximum_hinge_pivot_error_m=.0002,three_hinges_enabled=True,partition_free=True,partition_speed_m_s=0,partition_angular_rad_s=0)
  r=j.update(f)
  self.assertFalse(r['success']);self.assertEqual(r['final_progress'],80.)
  self.assertEqual([x['points'] for x in r['components']],[20.,40.,20.,0.])
 def test_c04_confirmation_without_pedals_is_not_success(self):
  j=Judge(SPECS['C04'],source='synthetic_protocol_test');f=frame(j,seat_loaded=True,final_hand_confirmation=True,all_pedals_released=True,button_released=True)
  self.assertFalse(advance(j,f,0,3)['success']);self.assertLessEqual(j.last['final_progress'],10)
 def test_c03_door_force_only_is_not_task_success(self):
  j=Judge(SPECS['C03'],source='synthetic_protocol_test');f=frame(j,door_angle_rad=1.4,door_angle_abs_rad=1.4,foot_opening_torque_Nm=1.)
  self.assertFalse(advance(j,f,0,3)['success']);self.assertEqual(j.last['final_progress'],35)
 def test_u04_centroid_inside_is_insufficient(self):
  j=Judge(SPECS['U04'],source='synthetic_protocol_test');f=frame(j,laptop_on_original_desk=True)
  j.update(f);f.update(laptop_transported_desk_to_cabinet=True,laptop_original=True,laptop_in_target=True,laptop_target_support_N=1,cabinet_door_closed=True,laptop_released=True)
  j.update(dict(f,t=.02));f.update(blouse_taken_from_bed_by_hand=True,blouse_original=True,skirt_taken_from_bed_by_hand=True,skirt_original=True)
  j.update(dict(f,t=.04));r=advance(j,f,.06,3);self.assertFalse(r['success']);self.assertLessEqual(r['final_progress'],40)
 def test_m03_contact_not_a_termination_field(self):
  j=Judge(SPECS['M03'],source='synthetic_protocol_test');self.assertNotIn('facility_collision',j.required)
  f=frame(j,facility_collision=True);r=j.update(f);self.assertIsNone(r['invalid'])
 def test_forbidden_writes_latch_until_reset(self):
  j=Judge(SPECS['U02'],source='synthetic_protocol_test');f=frame(j,state_writes=1)
  self.assertEqual(j.update(f)['invalid'],'operation_state_write');self.assertEqual(j.update(dict(f,t=.02,state_writes=0))['invalid'],'operation_state_write')

if __name__=='__main__':unittest.main(verbosity=2)
