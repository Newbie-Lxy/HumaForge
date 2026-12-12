import unittest
from types import SimpleNamespace
from unittest.mock import patch
from c04_seat_support import SeatTopSupport, select_seat_top, _seat_prim_path

SEAT='/World/envs/env_0/seat/chair_assembly/col_9'
ROOT='/World/envs/env_0/robot/pelvis/'
BODIES=('pelvis','left_hip_pitch_link','right_hip_roll_link','left_hip_yaw_link',
        'left_knee_link','left_ankle_roll_link','left_wrist_yaw_link','left_dex1_finger_link_1','torso_link')
PATHS={body:ROOT+body+'/collisions/shape' for body in BODIES}
BOUNDS={SEAT:((1.35,-.195,.434333),(1.75,.195,.453))}

def row(body='pelvis',xyz=(1.55,0,.4528),impulse=(0,0,.01)):
    return dict(collider0=PATHS[body],collider1=SEAT,position=list(xyz),impulse=list(impulse))

class TestSeatSupport(unittest.TestCase):
    def setUp(self):self.support=SeatTopSupport({v:k for k,v in PATHS.items()},BOUNDS)
    def test_fixed_xform_prim_view_public_path_without_cfg(self):
        # Exact public API of IsaacLab 2.3 XformPrimView: no cfg attribute.
        class XformPrimView:
            @property
            def prim_paths(self):return ['/World/envs/env_0/seat']
        self.assertEqual(_seat_prim_path(XformPrimView()), '/World/envs/env_0/seat')
    def test_ambiguous_or_missing_prim_view_binding_is_refused(self):
        for seat in [SimpleNamespace(prim_paths=[]), SimpleNamespace(prim_paths=['a','b']), SimpleNamespace()]:
            with self.assertRaises(ValueError):_seat_prim_path(seat)
    def test_preserves_pelvis_and_proximal_hip_top_load(self):
        for body in BODIES[:4]:self.assertAlmostEqual(self.support.force([row(body)],.001),10.)
    def test_pelvis_ancestor_does_not_admit_hands_legs_or_torso(self):
        for body in BODIES[4:]:self.assertEqual(self.support.force([row(body)],.001),0.)
    def test_standing_hip_yaw_bumps_seat_bottom_not_top(self):
        r=row('left_hip_yaw_link',xyz=(1.749468,.109875,.434333),impulse=(.0166,0,-.004087))
        self.assertEqual(self.support.force([r],.001),0.)
    def test_side_frame_and_outside_footprint_do_not_count(self):
        for xyz in [(1.55,0,.40),(1.80,0,.453),(1.55,.3,.453)]:
            self.assertEqual(self.support.force([row(xyz=xyz)],.001),0.)
        r=row();r['collider1']=SEAT.replace('col_9','col_1')
        self.assertEqual(self.support.force([r],.001),0.)
    def test_pair_order_and_vertical_impulse_convention(self):
        r=row(impulse=(100,100,-.01));r['collider0'],r['collider1']=r['collider1'],r['collider0']
        self.assertEqual(self.support.force([r],.001),10.)
        self.assertEqual(self.support.force([row(impulse=(100,100,0))],.001),0.)
    def test_exact_point_one_threshold_preserved_by_caller(self):
        self.assertFalse(self.support.force([row(impulse=(0,0,.0001))],.001)>.1)
        self.assertTrue(self.support.force([row(impulse=(0,0,.000101))],.001)>.1)
    def test_top_selected_by_geometry_without_world_height_assumption(self):
        bounds=dict(BOUNDS, back=((1.3,-.2,.45),(1.34,.2,.85)),leg=((1.3,-.2,0),(1.34,-.16,.45)))
        self.assertEqual(select_seat_top(bounds),BOUNDS)
        shifted={k:(tuple(x+3 for x in lo),tuple(x+3 for x in hi))for k,(lo,hi)in BOUNDS.items()}
        self.assertEqual(select_seat_top(shifted),shifted)
    def test_ambiguous_geometry_is_refused(self):
        with self.assertRaises(ValueError):select_seat_top(dict(BOUNDS,other=BOUNDS[SEAT]))
    def test_existing_collisioncloud_ownership_and_single_binding(self):
        cloud=SimpleNamespace(paths=list(PATHS.values()),ids=[i for i in range(len(BODIES))for _ in range(8)],ob=SimpleNamespace(body_names=BODIES))
        world=SimpleNamespace(clouds={'robot':cloud})
        with patch('c04_seat_support._static_seat_bounds',return_value=BOUNDS) as bind:
            support=SeatTopSupport.from_world(world)
            self.assertIs(support,SeatTopSupport.from_world(world))
            self.assertEqual(bind.call_count,1)
            for _ in range(100):self.assertEqual(support.force([row()],.001),10.)
            self.assertEqual(bind.call_count,1)

if __name__=='__main__':unittest.main()
