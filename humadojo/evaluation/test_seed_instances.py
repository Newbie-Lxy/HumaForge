import hashlib
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from scenes import scene

TASKS = ('C01','C02','C03','C04','H01','H02','H03','H04','H05','I01','I02','I03','I04',
         'M01','M02','M03','M04','M05','P01','P02','P03','P04','S01','S02','S03','S04',
         'U01','U02','U03','U04')
SEEDS = (1001, 1002, 1003)


def digest(value):
    return hashlib.sha256(json.dumps(value, ensure_ascii=False, sort_keys=True,
                                     separators=(',', ':'), default=list).encode()).hexdigest()


def physical_projection(s):
    # Exclude selector bookkeeping and the explanatory note; this proves the
    # seed changes an initial condition, rather than only changing metadata.
    return {k: s.get(k) for k in ('design', 'room', 'boxes', 'objects', 'marks',
                                  'labels', 'robot', 'robot_yaw', 'obstacle_aabbs_xy')}


class SeedInstanceTests(unittest.TestCase):
    def test_three_official_instances_are_reproducible_and_distinct(self):
        for task in TASKS:
            first = [scene(task, seed=s) for s in SEEDS]
            second = [scene(task, seed=s) for s in SEEDS]
            self.assertEqual([digest(x) for x in first], [digest(x) for x in second], task)
            self.assertEqual([x['instance_id'] for x in first], ['E1', 'E2', 'E3'])
            self.assertEqual([x['instance_parameters']['official_seed'] for x in first], list(SEEDS))
            self.assertEqual(len({digest(physical_projection(x)) for x in first}), 3, task)

    def test_seed_does_not_change_asset_identity_or_physical_contract(self):
        for task in TASKS:
            variants = [scene(task, seed=s) for s in SEEDS]
            names_assets = [[(o['name'], o['asset']) for o in v['objects']] for v in variants]
            self.assertTrue(all(x == names_assets[0] for x in names_assets), task)
            self.assertTrue(all(v['room'] == variants[0]['room'] for v in variants), task)
            box_contract = [[(b['name'], tuple(b['size']), b.get('finish'), b.get('collision')) for b in v['boxes']] for v in variants]
            self.assertTrue(all(x == box_contract[0] for x in box_contract), task)

    def test_action_relevant_bindings(self):
        self.assertNotEqual(scene('C04', seed=1001).get('pedal_order'), scene('C04', seed=1002).get('pedal_order'))
        for seed in SEEDS:
            m03 = scene('M03', seed=seed)
            self.assertEqual(len(m03['obstacle_aabbs_xy']), 5)
            for lo, hi, ymin, ymax in m03['obstacle_aabbs_xy']:
                self.assertLess(lo, hi); self.assertLess(ymin, ymax)
            s01 = scene('S01', seed=seed)
            self.assertIn('target_box', {o['name'] for o in s01['objects']})
            self.assertIn('low_shelf', {o['name'] for o in s01['objects']})
            self.assertIn('high_shelf', {o['name'] for o in s01['objects']})

    def test_wheelchair_variants_keep_both_brakes_released(self):
        for task in ('H05', 'I02'):
            for seed in SEEDS:
                chair = next(o for o in scene(task, seed=seed)['objects'] if o['name'] == 'wheelchair')
                joints = chair.get('joints', {})
                self.assertTrue(all(float(v) == 0.0 for k, v in joints.items() if 'brake' in k or 'brake' in str(k)))


if __name__ == '__main__':
    unittest.main()
