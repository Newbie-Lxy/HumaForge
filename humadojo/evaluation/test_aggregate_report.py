import unittest
from aggregate_report import summarize_episode_records


class AggregateReportTests(unittest.TestCase):
    def test_success_rate_excludes_scoring_errors_but_keeps_invalid_failures(self):
        rows = [
            dict(task_id='C04', instance_id='E1', seed=1001, success=True, final_progress=100, peak_progress=100,
                 components=[dict(name='ordered', fraction=1)], termination_reason='success', events={'ordered': 1}),
            dict(task_id='C04', instance_id='E2', seed=1002, success=False, final_progress=40, peak_progress=60,
                 components=[dict(name='ordered', fraction=.4)], invalid='contact', termination_reason='contact'),
            dict(task_id='C04', instance_id='E3', seed=1003, scoring_error='missing evidence', termination_reason='scoring_error'),
        ]
        report = summarize_episode_records(rows, task_id='C04')
        self.assertEqual(report['episode_count'], 3)
        self.assertEqual(report['scored_episode_count'], 2)
        self.assertEqual(report['scoring_error_count'], 1)
        self.assertEqual(report['success_count'], 1)
        self.assertEqual(report['success_rate'], .5)
        self.assertEqual(report['invalid_counts'], {'contact': 1})
        self.assertEqual(report['phase_rates']['ordered']['passed_count'], 1)


if __name__ == '__main__':
    unittest.main()
