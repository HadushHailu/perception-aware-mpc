"""Reject corrupted logs and false success claims without rerunning a plant."""
import copy
import json
from pathlib import Path
import unittest

from perception_mpc.analysis.audit_patil_closed_loop import audit_case


class PatilClosedLoopAuditChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).parent / 'fixtures/patil_closed_loop_prefix.json'
        cls.fixture = json.loads(path.read_text())

    def test_incomplete_prefix_can_have_valid_trace_but_never_task_success(self):
        report = audit_case(self.fixture['configuration'], self.fixture['episode'])
        self.assertTrue(report['trace_checks_passed'], report['errors'])
        self.assertEqual(report['applied_steps'], 2)
        self.assertFalse(report['complete'])
        self.assertFalse(report['closed_loop_case_passed'])

    def test_fabricated_completion_and_final_error_are_rejected(self):
        episode = copy.deepcopy(self.fixture['episode'])
        episode.update(status='complete', complete=True, reached_object=True, final_reach_error_m=0.)
        report = audit_case(self.fixture['configuration'], episode)
        self.assertFalse(report['closed_loop_case_passed'])
        self.assertIn('completion_scoring', report['errors'])
        self.assertIn('reach_scoring', report['errors'])
        self.assertIn('final_error_scoring', report['errors'])

    def test_wrong_command_and_warm_start_are_detected(self):
        episode = copy.deepcopy(self.fixture['episode'])
        episode['records'][0]['command'][0] += 0.01
        episode['records'][1]['prior']['warm_start'][0][0] += 0.02
        report = audit_case(self.fixture['configuration'], episode)
        self.assertFalse(report['trace_checks_passed'])
        self.assertIn('first_command_only:0', report['errors'])
        self.assertIn('warm_start:1', report['errors'])

    def test_changed_measurement_and_non_PSD_covariance_are_detected(self):
        episode = copy.deepcopy(self.fixture['episode'])
        episode['records'][0]['observation'][-1] += 0.02
        episode['records'][0]['covariance'][-1][-1] = -1.
        report = audit_case(self.fixture['configuration'], episode)
        self.assertFalse(report['trace_checks_passed'])
        self.assertIn('sensor_replay:0', report['errors'])
        self.assertIn('posterior_covariance:0', report['errors'])
        self.assertIn('covariance_PSD:0', report['errors'])


if __name__ == '__main__':
    unittest.main()
