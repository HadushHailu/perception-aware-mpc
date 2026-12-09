"""Acquisition-to-posterior semantic regressions, without a planning solve."""
import copy
import json
from pathlib import Path
import unittest

import numpy as np

from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem
from perception_mpc.experiments.validate_patil_nondetection import (
    acquire_frame, consume_frame, scripted_check,
)


ROOT = Path(__file__).resolve().parents[1]


class PatilNondetectionChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        protocol = json.loads((ROOT / 'configs/patil_mechanism_diagnostic_v1.json').read_text())
        cls.report = scripted_check(cls.config, protocol['scripted_sensor_fixture'])

    def test_completed_negative_frame_and_dropout_match_independent_moments(self):
        report = self.report
        self.assertTrue(report['all_checks_passed'], report['checks'])
        negative, dropout = report['cases']['completed'], report['cases']['camera_dropout']
        self.assertGreater(negative['event']['geometric_constraints'], 0)
        self.assertEqual(dropout['event']['geometric_constraints'], 0)
        self.assertEqual(negative['frame']['observation'], dropout['frame']['observation'])
        self.assertLess(report['independent_mean_max_error'], 1e-9)
        self.assertLess(report['independent_covariance_max_error'], 1e-10)

    def test_inconsistent_acquisition_and_fabricated_missing_channels_are_rejected(self):
        problem = PatilArmProblem(self.config, False)
        prior = GaussianBelief(self.report['prior_mean'], self.report['prior_covariance'])
        frame = copy.deepcopy(self.report['cases']['completed']['frame'])
        frame['acquisition_completed'] = False
        with self.assertRaisesRegex(ValueError, 'completed acquisition'):
            consume_frame(problem, prior, np.zeros(3), frame)
        frame = copy.deepcopy(self.report['cases']['camera_dropout']['frame'])
        frame['observation'][-2:] = [0., 0.]
        with self.assertRaisesRegex(ValueError, 'fabricated'):
            consume_frame(problem, prior, np.zeros(3), frame)

    def test_completed_detection_uses_camera_and_outage_cannot_claim_detection(self):
        problem = PatilArmProblem(self.config, False)
        prior = GaussianBelief(self.report['prior_mean'], self.report['prior_covariance'])
        # Same scene geometry, with the actual object placed at the visible mean.
        frame = acquire_frame(problem, prior.mean, acquisition_completed=True, frame_index=0)
        self.assertTrue(frame['object_detected'])
        posterior, event = consume_frame(problem, prior, np.zeros(3), frame)
        self.assertEqual(event['reason'], 'detected')
        self.assertEqual(event['geometric_constraints'], 0)
        np.testing.assert_allclose(posterior.mean, prior.mean, atol=1e-12)
        self.assertLess(np.trace(posterior.covariance[-2:, -2:]), np.trace(prior.covariance[-2:, -2:]))
        frame['acquisition_completed'] = False
        with self.assertRaisesRegex(ValueError, 'missing acquisition'):
            consume_frame(problem, prior, np.zeros(3), frame)

    def test_packet_loss_and_unknown_cause_do_not_condition_on_geometry(self):
        problem = PatilArmProblem(self.config, False)
        prior = GaussianBelief(self.report['prior_mean'], self.report['prior_covariance'])
        reference = self.report['cases']['camera_dropout']
        for cause in ['packet_loss', 'unknown']:
            frame = copy.deepcopy(reference['frame'])
            frame['missing_observation_cause'] = cause
            posterior, event = consume_frame(problem, prior, np.zeros(3), frame)
            self.assertEqual(event['geometric_constraints'], 0)
            self.assertEqual(event['reason'], cause)
            np.testing.assert_allclose(posterior.mean, reference['posterior_mean'], atol=1e-12)
            np.testing.assert_allclose(posterior.covariance, reference['posterior_covariance'], atol=1e-12)


if __name__ == '__main__':
    unittest.main()
