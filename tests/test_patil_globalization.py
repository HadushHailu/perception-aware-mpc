"""Rejected-branch memory locality and backtracking feedback regressions."""
import json
import time
import unittest

import numpy as np

from perception_mpc.benchmarks.patil_globalization import (
    BranchPointMemory, trust_after_backtracking,
)
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem
from perception_mpc.benchmarks.patil_nonsmooth import VisibilityBundleSQP, sample_distance_branches
from perception_mpc.experiments.validate_patil_globalization import forecast_audit, verify_protocol
from tests.test_patil_nonsmooth import ExactCornerProblem, ROOT


class PatilGlobalizationChecks(unittest.TestCase):
    def test_short_step_changes_next_radius_without_crossing_minimum(self):
        self.assertAlmostEqual(trust_after_backtracking(.03125, 1 / 32768, 2.929e-7, 1e-5), 1e-5)
        self.assertAlmostEqual(trust_after_backtracking(.5, .125, .02, 1e-5), .04)
        self.assertEqual(trust_after_backtracking(.5, .5, .02, 1e-5), .5)
        self.assertEqual(trust_after_backtracking(.01, .25, .02, 1e-5), .01)

    def test_memory_keeps_nearest_point_per_feature_and_copies_input(self):
        memory = BranchPointMemory(1, 1)
        centers = np.array([[0., .4, .5]])
        point = centers.copy(); point[0, 0] = .0008
        key = (('side', 1),)
        self.assertEqual(memory.observe(point, [key], centers), 1)
        point[0, 0] = .0004
        self.assertEqual(memory.observe(point, [key], centers), 0)
        point[0, 0] = .0009
        self.assertAlmostEqual(memory.required_radius(centers), .0004)
        self.assertAlmostEqual(memory.samples(0, centers[0], .0005)[0][0], .0004)
        self.assertEqual(memory.samples(0, centers[0], 1e-7), [])

    def test_nonlocal_and_already_represented_points_are_excluded(self):
        memory = BranchPointMemory(1, 1)
        centers = np.zeros((1, 3)); key = (('side', 1),)
        self.assertEqual(memory.observe([[.01, 0., 0.]], [key], centers), 0)
        self.assertEqual(memory.observe([[.0001, 0., 0.]], [key], centers, [(key,)]), 0)
        self.assertEqual(memory.required_radius(centers), 0.)

    def test_memory_cap_and_refinement_prune_farthest_points(self):
        memory = BranchPointMemory(1, 1)
        centers = np.zeros((1, 3))
        for i in reversed(range(10)):
            memory.observe([[1e-5 * (i + 1), 0., 0.]], [(('side', i),)], centers)
        self.assertEqual(len(memory.points[0]), 8)
        self.assertAlmostEqual(memory.required_radius(centers), 8e-5)
        memory.prune(centers, 2e-5)
        self.assertEqual(len(memory.points[0]), 2)
        memory.prune(centers, 1e-7)
        self.assertEqual(memory.required_radius(centers), 0.)

    def test_saved_rejected_branch_is_retained_but_cannot_enter_final_radius(self):
        fixture = json.loads((ROOT / 'tests/fixtures/patil_rejected_branch_point.json').read_text())
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        geometry = PatilArmProblem(config, False).geometry
        center, point = np.array(fixture['center_state']), np.array(fixture['rejected_trial_state'])
        center_key = geometry.region(center).nearest_features(center[-2:])
        trial_key = geometry.region(point).nearest_features(point[-2:])
        self.assertEqual(center_key, (('shadow', 0, 4),))
        self.assertEqual(trial_key, (('shadow', 0, 12),))
        memory = BranchPointMemory(1, 3)
        self.assertEqual(memory.observe([point], [trial_key], [center], [(center_key,)]), 1)
        radius = memory.required_radius([center])
        self.assertGreater(radius, fixture['original_sampling_radius_rad'])
        note = {}
        _, keys, _ = sample_distance_branches(geometry, center, radius, [1e-7, 1e-8, 1e-9],
            time.perf_counter() + 10, note, memory.samples(0, center, radius))
        self.assertIn(trial_key, keys)
        self.assertEqual(note['retained_trial_sample_count'], 1)
        self.assertLessEqual(np.max(abs(np.array(note['sample_poses']) - center[:3])), radius + 1e-12)
        memory.prune([center], 1e-7)
        self.assertEqual(memory.samples(0, center, 1e-7), [])

    def test_extra_sample_with_different_object_mean_cannot_enter_model(self):
        fixture = json.loads((ROOT / 'tests/fixtures/patil_rejected_branch_point.json').read_text())
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        geometry = PatilArmProblem(config, False).geometry
        center = np.array(fixture['center_state']); point = center.copy(); point[-1] += .01
        note = {}
        sample_distance_branches(geometry, center, 1e-7, [1e-7, 1e-8, 1e-9],
            time.perf_counter() + 10, note, [point])
        self.assertEqual(note['retained_trial_sample_count'], 0)

    def test_short_step_feedback_does_not_replace_stationarity_check(self):
        problem = ExactCornerProblem()
        solver = VisibilityBundleSQP(problem)
        controls, _, status, rows = solver.solve_stage(None, np.array([[.2]]), 1., time.perf_counter() + 10)
        contracted = [r for r in rows if r.get('trust_feedback') == 'contract_to_accepted_step_scale']
        self.assertTrue(contracted)
        for row in contracted:
            self.assertGreater(row['physical_stationarity']['residual_inf'], 1e-5)
            self.assertLess(row['next_trust_radius_rad_s'], row['trust_radius'])
        self.assertEqual(status, 'converged')
        self.assertLessEqual(abs(controls[0, 0]), 1.01e-7)
        self.assertLessEqual(rows[-1]['physical_stationarity']['residual_inf'], 1e-5)
        self.assertLessEqual(rows[-1]['sampling_radius_rad'], 1e-7)

    def test_saved_stage_protocol_rejects_full_plan_or_episode_scope(self):
        from perception_mpc.benchmarks.patil_globalization import GLOBALIZATION_SETTINGS
        from perception_mpc.benchmarks.patil_nonsmooth import BRANCH_SETTINGS
        protocol = {'frozen_before_saved_stage_validation': True, 'maximum_saved_stage_solves': 2,
                    'cases': [{}, {}], 'maximum_full_plan_calls': 0, 'maximum_new_robot_episodes': 0,
                    'globalization_settings': GLOBALIZATION_SETTINGS, 'branch_settings': BRANCH_SETTINGS,
                    'source_and_input_sha256': {}}
        verify_protocol(protocol)
        for field in ['maximum_saved_stage_solves', 'maximum_full_plan_calls', 'maximum_new_robot_episodes']:
            bad = dict(protocol); bad[field] += 1
            with self.assertRaises(ValueError):
                verify_protocol(bad)
        bad = dict(protocol); bad['source_and_input_sha256'] = {'tests/test_patil_globalization.py': 'wrong'}
        with self.assertRaises(ValueError):
            verify_protocol(bad)

    def test_stage_forecast_audit_detects_tampered_covariance(self):
        from dataclasses import replace
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        problem = PatilArmProblem(config, False)
        belief = problem.initial_belief
        prior = {'mean': belief.mean, 'covariance': belief.covariance}
        u = problem.initialize(belief, 12)
        value = problem.evaluate(belief, u, 27.)
        clean = forecast_audit(config, prior, u, 27., value, problem.geometry)
        self.assertTrue(clean['checks']['forecast_values_match'])
        covariance = value.covariances.copy(); covariance[-1, -1, -1] += 1e-4
        bad = forecast_audit(config, prior, u, 27., replace(value, covariances=covariance), problem.geometry)
        self.assertFalse(bad['passed'])
        self.assertAlmostEqual(bad['errors']['covariance'], 1e-4, delta=1e-12)


if __name__ == '__main__':
    unittest.main()
