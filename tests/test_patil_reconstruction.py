"""Geometry/gradient/solver checks; no comparative manipulation trials."""
import copy
import json
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_geometry import VisibleRegion
from perception_mpc.benchmarks.patil_mpc import (
    PatilArmProblem, PatilArmMPC, PlanEvaluation, TrustRegionSQP,
)
from perception_mpc.experiments.validate_patil_reconstruction import update_from_frame


CONFIG = Path(__file__).resolve().parents[1] / 'configs/patil_2014_reconstruction_v1.json'


class PatilReconstructionChecks(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(CONFIG.read_text())
        self.problem = PatilArmProblem(self.config, False)

    def test_triangle_distance_ignores_internal_decomposition_edges(self):
        polygon = np.array([[0., 0.], [2., -1.], [2., 1.]])
        triangles = np.array([[[0., 0.], [2., -1.], [2., 0.]],
                              [[0., 0.], [2., 0.], [2., 1.]]])
        region = VisibleRegion(polygon, triangles)
        self.assertAlmostEqual(region.signed_distance([1., 0.]), -1 / np.sqrt(5))
        self.assertAlmostEqual(region.signed_distance([3., 0.]), 1.)
        self.assertAlmostEqual(region.signed_distance([-1., 0.]), 1.)

    def test_decomposition_matches_independent_ray_test_with_moving_links_and_camera(self):
        rng = np.random.default_rng(721)
        checked = 0
        for moving in (False, True):
            problem = PatilArmProblem(self.config, moving)
            for _ in range(8):
                state = problem.initial_belief.mean.copy()
                state[:problem.nu] += rng.uniform(-0.2, 0.2, problem.nu)
                region = problem.geometry.region(state)
                for point in rng.uniform([-0.7, -0.3], [1.4, 1.4], (80, 2)):
                    distance = region.signed_distance(point)
                    if abs(distance) > 1e-7:
                        self.assertEqual(distance < 0, problem.geometry.visible_by_ray(state, point))
                        checked += 1
        self.assertGreater(checked, 1200)

    def test_complement_halfspaces_share_exterior_witness_and_exclude_visible_cells(self):
        geometry = self.problem.geometry
        state = self.problem.initial_belief.mean.copy()
        rng = np.random.default_rng(22)
        region = geometry.region(state)
        # An arbitrary visible point, selected without using the hidden target.
        triangle = region.triangles[0]
        point = triangle.mean(axis=0)
        self.assertLess(region.signed_distance(point), 0)
        a, b, witness = region.complement_halfspaces(point, 5)
        self.assertLessEqual(float(np.max(a[:, -2:] @ witness - b)), 1e-8)
        self.assertGreater(region.signed_distance(witness), 0)
        for point in rng.uniform([-1., -0.7], [1.8, 1.8], (1000, 2)):
            if np.all(a[:, -2:] @ point <= b - 1e-8):
                self.assertGreaterEqual(region.signed_distance(point), -1e-8)

    def test_tip_jacobian_matches_finite_differences(self):
        geometry = self.problem.geometry
        angles = np.array([0.4, -0.8, 0.7])
        tip, jacobian = geometry.tip_and_jacobian(angles)
        for i in range(3):
            d = np.eye(3)[i] * 1e-6
            numerical = (geometry.joint_positions(angles + d)[-1]
                         - geometry.joint_positions(angles - d)[-1]) / 2e-6
            np.testing.assert_allclose(jacobian[:, i], numerical, atol=1e-9)
        np.testing.assert_allclose(tip, geometry.joint_positions(angles)[-1])

    def test_cost_and_constraint_gradients_match_whole_rollout_differences(self):
        for moving in (False, True):
            problem = PatilArmProblem(self.config, moving)
            u = problem.initialize(problem.initial_belief, 12)[:3]
            actual = problem.evaluate(problem.initial_belief, u, 9., derivatives=True)
            for index in range(u.size):
                d = np.zeros(u.size)
                d[index] = 2e-6
                plus = problem.evaluate(problem.initial_belief, u + d.reshape(u.shape), 9.)
                minus = problem.evaluate(problem.initial_belief, u - d.reshape(u.shape), 9.)
                numerical = (plus.loss - minus.loss) / 4e-6
                self.assertAlmostEqual(actual.gradient[index], numerical, delta=2e-5)
                np.testing.assert_allclose(actual.jacobian[:, index],
                                           (plus.constraints - minus.constraints) / 4e-6,
                                           atol=1e-8)

    def test_horizon_covariance_matches_independent_step_integration(self):
        problem = self.problem
        u = problem.initialize(problem.initial_belief, 12)[:4]
        evaluation = problem.evaluate(problem.initial_belief, u, 27.)
        belief = problem.initial_belief
        for k, control in enumerate(u):
            belief = problem.model.forecast(belief, control, problem.geometry.signed_distance, 27.)
            np.testing.assert_allclose(evaluation.covariances[k + 1], belief.covariance, atol=1e-14)
            self.assertGreater(np.linalg.eigvalsh(belief.covariance)[0], 0)

    def test_sqp_solves_known_quadratic_with_feasible_zero_control(self):
        config = copy.deepcopy(self.config)
        config['objective'].update(joint_covariance_weight=0., object_covariance_weight=0., control_effort_weight=1.)
        problem = PatilArmProblem(config, False)
        mean = problem.initial_belief.mean.copy()
        mean[-2:] = problem.geometry.joint_positions(mean[:3])[-1]
        belief = GaussianBelief(mean, problem.initial_belief.covariance)
        controls = np.array([[0.03, -0.02, 0.01]])
        result, evaluation, status, records = TrustRegionSQP(problem).solve_stage(
            belief, controls, 1., time.perf_counter() + 15)
        self.assertEqual(status, 'converged')
        self.assertLess(np.max(np.abs(result)), 1e-4)
        self.assertLessEqual(evaluation.violation, config['solver']['feasibility_tolerance'])
        self.assertTrue(records)

    def test_homotopy_limit_and_boundary_are_never_accepted(self):
        problem = self.problem
        problem.config['solver']['max_homotopy_stages'] = 2
        evaluation = PlanEvaluation(0., np.ones(4), np.zeros((2, 5)), np.zeros((2, 5, 5)), np.zeros(2))
        controller = PatilArmMPC(problem)
        controls = np.zeros((1, 3))
        with patch.object(controller.inner, 'solve_stage', return_value=(controls, evaluation, 'converged', [])), \
             patch.object(problem, 'evaluate', return_value=evaluation):
            plan = controller.plan(problem.initial_belief, 1, controls)
        self.assertEqual(plan['status'], 'homotopy_limit')
        self.assertFalse(plan['accepted'])
        self.assertEqual([s['optimized_alpha'] for s in plan['stages']], [1., 3.])
        self.assertTrue(all(s['binary_error'] == 0.5 for s in plan['stages']))

    def test_late_plan_is_rejected_even_if_math_checks_pass(self):
        problem = self.problem
        evaluation = PlanEvaluation(0., np.ones(4), np.zeros((2, 5)), np.zeros((2, 5, 5)), -np.ones(2) * 10)
        controller = PatilArmMPC(problem)
        controls = np.zeros((1, 3))
        with patch.object(controller.inner, 'solve_stage', return_value=(controls, evaluation, 'converged', [])), \
             patch.object(problem, 'evaluate', return_value=evaluation):
            plan = controller.plan(problem.initial_belief, 1, controls, remaining_wall_s=0.)
        self.assertEqual(plan['status'], 'wall_limit')
        self.assertFalse(plan['accepted'])

    def test_frozen_configuration_keeps_source_and_reconstruction_distinct(self):
        self.assertTrue(self.config['frozen_before_optimizer_trials'])
        self.assertEqual(self.config['model']['initial_intervals'], 12)
        self.assertEqual(self.config['solver']['homotopy_multiplier'], 3.)
        self.assertFalse(self.config['validation']['performance_claims_admitted'])
        self.assertEqual(self.config['validation']['max_closed_loop_episodes'], 2)
        self.assertFalse(self.config['validation']['retries_or_outcome_dependent_parameter_changes'])

    def test_controller_never_retains_evaluator_truth_or_seed_settings(self):
        self.assertNotIn('validation', self.problem.config)
        self.assertNotIn('hidden_object_truth_m', str(self.problem.config))
        self.assertNotIn('330001', str(self.problem.config))

    def test_execution_dropout_does_not_infer_a_geometric_nondetection(self):
        problem = self.problem
        mean = problem.initial_belief.mean.copy()
        region = problem.geometry.region(mean)
        triangle = max(region.triangles, key=lambda t: abs(np.linalg.det((t[1:] - t[0]).T)))
        mean[-2:] = triangle.mean(axis=0)
        belief = GaussianBelief(mean, problem.initial_belief.covariance)
        observation = problem.model.expected_observation(mean)
        observation[-2:] = np.nan
        updated, event = update_from_frame(problem, belief, np.zeros(3), observation, False, 'camera_dropout')
        self.assertEqual(event['geometric_constraints'], 0)
        np.testing.assert_allclose(updated.covariance[-2:, -2:], belief.covariance[-2:, -2:])
        geometric, event = update_from_frame(problem, belief, np.zeros(3), observation, False, 'geometric_nondetection')
        self.assertGreater(event['geometric_constraints'], 0)
        self.assertFalse(np.allclose(geometric.mean[-2:], belief.mean[-2:]))

    def test_captured_degenerate_qp_gets_a_checked_solution_without_changing_objective(self):
        fixture = Path(__file__).parent / 'fixtures/patil_fixed_failed_qp.npz'
        with np.load(fixture) as q:
            result, info = TrustRegionSQP(self.problem).solve_qp(
                q['h'], q['g'].ravel(), q['a'], q['lba'], q['lbx'], q['ubx'])
            self.assertTrue(info['success'])
            self.assertEqual(info['backend'], 'slsqp_qp')
            self.assertLess(info['primal_violation'], 1e-7)
            self.assertLess(info['stationarity_residual'], 1e-5)
            self.assertLess(info['complementarity'], 1e-5)
            z = np.asarray(result['x']).ravel()
            self.assertLess(0.5 * z @ q['h'] @ z + q['g'].ravel() @ z, -1e-6)


if __name__ == '__main__':
    unittest.main()
