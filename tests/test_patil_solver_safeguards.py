"""Known-objective stopping and boundary-step checks; no robot episodes."""
import json
from pathlib import Path
import time
import unittest
from unittest.mock import patch

import numpy as np

from perception_mpc.benchmarks.patil_geometry import VisibleRegion
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PlanEvaluation, TrustRegionSQP


ROOT = Path(__file__).resolve().parents[1]


class ScalarProblem:
    """An explicit one-control objective with four inactive terminal rows."""
    nu = 1
    effort = 0.5
    speed = np.array([2.])

    def __init__(self, mode='linear', radius=.5):
        self.mode = mode
        self.config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        self.config['solver'].update(max_sqp_iterations_per_stage=1, trust_radius_init_rad_s=radius)

    def evaluate(self, belief, controls, alpha, derivatives=False):
        value = float(np.asarray(controls).ravel()[0])
        if self.mode == 'linear':
            loss, gradient, features = value, 1., None
        elif self.mode == 'constant':
            loss, gradient, features = 1., 0., None
        else:
            loss = abs(value - .03) + .01 * value * value
            gradient = np.sign(value - .03) + .02 * value
            features = (('left',) if value < .03 else ('right',),)
        return PlanEvaluation(loss, np.ones(4), np.array([[value]]), np.zeros((1, 1, 1)),
                              np.array([value]), np.array([gradient]) if derivatives else None,
                              np.zeros((4, 1)) if derivatives else None,
                              np.ones((1, 1)) if derivatives else None, features)


def solve(problem, value):
    return TrustRegionSQP(problem).solve_stage(None, np.array([[value]]), 1., time.perf_counter() + 10)


class PatilSolverSafeguardChecks(unittest.TestCase):
    def test_small_trust_radius_and_small_predicted_reduction_cannot_claim_convergence(self):
        for radius in [1e-6, 1e-10]:
            with self.subTest(radius=radius):
                controls, _, status, rows = solve(ScalarProblem(radius=radius), .2)
                self.assertNotEqual(status, 'converged')
                self.assertTrue(rows[0]['small_model_step'])
                self.assertFalse(rows[0]['stationary'])
                self.assertAlmostEqual(rows[0]['physical_stationarity']['residual_inf'], 1.)
                self.assertLessEqual(controls[0, 0], .2)

    def test_small_step_from_large_curvature_cannot_claim_convergence(self):
        problem = ScalarProblem()
        problem.effort = 5e8
        _, _, status, rows = solve(problem, .2)
        self.assertNotEqual(status, 'converged')
        self.assertLess(rows[0]['step_norm_inf'], 1e-4)
        self.assertAlmostEqual(rows[0]['physical_stationarity']['residual_inf'], 1.)

    def test_true_stationarity_and_a_physical_bound_can_converge(self):
        for problem, value in [(ScalarProblem(mode='constant'), .2), (ScalarProblem(), -2.)]:
            _, _, status, rows = solve(problem, value)
            self.assertEqual(status, 'converged')
            self.assertLessEqual(rows[0]['physical_stationarity']['residual_inf'], 1e-12)
            self.assertEqual(rows[0]['convergence_basis'], 'small_model_step_and_physical_first_order_residual')

    def test_piecewise_objective_backtracks_and_avoids_cross_feature_secant(self):
        problem = ScalarProblem(mode='piecewise')
        controls, evaluation, status, rows = solve(problem, .2)
        self.assertNotEqual(status, 'converged')
        row = rows[0]
        self.assertTrue(row['accepted'])
        self.assertEqual(row['step_fraction'], .5)
        self.assertLess(row['line_search'][0]['actual_reduction'], 0)
        self.assertGreater(row['line_search'][1]['actual_reduction'], 0)
        self.assertEqual(row['curvature_update'], 'skipped_visibility_feature_change')
        self.assertAlmostEqual(controls[0, 0], -.05)
        self.assertAlmostEqual(evaluation.loss, abs(-.05 - .03) + .01 * .05 ** 2)
        # The accepted-step ratio must use the model at that fraction.
        predicted = -1.004 * (-.25) - .5 * .25 ** 2
        self.assertAlmostEqual(row['accepted_predicted_reduction'], predicted)
        self.assertAlmostEqual(row['ratio'], row['actual_reduction'] / predicted)

    def test_backtracking_deadline_never_advances_the_candidate(self):
        problem = ScalarProblem(mode='piecewise')
        controller = TrustRegionSQP(problem)
        with patch('perception_mpc.benchmarks.patil_mpc.time.perf_counter', side_effect=[0., 11.]):
            controls, _, status, _ = controller.solve_stage(None, np.array([[.2]]), 1., 10.)
        self.assertEqual(status, 'wall_limit')
        self.assertAlmostEqual(controls[0, 0], .2)

    def test_event_subdivision_does_not_change_physical_feature_identity(self):
        square = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
        subdivided = np.array([[0., 0.], [.5, 0.], [1., 0.], [1., 1.], [0., 1.]])
        features = (('surface', 0), ('surface', 1), ('surface', 2), ('surface', 3))
        first = VisibleRegion(square, np.empty((0, 3, 2)), features)
        second = VisibleRegion(subdivided, np.empty((0, 3, 2)), (features[0], *features))
        for point in [np.array([.2, .1]), np.array([.8, .1])]:
            self.assertEqual(first.nearest_features(point), second.nearest_features(point))
            self.assertAlmostEqual(first.signed_distance(point), second.signed_distance(point))

    def test_surface_metadata_matches_the_actual_arm_or_frustum_edge(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        for moving in [False, True]:
            p = PatilArmProblem(config, moving)
            state = p.initial_belief.mean
            region = p.geometry.region(state)
            _, frustum = p.geometry.frustum(state)
            polygons = p.geometry.occluders(state[:3])
            starts = np.vstack((frustum[1:2], polygons.reshape(-1, 2)))
            ends = np.vstack((frustum[2:3], np.roll(polygons, -1, axis=1).reshape(-1, 2)))
            self.assertEqual(len(region.polygon), len(region.edge_features))
            for a, b, feature in zip(region.polygon, np.roll(region.polygon, -1, axis=0), region.edge_features):
                if feature[0] != 'surface':
                    continue
                index = feature[1]
                point = (a + b) / 2
                direction = ends[index] - starts[index]
                fraction = (point - starts[index]) @ direction / (direction @ direction)
                self.assertGreaterEqual(fraction, -1e-9)
                self.assertLessEqual(fraction, 1 + 1e-9)
                np.testing.assert_allclose(point, starts[index] + fraction * direction, atol=1e-9)


if __name__ == '__main__':
    unittest.main()
