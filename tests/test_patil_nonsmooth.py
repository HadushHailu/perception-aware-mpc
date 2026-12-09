"""Independent sensitivity checks and known nonsmooth constrained optima."""
import json
from pathlib import Path
import time
import unittest
from unittest.mock import patch

import numpy as np

from perception_mpc.benchmarks.patil_belief import GaussianBelief, sensing_weight
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PatilArmMPC, PlanEvaluation
from perception_mpc.benchmarks.patil_nonsmooth import (
    VisibilityBundleSQP, distance_cost_gradient, sample_distance_branches,
)


ROOT = Path(__file__).resolve().parents[1]


class ExactCornerProblem:
    """f(x)=|x|+.5(x-a)^2, or f(x,y)=|x|+.5(y-1)^2."""
    def __init__(self, a=.2, lower=None, two_dimensional=False):
        self.config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        self.a, self.lower, self.nu = a, lower, 2 if two_dimensional else 1
        self.effort, self.speed = .5, np.full(self.nu, 2.)

    def evaluate(self, belief, controls, alpha, derivatives=False):
        x = np.asarray(controls).ravel()
        loss = abs(x[0]) + .5 * ((x[1] - 1) ** 2 if self.nu == 2 else (x[0] - self.a) ** 2)
        gradient = np.array([np.sign(x[0]), x[1] - 1]) if self.nu == 2 else np.array([np.sign(x[0]) + x[0] - self.a])
        constraints, jac = np.ones(4), np.zeros((4, self.nu))
        if self.lower is not None:
            constraints[0], jac[0, 0] = x[0] - self.lower, 1.
        return PlanEvaluation(loss, constraints, np.array([x]), np.zeros((1, self.nu, self.nu)),
                              np.array([x[0]]), gradient if derivatives else None,
                              jac if derivatives else None)

    def sampled_branch_model(self, controls, evaluation, radius):
        x = np.asarray(controls).ravel()
        slopes = [-1., 1.] if abs(x[0]) <= radius else [float(np.sign(x[0]))]
        group = np.zeros((len(slopes), self.nu))
        group[:, 0] = slopes
        base = np.array([0., x[1] - 1]) if self.nu == 2 else np.array([x[0] - self.a])
        return {'base_gradient': base, 'groups': [group], 'features': tuple(slopes),
                'center_gradient': base + group[0] if len(slopes) == 1 else None,
                'sampling_radius_rad': radius}


class PatilNonsmoothChecks(unittest.TestCase):
    def test_gradient_sampling_can_skip_a_nondifferentiable_center(self):
        class CornerRegion:
            def __init__(self, x):
                self.x = x
            def nearest_features(self, point):
                return (('corner', 0),) if self.x == 0 else (('side', int(np.sign(self.x))),)
            def signed_distance(self, point):
                return abs(self.x)
        class CornerGeometry:
            nx = 3
            def region(self, state):
                return CornerRegion(state[0])
        gradients, keys, center = sample_distance_branches(CornerGeometry(), np.zeros(3),
            1e-3, [1e-7, 1e-8, 1e-9], time.perf_counter() + 10)
        self.assertIsNone(center)
        np.testing.assert_allclose(sorted(gradients.ravel()), [-1., 1.], atol=1e-8)
        self.assertEqual(len(keys), 2)
    def test_public_controller_uses_the_sampled_branch_solver(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        self.assertIsInstance(PatilArmMPC(PatilArmProblem(config, True)).inner, VisibilityBundleSQP)

    def test_known_object_semidefinite_covariance_needs_no_inverse_or_floor(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        p = PatilArmProblem(config, False)
        covariance = p.initial_belief.covariance.copy()
        covariance[-2:, -2:] = 0.
        belief = GaussianBelief(p.initial_belief.mean, covariance)
        u = p.initialize(belief, 12)[:3]
        value = p.evaluate(belief, u, 9., True)
        np.testing.assert_array_equal(distance_cost_gradient(p, value, 9.), np.zeros(3))
        np.testing.assert_array_equal(value.covariances[:, -2:, -2:], np.zeros((4, 2, 2)))

    def test_reverse_covariance_distance_gradient_matches_independent_differences(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        for moving in [False, True]:
            p = PatilArmProblem(config, moving)
            rng = np.random.default_rng(412 + moving)
            factor = rng.normal(size=(p.nx, p.nx)) * .01
            belief = GaussianBelief(p.initial_belief.mean, p.initial_belief.covariance + factor @ factor.T)
            u = p.initialize(belief, 12)[:4]
            value = p.evaluate(belief, u, 9., derivatives=True)
            beta = distance_cost_gradient(p, value, 9.)
            def covariance_cost(distances):
                covariance = belief.covariance.copy()
                loss = float(np.trace(p.covariance_cost @ covariance))
                q = p.model.process_noise_factor @ p.model.process_noise_factor.T
                for d in distances:
                    w = float(sensing_weight(d, 9.))
                    delta = np.r_[np.ones(p.nu), w, w]
                    covariance = np.linalg.inv(np.linalg.inv(covariance + q) + np.diag(delta ** 2 / p.noise_variance))
                    loss += np.trace(p.covariance_cost @ covariance)
                return loss
            distances = value.distances[1:]
            for k in range(len(u)):
                delta = np.eye(len(u))[k] * 1e-6
                numerical = (covariance_cost(distances + delta) - covariance_cost(distances - delta)) / 2e-6
                self.assertAlmostEqual(beta[k], numerical, delta=2e-7)
            np.testing.assert_allclose(2 * p.effort * u.ravel() + beta @ value.distance_jacobian[1:],
                                       value.gradient, atol=1e-11)
            self.assertTrue(np.all(beta >= 0))

    def test_known_corner_converges_with_valid_convex_weights_and_final_radius(self):
        p = ExactCornerProblem()
        solver = VisibilityBundleSQP(p)
        controls, _, status, rows = solver.solve_stage(None, np.array([[0.]]), 1., time.perf_counter() + 10)
        self.assertEqual(status, 'converged')
        last = rows[-1]
        self.assertLessEqual(last['sampling_radius_rad'], solver.branch_settings['sampling_radius_final_rad'])
        self.assertAlmostEqual(controls[0, 0], 0., delta=1e-10)
        weights = last['physical_stationarity']['branch_weights'][0]
        self.assertGreaterEqual(min(weights), -1e-10)
        self.assertAlmostEqual(sum(weights), 1., delta=1e-10)
        self.assertAlmostEqual(-1.2 * weights[0] + .8 * weights[1], 0., delta=1e-10)

    def test_nearby_opposing_slopes_cannot_certify_a_coarse_neighborhood(self):
        p = ExactCornerProblem()
        p.config['solver']['max_sqp_iterations_per_stage'] = 1
        _, _, status, rows = VisibilityBundleSQP(p).solve_stage(None, np.array([[.0005]]), 1., time.perf_counter() + 10)
        self.assertNotEqual(status, 'converged')
        self.assertEqual(rows[-1]['action'], 'refine_sampling_neighborhood')

    def test_moves_to_corner_instead_of_only_certifying_its_initial_point(self):
        p = ExactCornerProblem()
        controls, value, status, rows = VisibilityBundleSQP(p).solve_stage(None, np.array([[.2]]), 1., time.perf_counter() + 10)
        self.assertEqual(status, 'converged')
        self.assertLessEqual(abs(controls[0, 0]), 1.01e-7)
        self.assertAlmostEqual(value.loss, .02, delta=1e-7)
        self.assertTrue(any(r.get('accepted') for r in rows))

    def test_corner_does_not_hide_an_improving_tangential_direction(self):
        p = ExactCornerProblem(two_dimensional=True)
        p.config['solver']['max_sqp_iterations_per_stage'] = 1
        controls, _, status, rows = VisibilityBundleSQP(p).solve_stage(None, np.array([[0., 0.]]), 1., time.perf_counter() + 10)
        self.assertNotEqual(status, 'converged')
        self.assertGreater(controls[0, 1], .1)
        self.assertAlmostEqual(controls[0, 0], 0., delta=1e-10)
        self.assertGreater(rows[0]['physical_stationarity']['residual_inf'], .5)

    def test_nonsmooth_objective_respects_an_active_physical_constraint(self):
        p = ExactCornerProblem(lower=.05)
        controls, _, status, rows = VisibilityBundleSQP(p).solve_stage(None, np.array([[.1]]), 1., time.perf_counter() + 10)
        self.assertEqual(status, 'converged')
        self.assertAlmostEqual(controls[0, 0], .05, delta=1e-8)
        self.assertLessEqual(rows[-1]['violation'], 1e-10)
        certificate = rows[-1]['physical_stationarity']
        self.assertEqual(list(certificate['active_constraint_indices']), [0])
        self.assertAlmostEqual(certificate['multipliers'][0], .85, delta=1e-8)

    def test_missing_convex_weights_cannot_create_a_stationarity_certificate(self):
        p = ExactCornerProblem()
        solver = VisibilityBundleSQP(p)
        u = np.array([[0.]])
        value = p.evaluate(None, u, 1., True)
        model = solver.branch_model(None, u, 1., value, 1e-7, time.perf_counter() + 10)
        fake = {'x': np.zeros(6), 'lam_a': np.zeros(6)}
        with patch.object(solver, 'solve_qp', return_value=(fake, {'success': True})):
            _, certificate, _, _ = solver.bundle_qp(value, model, np.eye(1), u.ravel(), p.speed, .5, 100.)
        self.assertIsNone(certificate['residual_inf'])
        self.assertGreater(certificate['sampled_branch_simplex_error'], .1)

    def test_saved_stall_contains_distinct_feature_consistent_shadow_slopes(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        p = PatilArmProblem(config, True)
        saved = json.loads((ROOT / 'results/patil_solver_safeguards_v1/planning_replay.json').read_text())
        state = np.asarray(saved['prediction']['states'][5])
        gradients, features, _ = sample_distance_branches(p.geometry, state, 1e-5,
                                                          [1e-7, 1e-8, 1e-9], time.perf_counter() + 10)
        self.assertGreaterEqual(len(features), 2)
        self.assertGreater(np.max(np.ptp(gradients, axis=0)), .1)

    def test_unusable_first_representative_cannot_erase_a_valid_observed_branch(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        p = PatilArmProblem(config, True)
        fixture = json.loads((ROOT / 'tests/fixtures/patil_branch_representative.json').read_text())
        gradients, features, _ = sample_distance_branches(p.geometry, np.array(fixture['state']),
            fixture['radius_rad'], [1e-7, 1e-8, 1e-9], time.perf_counter() + 10)
        self.assertEqual(len(features), 2)
        self.assertEqual(set(features), {(('shadow', 0, 4),), (('shadow', 0, 12),)})
        self.assertGreater(np.max(np.ptp(gradients, axis=0)), .5)


if __name__ == '__main__':
    unittest.main()
