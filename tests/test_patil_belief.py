"""Mathematical validation, not robot trials or author-code equivalence.

All numerical values below are synthetic test fixtures, not recovered settings
from the Patil arm experiments. Oracles use information-form conditioning,
deleted observation rows, numerical quadrature and finite differences.
"""

import math
import unittest

import numpy as np
from scipy.integrate import quad

from perception_mpc.benchmarks.patil_belief import (
    GaussianBelief, MissingObservationCause, PlanarArmModel,
    condition_on_nondetection, masked_measurement_update, pack_belief,
    principal_covariance_root, sensing_weight, truncate_halfspace, unpack_belief,
)


def upper_truncated_moments_by_quadrature(threshold):
    """Integrate a shifted/rescaled density to avoid a tiny tail normalizer."""
    if threshold < -1:
        scale = -threshold
        density = lambda v: math.exp(-v - v * v / (2 * scale * scale))
        moments = [quad(lambda v: v ** k * density(v), 0, np.inf,
                        epsabs=1e-12, epsrel=1e-12)[0] for k in range(3)]
        offset = moments[1] / moments[0] / scale
        variance = (moments[2] / moments[0]
                    - (moments[1] / moments[0]) ** 2) / scale ** 2
        return threshold - offset, variance
    density = lambda x: math.exp(-x * x / 2)
    moments = [quad(lambda x: x ** k * density(x), -np.inf, threshold,
                    epsabs=1e-12, epsrel=1e-12)[0] for k in range(3)]
    mean = moments[1] / moments[0]
    return mean, moments[2] / moments[0] - mean ** 2


class PatilBeliefChecks(unittest.TestCase):
    def setUp(self):
        self.prior = GaussianBelief([0.3, -0.4, 0.7],
                                   [[0.8, 0.2, -0.1], [0.2, 0.5, 0.05],
                                    [-0.1, 0.05, 0.4]])
        self.h = np.array([[1., 0.3, -0.1], [0.2, -0.4, 0.8]])

    def test_relaxed_covariance_matches_independent_information_form(self):
        # Correlated noise, strictly positive relaxation: V_eff = D V D.
        factor = np.array([[0.3, 0.], [0.06, 0.2]])
        for delta in (np.ones(2), np.array([0.13, 0.72]), np.array([0.9, 0.04])):
            with self.subTest(delta=delta):
                effective_noise = (factor @ factor.T) / np.outer(delta, delta)
                precision = (np.linalg.inv(self.prior.covariance)
                             + self.h.T @ np.linalg.solve(effective_noise, self.h))
                expected = np.linalg.inv(precision)
                actual = masked_measurement_update(self.prior, self.h, factor, delta)
                np.testing.assert_allclose(actual.belief.covariance, expected,
                                           rtol=1e-12, atol=1e-14)
                np.testing.assert_array_equal(actual.belief.mean, self.prior.mean)
                self.assertGreaterEqual(np.linalg.eigvalsh(actual.belief.covariance)[0], 0)

    def test_binary_partial_update_matches_deleting_independent_channels(self):
        h = np.vstack((self.h, [0., 1., 0.]))
        noise = np.diag([0.2, 0.5, 0.3])
        residual = np.array([0.4, np.nan, -0.2])
        observed = [0, 2]
        selected_h = h[observed]
        selected_v = (noise @ noise.T)[np.ix_(observed, observed)]
        expected_covariance = np.linalg.inv(
            np.linalg.inv(self.prior.covariance)
            + selected_h.T @ np.linalg.solve(selected_v, selected_h))
        expected_mean = self.prior.mean + expected_covariance @ selected_h.T @ np.linalg.solve(
            selected_v, residual[observed])
        actual = masked_measurement_update(self.prior, h, noise, [1, 0, 1], residual)
        np.testing.assert_allclose(actual.belief.covariance, expected_covariance, atol=1e-14)
        np.testing.assert_allclose(actual.belief.mean, expected_mean, atol=1e-14)
        np.testing.assert_array_equal(actual.gain[:, 1], 0)

    def test_all_missing_is_prediction_only_even_with_nan_placeholder(self):
        result = masked_measurement_update(self.prior, self.h, np.eye(2),
                                           [0, 0], [np.nan, np.nan])
        np.testing.assert_array_equal(result.belief.mean, self.prior.mean)
        np.testing.assert_array_equal(result.belief.covariance, self.prior.covariance)
        np.testing.assert_array_equal(result.gain, np.zeros((3, 2)))

    def test_scalar_noise_is_scaled_by_inverse_weight_squared(self):
        # The paper's relaxation is not a Bernoulli mixture update.
        prior = GaussianBelief([0], [[4]])
        actual = masked_measurement_update(prior, [[1]], [[2]], [0.5])
        self.assertAlmostEqual(actual.belief.covariance[0, 0], 3.2)
        self.assertNotAlmostEqual(actual.belief.covariance[0, 0], 3.0)

    def test_principal_root_is_symmetric_and_belief_packing_has_native_dimensions(self):
        root = principal_covariance_root(self.prior.covariance)
        np.testing.assert_allclose(root, root.T, atol=1e-14)
        np.testing.assert_allclose(root @ root, self.prior.covariance, atol=1e-14)
        self.assertFalse(np.allclose(root, np.linalg.cholesky(self.prior.covariance)))
        reconstructed = unpack_belief(pack_belief(self.prior), 3)
        np.testing.assert_allclose(reconstructed.covariance, self.prior.covariance, atol=1e-14)
        for nx, expected_size in ((5, 20), (6, 27)):
            self.assertEqual(pack_belief(GaussianBelief(np.zeros(nx), np.eye(nx))).size,
                             expected_size)
        singular = GaussianBelief([0, 0], [[1, 1], [1, 1]])
        np.testing.assert_allclose(unpack_belief(pack_belief(singular), 2).covariance,
                                   singular.covariance, atol=1e-14)

    def test_visibility_sign_saturation_and_boundary_nonconvergence(self):
        for alpha in (1., 3., 9., 27.):
            weights = sensing_weight(np.array([-0.3, 0., 0.3]), alpha)
            self.assertGreater(weights[0], 0.5)
            self.assertEqual(weights[1], 0.5)
            self.assertLess(weights[2], 0.5)
        self.assertGreater(sensing_weight(-0.3, 27), sensing_weight(-0.3, 1))
        np.testing.assert_array_equal(sensing_weight([-1000, 1000], 1000), [1, 0])
        self.assertEqual(abs(float(sensing_weight(0, 1e12)) - float(0 < 0)), 0.5)

    def test_native_model_equations_and_jacobians_for_both_camera_variants(self):
        for moving in (False, True):
            with self.subTest(rotating_camera=moving):
                nx = 6 if moving else 5
                nu = nx - 2
                model = PlanarArmModel(0.2, [0.1, -0.3], np.eye(nx) * 0.02,
                                       np.eye(nx) * 0.03, moving)
                state = np.arange(nx, dtype=float) / 10
                control = np.linspace(-0.2, 0.3, nu)
                prior = GaussianBelief(state, np.eye(nx) * 0.1)
                predicted = model.predict(prior, control)
                expected = state.copy()
                expected[:nu] += control * 0.2
                np.testing.assert_allclose(predicted.mean, expected)
                np.testing.assert_array_equal(predicted.mean[-2:], state[-2:])
                np.testing.assert_allclose(predicted.covariance, np.eye(nx) * 0.1004)
                obs = state.copy()
                obs[-2:] -= [0.1, -0.3]
                np.testing.assert_allclose(model.expected_observation(state), obs)
                a, b = model.dynamics_jacobians()
                eps = 1e-6
                for col in range(nx):
                    perturbation = np.eye(nx)[col] * eps
                    difference = (model.predict(GaussianBelief(state + perturbation, prior.covariance), control).mean
                                  - model.predict(GaussianBelief(state - perturbation, prior.covariance), control).mean) / (2 * eps)
                    np.testing.assert_allclose(difference, a[:, col], atol=1e-10)
                    h_difference = (model.expected_observation(state + perturbation)
                                    - model.expected_observation(state - perturbation)) / (2 * eps)
                    np.testing.assert_allclose(h_difference, np.eye(nx)[:, col], atol=1e-10)
                for col in range(nu):
                    perturbation = np.eye(nu)[col] * eps
                    difference = (model.predict(prior, control + perturbation).mean
                                  - model.predict(prior, control - perturbation).mean) / (2 * eps)
                    np.testing.assert_allclose(difference, b[:, col], atol=1e-10)

    def test_future_covariance_depends_on_candidate_action(self):
        # Synthetic camera-angle boundary, NOT reconstructed native occlusion.
        model = PlanarArmModel(1., [0., 0.], np.zeros((6, 6)), np.eye(6) * 0.1, True)
        prior = GaussianBelief(np.zeros(6), np.eye(6))
        observed_callback_states = []

        def synthetic_distance(state):
            observed_callback_states.append(state.copy())
            return 0.5 - state[3]

        hidden = model.forecast(prior, [0, 0, 0, 0], synthetic_distance, 20)
        visible = model.forecast(prior, [0, 0, 0, 1], synthetic_distance, 20)
        self.assertEqual(observed_callback_states[0][3], 0)
        self.assertEqual(observed_callback_states[1][3], 1)
        self.assertLess(visible.covariance[-1, -1], hidden.covariance[-1, -1] / 50)
        np.testing.assert_array_equal(visible.mean[-2:], prior.mean[-2:])

    def test_truncated_moments_match_quadrature_including_rare_tail(self):
        prior = GaussianBelief([0.], [[1.]])
        for threshold in (-40., -8., -0.6, 0., 1.5, 8.):
            with self.subTest(threshold=threshold):
                expected_mean, expected_variance = upper_truncated_moments_by_quadrature(threshold)
                actual = truncate_halfspace(prior, [1.], threshold)
                self.assertAlmostEqual(actual.mean[0], expected_mean, delta=2e-10)
                self.assertAlmostEqual(actual.covariance[0, 0], expected_variance, delta=2e-9)
                self.assertGreater(actual.covariance[0, 0], 0)

    def test_correlated_halfspace_updates_cross_covariance_and_is_scale_invariant(self):
        prior = GaussianBelief([0., 0.], [[1., 0.6], [0.6, 2.]])
        actual = truncate_halfspace(prior, [1., 0.], 0.)
        cross = np.array([1., 0.6])
        np.testing.assert_allclose(actual.mean, -cross * math.sqrt(2 / math.pi), atol=1e-14)
        np.testing.assert_allclose(actual.covariance,
                                   prior.covariance - np.outer(cross, cross) * 2 / math.pi,
                                   atol=1e-14)
        scaled = truncate_halfspace(prior, [10., 0.], 0.)
        np.testing.assert_allclose(scaled.covariance, actual.covariance, atol=1e-14)

    def test_nondetection_metadata_blocks_dropout_and_unknown_cause(self):
        for cause in (MissingObservationCause.CAMERA_DROPOUT,
                      MissingObservationCause.PACKET_LOSS, MissingObservationCause.UNKNOWN):
            with self.subTest(cause=cause):
                update = condition_on_nondetection(self.prior, None, None,
                                                   cause=cause, expected_visible=True)
                self.assertIs(update.belief, self.prior)
                self.assertEqual(update.applied_constraints, 0)
        update = condition_on_nondetection(self.prior, None, None,
                                           cause="geometric_nondetection", expected_visible=False)
        self.assertEqual(update.applied_constraints, 0)
        self.assertIs(update.belief, self.prior)

    def test_sequential_nondetection_matches_independent_axis_moments(self):
        prior = GaussianBelief([0, 0], np.eye(2))
        update = condition_on_nondetection(prior, np.eye(2), [0, 0],
                                           cause="geometric_nondetection", expected_visible=True)
        self.assertEqual(update.applied_constraints, 2)
        np.testing.assert_allclose(update.belief.mean, -np.ones(2) * math.sqrt(2 / math.pi))
        np.testing.assert_allclose(update.belief.covariance, np.eye(2) * (1 - 2 / math.pi))

    def test_invalid_inputs_and_impossible_conditioning_fail_explicitly(self):
        bad_beliefs = (([0], [[-1]]), ([0], [[np.nan]]), ([0, 0], [[1, 0.1], [0, 1]]))
        for mean, covariance in bad_beliefs:
            with self.assertRaises(ValueError):
                GaussianBelief(mean, covariance)
        for delta, innovation in (([1.1, 1], None), ([1, 1], [np.nan, 0]), ([0.5, 1], [0, 0])):
            with self.assertRaises(ValueError):
                masked_measurement_update(self.prior, self.h, np.eye(2), delta, innovation)
        with self.assertRaises(ValueError):
            masked_measurement_update(self.prior, self.h, np.zeros((2, 2)), [1, 1])
        with self.assertRaises(ValueError):
            truncate_halfspace(GaussianBelief([1.], [[0.]]), [1.], 0.)
        with self.assertRaises(ValueError):
            truncate_halfspace(GaussianBelief([0.], [[1e-300]]), [1.], 1e300)
        unchanged = GaussianBelief([0.], [[0.]])
        self.assertIs(truncate_halfspace(unchanged, [1.], 0.), unchanged)
        with self.assertRaises(ValueError):
            condition_on_nondetection(self.prior, None, None, cause="not_a_status", expected_visible=True)
        with self.assertRaises(ValueError):
            sensing_weight(0., 0.)
        with self.assertRaises(ValueError):
            unpack_belief([0., -1.], 1)

    def test_belief_construction_does_not_alias_or_modify_inputs(self):
        mean = np.array([0., 1.])
        covariance = np.eye(2)
        belief = GaussianBelief(mean, covariance)
        mean[:] = 8
        covariance[:] = 9
        np.testing.assert_array_equal(belief.mean, [0, 1])
        np.testing.assert_array_equal(belief.covariance, np.eye(2))
        with self.assertRaises(ValueError):
            belief.covariance[0, 0] = 0


if __name__ == "__main__":
    unittest.main()
