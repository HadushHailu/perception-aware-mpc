"""Independent equation fixtures, information timing, outage and parity checks."""
import copy
from fractions import Fraction
import json
from pathlib import Path
import unittest

import numpy as np

from perception_mpc.estimation.calibration_estimators import (
    CalibrationEstimator, VBPositionPredictor, camera_batch_to_grasp,
    fit_fixed_scale, vb_linear_update,
)
from perception_mpc.estimation.grasp_prediction import PositionMeasurement, PositionPredictor
from perception_mpc.estimation.uncertainty import PoseObservation
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.experiments.qualify_calibration_estimators import synthetic_stream


class CalibrationEstimatorChecks(unittest.TestCase):
    def setUp(self):
        self.predictor = json.loads((CONFIG_DIR / "grasp_prediction_config.json").read_text())
        self.config = json.loads((CONFIG_DIR / "covariance_estimator_qualification_v1.json").read_text())
        self.predictor["measurement_noise_adaptation"] = self.config["adaptation"]
        self.cameras = self.config["camera_names"]

    def pair(self, now=0., positions=None, covariance=None):
        if positions is None:
            positions = [np.array([.01, -.02, .003]), np.array([.012, -.018, .004])]
        if covariance is None:
            covariance = np.eye(3) * .003**2
        return [PositionMeasurement(name, now, np.asarray(position), covariance.copy()) for name, position in zip(self.cameras, positions)]

    def make(self, method):
        return CalibrationEstimator(method, self.predictor, self.cameras, fixed_scale=4., vb_settings=self.config["vb"])

    def test_paper_scalar_rational_fixture_one_and_two_iterations(self):
        fixture = json.loads((Path(__file__).parent / "fixtures/vb_2009_scalar_update.json").read_text())
        arguments = [np.array(fixture[key]) for key in ("mean", "covariance", "design", "observed", "alpha_prior", "beta_prior")]
        for iterations, key in [(1, "one_iteration"), (2, "two_iterations")]:
            actual = vb_linear_update(*arguments, iterations)
            expected = [float(Fraction(fixture[key][name])) for name in ("mean", "covariance", "alpha", "beta", "used_variance")]
            np.testing.assert_allclose([float(a.flat[0]) for a in actual], expected, atol=1e-14, rtol=1e-14)
        self.assertEqual(actual[2][0], 2.5)  # Increment once, not once per iteration.
        self.assertNotAlmostEqual(actual[4][0], actual[3][0] / (actual[2][0] - 1.))

    def test_fixed_scale_fit_uses_only_pairs_and_one_global_scale(self):
        pair = self.pair(positions=[[2, 2, 2], [-2, -2, -2]], covariance=np.eye(3) * .5)
        fit = fit_fixed_scale([pair])
        self.assertAlmostEqual(fit["variance_scale"], 16.)
        other = self.pair(positions=[[.5, .5, .5], [-.5, -.5, -.5]], covariance=np.eye(3) * .5)
        self.assertAlmostEqual(fit_fixed_scale([pair, other])["variance_scale"], 8.5)
        self.assertEqual(fit_fixed_scale([pair], (1., 10.))["variance_scale"], 10.)
        with self.assertRaises(ValueError):
            fit_fixed_scale([])
        with self.assertRaises(ValueError):
            fit_fixed_scale([pair[:1]])

    def test_existing_fixed_and_pair_adaptive_filters_are_preserved(self):
        rng = np.random.default_rng(67)
        for method in ("F-N", "A-P"):
            legacy_settings = copy.deepcopy(self.predictor)
            legacy_settings["measurement_noise_adaptation"]["enabled"] = method == "A-P"
            legacy = PositionPredictor("grasp_motion", np.zeros(3), np.eye(3), legacy_settings)
            candidate = self.make(method)
            for tick in range(25):
                if tick:
                    legacy.predict(.1)
                batch = [] if 8 <= tick < 15 else self.pair(round(tick * .1, 10), rng.normal(0, .012, (2, 3)))
                legacy.update_batch(batch)
                candidate.step(round(tick * .1, 10), batch)
                np.testing.assert_allclose(candidate.filter.x, legacy.x, atol=1e-14)
                np.testing.assert_allclose(candidate.filter.P, legacy.P, atol=1e-14)
                self.assertAlmostEqual(candidate.filter.measurement_noise_scale, legacy.measurement_noise_scale)

    def test_predictive_nis_precedes_current_pair_adaptation(self):
        estimator = self.make("A-P")
        prior = estimator.filter.P.copy()
        pair = self.pair(positions=[[.1, .1, .1], [-.1, -.1, -.1]])
        design = np.tile(np.eye(3), (2, 1))
        residual = np.concatenate([obs.position for obs in pair])
        expected = residual @ np.linalg.solve(design @ prior @ design.T + np.eye(6) * .003**2, residual)
        row = estimator.step(0., pair)
        self.assertAlmostEqual(row["predictive_nis"], expected)
        self.assertEqual(row["predictive_nis_dimension"], 6)
        self.assertGreater(row["variance_scale"], 1.)

    def test_outage_preserves_noise_precision_and_propagates_Q(self):
        estimator = self.make("A-VB")
        estimator.step(0., self.pair())
        before_p = estimator.filter.P.copy()
        alpha = {name: value.copy() for name, value in estimator.filter.alpha.items()}
        beta = {name: value.copy() for name, value in estimator.filter.beta.items()}
        row = estimator.step(1.2, [])
        factor = self.config["vb"]["rho_per_period"]**12
        for name in self.cameras:
            np.testing.assert_allclose(estimator.filter.alpha[name], alpha[name] * factor)
            np.testing.assert_allclose(estimator.filter.beta[name], beta[name] * factor)
            np.testing.assert_allclose(estimator.filter.beta[name] / estimator.filter.alpha[name], beta[name] / alpha[name])
        np.testing.assert_allclose(estimator.filter.P, before_p + np.eye(3) * self.predictor["offset_diffusion_m_sqrt_s"]**2 * 1.2)
        self.assertIsNone(row["predictive_nis"])
        self.assertEqual(row["predictive_nis_dimension"], 0)

    def test_partial_camera_updates_only_present_noise_parameters(self):
        estimator = self.make("A-VB")
        estimator.step(0., self.pair()[:1])
        np.testing.assert_allclose(estimator.filter.alpha[self.cameras[0]], 1.5)
        np.testing.assert_allclose(estimator.filter.alpha[self.cameras[1]], 1.)
        np.testing.assert_allclose(estimator.filter.beta[self.cameras[1]], 1.)

    def test_batch_permutation_does_not_change_VB_result(self):
        first, second = self.make("A-VB"), self.make("A-VB")
        first.step(0., self.pair())
        second.step(0., self.pair()[::-1])
        np.testing.assert_array_equal(first.filter.x, second.filter.x)
        np.testing.assert_array_equal(first.filter.P, second.filter.P)

    def test_whitening_matches_independent_information_form_update(self):
        config = {**self.config["vb"], "iterations": 1, "alpha0": 2., "beta0": 2.}
        predictor = VBPositionPredictor(self.predictor, self.cameras, config)
        nominal = np.array([[9., 2., 1.], [2., 6., -.5], [1., -.5, 4.]]) * 1e-6
        pair = self.pair(covariance=nominal)
        prior = predictor.P.copy()
        effective_R = nominal * (2. / 2.5)
        precision = np.linalg.inv(prior) + 2 * np.linalg.inv(effective_R)
        expected_P = np.linalg.inv(precision)
        expected_x = expected_P @ np.linalg.solve(effective_R, pair[0].position + pair[1].position)
        predictor.update_batch(pair)
        np.testing.assert_allclose(predictor.x, expected_x, atol=1e-13)
        np.testing.assert_allclose(predictor.P, expected_P, atol=1e-16)

    def test_invalid_inputs_are_rejected_before_state_or_time_changes(self):
        for method in CalibrationEstimator.METHODS:
            estimator = self.make(method)
            initial = estimator.filter.P.copy()
            invalid = self.pair(covariance=np.diag([1., 1., -1.]))
            for batch in (invalid, [self.pair()[0], self.pair()[0]], self.pair(now=.1)):
                with self.assertRaises(ValueError):
                    estimator.step(0., batch)
                self.assertIsNone(estimator.last_time)
                np.testing.assert_array_equal(estimator.filter.P, initial)
            estimator.step(0., [])
            with self.assertRaises(ValueError):
                estimator.step(0., [])

    def test_camera_adapter_uses_noisy_observation_and_captured_tool_frame(self):
        public = json.loads((CONFIG_DIR / "uncertainty_config.json").read_text())
        public.update(distance_weight=0., speed_weight=0., edge_weight=0.)
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        obs = PoseObservation("wrist_rgbd", np.array([.1, .2, -.3]), np.eye(3), np.array([1., 2., 3.]), np.eye(3), 0., 65., 0.)
        measured = camera_batch_to_grasp([obs, None], np.array([1., 2., 3.]), rotation, public)[0]
        np.testing.assert_allclose(measured.position, rotation.T @ obs.position_camera)
        np.testing.assert_allclose(measured.covariance, np.eye(3) * .003**2, atol=1e-15)

    def test_qualification_streams_share_truth_and_draws_through_outage(self):
        streams = {name: list(synthetic_stream(self.config, self.predictor, name, 1001)) for name in ("S0", "S1", "S2")}
        for index in range(120):
            now, nominal, truth = streams["S0"][index]
            np.testing.assert_array_equal(truth, streams["S1"][index][2])
            np.testing.assert_array_equal(truth, streams["S2"][index][2])
            multiplier = 4. if 4. <= now < 7. else 1.
            for first, noisy in zip(nominal, streams["S1"][index][1]):
                np.testing.assert_allclose(noisy.position - truth, multiplier * (first.position - truth), atol=1e-16)
            if 5. <= now < 6.2:
                self.assertEqual(streams["S2"][index][1], [])
            else:
                for first, second in zip(streams["S1"][index][1], streams["S2"][index][1]):
                    np.testing.assert_array_equal(first.position, second.position)


if __name__ == "__main__":
    unittest.main()
