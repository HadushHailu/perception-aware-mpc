"""Directional Gaussian projection, changing-normal derivatives, and pairing."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.stats import norm

from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
from perception_mpc.controllers.nmpc import KinematicNMPC
from perception_mpc.estimation.directional_constraints import box_distance_hessian, gaussian_directional_margin
from perception_mpc.experiments.compare_directional_constraints import projection_metrics
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.simulation.experiment import create_episode, run


class DirectionalConstraintChecks(unittest.TestCase):
    def settings(self):
        load = lambda name: json.loads((CONFIG_DIR/name).read_text())
        return (load("task_config.json"), load("nmpc_config.json"), load("uncertainty_config.json"),
                load("belief_mpc_config.json"), load("grasp_prediction_config.json"))

    def policy(self, mode):
        task, settings, sensor, risk, predictor = self.settings()
        model, data, scene, reference, _ = create_episode(task)
        motion = json.loads((ROOT/"results/motion_covariance_calibration_v1/calibrated_model.json").read_text())
        policy = GraspMotionNMPC(model, scene, reference, .1, settings, sensor, risk, predictor,
                                 "calibrated", motion, constraint_mode=mode)
        q0 = data.qpos[:7].copy()
        policy.update_estimate(0., {"joint_position": q0, "joint_velocity": np.zeros(7), "camera_observations": []})
        return policy, q0

    def test_isotropic_projection_equals_spectral_and_anisotropic_is_bounded(self):
        rng = np.random.default_rng(907)
        for _ in range(100):
            direction = rng.normal(size=3)
            direction /= np.linalg.norm(direction)
            isotropic, _ = gaussian_directional_margin(np.eye(3)*4e-6, direction, 3.)
            self.assertAlmostEqual(isotropic, .006)
            margin, _ = gaussian_directional_margin(np.diag([1e-6, 9e-6, 4e-6]), direction, 3.)
            self.assertGreaterEqual(margin, .003-1e-12)
            self.assertLessEqual(margin, .009+1e-12)

    def test_changing_box_normal_margin_gradient(self):
        center, half = np.zeros(3), np.ones(3)
        covariance = np.array([[4e-5, 1e-5, 0], [1e-5, 9e-6, 0], [0, 0, 2e-6]])
        for point in (np.array([1.4, 1.3, .2]), np.array([1.4, 1.3, 1.2]), np.array([.2, .3, .4])):
            direction = KinematicNMPC.box_distance(point, center, half)[1]
            hessian = box_distance_hessian(point, center, half, direction)
            _, analytic = gaussian_directional_margin(covariance, direction, 2.8, hessian)
            numeric = np.zeros(3)
            for i in range(3):
                delta = np.eye(3)[i]*1e-6
                normals = [KinematicNMPC.box_distance(point+sign*delta, center, half)[1] for sign in (1, -1)]
                margins = [gaussian_directional_margin(covariance, n, 2.8)[0] for n in normals]
                numeric[i] = (margins[0]-margins[1])/2e-6
            np.testing.assert_allclose(analytic, numeric, atol=1e-9, rtol=1e-5)

    def test_linear_gaussian_projection_has_the_requested_one_sided_tail(self):
        covariance = np.array([[4., .8, 0], [.8, 1., 0], [0, 0, .5]])*1e-4
        direction = np.array([1., 2., -1.])/np.sqrt(6.)
        margin, _ = gaussian_directional_margin(covariance, direction, norm.ppf(.99))
        draws = np.random.default_rng(908).normal(size=(100000, 3)) @ np.linalg.cholesky(covariance).T
        violations = np.mean(draws @ direction > margin)
        self.assertGreater(violations, .0085)
        self.assertLess(violations, .0115)

    def test_full_directional_constraints_have_correct_joint_derivatives(self):
        policy, q0 = self.policy("directional")
        policy.grasp_filter.x[:] = [.014, -.009, .003]
        covariance = np.array([[4e-5, 1e-5, 0], [1e-5, 9e-6, 0], [0, 0, 2e-6]])
        policy.prediction_covariances = [covariance.copy() for _ in range(policy.n)]
        problem, reference = policy.problem(.6, q0)
        x = reference.ravel()+np.linspace(-.004, .004, reference.size)
        jacobian = problem(x)[3]
        numeric = np.zeros_like(jacobian)
        for i in range(len(x)):
            delta = np.eye(len(x))[i]*1e-6
            numeric[:, i] = (problem(x+delta)[2]-problem(x-delta)[2])/2e-6
        np.testing.assert_allclose(jacobian, numeric, atol=4e-7, rtol=3e-5)

    def test_same_covariance_and_estimate_with_only_projection_changed(self):
        spectral, q0 = self.policy("spectral")
        directional, _ = self.policy("directional")
        for policy in (spectral, directional):
            covariance, _ = policy.forecast_covariances(q0)
            policy.prediction_covariances = covariance
            policy.clearance_tightening = np.array([policy.quantile*np.sqrt(np.linalg.eigvalsh(c).max()) for c in covariance])
        np.testing.assert_array_equal(spectral.filter.position, directional.filter.position)
        np.testing.assert_array_equal(spectral.prediction_covariances, directional.prediction_covariances)
        a, b = np.array(spectral.audit_constraint_margins(q0)), np.array(directional.audit_constraint_margins(q0))
        self.assertTrue(np.all(b <= a+1e-12))
        self.assertGreater(np.max(a-b), .001)
        ca = spectral.problem(0., q0)[0](np.zeros(spectral.n*7))[2]
        cb = directional.problem(0., q0)[0](np.zeros(directional.n*7))[2]
        self.assertTrue(np.all(cb >= ca-1e-12))

    def test_table_uses_vertical_uncertainty_and_spectral_keeps_old_value(self):
        policy, _ = self.policy("directional")
        policy.prediction_covariances = [np.diag([9e-6, 4e-6, 1e-6]) for _ in range(policy.n)]
        self.assertAlmostEqual(policy.table_tightening(0), policy.quantile*.001)
        policy.constraint_mode = "spectral"
        policy.clearance_tightening[:] = .02
        self.assertEqual(policy.table_tightening(0), .02)

    def test_closed_loop_directional_projection_is_logged_and_bounded(self):
        task, _, sensor, _, _ = self.settings()
        task.update(control_period=.1, timeout_seconds=.3)
        sensor.update(process_force_std_n=0., dropout_interval_s=[0, 0])
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            result = run(task, output, controller="belief-grasp-directional", uncertainty_settings=sensor,
                         grasp_offset_hand_m=[.01, -.01, .002])
            self.assertEqual(result["constraint_mode"], "directional")
            self.assertFalse(result["covariance_risk_guarantee"])
            metrics = projection_metrics(output, result)
            self.assertLess(metrics["actual_to_spectral_ratio"], 1.)
            self.assertGreater(metrics["actual_to_spectral_ratio"], 0.)

    def test_missing_numerical_failure_logs_do_not_become_zero_margins(self):
        with tempfile.TemporaryDirectory() as directory:
            metrics = projection_metrics(Path(directory), {"numerical_failure": True})
            self.assertIsNone(metrics["mean_actual_margin_mm"])
            self.assertIsNone(metrics["actual_to_spectral_ratio"])


if __name__ == "__main__":
    unittest.main()
