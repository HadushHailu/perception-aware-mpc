"""Unknown-grasp geometry, causal estimation, and closed-loop integration."""
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from perception_mpc.controllers.dropout_pause import DropoutPauseController
from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
from perception_mpc.estimation.uncertainty import PoseObservation
from perception_mpc.experiments.compare_grasp_mpc import episode_metrics, summarize
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.simulation.experiment import create_episode, run


class GraspMPCChecks(unittest.TestCase):
    def setUp(self):
        self.task = json.loads((CONFIG_DIR/"task_config.json").read_text())
        self.task["control_period"] = .1
        self.settings = json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        self.sensor = json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        self.risk = json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
        self.predictor = json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())
        self.motion = json.loads((ROOT/"results/motion_covariance_calibration_v1/calibrated_model.json").read_text())
        self.model, self.data, self.scene, self.reference, _ = create_episode(
            self.task, grasp_offset_hand_m=[.01, -.01, .002])
        self.q0 = self.data.qpos[:7].copy()

    def policy(self, mode="calibrated", sensor=None):
        return GraspMotionNMPC(self.model, self.scene, self.reference, .1, self.settings,
                               sensor or self.sensor, self.risk, self.predictor, mode,
                               self.motion if mode == "calibrated" else None)

    def observation(self, q=None, observations=()):
        return {"joint_position": self.q0.copy() if q is None else q,
                "joint_velocity": np.zeros(7), "camera_observations": list(observations)}

    def test_hidden_plant_weld_is_removed_from_private_controller_model(self):
        policy = self.policy()
        eq = self.model.equality("transport_grasp").id
        self.assertFalse(np.array_equal(self.model.eq_data[eq, 3:6], policy.model.eq_data[eq, 3:6]))
        np.testing.assert_allclose(policy.model.eq_data[eq, 3:6], [0, 0, .103])
        self.assertFalse(policy.model.eq_active0[eq])
        self.assertIsNot(policy.data, self.data)
        self.assertNotIn("degradation_interval_s", policy.public_noise)
        self.assertNotIn("grasp_seeds", policy.predictor_settings)

    def test_offset_rotation_objective_and_constraint_derivatives(self):
        policy = self.policy()
        policy.update_estimate(0., self.observation())
        policy.grasp_filter.x[:] = [.014, -.011, .003]
        evaluate, reference = policy.problem(.6, self.q0)
        x = reference.ravel()+np.linspace(-.004, .004, reference.size)
        _, gradient, _, jacobian = evaluate(x)
        numeric_gradient, numeric_jacobian = np.zeros_like(gradient), np.zeros_like(jacobian)
        for index in range(len(x)):
            delta = np.zeros_like(x)
            delta[index] = 1e-6
            plus, minus = evaluate(x+delta), evaluate(x-delta)
            numeric_gradient[index] = (plus[0]-minus[0])/2e-6
            numeric_jacobian[:, index] = (plus[2]-minus[2])/2e-6
        np.testing.assert_allclose(gradient, numeric_gradient, atol=2e-6, rtol=2e-5)
        np.testing.assert_allclose(jacobian, numeric_jacobian, atol=3e-7, rtol=2e-5)
        offset_loss = evaluate(np.zeros_like(x))[0]
        policy.grasp_filter.x[:] = 0
        nominal, _ = policy.problem(.6, self.q0)
        self.assertGreater(abs(offset_loss-nominal(np.zeros_like(x))[0]), .01)

    def test_capture_encoder_pose_is_used_during_delayed_rotating_motion(self):
        sensor = {**self.sensor, "position_std_m": 1e-5, "camera_delay_s": .3}
        policy = self.policy(sensor=sensor)
        known_offset = np.array([.012, -.009, .002])
        captured = []
        for tick in range(16):
            q = self.q0.copy()
            q[0] += tick*.03
            p, rotation = policy.geometry(q)[:2]
            world = p+rotation @ known_offset
            camera = np.array([0., 0., 2.])
            captured.append(PoseObservation("test", world-camera, np.eye(3), camera,
                                            np.eye(3), 0., 60., tick*.1))
            delivered = [captured[tick-3]] if tick >= 3 else []
            policy.update_estimate(tick*.1, self.observation(q, delivered))
        np.testing.assert_allclose(policy.grasp_filter.x, known_offset, atol=2e-5)
        np.testing.assert_allclose(policy.filter.position, world, atol=2e-5)
        self.assertAlmostEqual(policy.timestamp_estimator.max_age, .3)
        self.assertEqual(policy.invalid_capture_motion, 0)

    def test_covariance_changes_constraints_without_changing_posterior_mean(self):
        fixed, calibrated = self.policy("fixed"), self.policy()
        for policy in (fixed, calibrated):
            policy.update_estimate(0., self.observation())
        np.testing.assert_array_equal(fixed.filter.position, calibrated.filter.position)
        fixed_cov, _ = fixed.forecast_covariances(self.q0)
        calibrated_cov, lookups = calibrated.forecast_covariances(self.q0)
        np.testing.assert_allclose(lookups, [.1, .3, .3, .6, .6, .6])
        constraints = []
        for policy, covariances in ((fixed, fixed_cov), (calibrated, calibrated_cov)):
            policy.clearance_tightening = np.array([policy.quantile*np.sqrt(np.linalg.eigvalsh(c).max()) for c in covariances])
            problem, _ = policy.problem(0., self.q0)
            constraints.append(problem(np.zeros(policy.n*7))[2])
        self.assertGreater(np.max(np.abs(constraints[0]-constraints[1])), .001)

    def test_physical_grasp_model_follows_deferred_release(self):
        policy = self.policy()
        policy.physical_phase = "lower"
        policy.reference_elapsed = 9.
        policy.update_estimate(0., self.observation())
        self.assertTrue(policy.held)
        policy.physical_phase = "release"
        policy.update_estimate(.1, self.observation())
        self.assertFalse(policy.held)
        p, rotation, jp, jr = policy.geometry(self.q0)[:4]
        center, jacobian = policy.object_center(p, rotation, jp, jr)
        np.testing.assert_array_equal(center, p)
        np.testing.assert_array_equal(jacobian, jp)

    def test_delayed_short_closed_loop_logs_model_and_hold(self):
        task = {**self.task, "timeout_seconds": .7}
        sensor = {**self.sensor, "camera_delay_s": .3, "process_force_std_n": 0.,
                  "dropout_interval_s": [0, 0]}
        with tempfile.TemporaryDirectory() as directory:
            result = run(task, Path(directory), controller="belief-grasp-calibrated", uncertainty_settings=sensor,
                         grasp_offset_hand_m=[.01, -.01, .002])
            self.assertEqual(result["optimizer"]["failures"], 0)
            self.assertGreaterEqual(result["observation_hold_updates"], 3)
            self.assertEqual(result["motion_covariance_mode"], "calibrated")
            self.assertFalse(result["covariance_risk_guarantee"])
            self.assertFalse(result["grasp_displacement_known_to_controller"])
            self.assertEqual(result["invalid_capture_motion"], 0)
            self.assertFalse(result["success"])

    def test_infeasible_plan_holds_without_script_fallback(self):
        policy = self.policy()
        policy.scene["table"]["height"] += 10
        policy.settings["max_iterations"] = 1
        command, _ = policy.command(0., self.observation())
        self.assertFalse(policy.records[-1]["accepted"])
        np.testing.assert_array_equal(command[:7], self.q0)

    def test_numerical_failure_stays_in_study_denominator(self):
        with tempfile.TemporaryDirectory() as directory:
            failed = episode_metrics({"numerical_failure": True}, Path(directory),
                                     {"scenario": "delay", "controller": "belief-grasp-fixed"})
            report = summarize([failed])[0]
            self.assertEqual(report["runs"], 1)
            self.assertEqual(report["strict_successes"], 0)
            self.assertEqual(report["numerical_failures"], 1)
            self.assertEqual(report["unknown_collision_outcomes"], 1)
            self.assertEqual(report["placement_error_xy_mm_valid_runs"], 0)


if __name__ == "__main__":
    unittest.main()
