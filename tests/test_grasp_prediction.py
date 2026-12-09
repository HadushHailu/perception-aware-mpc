"""Information-boundary, timestamp, covariance, and physical reset checks."""
import copy
import json
import unittest

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from perception_mpc.estimation.delayed_estimator import FixedLagPoseEstimator
from perception_mpc.estimation.grasp_prediction import PositionMeasurement, PositionPredictor, grasp_measurement
from perception_mpc.experiments.compare_grasp_prediction import compare
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.experiment import create_episode


class GraspPredictionChecks(unittest.TestCase):
    def setUp(self):
        self.settings = json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())

    def test_hidden_reset_changes_weld_not_reference_or_scene(self):
        task = json.loads((CONFIG_DIR/"task_config.json").read_text())
        nominal, _, scene0, reference0, _ = create_episode(task)
        offset = np.array([.008, -.006, .002])
        model, data, scene, reference, steps = create_episode(task, grasp_offset_hand_m=offset)
        self.assertEqual(scene, scene0)
        np.testing.assert_array_equal(reference.q, reference0.q)
        site, obj = model.site("grasp_site").id, model.body("object").id
        rotation = data.site_xmat[site].reshape(3, 3)
        np.testing.assert_allclose(rotation.T @ (data.xpos[obj]-data.site_xpos[site]), offset, atol=1e-12)
        eq = model.equality("transport_grasp").id
        np.testing.assert_allclose(model.eq_data[eq, 3:6]-nominal.eq_data[eq, 3:6], offset)
        for _ in range(10*steps):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        realized = data.site_xmat[site].reshape(3, 3).T @ (data.xpos[obj]-data.site_xpos[site])
        # The compliant weld must retain the displacement rather than snap back.
        self.assertLess(np.linalg.norm(realized-offset), .003)
        self.assertGreater(np.linalg.norm(realized), .007)
        with self.assertRaises(ValueError):
            create_episode(task, grasp_offset_hand_m=[float("nan"), 0, 0])

    def test_capture_frame_conversion_under_rotation_and_delay(self):
        filt = PositionPredictor("grasp_motion", np.zeros(3), np.eye(3), self.settings)
        replay = FixedLagPoseEstimator(filt, 1.)
        displacement = np.array([.01, -.012, .002])
        frames = []
        for tick in range(15):
            t = tick*.05
            p = np.array([t*t, -.1*t, 0.])
            r = Rotation.from_rotvec([0., 0., 2*t]).as_matrix()
            frames.append((p, r))
            batch = []
            if tick >= 4:
                captured = tick-4
                pc, rc = frames[captured]
                obs = PositionMeasurement("camera", captured*.05, pc+rc@displacement, np.eye(3)*1e-9)
                batch = [grasp_measurement(obs, pc, rc)]
            replay.update(t, batch)
        np.testing.assert_allclose(filt.x, displacement, atol=2e-6)
        p, r = frames[-1]
        mean, _ = filt.forecast(0., p, r)
        np.testing.assert_allclose(mean, p+r@displacement, atol=2e-6)
        # Using the arrival transform would produce a biased grasp measurement.
        wrong = grasp_measurement(obs, p, r)
        self.assertGreater(np.linalg.norm(wrong.position-displacement), .05)
        self.assertEqual(replay.rejected_invalid, 0)
        self.assertAlmostEqual(replay.max_age, .2)

    def test_cv_covariance_is_consistent_across_time_subdivision(self):
        one = PositionPredictor("world_cv", np.zeros(3), np.eye(3), self.settings)
        split = copy.deepcopy(one)
        one.predict(.6)
        for _ in range(12):
            split.predict(.05)
        np.testing.assert_allclose(one.P, split.P, atol=1e-12)

    def test_forecasts_do_not_read_future_measured_motion_or_object_truth(self):
        settings = {**self.settings, "prediction_horizons_s": [.1]}
        frames = [{"time": k*.05, "tool_position": np.array([k*.001, 0., 0.]),
                   "tool_rotation": np.eye(3), "plan_position": np.array([k*.002, 0., 0.]),
                   "plan_rotation": np.eye(3), "position": np.array([k*.001, .01, 0.])} for k in range(5)]
        regime = {"dropout_interval_s": [0, 0], "degradation_interval_s": [0, 0]}
        rows, _ = compare(frames, [[]]*5, settings, 0., {}, regime)
        changed = copy.deepcopy(frames)
        changed[2]["tool_position"] += 10.
        for frame in changed:
            frame["position"] += 100.
        altered, _ = compare(changed, [[]]*5, settings, 0., {}, regime)
        first = [r for r in rows if r["origin_time_s"] == 0 and r["horizon_s"] == .1]
        second = [r for r in altered if r["origin_time_s"] == 0 and r["horizon_s"] == .1]
        for before, after in zip(first, second):
            for axis in "xyz":
                self.assertEqual(before[f"prediction_{axis}_m"], after[f"prediction_{axis}_m"])
            self.assertNotEqual(before["squared_error_m2"], after["squared_error_m2"])

    def test_motion_model_follows_acceleration_without_future_measurements(self):
        motion = PositionPredictor("grasp_motion", np.zeros(3), np.eye(3), self.settings)
        cv = PositionPredictor("world_cv", np.zeros(3), np.eye(3), self.settings)
        for filt in (motion, cv):
            filt.update(PositionMeasurement("camera", 0., np.array([.01, 0., 0.]), np.eye(3)*1e-10))
        tool_future = np.array([.2, 0., 0.])
        predicted, covariance = motion.forecast(.6, tool_future, np.eye(3))
        old, _ = cv.forecast(.6, tool_future, np.eye(3))
        self.assertLess(np.linalg.norm(predicted-(tool_future+[.01, 0, 0])), 1e-7)
        self.assertGreater(np.linalg.norm(old-(tool_future+[.01, 0, 0])), .19)
        self.assertGreater(np.linalg.eigvalsh(covariance).min(), 0.)


if __name__ == "__main__":
    unittest.main()
