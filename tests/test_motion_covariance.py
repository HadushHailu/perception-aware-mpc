"""Calibration isolation, physical-frame, and unchanged-mean checks."""
import copy
import json
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from perception_mpc.estimation.motion_covariance import MotionErrorCovariance
from perception_mpc.experiments.calibrate_motion_covariance import (
    decompose_object_errors, motion_records, validate_splits,
)
from perception_mpc.experiments.compare_grasp_prediction import compare
from perception_mpc.paths import CONFIG_DIR


class MotionCovarianceChecks(unittest.TestCase):
    def samples(self, seed, count=300, scale=1.):
        errors = np.random.default_rng(seed).normal(size=(count, 3))*[.002, .005, .009]*scale
        errors += [.003, 0, 0]
        return [{"horizon_s": .1, "planned_displacement_m": .03, "error_local_m": e.tolist()} for e in errors]

    def model(self):
        return MotionErrorCovariance.fit(self.samples(10), [.1], [.02, .06], .0001, 40)

    def test_uncentered_shape_retains_bias_and_sparse_bins_fall_back(self):
        rows = self.samples(10)
        model = self.model()
        errors = np.asarray([r["error_local_m"] for r in rows])
        expected = errors.T @ errors/len(errors)+np.eye(3)*.0001**2
        np.testing.assert_allclose(model.covariance(.1, [.03, 0, 0], np.eye(3)), expected, atol=1e-12)
        self.assertGreater(expected[0, 0], np.var(errors[:, 0]))
        self.assertIsNone(model.tables[0]["bins"][0])
        np.testing.assert_allclose(model.covariance(.1, [0., 0, 0], np.eye(3)), expected, atol=1e-12)

    def test_independent_calibration_inflates_and_generalizes_to_iid_fixture(self):
        model = self.model()
        shape = copy.deepcopy(model.tables[0]["bins"][1]["second_moment_m2"])
        model.calibrate(self.samples(20, 1500, 3.), min_samples=40)
        np.testing.assert_array_equal(model.tables[0]["bins"][1]["second_moment_m2"], shape)
        self.assertGreater(model.tables[0]["bins"][1]["scale"], 2.)
        covariance = model.covariance(.1, [.03, 0, 0], np.eye(3))
        held = np.asarray([r["error_local_m"] for r in self.samples(30, 3000, 3.)])
        scores = np.einsum("ni,ij,nj->n", held, np.linalg.inv(covariance), held)
        coverage = np.mean(scores <= chi2.ppf(.95, 3))
        self.assertGreater(coverage, .91)
        self.assertLess(coverage, .99)

    def test_rotates_covariance_and_refuses_horizon_extrapolation(self):
        model = self.model()
        rotation = Rotation.from_rotvec([.3, -.2, .8]).as_matrix()
        local = model.covariance(.1, [.03, 0, 0], np.eye(3))
        world = model.covariance(.1, [.03, 0, 0], rotation)
        np.testing.assert_allclose(world, rotation @ local @ rotation.T, atol=1e-12)
        np.testing.assert_array_equal(model.covariance(0., [0, 0, 0], rotation), np.zeros((3, 3)))
        with self.assertRaises(ValueError):
            model.covariance(.2, [0, 0, 0], rotation)
        frozen = model.to_dict()
        model.covariance(.1, [0, 0, 0], rotation)
        self.assertEqual(model.to_dict(), frozen)
        self.assertEqual(MotionErrorCovariance.from_dict(frozen).to_dict(), frozen)

    def test_motion_targets_do_not_require_object_truth(self):
        frames = [{"time": k*.05, "tool_position": np.array([k*.01, 0., 0.]),
                   "tool_rotation": np.eye(3), "plan_position": np.array([k*.02, 0., 0.]),
                   "plan_rotation": np.eye(3)} for k in range(5)]
        rows = motion_records(frames, [.1], .05, {"split": "fit"})
        self.assertEqual(len(rows), 3)
        np.testing.assert_allclose(rows[0]["error_local_m"], [-.02, 0, 0])
        self.assertAlmostEqual(rows[0]["planned_displacement_m"], .04)

    def test_covariance_branch_preserves_all_means_and_current_covariance(self):
        study = json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())
        study["prediction_horizons_s"] = [.1]
        frames = [{"time": k*.05, "tool_position": np.array([k*.01, 0., 0.]),
                   "tool_rotation": np.eye(3), "plan_position": np.array([k*.02, 0., 0.]),
                   "plan_rotation": np.eye(3), "position": np.array([k*.01, .01, 0.])} for k in range(5)]
        regime = {"dropout_interval_s": [0, 0], "degradation_interval_s": [0, 0]}
        plain, _ = compare(frames, [[]]*5, study, 0., {}, regime)
        calibrated, _ = compare(frames, [[]]*5, study, 0., {}, regime, self.model())
        self.assertEqual(plain, [r for r in calibrated if r["mode"] != "grasp_calibrated"])
        for row in calibrated:
            if row["mode"] != "grasp_calibrated":
                continue
            original = next(r for r in plain if r["mode"] == "grasp_motion" and
                            r["origin_time_s"] == row["origin_time_s"] and r["horizon_s"] == row["horizon_s"])
            for axis in "xyz":
                self.assertEqual(row[f"prediction_{axis}_m"], original[f"prediction_{axis}_m"])
            self.assertEqual(row["squared_error_m2"], original["squared_error_m2"])
            if row["horizon_s"] == 0:
                for i in range(3):
                    for j in range(3):
                        self.assertEqual(row[f"cov_{i}{j}_m2"], original[f"cov_{i}{j}_m2"])

    def test_decomposition_keeps_rotation_grasp_change_and_cross_terms(self):
        frames = [{"time": k*.05, "tool_position": np.array([k*.01, 0., 0.]),
                   "tool_rotation": Rotation.from_rotvec([0, 0, k*.1]).as_matrix(),
                   "plan_position": np.array([k*.02, 0., 0.]), "plan_rotation": np.eye(3),
                   "position": np.array([k*.01+.008, .005+k*.001, .001])} for k in range(3)]
        row = {"grasp_seed": 1, "sensor_seed": 2, "motion_time_scale": 1., "scenario": "nominal",
               "mode": "grasp_calibrated", "origin_time_s": 0., "horizon_s": .1,
               "prediction_x_m": .042, "prediction_y_m": .003, "prediction_z_m": .001}
        result = decompose_object_errors(frames, [row], .05)[0]
        terms = [result[f"{name}_squared_m2"] for name in
                 ("tool_translation", "tool_rotation", "grasp_change", "grasp_estimation")]
        self.assertGreater(terms[1], 0)
        self.assertGreater(terms[2], 0)
        self.assertAlmostEqual(sum(terms)+result["cross_terms_m2"], result["total_squared_m2"])

    def test_split_overlap_is_rejected(self):
        settings = json.loads((CONFIG_DIR/"motion_calibration_config.json").read_text())
        validate_splits(settings)
        settings["validation"]["grasp_seeds"][0] = settings["fit"]["grasp_seeds"][0]
        with self.assertRaises(ValueError):
            validate_splits(settings)


if __name__ == "__main__":
    unittest.main()
