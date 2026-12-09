"""Calibration setup isolation, fault boundaries and matched public observations."""
import copy
import gzip
import json
from pathlib import Path
import tempfile
import unittest

from perception_mpc.experiments.prepare_covariance_setup import effective_setup, prepare, sensor_wiring
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.experiment import create_episode


class CovarianceSetupChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.study = json.loads((CONFIG_DIR / "covariance_calibration_study_v1.json").read_text())

    def test_geometry_and_four_pipeline_mapping(self):
        before = copy.deepcopy(self.study)
        effective = effective_setup(self.study)
        left, right = effective["scene"]["obstacles"]
        gap = right["position_xy"][0] - right["size"][0] / 2 - left["position_xy"][0] - left["size"][0] / 2
        self.assertAlmostEqual(gap, .18)
        self.assertEqual(effective["task"]["control_period"], .1)
        self.assertEqual(effective["control"]["horizon_steps"], 3)
        self.assertEqual(list(effective["pipelines"]), ["D-F", "D-A", "G-F", "G-A"])
        for name, pipeline in effective["pipelines"].items():
            self.assertEqual(pipeline["predictor"]["measurement_noise_adaptation"]["enabled"], name.endswith("A"))
            self.assertEqual(pipeline["comparison_mode"], "deterministic" if name.startswith("D") else "frozen_gaussian")
        self.assertEqual(self.study, before)

    def test_hidden_schedule_does_not_enter_public_configuration(self):
        effective = effective_setup(self.study)
        public = {k: v for k, v in effective.items() if k != "evaluator_sensor_settings"}
        forbidden = {"noise_interval_s", "noise_std_multiplier", "dropout_interval_s", "degradation_interval_s",
                     "degradation_std_multiplier", "process_force_seed", "sensor_seed", "grasp_seeds", "sensor_seeds", "scenarios"}
        def keys(value):
            if isinstance(value, dict):
                return set(value) | set().union(*(keys(v) for v in value.values()))
            if isinstance(value, list):
                return set().union(*(keys(v) for v in value))
            return set()
        self.assertFalse(keys(public) & forbidden)
        self.assertEqual(effective["public_sensor_settings"]["camera_delay_s"], 0.)
        for settings in effective["evaluator_sensor_settings"].values():
            self.assertEqual(settings["camera_delay_s"], 0.)
            self.assertEqual(settings["process_force_std_n"], 0.)

    def test_delay_joint_mode_and_mismatched_faults_rejected(self):
        delayed = copy.deepcopy(self.study)
        delayed["conditions"][2]["camera_delay_s"] = .3
        joint = copy.deepcopy(self.study)
        joint["pipelines"][0]["mode"] = "joint"
        mismatch = copy.deepcopy(self.study)
        mismatch["conditions"][2]["noise_std_multiplier"] = 5.
        for settings in (delayed, joint, mismatch):
            with self.assertRaises(ValueError):
                effective_setup(settings)

    def test_actual_sensor_wiring_boundaries_and_no_runtime_truth(self):
        effective = effective_setup(self.study)
        model, data, _, _, _ = create_episode(effective["task"], scene_config=effective["scene"])
        initial_time = data.time
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            result = sensor_wiring(model, data, effective, output)
            self.assertTrue(result["passed"])
            self.assertLess(result["maximum_matched_position_error_m"], 1e-12)
            self.assertEqual(result["conditions"]["S0"]["received_observations"], 240)
            self.assertEqual(result["conditions"]["S1"]["received_observations"], 240)
            self.assertEqual(result["conditions"]["S2"]["received_observations"], 216)
            self.assertEqual(result["conditions"]["S2"]["outage_ticks"], 12)
            with gzip.open(output / "sensor_wiring/S2/public_observations.json.gz", "rt") as stream:
                rows = json.load(stream)
            lookup = {row["arrival_time_s"]: row for row in rows}
            self.assertTrue(all(o is None for o in lookup[5.]["camera_observations"]))
            self.assertTrue(all(o is None for o in lookup[6.1]["camera_observations"]))
            self.assertTrue(all(o is not None for o in lookup[6.2]["camera_observations"]))
            self.assertEqual(set(rows[0]), {"arrival_time_s", "joint_position", "joint_velocity", "camera_observations"})
        self.assertEqual(data.time, initial_time)

    def test_output_directory_cannot_be_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            (output / "sentinel").write_text("preserve")
            with self.assertRaises(FileExistsError):
                prepare(CONFIG_DIR / "covariance_calibration_study_v1.json", output, render=False)
            self.assertEqual((output / "sentinel").read_text(), "preserve")


if __name__ == "__main__":
    unittest.main()
