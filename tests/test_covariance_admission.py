"""Admission scope, nominal stopping requirements and held-window denominators."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from perception_mpc.analysis.analyze_covariance_admission import nominal_passes, window_metrics
from perception_mpc.experiments.prepare_covariance_setup import effective_setup
from perception_mpc.experiments.run_covariance_admission import preflight, validate_config, verify_frozen, verify_prior
from perception_mpc.paths import ROOT, CONFIG_DIR
from perception_mpc.simulation.recording import sha256


class AdmissionChecks(unittest.TestCase):
    def test_finite_predeclared_cases_and_fail_closed_scope(self):
        config = json.loads((CONFIG_DIR / "covariance_manipulation_admission_v1.json").read_text())
        validate_config(config)
        for key, value in (("maximum_robot_episodes", 13), ("fresh_evaluation_allowed", True),
                           ("retry_failed_cases", True), ("grasp_seed", 902),
                           ("stop_after_first_nominal_admission_failure", False)):
            changed = copy.deepcopy(config)
            changed[key] = value
            with self.assertRaises(ValueError):
                validate_config(changed)

    def test_nominal_requires_completion_clearance_and_reliability(self):
        score = dict(physical_task_success=True, optimizer_rejections=0, optimizer_calls=140)
        self.assertTrue(nominal_passes(score, .001))
        self.assertFalse(nominal_passes(score, .00099))
        self.assertFalse(nominal_passes({**score, "physical_task_success": False}, .01))
        self.assertFalse(nominal_passes({**score, "optimizer_rejections": 1}, .01))
        self.assertFalse(nominal_passes({**score, "optimizer_calls": 0}, .01))

    def test_phase_boundaries_and_missing_exposure_not_filled(self):
        def row(t, held=True):
            return dict(time_s=t, held=held, nees=1., squared_error_m2=1e-6, volume_95_mm3=20.)
        rows = [row(3.9), row(4.), row(6.9), row(7.), row(7.1, False)]
        result = window_metrics(rows, 4., 7.)
        self.assertEqual(result["updates"], 2)
        self.assertAlmostEqual(result["rmse_mm"], 1.)
        self.assertEqual(window_metrics(rows, 5., 6.2)["updates"], 0)
        self.assertIsNone(window_metrics(rows, 5., 6.2)["coverage"])

    def test_completed_estimator_archive_is_unchanged(self):
        self.assertTrue(verify_prior(ROOT / "results/covariance_estimator_study_v2")["passed"])

    def test_instantiated_controllers_match_qualified_estimators(self):
        study = json.loads((CONFIG_DIR / "covariance_calibration_study_v1.json").read_text())
        motion = json.loads((ROOT / "results/motion_covariance_calibration_v1/calibrated_model.json").read_text())
        result = preflight(effective_setup(study), motion)
        self.assertTrue(result["passed"])
        self.assertEqual(result["MPC_calls"], 0)
        self.assertEqual(result["new_robot_episodes"], 0)
        for name, controller in result["instantiated"].items():
            self.assertEqual(controller["adaptive"], name.endswith("A"))
            self.assertFalse(controller["backend_built"])
            self.assertEqual(controller["solver_cpu_limit_s"], 5.)

    def test_freeze_rejects_changed_manifest(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            (output / "frozen.json").write_text("{}")
            (output / "frozen.sha256").write_text(sha256(output / "frozen.json"))
            (output / "frozen.json").write_text('{"changed": true}')
            with self.assertRaisesRegex(ValueError, "checksum"):
                verify_frozen(output)


if __name__ == "__main__":
    unittest.main()
