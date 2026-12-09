"""Frozen study integrity and independent statistical aggregation checks."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from perception_mpc.analysis.analyze_covariance_study import (
    bootstrap_weights, first_sustained, paired_absolute_coverage_contrast, score_arrays,
)
from perception_mpc.experiments.run_covariance_estimator_study import audit_seeds, validate_protocol, verify_sources
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.recording import sha256


class CovarianceStudyChecks(unittest.TestCase):
    def test_absolute_error_is_taken_per_seed_before_averaging(self):
        weights = np.array([[1., 0.], [0., 1.], [.5, .5]])
        result = paired_absolute_coverage_contrast([.90, 1.], [.95, .95], weights)
        self.assertAlmostEqual(result["estimate"], .05)
        self.assertNotAlmostEqual(result["estimate"], abs(np.mean([.90, 1.]) - .95))

    def test_bootstrap_weights_keep_whole_paired_blocks(self):
        weights = bootstrap_weights(5, 100, 67)
        np.testing.assert_allclose(weights.sum(axis=1), 1.)
        np.testing.assert_allclose(weights * 5, np.round(weights * 5))
        np.testing.assert_array_equal(weights, bootstrap_weights(5, 100, 67))

    def test_joint_whitening_and_logdet_use_full_covariance(self):
        lower = np.array([[2., 0., 0.], [.4, 1., 0.], [.2, -.1, .5]])
        covariance = lower @ lower.T
        error = lower @ np.array([1., 2., 3.])
        scored = score_arrays(error, covariance)
        self.assertAlmostEqual(float(scored["nees"]), 14.)
        self.assertAlmostEqual(float(scored["logdet"]), np.linalg.slogdet(covariance)[1])
        with self.assertRaises(np.linalg.LinAlgError):
            score_arrays(error, np.diag([1., 1., -1.]))

    def test_recovery_requires_sustained_band_and_handles_censoring(self):
        times = np.arange(10) * .1
        values = np.array([.95, .95, .80, .95, .95, .95, .95, .95, .95, .95])
        result = first_sustained(times, values, 0., 1., .925, .975, 5)
        self.assertAlmostEqual(result["time_s"], .3)
        self.assertTrue(first_sustained(times, values, .8, 1., .925, .975, 5)["censored"])

    def test_seed_audit_finds_recorded_seed_fields_and_excludes_protocol(self):
        config = dict(seed_base=760000000, independent_seed_blocks=300)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "configs").mkdir()
            protocol = root / "configs/protocol.json"
            protocol.write_text(json.dumps(config))
            self.assertTrue(audit_seeds(config, protocol, root)["passed"])
            (root / "configs/old.json").write_text(json.dumps({"sensor_seed": 760000123}))
            self.assertFalse(audit_seeds(config, protocol, root)["passed"])

    def test_frozen_source_changes_and_scope_expansion_are_rejected(self):
        config = json.loads((CONFIG_DIR / "covariance_estimator_study_v2.json").read_text())
        validate_protocol(config)
        config["independent_seed_blocks"] = 301
        with self.assertRaises(ValueError):
            validate_protocol(config)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "source.py"
            path.write_text("original")
            frozen = {"source_sha256": {"source.py": sha256(path)}}
            verify_sources(frozen, root)
            path.write_text("changed")
            with self.assertRaises(ValueError):
                verify_sources(frozen, root)


if __name__ == "__main__":
    unittest.main()
