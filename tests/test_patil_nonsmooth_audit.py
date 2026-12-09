"""Saved-certificate algebra and tampering regressions; no new solve."""
import copy
import json
from pathlib import Path
import unittest

from perception_mpc.analysis.audit_patil_nonsmooth import audit_certificate


ROOT = Path(__file__).resolve().parents[1]


class PatilNonsmoothAuditChecks(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        self.fixture = json.loads((ROOT / 'tests/fixtures/patil_nonsmooth_certificate.json').read_text())

    def audit(self, row):
        return audit_certificate(self.config, self.fixture['prior'], self.fixture['alpha'], row)

    def test_saved_finite_neighborhood_certificate_passes_independent_algebra(self):
        result = self.audit(self.fixture['record'])
        self.assertTrue(result['passed'], result)
        self.assertLessEqual(result['residual_inf'], 1e-5)

    def test_modified_convex_or_normal_multipliers_are_rejected(self):
        row = copy.deepcopy(self.fixture['record'])
        row['physical_stationarity']['branch_weights'][0][0] += .1
        self.assertFalse(self.audit(row)['passed'])
        row = copy.deepcopy(self.fixture['record'])
        row['physical_stationarity']['multipliers'][0] += 1.
        self.assertFalse(self.audit(row)['passed'])

    def test_coarse_or_out_of_neighborhood_samples_cannot_certify_convergence(self):
        row = copy.deepcopy(self.fixture['record'])
        row['sampling_radius_rad'] = 1e-4
        self.assertFalse(self.audit(row)['passed'])
        row = copy.deepcopy(self.fixture['record'])
        row['bundle_model']['sampling_notes'][0]['sample_poses'][0][0] += .001
        self.assertFalse(self.audit(row)['passed'])


if __name__ == '__main__':
    unittest.main()
