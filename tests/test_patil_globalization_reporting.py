"""Failed-certificate reporting and reporting-only recovery scope checks."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from perception_mpc.analysis.audit_patil_nonsmooth import audit_certificate
from perception_mpc.experiments.validate_patil_globalization import run
from tests.test_patil_nonsmooth import ROOT


class PatilGlobalizationReportingChecks(unittest.TestCase):
    def test_absent_residual_is_reported_as_failed_certificate(self):
        config = json.loads((ROOT / 'configs/patil_2014_reconstruction_v1.json').read_text())
        fixture = json.loads((ROOT / 'tests/fixtures/patil_nonsmooth_certificate.json').read_text())
        row = copy.deepcopy(fixture['record'])
        row['physical_stationarity']['residual_inf'] = None
        result = audit_certificate(config, fixture['prior'], fixture['alpha'], row)
        self.assertFalse(result['passed'])
        self.assertFalse(result['checks']['residual_record_matches'])

    def test_reporting_amendment_cannot_change_solver_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            amendment = Path(tmp) / 'amendment.json'
            amendment.write_text(json.dumps({'postprocessing_source_sha256': {
                'perception_mpc/benchmarks/patil_nonsmooth.py': 'changed'}}))
            with self.assertRaisesRegex(ValueError, 'reporting-only'):
                run(ROOT / 'configs/patil_globalization_validation_v1.json', Path(tmp) / 'output', amendment)
            self.assertFalse((Path(tmp) / 'output').exists())


if __name__ == '__main__':
    unittest.main()
