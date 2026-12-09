"""Certificate/acceptance regressions; captured QPs are checked without solving."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.optimize import OptimizeResult

from perception_mpc.analysis.audit_patil_qp import audit_arrays
from perception_mpc.benchmarks.patil_mpc import TrustRegionSQP
from perception_mpc.benchmarks.patil_qp_certificate import polished_qp_certificate


FIXTURES = Path(__file__).parent / 'fixtures'


def certify(data):
    return polished_qp_certificate(*(data[k] for k in
        ['h', 'g', 'a', 'lba', 'lbx', 'ubx', 'polished_x', 'multipliers_all']))


def unconstrained():
    return {'h': np.eye(2), 'g': np.zeros(2), 'a': np.empty((0, 2)), 'lba': np.empty(0),
            'lbx': np.full(2, -np.inf), 'ubx': np.full(2, np.inf),
            'polished_x': np.zeros(2), 'multipliers_all': np.zeros(4)}


class QPCertificateChecks(unittest.TestCase):
    def test_both_actual_rejected_polished_QPs_pass_independent_checks(self):
        for camera in ['fixed', 'rotating']:
            with self.subTest(camera=camera), np.load(FIXTURES / f'patil_{camera}_polished_qp.npz') as q:
                self.assertTrue(certify(q)['passed'])
                self.assertTrue(audit_arrays(q)['passed'])

    def test_bound_violation_cannot_pass(self):
        data = unconstrained()
        data['ubx'][0] = -.1
        self.assertFalse(certify(data)['checks']['primal_feasibility'])
        self.assertFalse(audit_arrays(data)['passed'])

    def test_negative_dual_cannot_pass(self):
        data = unconstrained()
        data['multipliers_all'][0] = -1.
        self.assertFalse(certify(data)['checks']['nonnegative_duals'])
        self.assertFalse(audit_arrays(data)['passed'])

    def test_unbounded_row_duals_cannot_cancel_and_hide_missing_certificate(self):
        data = unconstrained()
        data['multipliers_all'][0] = data['multipliers_all'][2] = 1.
        result = certify(data)
        self.assertTrue(result['checks']['stationarity'])
        self.assertFalse(result['checks']['unbounded_rows_have_zero_dual'])
        self.assertFalse(audit_arrays(data)['passed'])

    def test_nonstationarity_and_noncomplementarity_are_rejected(self):
        data = unconstrained()
        data['g'][0] = 1e-3
        self.assertFalse(certify(data)['checks']['stationarity'])
        data = unconstrained()
        data['lbx'][0] = -1.
        data['g'][0] = data['multipliers_all'][0] = 1e-3
        result = certify(data)
        self.assertTrue(result['checks']['stationarity'])
        self.assertFalse(result['checks']['complementarity'])
        self.assertFalse(audit_arrays(data)['passed'])

    def test_stationary_maximum_and_asymmetric_hessian_are_rejected(self):
        data = unconstrained()
        data['h'] = -np.eye(2)
        self.assertFalse(certify(data)['checks']['positive_semidefinite_hessian'])
        self.assertFalse(audit_arrays(data)['passed'])
        data = unconstrained()
        data['h'][0, 1] = 1e-4
        self.assertFalse(certify(data)['checks']['symmetric_hessian'])
        self.assertFalse(audit_arrays(data)['passed'])

    def test_nonfinite_and_malformed_data_are_rejected(self):
        for field in ['h', 'g', 'polished_x', 'multipliers_all', 'lbx']:
            with self.subTest(field=field):
                data = unconstrained()
                data[field].flat[0] = np.nan
                self.assertFalse(certify(data)['passed'])
                self.assertFalse(audit_arrays(data)['passed'])
        data = unconstrained()
        data['multipliers_all'] = np.zeros(3)
        self.assertFalse(certify(data)['passed'])
        self.assertFalse(audit_arrays(data)['passed'])

    def solve_mocked_seed(self, seed_success, wrong_polish=False):
        solver = TrustRegionSQP(SimpleNamespace(config={'solver': {'qp_max_iterations': 1000}}))
        class QRFailure:
            def __call__(self, **kwargs):
                return {'x': np.zeros(5), 'lam_a': np.zeros(4), 'lam_x': np.zeros(5)}

            def stats(self):
                return {'success': False, 'return_status': 'synthetic QR failure'}

        seed = OptimizeResult(x=np.zeros(5), success=seed_success, status=8,
                              message='synthetic seed status', nit=1)
        h, g, a = np.eye(5), np.r_[-1., np.zeros(4)], np.c_[np.zeros(4), np.eye(4)]
        lo, hi = np.r_[-1., np.zeros(4)], np.r_[.25, np.full(4, np.inf)]
        with patch.object(solver, '_qp', return_value=QRFailure()), \
             patch('perception_mpc.benchmarks.patil_mpc.minimize', return_value=seed):
            if wrong_polish:
                with patch.object(solver, 'polish_active_set', return_value=(np.zeros(5), 1)):
                    return solver.solve_qp(h, g, a, np.zeros(4), lo, hi)
            return solver.solve_qp(h, g, a, np.zeros(4), lo, hi)

    def test_unsuccessful_seed_status_can_yield_a_certified_polished_bound_solution(self):
        result, info = self.solve_mocked_seed(False)
        self.assertTrue(info['success'])
        self.assertFalse(info['slsqp_success'])
        self.assertTrue(info['certificate']['passed'])
        self.assertAlmostEqual(result['x'][0], .25)
        self.assertAlmostEqual(result['lam_x'][0], .75)

    def test_successful_seed_status_cannot_override_an_invalid_polished_result(self):
        _, info = self.solve_mocked_seed(True, wrong_polish=True)
        self.assertFalse(info['success'])
        self.assertTrue(info['slsqp_success'])
        self.assertFalse(info['certificate']['checks']['stationarity'])


if __name__ == '__main__':
    unittest.main()
