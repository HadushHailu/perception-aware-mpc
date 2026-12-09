"""Primal/dual admission of the polished convex QP, independent of seed status.

This is a finite-tolerance numerical check. It does not change or regularize the
QP and does not replace nonlinear merit, homotopy or plan acceptance checks.
"""
import numpy as np


QP_CERTIFICATE_TOLERANCES = {
    'primal': 1e-7, 'stationarity': 1e-5, 'complementarity': 1e-5,
    'dual_nonnegative': 1e-10, 'inactive_dual': 1e-10,
    'hessian_relative_roundoff': 1e-12,
}


def polished_qp_certificate(h, g, a, lba, lbx, ubx, x, multipliers):
    """Check min .5*x'Hx+g'x with [A; I; -I] multipliers >= 0.

Infinite lower/upper bounds mean absent rows, whose multipliers must be zero.
The original primal/stationarity/complementarity thresholds are preserved.
Additional shape, finite, sign and Hessian checks reject invalid certificates.
"""
    tolerance = QP_CERTIFICATE_TOLERANCES
    checks, metrics = {}, {}
    try:
        h, g, a, lba, lbx, ubx, x, multipliers = [np.asarray(v, dtype=float) for v in
                                               [h, g, a, lba, lbx, ubx, x, multipliers]]
        n, m = g.size, lba.size
        checks['dimensions'] = bool(n > 0 and g.shape == x.shape == lbx.shape == ubx.shape == (n,)
                                    and h.shape == (n, n) and a.shape == (m, n)
                                    and lba.shape == (m,) and multipliers.shape == (m + 2 * n,))
        if not checks['dimensions']:
            raise ValueError('Invalid QP dimensions')
        checks['finite_data_and_solution'] = all(np.isfinite(v).all() for v in [h, g, a, x, multipliers])
        bounds = np.r_[lba, lbx, -ubx]
        checks['valid_bounds'] = bool(not np.isnan(bounds).any() and not np.isposinf(bounds).any()
                                     and np.all(lbx <= ubx))
        if not checks['finite_data_and_solution'] or not checks['valid_bounds']:
            raise ValueError('Nonfinite data or invalid bounds')
        rows = np.vstack((a, np.eye(n), -np.eye(n)))
        finite = np.isfinite(bounds)
        slack = rows[finite] @ x - bounds[finite]
        scale = max(1., float(np.max(abs(h))))
        metrics = {
            'primal_violation': float(np.max(np.maximum(-slack, 0), initial=0.)),
            'stationarity_residual': float(np.max(abs(h @ x + g - rows.T @ multipliers))),
            'complementarity': float(np.max(abs(slack * multipliers[finite]), initial=0.)),
            'minimum_multiplier': float(np.min(multipliers, initial=0.)),
            'unbounded_row_multiplier_inf': float(np.max(abs(multipliers[~finite]), initial=0.)),
            'hessian_symmetry_error': float(np.max(abs(h - h.T))),
            'hessian_min_eigenvalue': float(np.linalg.eigvalsh((h + h.T) / 2)[0]),
            'hessian_roundoff_tolerance': tolerance['hessian_relative_roundoff'] * scale,
            'objective': float(.5 * x @ h @ x + g @ x),
        }
        checks.update(
            primal_feasibility=metrics['primal_violation'] <= tolerance['primal'],
            stationarity=metrics['stationarity_residual'] <= tolerance['stationarity'],
            complementarity=metrics['complementarity'] <= tolerance['complementarity'],
            nonnegative_duals=metrics['minimum_multiplier'] >= -tolerance['dual_nonnegative'],
            unbounded_rows_have_zero_dual=metrics['unbounded_row_multiplier_inf'] <= tolerance['inactive_dual'],
            symmetric_hessian=metrics['hessian_symmetry_error'] <= metrics['hessian_roundoff_tolerance'],
            positive_semidefinite_hessian=metrics['hessian_min_eigenvalue'] >= -metrics['hessian_roundoff_tolerance'],
            finite_residuals=all(np.isfinite(v) for v in metrics.values()))
    except (ValueError, TypeError, np.linalg.LinAlgError) as exc:
        checks['well_formed_certificate'] = False
        metrics['error'] = str(exc)
    return {'passed': bool(checks and all(checks.values())),
            'checks': {key: bool(value) for key, value in checks.items()},
            'metrics': metrics, 'tolerances': dict(tolerance),
            'basis': 'polished_primal_dual_certificate_not_original_SLSQP_success_flag'}
