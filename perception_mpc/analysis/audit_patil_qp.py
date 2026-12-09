"""Independent algebraic checks of complete saved QPs; no optimizer calls.

For min .5*x'Hx+g'x, A*x >= lba, lbx <= x <= ubx, recorded nonnegative
multipliers are ordered [linear lower, variable lower, variable upper].
This checker deliberately does not import the controller's certificate code.
"""
import argparse
import json
from pathlib import Path

import numpy as np


def audit_arrays(data):
    checks, metrics = {}, {}
    try:
        h, g, a = (np.asarray(data[key], dtype=float) for key in ['h', 'g', 'a'])
        b, lo, hi = (np.asarray(data[key], dtype=float) for key in ['lba', 'lbx', 'ubx'])
        x, dual = (np.asarray(data[key], dtype=float) for key in ['polished_x', 'multipliers_all'])
        n, m = g.size, b.size
        checks['dimensions'] = (g.shape == x.shape == lo.shape == hi.shape == (n,)
                                and h.shape == (n, n) and a.shape == (m, n)
                                and b.shape == (m,) and dual.shape == (m + 2 * n,))
        if not checks['dimensions']:
            raise ValueError('Invalid QP dimensions')
        checks['finite_data_and_solution'] = all(np.isfinite(v).all() for v in [h, g, a, x, dual])
        checks['valid_bounds'] = bool(not np.isnan(np.r_[b, lo, hi]).any()
                                     and not np.isposinf(np.r_[b, lo]).any()
                                     and not np.isneginf(hi).any() and np.all(lo <= hi))
        if not checks['finite_data_and_solution'] or not checks['valid_bounds']:
            raise ValueError('Nonfinite data or invalid bounds')
        linear, lower, upper = dual[:m], dual[m:m + n], dual[m + n:]
        finite_b, finite_lo, finite_hi = np.isfinite(b), np.isfinite(lo), np.isfinite(hi)
        slacks = np.r_[(a @ x - b)[finite_b], (x - lo)[finite_lo], (hi - x)[finite_hi]]
        weights = np.r_[linear[finite_b], lower[finite_lo], upper[finite_hi]]
        absent = np.r_[linear[~finite_b], lower[~finite_lo], upper[~finite_hi]]
        symmetric = (h + h.T) / 2
        scale = max(1., float(np.max(abs(h), initial=0.)))
        metrics = {'primal_violation': float(max(0., -np.min(slacks, initial=0.))),
                   'stationarity_residual': float(np.max(abs(h @ x + g - a.T @ linear - lower + upper), initial=0.)),
                   'complementarity': float(np.max(abs(weights * slacks), initial=0.)),
                   'minimum_multiplier': float(np.min(dual, initial=0.)),
                   'unbounded_row_multiplier_inf': float(np.max(abs(absent), initial=0.)),
                   'hessian_symmetry_error': float(np.max(abs(h - h.T), initial=0.)),
                   'hessian_min_eigenvalue': float(np.linalg.eigvalsh(symmetric)[0]),
                   'hessian_roundoff_tolerance': 1e-12 * scale,
                   'objective': float(.5 * x @ h @ x + g @ x)}
        checks.update(
            primal_feasibility=metrics['primal_violation'] <= 1e-7,
            stationarity=metrics['stationarity_residual'] <= 1e-5,
            complementarity=metrics['complementarity'] <= 1e-5,
            nonnegative_duals=metrics['minimum_multiplier'] >= -1e-10,
            unbounded_rows_have_zero_dual=metrics['unbounded_row_multiplier_inf'] <= 1e-10,
            symmetric_hessian=metrics['hessian_symmetry_error'] <= metrics['hessian_roundoff_tolerance'],
            positive_semidefinite_hessian=metrics['hessian_min_eigenvalue'] >= -metrics['hessian_roundoff_tolerance'],
            finite_residuals_and_objective=all(np.isfinite(v) for v in metrics.values()))
    except (ValueError, KeyError, TypeError, np.linalg.LinAlgError) as exc:
        checks['well_formed_certificate'] = False
        metrics['error'] = str(exc)
    checks = {key: bool(value) for key, value in checks.items()}
    return {'passed': bool(checks and all(checks.values())), 'checks': checks, 'metrics': metrics,
            'scope': 'finite_tolerance_KKT_checks_for_saved_convex_QP_not_nonlinear_plan_acceptance',
            'optimizer_calls': 0, 'plant_calls': 0}


def audit_file(path):
    with np.load(path, allow_pickle=False) as data:
        return audit_arrays(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qp', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = audit_file(args.qp)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps(report))
    if not report['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
