"""CC-VPSTO Eq. (10) and joint-path counts; not the complete planner.

Independent implementation from arXiv:2402.01370v4, Sections 4.2--4.4.
The binomial bound is for a fixed candidate independent of the test samples.
Optimizing on those same samples does not provide an unconditional certificate.
This module neither verifies the paper's receding-horizon assumption nor claims
closed-loop/recursive safety. Keep these limits in the eventual adapter.
"""
import math

import numpy as np
from scipy.stats import binom


def confidence_violation_limit(sample_count, risk_eta, confidence_beta):
    """Largest k with BinomialCDF(k; N, eta) <= beta, or -1 if none exists.

    A -1 result is deliberately infeasible even at zero observed violations;
    clamping it to zero would silently remove the requested confidence padding.
    """
    if type(sample_count) is not int or sample_count < 1:
        raise ValueError("sample_count must be a positive integer")
    if not all(math.isfinite(value) and 0 < value < 1 for value in (risk_eta, confidence_beta)):
        raise ValueError("eta and beta must be finite and strictly between zero and one")
    lower, upper, accepted = 0, sample_count - 1, -1
    while lower <= upper:
        candidate = (lower + upper) // 2
        if binom.cdf(candidate, sample_count, risk_eta) <= confidence_beta:
            accepted, lower = candidate, candidate + 1
        else:
            upper = candidate - 1
    return accepted


def joint_path_violation_count(clearances):
    """Count paths with any negative clearance, not colliding time points.

    First axis indexes independent disturbance trajectories. All remaining axes
    (times, geometry pairs, constraints) belong to that same sample path.
    """
    values = np.asarray(clearances, dtype=float)
    if values.ndim < 2 or not values.size or any(size == 0 for size in values.shape):
        raise ValueError("Expected a nonempty sample-by-time/constraint array")
    if not np.isfinite(values).all():
        raise ValueError("Nonfinite constraints must not pass a chance-constraint check")
    return int(np.any(values.reshape(values.shape[0], -1) < 0, axis=1).sum())
