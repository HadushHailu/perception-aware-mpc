"""Local Gaussian clearance projection with fixed covariance during a solve."""
import numpy as np


def box_distance_hessian(point, center, half_size, direction):
    """Piecewise Hessian of the box signed distance, away from feature switches.

    Outside: differentiate the normal of the closest face/edge/corner. Inside:
    the selected nearest-face branch is affine. Face ties and entry into a new
    active feature remain nonsmooth, as in the underlying signed distance.
    """
    excess = np.abs(point-center)-half_size
    outside = np.maximum(excess, 0.)
    distance = np.linalg.norm(outside)
    if distance <= 1e-12:
        return np.zeros((3, 3))
    return (np.diag((excess > 0).astype(float))-np.outer(direction, direction))/distance


def gaussian_directional_margin(covariance, normal, quantile, normal_jacobian=None):
    """Return z*sqrt(n'C n) and its point derivative through a changing normal.

    Covariance is fixed. For a box, normal_jacobian is its distance Hessian.
    This does not validate the assumed Gaussian law or empirical covariance.
    """
    variance = max(float(normal @ covariance @ normal), 0.)
    sigma = np.sqrt(variance)
    gradient = np.zeros(3)
    if normal_jacobian is not None and sigma > 1e-12:
        gradient = quantile*(normal_jacobian.T @ covariance @ normal)/sigma
    return quantile*sigma, gradient
