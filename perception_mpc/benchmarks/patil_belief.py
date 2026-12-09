"""Independent numerical core for Patil et al., ICRA 2014.

Source: https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf
Equations (3), (5), (6), (10), (11), and Section V. This is NOT the full
SQP/homotopy MPC algorithm, a native-task reproduction, or a Franka adapter.
No author source code is incorporated. Numerical parameters have no defaults:
the original arm geometry/noise/settings have not all been recovered.
"""

from dataclasses import dataclass
from enum import Enum
import math

import numpy as np
from scipy.special import expit, log_ndtr


def _vector(value, name, size=None):
    result = np.asarray(value, dtype=float)
    if result.ndim != 1 or not result.size or not np.isfinite(result).all():
        raise ValueError(f"{name} must be a nonempty finite vector")
    if size is not None and result.size != size:
        raise ValueError(f"{name} must have {size} entries")
    return result.copy()


def _matrix(value, name, rows=None):
    result = np.asarray(value, dtype=float)
    if result.ndim != 2 or not result.size or not np.isfinite(result).all():
        raise ValueError(f"{name} must be a nonempty finite matrix")
    if rows is not None and result.shape[0] != rows:
        raise ValueError(f"{name} must have {rows} rows")
    return result.copy()


def _symmetric_psd(value, name, size):
    result = _matrix(value, name, size)
    if result.shape[1] != size:
        raise ValueError(f"{name} must be square")
    scale = max(float(np.max(np.abs(result))), np.finfo(float).tiny)
    tolerance = 128 * np.finfo(float).eps * scale * size
    if np.max(np.abs(result - result.T)) > tolerance:
        raise ValueError(f"{name} must be symmetric")
    result = (result + result.T) / 2
    if np.linalg.eigvalsh(result)[0] < -tolerance:
        raise ValueError(f"{name} must be positive semidefinite")
    return result


@dataclass(frozen=True)
class GaussianBelief:
    mean: np.ndarray
    covariance: np.ndarray

    def __post_init__(self):
        mean = _vector(self.mean, "mean")
        covariance = _symmetric_psd(self.covariance, "covariance", mean.size)
        mean.setflags(write=False)
        covariance.setflags(write=False)
        object.__setattr__(self, "mean", mean)
        object.__setattr__(self, "covariance", covariance)


def principal_covariance_root(covariance):
    """Symmetric PSD principal root, not the lower Cholesky factor (Section III).

    Only negative eigenvalues within the input roundoff tolerance are set to
    zero. There is no positive variance floor or numerical jitter.
    """
    value = np.asarray(covariance, dtype=float)
    if value.ndim != 2:
        raise ValueError("covariance must be a matrix")
    value = _symmetric_psd(value, "covariance", value.shape[0])
    eigenvalues, eigenvectors = np.linalg.eigh(value)
    return (eigenvectors * np.sqrt(np.maximum(eigenvalues, 0))) @ eigenvectors.T


def pack_belief(belief):
    """Mean followed by lower triangle of the principal root, column by column."""
    root = principal_covariance_root(belief.covariance)
    entries = [root[row, col] for col in range(root.shape[0])
               for row in range(col, root.shape[0])]
    return np.concatenate((belief.mean, entries))


def unpack_belief(packed, state_dimension):
    if type(state_dimension) is not int or state_dimension < 1:
        raise ValueError("state_dimension must be a positive integer")
    n = state_dimension
    values = _vector(packed, "packed belief", n + n * (n + 1) // 2)
    root = np.zeros((n, n))
    index = n
    for col in range(n):
        for row in range(col, n):
            root[row, col] = root[col, row] = values[index]
            index += 1
    _symmetric_psd(root, "principal root", n)
    return GaussianBelief(values[:n], root @ root.T)


def sensing_weight(signed_distance, alpha):
    """Eq. (5): negative distance is visible; zero has relaxed weight 1/2.

    This weight is a noise-scaling relaxation, NOT a packet-arrival probability.
    Even as alpha grows, a point exactly on the boundary cannot meet a binary
    agreement tolerance smaller than 1/2.
    """
    distance = np.asarray(signed_distance, dtype=float)
    if not np.isfinite(distance).all() or not math.isfinite(alpha) or alpha <= 0:
        raise ValueError("distance must be finite and alpha finite and positive")
    with np.errstate(over="ignore"):
        return expit(-alpha * distance)


@dataclass(frozen=True)
class MeasurementUpdate:
    belief: GaussianBelief
    gain: np.ndarray


def masked_measurement_update(prior, measurement_jacobian, noise_factor,
                              availability, innovation=None):
    """Eq. (3e), with optional actual innovation from Eq. (6a).

    V = noise_factor @ noise_factor.T must be positive definite. The covariance
    subtraction uses a symmetric solve; no variance floor is added. Fractional
    availability is allowed only for maximum-likelihood prediction. An execution
    innovation requires binary availability; NaNs are allowed only in absent
    channels and are never used as measurements.

    This implements the literal source gain, including for correlated noise.
    Binary partial availability is equivalent to deleting measurement rows for
    independent channel noise; that equivalence is NOT asserted for arbitrary
    correlated noise. See the admission manifest before extending sensor models.
    """
    n = prior.mean.size
    h = _matrix(measurement_jacobian, "measurement_jacobian")
    if h.shape[1] != n:
        raise ValueError("measurement_jacobian has wrong state dimension")
    m = h.shape[0]
    factor = _matrix(noise_factor, "noise_factor", m)
    delta = _vector(availability, "availability", m)
    if np.any((delta < 0) | (delta > 1)):
        raise ValueError("availability must be in [0, 1]")
    noise = factor @ factor.T
    try:
        np.linalg.cholesky(noise)
    except np.linalg.LinAlgError as exc:
        raise ValueError("measurement noise covariance must be positive definite") from exc
    residual = np.zeros(m)
    if innovation is not None:
        if np.any((delta != 0) & (delta != 1)):
            raise ValueError("execution innovation requires binary availability")
        supplied = np.asarray(innovation, dtype=float)
        if supplied.shape != (m,) or not np.isfinite(supplied[delta == 1]).all():
            raise ValueError("innovation must be finite in observed channels")
        residual = np.where(delta == 0, 0, supplied)
    pht = prior.covariance @ h.T
    cross = pht * delta[None, :]
    system = (h @ pht) * delta[:, None] * delta[None, :] + noise
    solved = np.linalg.solve(system, cross.T)
    gain = solved.T * delta[None, :]
    covariance = prior.covariance - cross @ solved
    return MeasurementUpdate(
        GaussianBelief(prior.mean + gain @ residual, (covariance + covariance.T) / 2),
        gain,
    )


@dataclass(frozen=True)
class PlanarArmModel:
    """Eqs. (10)/(11) only; geometry, visibility and optimizer are separate.

    Last two states are the object's world position. With a rotating camera the
    fourth state/control is camera angle/angular speed. In Eq. (11b) object
    observations remain world-axis offsets from the camera base; camera rotation
    changes visibility, not these measured coordinates. All numerical inputs
    must be supplied and labeled in the eventual reconstruction configuration.
    """
    dt: float
    camera_position: np.ndarray
    process_noise_factor: np.ndarray
    measurement_noise_factor: np.ndarray
    rotating_camera: bool = False

    def __post_init__(self):
        if not math.isfinite(self.dt) or self.dt <= 0:
            raise ValueError("dt must be finite and positive")
        if type(self.rotating_camera) is not bool:
            raise ValueError("rotating_camera must be boolean")
        for name, value in (
            ("camera_position", _vector(self.camera_position, "camera_position", 2)),
            ("process_noise_factor", _matrix(self.process_noise_factor, "process_noise_factor", self.nx)),
            ("measurement_noise_factor", _matrix(self.measurement_noise_factor, "measurement_noise_factor", self.nx)),
        ):
            value.setflags(write=False)
            object.__setattr__(self, name, value)

    @property
    def nx(self):
        return 6 if self.rotating_camera else 5

    @property
    def nu(self):
        return self.nx - 2

    def dynamics_jacobians(self):
        b = np.zeros((self.nx, self.nu))
        b[:self.nu] = np.eye(self.nu) * self.dt
        return np.eye(self.nx), b

    def predict(self, belief, control):
        if belief.mean.size != self.nx:
            raise ValueError("belief has wrong state dimension")
        control = _vector(control, "control", self.nu)
        a, b = self.dynamics_jacobians()
        factor = self.process_noise_factor
        return GaussianBelief(a @ belief.mean + b @ control,
                              a @ belief.covariance @ a.T + factor @ factor.T)

    def expected_observation(self, state):
        observation = _vector(state, "state", self.nx)
        observation[-2:] -= self.camera_position
        return observation

    def forecast(self, belief, control, sensing_distance, alpha):
        """One ML belief step. Distance callback receives the NEW candidate mean.

        The callback must implement the task's current geometry; this module
        supplies no native arm-occlusion reconstruction. Encoders stay available;
        the two object channels share the relaxed camera visibility weight.
        """
        predicted = self.predict(belief, control)
        distance = np.asarray(sensing_distance(predicted.mean), dtype=float)
        if distance.ndim != 0:
            raise ValueError("sensing_distance must return a scalar")
        delta = np.ones(self.nx)
        delta[-2:] = sensing_weight(distance, alpha)
        return masked_measurement_update(predicted, np.eye(self.nx),
                                         self.measurement_noise_factor, delta).belief


def truncate_halfspace(belief, normal, bound):
    """Section V: exact first two conditional moments for normal @ x <= bound.

    The resulting Gaussian moment-matches a non-Gaussian conditional density.
    Sequential calls for a general intersection are an order-dependent
    approximation, not exact multivariate truncation. Extreme tails that lose
    numerical precision fail explicitly instead of adding variance floors.
    """
    normal = _vector(normal, "normal", belief.mean.size)
    length = float(np.linalg.norm(normal))
    if not math.isfinite(bound) or not math.isfinite(length) or length == 0:
        raise ValueError("bound must be finite and normal nonzero")
    normal = normal / length
    bound = bound / length
    projected_mean = float(normal @ belief.mean)
    variance = float(normal @ belief.covariance @ normal)
    if variance <= 0:
        if projected_mean > bound:
            raise ValueError("conditioning event has zero probability")
        return belief
    sigma = math.sqrt(variance)
    threshold = (bound - projected_mean) / sigma
    if not math.isfinite(threshold):
        raise ValueError("conditioning threshold is outside finite precision")
    mills = math.exp(-0.5 * threshold * threshold - 0.5 * math.log(2 * math.pi)
                     - float(log_ndtr(threshold)))
    reduction = mills * (mills + threshold)
    if not math.isfinite(reduction) or not 0 <= reduction < 1:
        raise ValueError("truncated moments lost precision in an extreme tail")
    cross = belief.covariance @ normal / sigma
    mean = belief.mean - cross * mills
    covariance = belief.covariance - np.outer(cross, cross) * reduction
    return GaussianBelief(mean, (covariance + covariance.T) / 2)


class MissingObservationCause(str, Enum):
    GEOMETRIC_NONDETECTION = "geometric_nondetection"
    CAMERA_DROPOUT = "camera_dropout"
    PACKET_LOSS = "packet_loss"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class NondetectionUpdate:
    belief: GaussianBelief
    applied_constraints: int
    reason: str


def condition_on_nondetection(belief, normals, bounds, *, cause, expected_visible):
    """Apply Section V's negative-observation step only with suitable metadata.

    GEOMETRIC_NONDETECTION means acquisition completed under an ideal/reliable
    detection model. It must NOT be inferred merely from an absent packet. The
    caller supplies a local convex approximation of the sensing complement;
    deriving that approximation from arm occlusion is not implemented here.
    No geometric conditioning is performed for transport loss, camera dropout,
    unknown cause, or an object not expected to be visible. Mixtures of unknown
    failure causes need a different likelihood model, not this native update.
    """
    cause = MissingObservationCause(cause)
    if type(expected_visible) is not bool:
        raise ValueError("expected_visible must be boolean")
    if cause is not MissingObservationCause.GEOMETRIC_NONDETECTION:
        return NondetectionUpdate(belief, 0, cause.value)
    if not expected_visible:
        return NondetectionUpdate(belief, 0, "not_expected_visible")
    normals = _matrix(normals, "normals")
    if normals.shape[1] != belief.mean.size:
        raise ValueError("normals have wrong state dimension")
    bounds = _vector(bounds, "bounds", normals.shape[0])
    result = belief
    for normal, bound in zip(normals, bounds):
        result = truncate_halfspace(result, normal, bound)
    return NondetectionUpdate(result, len(bounds), "geometric_nondetection")
