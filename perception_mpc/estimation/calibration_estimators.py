"""Matched position estimators for calibration experiments, independent of MPC.

VB: Särkkä and Nummenmaa (2009), equations 7-8 and Algorithm 1:
https://users.aalto.fi/~ssarkka/pub/vb-akf-ieee.pdf
Independently written from the equations; no author demonstration code copied.
Nominal-covariance whitening and absent-camera handling are our adapters.
"""
import copy

import numpy as np
from scipy.linalg import block_diag

from perception_mpc.estimation.grasp_prediction import (
    PositionMeasurement, PositionPredictor, grasp_measurement,
)
from perception_mpc.estimation.uncertainty import noise_shape, symmetric_psd


def checked_batch(measurements, now=None):
    """Validate a synchronized batch before modifying any filter state."""
    batch = list(measurements)
    names = set()
    stamp = None
    validated = []
    for obs in batch:
        if not isinstance(obs.camera, str) or not obs.camera or obs.camera in names:
            raise ValueError("Camera names must be nonempty and distinct within a capture")
        names.add(obs.camera)
        capture = float(obs.capture_time_s)
        if not np.isfinite(capture) or capture < 0:
            raise ValueError("Invalid capture timestamp")
        if (stamp is not None and abs(capture - stamp) > 1e-8) or (now is not None and abs(capture - now) > 1e-8):
            raise ValueError("This zero-delay interface requires one synchronized current capture")
        stamp = capture
        position, covariance = np.asarray(obs.position, dtype=float), np.asarray(obs.covariance, dtype=float)
        if position.shape != (3,) or covariance.shape != (3, 3) or not np.isfinite(position).all() or not np.isfinite(covariance).all():
            raise ValueError("Expected finite 3D positions and 3 by 3 covariances")
        if not np.allclose(covariance, covariance.T, atol=1e-14, rtol=1e-10):
            raise ValueError("Nominal measurement covariance must be symmetric")
        try:
            np.linalg.cholesky(covariance)
        except np.linalg.LinAlgError as error:
            raise ValueError("Nominal measurement covariance must be positive definite") from error
        validated.append(PositionMeasurement(obs.camera, capture, position.copy(), covariance.copy()))
    return validated


def camera_batch_to_grasp(observations, tool_position, tool_rotation, public_noise):
    """Shared preprocessing from captured camera extrinsics and encoder tool pose.

    Retains the existing controller's nominal noise-shape evaluation at the noisy
    measured position. This plug-in covariance is not a ground-truth covariance.
    The caller must supply the tool transform at capture; this study has no delay.
    """
    batch = []
    for obs in observations:
        if obs is None:
            continue
        measured = obs.world_pose()[0]
        covariance = noise_shape(measured, obs.camera_position_world, obs.camera_rotation_world,
                                 obs.camera_speed, obs.fovy, public_noise)[:3, :3]
        batch.append(grasp_measurement(PositionMeasurement(
            obs.camera, obs.capture_time_s, measured, covariance), tool_position, tool_rotation))
    return checked_batch(batch)


def fit_fixed_scale(development_pairs, bounds=(1., 100.)):
    """One shared R multiplier fitted using development pairs, without truth.

    Equal weight per available synchronized pair; no per-condition/test refits.
    The caller must separate development inputs from evaluation inputs.
    """
    bounds = np.asarray(bounds, dtype=float)
    if bounds.shape != (2,) or not np.isfinite(bounds).all() or not 0 < bounds[0] <= bounds[1]:
        raise ValueError("Invalid fixed-scale bounds")
    samples = []
    for measurements in development_pairs:
        batch = checked_batch(measurements)
        if len(batch) != 2:
            raise ValueError("Development fitting requires exactly two cameras per pair")
        difference = batch[0].position - batch[1].position
        covariance = batch[0].covariance + batch[1].covariance
        samples.append(float(difference @ np.linalg.solve(covariance, difference) / 3.))
    if not samples:
        raise ValueError("No development pairs supplied")
    raw = float(np.mean(samples))
    return dict(variance_scale=float(np.clip(raw, *bounds)), unconstrained_variance_scale=raw,
                pairs=len(samples), bounds=bounds.tolist(), weighting="equal_per_available_pair",
                uses_state_truth=False, fit_scope="caller_supplied_development_pairs_only")


def vb_linear_update(mean, covariance, design, observed, alpha_prior, beta_prior, iterations):
    """Algorithm 1 update from one fixed state prior, not repeated assimilation.

    R = diag(beta / alpha) is inverse expected precision. It is NOT the
    inverse-Gamma variance mean beta/(alpha-1). Alpha increments once per capture.
    """
    mean, covariance, design, observed = map(np.asarray, (mean, covariance, design, observed))
    alpha_prior, beta_prior = np.asarray(alpha_prior), np.asarray(beta_prior)
    if type(iterations) is not int or iterations < 1:
        raise ValueError("A positive integer iteration budget is required")
    channels, dimension = len(observed), len(mean)
    if (covariance.shape != (dimension, dimension) or design.shape != (channels, dimension)
            or alpha_prior.shape != (channels,) or beta_prior.shape != (channels,)
            or not all(np.isfinite(a).all() for a in (mean, covariance, design, observed, alpha_prior, beta_prior))
            or np.any(alpha_prior <= 0) or np.any(beta_prior <= 0)):
        raise ValueError("Invalid linear VB inputs")
    alpha = alpha_prior + .5
    beta = beta_prior.copy()
    residual = observed - design @ mean
    for _ in range(iterations):
        used_variance = beta / alpha
        noise = np.diag(used_variance)
        innovation = design @ covariance @ design.T + noise
        gain = np.linalg.solve(innovation, design @ covariance).T
        posterior_mean = mean + gain @ residual
        complement = np.eye(dimension) - gain @ design
        posterior_covariance = symmetric_psd(complement @ covariance @ complement.T + gain @ noise @ gain.T)
        posterior_residual = observed - design @ posterior_mean
        beta = beta_prior + .5 * (posterior_residual**2 + np.diag(design @ posterior_covariance @ design.T))
    return posterior_mean, posterior_covariance, alpha, beta, used_variance


class VBPositionPredictor(PositionPredictor):
    """Linear held-grasp VB-AKF with three whitened variance channels per camera."""
    def __init__(self, settings, camera_names, vb):
        settings = copy.deepcopy(settings)
        settings["measurement_noise_adaptation"] = dict(enabled=False)
        super().__init__("grasp_motion", np.zeros(3), np.eye(3), settings)
        self.cameras = tuple(camera_names)
        if not self.cameras or len(set(self.cameras)) != len(self.cameras) or any(not isinstance(c, str) or not c for c in self.cameras):
            raise ValueError("Declare distinct nonempty camera names")
        self.rho, self.period = float(vb["rho_per_period"]), float(vb["period_s"])
        self.iterations = vb["iterations"]
        alpha, beta = float(vb["alpha0"]), float(vb["beta0"])
        if (not np.isfinite([self.rho, self.period, alpha, beta]).all()
                or not 0 < self.rho <= 1 or min(self.period, alpha, beta) <= 0
                or type(self.iterations) is not int or self.iterations < 1):
            raise ValueError("Invalid VB prior, forgetting or iteration budget")
        self.alpha = {name: np.full(3, alpha) for name in self.cameras}
        self.beta = {name: np.full(3, beta) for name in self.cameras}
        self.last_update = None

    def validate_cameras(self, batch):
        if any(obs.camera not in self.cameras for obs in batch):
            raise ValueError("Unregistered camera")

    def predict(self, dt):
        if not np.isfinite(dt) or dt < 0:
            raise ValueError("Invalid prediction interval")
        factor = self.rho**(dt / self.period)
        if factor <= 0 or any(np.any(self.alpha[c] * factor <= 0) or np.any(self.beta[c] * factor <= 0) for c in self.cameras):
            raise ValueError("Noise-prior forgetting underflow")
        super().predict(dt)
        for name in self.cameras:
            self.alpha[name] *= factor
            self.beta[name] *= factor

    def effective_measurement_covariance(self, measurement):
        lower = np.linalg.cholesky(measurement.covariance)
        scale = self.beta[measurement.camera] / self.alpha[measurement.camera]
        return lower @ np.diag(scale) @ lower.T

    def update_batch(self, measurements):
        batch = sorted(checked_batch(measurements), key=lambda obs: obs.camera)
        self.validate_cameras(batch)
        if not batch:
            self.last_update = None
            return
        lower = [np.linalg.cholesky(obs.covariance) for obs in batch]
        design = np.vstack([np.linalg.solve(l, np.eye(3)) for l in lower])
        observed = np.concatenate([np.linalg.solve(l, obs.position) for l, obs in zip(lower, batch)])
        alpha_prior = np.concatenate([self.alpha[obs.camera] for obs in batch])
        beta_prior = np.concatenate([self.beta[obs.camera] for obs in batch])
        self.x, self.P, alpha, beta, used = vb_linear_update(
            self.x, self.P, design, observed, alpha_prior, beta_prior, self.iterations)
        for index, obs in enumerate(batch):
            self.alpha[obs.camera] = alpha[3 * index:3 * index + 3].copy()
            self.beta[obs.camera] = beta[3 * index:3 * index + 3].copy()
        self.last_update = dict(cameras=[obs.camera for obs in batch],
                                used_whitened_variance=used.tolist(), iterations=self.iterations)


class CalibrationEstimator:
    """Zero-delay, timestamped common interface; inputs contain no state truth."""
    METHODS = ("F-N", "F-D", "A-P", "A-VB")

    def __init__(self, method, predictor_settings, camera_names, *, fixed_scale=None, vb_settings=None):
        if method not in self.METHODS:
            raise ValueError("Unknown calibration estimator")
        self.method, self.last_time = method, None
        self.cameras = tuple(camera_names)
        if not self.cameras or len(set(self.cameras)) != len(self.cameras) or any(not isinstance(c, str) or not c for c in self.cameras):
            raise ValueError("Declare distinct nonempty camera names")
        settings = copy.deepcopy(predictor_settings)
        adaptation = dict(settings.get("measurement_noise_adaptation", {}))
        adaptation["enabled"] = method == "A-P"
        settings["measurement_noise_adaptation"] = adaptation
        if method == "F-D" and (fixed_scale is None or not np.isfinite(fixed_scale) or fixed_scale <= 0):
            raise ValueError("F-D requires an independently fitted positive fixed scale")
        if method == "A-VB":
            if vb_settings is None:
                raise ValueError("Explicit VB parameters required")
            self.filter = VBPositionPredictor(settings, self.cameras, vb_settings)
        else:
            self.filter = PositionPredictor("grasp_motion", np.zeros(3), np.eye(3), settings)
            if method == "F-D":
                self.filter.measurement_noise_scale = float(fixed_scale)

    def step(self, now, measurements):
        if not np.isfinite(now) or now < 0 or (self.last_time is not None and now <= self.last_time):
            raise ValueError("Estimator timestamps must be finite, nonnegative and increasing")
        batch = checked_batch(measurements, now)
        if any(obs.camera not in self.cameras for obs in batch):
            raise ValueError("Unregistered camera")
        self.filter.predict(now - (self.last_time if self.last_time is not None else 0.))
        diagnostic = dict(time_s=float(now), observations=len(batch), predictive_nis=None,
                          predictive_nis_dimension=3 * len(batch),
                          predictive_R_convention="pre_capture_inverse_expected_precision" if self.method == "A-VB" else "pre_capture_scale_times_nominal_R")
        if batch:
            design = np.tile(np.eye(3), (len(batch), 1))
            noise = block_diag(*[
                self.filter.effective_measurement_covariance(obs) if self.method == "A-VB"
                else obs.covariance * self.filter.measurement_noise_scale for obs in batch])
            residual = np.concatenate([obs.position for obs in batch]) - design @ self.filter.x
            innovation = design @ self.filter.P @ design.T + noise
            diagnostic["predictive_nis"] = float(residual @ np.linalg.solve(innovation, residual))
        self.filter.update_batch(batch)
        self.last_time = float(now)
        diagnostic.update(position_mean=self.filter.x.copy(), position_covariance=self.filter.P.copy())
        if self.method == "A-VB":
            diagnostic["noise_parameters"] = {name: dict(alpha=self.filter.alpha[name].copy(), beta=self.filter.beta[name].copy()) for name in self.cameras}
        else:
            diagnostic["variance_scale"] = self.filter.measurement_noise_scale
        return diagnostic
