"""Position-only predictors for a held object with an unknown grasp offset.

Inputs are encoder-derived tool poses and timestamped noisy camera positions.
Neither predictor reads plant state, weld data, or a realized grasp displacement.
Both support FixedLagPoseEstimator's predict/update interface.
"""
from dataclasses import dataclass

import numpy as np

from perception_mpc.estimation.uncertainty import symmetric_psd


@dataclass(frozen=True)
class PositionMeasurement:
    camera: str
    capture_time_s: float
    position: np.ndarray
    covariance: np.ndarray


def grasp_measurement(world_measurement, tool_position, tool_rotation):
    """Transform using the encoder pose at capture, never the arrival pose."""
    return PositionMeasurement(
        world_measurement.camera, world_measurement.capture_time_s,
        tool_rotation.T @ (world_measurement.position - tool_position),
        tool_rotation.T @ world_measurement.covariance @ tool_rotation)


class PositionPredictor:
    """World constant velocity or gripper-frame random-walk grasp displacement.

    Covariance describes position conditional on supplied robot motion. Robot
    motion forecast error is a separately declared covariance floor, not learned.
    The grasp model is valid only while the rigid grasp remains active.
    """
    def __init__(self, mode, tool_position, tool_rotation, settings):
        if mode not in ("world_cv", "grasp_motion"):
            raise ValueError(mode)
        self.mode = mode
        self.acceleration_psd = float(settings["cv_acceleration_psd_m2_s3"])
        self.offset_diffusion = float(settings["offset_diffusion_m_sqrt_s"])
        prior = np.asarray(settings["grasp_prior_std_m"], dtype=float)
        velocity_std = float(settings["cv_velocity_prior_std_m_s"])
        if (prior.shape != (3,) or not np.isfinite(prior).all() or np.any(prior <= 0)
                or not np.isfinite([self.acceleration_psd, self.offset_diffusion, velocity_std]).all()
                or min(self.acceleration_psd, self.offset_diffusion, velocity_std) < 0):
            raise ValueError("Invalid predictor uncertainty settings")
        self.x = np.zeros(6 if mode == "world_cv" else 3)
        self.P = np.diag(np.r_[prior**2, [velocity_std**2]*3] if mode == "world_cv" else prior**2)
        if mode == "world_cv":
            self.x[:3] = tool_position
            self.P[:3, :3] = tool_rotation @ np.diag(prior**2) @ tool_rotation.T
        adaptation=settings.get('measurement_noise_adaptation',{})
        self.noise_adaptation_enabled=bool(adaptation.get('enabled',False))
        self.noise_adaptation_rate=float(adaptation.get('rate',.2))
        self.noise_scale_bounds=np.asarray(adaptation.get('variance_scale_bounds',[1.,100.]),dtype=float)
        if (not 0<self.noise_adaptation_rate<=1 or self.noise_scale_bounds.shape!=(2,)
                or not np.isfinite(self.noise_scale_bounds).all()
                or not 0<self.noise_scale_bounds[0]<=1<=self.noise_scale_bounds[1]):
            raise ValueError('Invalid measurement noise adaptation settings')
        self.measurement_noise_scale=1.
        self.noise_adaptation_records=[]

    def update_batch(self, measurements):
        """One causal scale update per synchronized camera pair, then fusion.

        For independent cameras observing the same position, E[dd^T]=s(R1+R2).
        This identifies a shared scalar variance multiplier, not individual
        camera noise, common bias, correlations or process covariance.
        Replay owns capture-time ordering and restores adaptation state too.
        """
        if self.noise_adaptation_enabled and len(measurements)>=2:
            ordered=sorted(measurements,key=lambda m:m.camera)
            first,second=ordered[:2]
            if first.camera==second.camera or abs(first.capture_time_s-second.capture_time_s)>1e-8:
                raise ValueError('Noise adaptation requires distinct synchronized camera measurements')
            difference=first.position-second.position
            covariance=first.covariance+second.covariance
            sample=float(difference@np.linalg.solve(covariance,difference)/3.)
            if not np.isfinite(sample) or sample<0:
                raise ValueError('Invalid paired-camera covariance statistic')
            self.measurement_noise_scale=float(np.clip(
                (1-self.noise_adaptation_rate)*self.measurement_noise_scale+self.noise_adaptation_rate*sample,
                *self.noise_scale_bounds))
            self.noise_adaptation_records.append(dict(capture_time_s=float(first.capture_time_s),
                cameras=[first.camera,second.camera],pair_variance_sample=sample,
                variance_scale=self.measurement_noise_scale))
        for measurement in measurements:self.update(measurement)

    def transition(self, dt):
        if not np.isfinite(dt) or dt < 0:
            raise ValueError("Prediction interval must be finite and nonnegative")
        f = np.eye(len(self.x))
        if self.mode == "grasp_motion":
            q = np.eye(3) * self.offset_diffusion**2 * dt
        else:
            f[:3, 3:] = np.eye(3)*dt
            # Continuous white acceleration, integrated exactly. The covariance
            # agrees whether a horizon is propagated once or in smaller steps.
            q = self.acceleration_psd * np.kron(
                np.array([[dt**3/3, dt**2/2], [dt**2/2, dt]]), np.eye(3))
        return f, q

    def predict(self, dt):
        f, q = self.transition(dt)
        self.x = f @ self.x
        self.P = symmetric_psd(f @ self.P @ f.T + q)

    def update(self, measurement):
        h = np.eye(3, len(self.x))
        residual = measurement.position - h @ self.x
        r = measurement.covariance*self.measurement_noise_scale
        innovation = h @ self.P @ h.T + r
        gain = np.linalg.solve(innovation, h @ self.P).T
        self.x += gain @ residual
        a = np.eye(len(self.x)) - gain @ h
        self.P = symmetric_psd(a @ self.P @ a.T + gain @ r @ gain.T)

    def forecast(self, horizon, tool_position, tool_rotation, motion_std_m=0.):
        if not np.isfinite(motion_std_m) or motion_std_m < 0:
            raise ValueError("Motion standard deviation must be finite and nonnegative")
        f, q = self.transition(horizon)
        x, covariance = f @ self.x, f @ self.P @ f.T + q
        if self.mode == "grasp_motion":
            mean = tool_position + tool_rotation @ x
            covariance = tool_rotation @ covariance @ tool_rotation.T
        else:
            mean, covariance = x[:3], covariance[:3, :3]
        return mean, symmetric_psd(covariance + motion_std_m**2*np.eye(3))
