"""Experimental unknown-grasp MPC with frozen object-prediction margins.

The calibrated tool-error table came from scripted motion, not MPC. Its Gaussian
clearance buffers are heuristics, not validated collision probabilities. Both
variants share the same mean estimator, geometry, pause and release policies.
"""
from perception_mpc.simulation.placement_support import support_height
import time
from types import SimpleNamespace

import numpy as np
from scipy.stats import norm

from perception_mpc.controllers.nmpc import KinematicNMPC
from perception_mpc.estimation.delayed_estimator import FixedLagPoseEstimator
from perception_mpc.estimation.grasp_prediction import PositionMeasurement, PositionPredictor, grasp_measurement
from perception_mpc.estimation.motion_covariance import MotionErrorCovariance
from perception_mpc.estimation.uncertainty import noise_shape
from perception_mpc.estimation.directional_constraints import box_distance_hessian, gaussian_directional_margin


class GraspMotionNMPC(KinematicNMPC):
    def __init__(self, model, scene, reference, period, settings, sensor_assumptions,
                 risk_settings, predictor_settings, covariance_mode="fixed", motion_model=None,
                 constraint_mode="spectral"):
        super().__init__(model, scene, reference, period, settings)
        if covariance_mode not in ("fixed", "calibrated"):
            raise ValueError("Unknown motion covariance mode")
        if covariance_mode == "calibrated" and motion_model is None:
            raise ValueError("Calibrated MPC requires a frozen motion covariance model")
        self.covariance_mode = covariance_mode
        if constraint_mode not in ("spectral", "directional"):
            raise ValueError("Unknown clearance projection")
        self.constraint_mode = constraint_mode
        self.prediction_covariances = None
        self.motion_model = MotionErrorCovariance.from_dict(motion_model) if motion_model is not None else None
        if self.motion_model is not None and self.n*self.dt > max(t["horizon_s"] for t in self.motion_model.tables)+1e-9:
            raise ValueError("MPC horizon exceeds calibrated tool-model support")
        self.predictor_settings = {key: predictor_settings[key] for key in (
            "grasp_prior_std_m", "offset_diffusion_m_sqrt_s", "cv_acceleration_psd_m2_s3",
            "cv_velocity_prior_std_m_s", "encoder_position_std_m", "future_motion_std_m", "replay_lag_s")}
        if 'measurement_noise_adaptation' in predictor_settings:
            self.predictor_settings['measurement_noise_adaptation']=dict(predictor_settings['measurement_noise_adaptation'])
        self.public_noise = {key: sensor_assumptions[key] for key in (
            "position_std_m", "rotation_std_rad", "distance_reference_m", "distance_weight", "speed_weight", "edge_weight")}
        if "spatial_quality_lane" in sensor_assumptions:
            self.public_noise["spatial_quality_lane"]=dict(sensor_assumptions["spatial_quality_lane"])
        self.risk_settings = risk_settings
        budget = risk_settings["horizon_risk_budget"]
        if not 0 < budget < .5:
            raise ValueError("Risk budget must be between 0 and 0.5")
        self.quantile = float(norm.ppf(1-budget/(self.n*(len(scene["obstacles"])+1))))
        self.expected_camera_delay_s = float(sensor_assumptions.get("camera_delay_s", 0.))
        self.delivery_delay_steps = int(np.ceil(self.expected_camera_delay_s/self.dt-1e-9))
        self.filter = SimpleNamespace(initialized=False, position=np.zeros(3), P=np.eye(3))
        self.grasp_filter = self.free_filter = None
        self.timestamp_estimator = self.free_estimator = None
        self.tool_history = {}
        self.invalid_capture_motion = 0
        self.held = True
        self.last_elapsed = None
        self.belief_records = []

    def update_estimate(self, elapsed, observation):
        q0 = observation["joint_position"]
        position, rotation = self.geometry(q0)[:2]
        self.tool_history[round(elapsed, 9)] = (position, rotation)
        if self.grasp_filter is None:
            self.grasp_filter = PositionPredictor("grasp_motion", position, rotation, self.predictor_settings)
            self.free_filter = PositionPredictor("world_cv", position, rotation, self.predictor_settings)
            lag = self.predictor_settings["replay_lag_s"]
            self.timestamp_estimator = FixedLagPoseEstimator(self.grasp_filter, lag)
            self.free_estimator = FixedLagPoseEstimator(self.free_filter, lag)
        world, local = [], []
        for obs in observation["camera_observations"]:
            if obs is None:
                continue
            capture = elapsed if obs.capture_time_s is None else obs.capture_time_s
            tool = self.tool_history.get(round(capture, 9))
            if tool is None or capture > elapsed+1e-8:
                self.invalid_capture_motion += 1
                continue
            measured = obs.world_pose()[0]
            covariance = noise_shape(measured, obs.camera_position_world, obs.camera_rotation_world,
                                     obs.camera_speed, obs.fovy, self.public_noise)[:3, :3]
            measurement = PositionMeasurement(obs.camera, capture, measured, covariance)
            world.append(measurement)
            local.append(grasp_measurement(measurement, *tool))
        self.timestamp_estimator.update(elapsed, local)
        self.free_estimator.update(elapsed, world)
        reference_time = getattr(self, "reference_elapsed", elapsed)
        encoders = {key: observation[key] for key in ("joint_position", "joint_velocity")}
        _, phase = self.reference.command(reference_time, encoders)
        self.held = getattr(self, "physical_phase", phase) in ("lift", "transfer", "lower")
        if self.held:
            self.filter.position, self.filter.P = self.grasp_filter.forecast(
                0., position, rotation, self.predictor_settings["encoder_position_std_m"])
        else:
            self.filter.position, self.filter.P = self.free_filter.forecast(0., position, rotation)
        self.filter.initialized = True  # a declared prior exists before first image
        self.last_elapsed = elapsed
        cutoff = elapsed-self.predictor_settings["replay_lag_s"]-self.period
        self.tool_history = {stamp: pose for stamp, pose in self.tool_history.items() if stamp >= cutoff}

    def object_center(self, position, rotation, position_jacobian, rotation_jacobian):
        if not self.held or self.grasp_filter is None:
            return position, position_jacobian
        offset = rotation @ self.grasp_filter.x
        cross = np.array([[0., -offset[2], offset[1]], [offset[2], 0., -offset[0]], [-offset[1], offset[0], 0.]])
        return position+offset, position_jacobian-cross @ rotation_jacobian

    def forecast_covariances(self, q0):
        current_position, current_rotation = self.geometry(q0)[:2]
        covariances, lookup_horizons = [], []
        for index, q in enumerate(q0+self.dt*np.cumsum(self.plan, axis=0)):
            horizon = (index+1)*self.dt
            position, rotation = self.geometry(q)[:2]
            if self.covariance_mode == "fixed":
                _, covariance = self.grasp_filter.forecast(horizon, position, rotation, self.predictor_settings["future_motion_std_m"])
                lookup = None
            else:
                _, covariance = self.grasp_filter.forecast(horizon, position, rotation, self.predictor_settings["encoder_position_std_m"])
                # Use the next supported horizon for intermediate MPC nodes.
                # This is a proxy, not an interpolation or calibrated bound.
                lookup = min(t["horizon_s"] for t in self.motion_model.tables if t["horizon_s"] >= horizon-1e-9)
                covariance += self.motion_model.covariance(lookup, position-current_position, current_rotation)
            covariances.append(covariance)
            lookup_horizons.append(lookup)
        return covariances, lookup_horizons

    def obstacle_tightening(self, step, point, center, half_size, direction):
        if self.constraint_mode == "spectral" or not self.held:
            return super().obstacle_tightening(step, point, center, half_size, direction)
        if self.prediction_covariances is None:
            raise RuntimeError("Directional constraints require a frozen covariance forecast")
        hessian = box_distance_hessian(point, center, half_size, direction)
        return gaussian_directional_margin(self.prediction_covariances[step], direction, self.quantile, hessian)

    def table_tightening(self, step):
        if self.constraint_mode == "spectral" or not self.held:
            return super().table_tightening(step)
        if self.prediction_covariances is None:
            raise RuntimeError("Directional constraints require a frozen covariance forecast")
        return gaussian_directional_margin(self.prediction_covariances[step], np.array([0., 0., 1.]), self.quantile)[0]

    def audit_constraint_margins(self, q0):
        """Actual object margins at the accepted plan (hold plan on rejection)."""
        margins = []
        audit={"object_obstacle":[],"hand_obstacle":[],"table":[],"ceiling":[]}
        for index, q in enumerate(q0+self.dt*np.cumsum(self.plan, axis=0)):
            position, rotation, jp, jr, hand, _ = self.geometry(q)
            point = self.object_center(position, rotation, jp, jr)[0]
            row, object_slacks, hand_slacks = [], [], []
            for obstacle in self.scene["obstacles"]:
                center = np.r_[obstacle["position_xy"], self.scene["table"]["height"]+obstacle["size"][2]/2]
                half = np.array(obstacle["size"])/2
                distance,direction = self.box_distance(point, center, half)
                margin=float(self.obstacle_tightening(index, point, center, half, direction)[0])
                row.append(margin)
                object_slacks.append(float(distance-(np.linalg.norm(self.scene["object"]["size"])/2+margin)-self.settings["obstacle_margin_m"]))
                hand_slacks.append(float(self.box_distance(hand,center,half)[0]-.055-self.settings["obstacle_margin_m"]))
            row.append(float(self.table_tightening(index)))
            margins.append(row)
            audit["object_obstacle"].append(object_slacks)
            audit["hand_obstacle"].append(hand_slacks)
            audit["table"].append(float(point[2]-support_height(self.scene)-self.scene["object"]["size"][2]/2-row[-1]))
            ceiling=self.scene.get("workspace",{}).get("object_center_max_z_m")
            if ceiling is not None:
                audit["ceiling"].append(float(ceiling-point[2]))
        self.last_constraint_audit=audit
        return margins

    def command(self, elapsed, observation):
        start = time.perf_counter()
        self.update_estimate(elapsed, observation)
        encoders = {key: observation[key] for key in ("joint_position", "joint_velocity")}
        q0 = encoders["joint_position"]
        covariances, lookups = self.forecast_covariances(q0)
        self.prediction_covariances = covariances
        self.clearance_tightening = np.array([self.quantile*np.sqrt(np.linalg.eigvalsh(c).max())
                                             for c in covariances]) if self.held else np.zeros(self.n)
        position, rotation = self.geometry(q0)[:2]
        self.belief_records.append({
            "time_s": elapsed, "held": self.held, "estimated_position": self.filter.position.tolist(),
            "observations": sum(o is not None for o in observation["camera_observations"]),
            "estimation_covariance": self.filter.P.tolist(),
            "grasp_offset_local_m": self.grasp_filter.x.tolist(),
            "object_mean_offset_m": (rotation @ self.grasp_filter.x).tolist(),
            "tightening_m": self.clearance_tightening.tolist(),
            "object_prediction_covariances": [c.tolist() for c in covariances],
            "motion_covariance_lookup_horizons_s": lookups,
            "covariance_mode": self.covariance_mode, "future_camera_updates_assumed": False,
            "constraint_mode": self.constraint_mode,
            "measurement_noise_variance_scale": self.grasp_filter.measurement_noise_scale if self.held else self.free_filter.measurement_noise_scale,
        })
        reference_time = getattr(self, "reference_elapsed", elapsed)
        command, phase = super().command(reference_time, encoders)
        margins = self.audit_constraint_margins(q0)
        self.belief_records[-1].update(object_constraint_tightening_m=margins,
                                       spectral_envelope_m=self.clearance_tightening.tolist(),
                                       constraint_slack_m=self.last_constraint_audit,
                                       candidate_accepted=self.records[-1]["accepted"],
                                       tightening_m=[max(row) for row in margins])
        self.records[-1].update(time_s=elapsed, reference_time_s=reference_time,
                                solve_s=time.perf_counter()-start,
                                max_tightening_m=float(np.max(margins)))
        return command, phase
