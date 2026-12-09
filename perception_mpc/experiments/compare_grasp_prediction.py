"""Matched hidden-grasp localization and causal command-forecast diagnostic."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np
from scipy.stats import chi2

from perception_mpc.estimation.delayed_estimator import FixedLagPoseEstimator
from perception_mpc.estimation.grasp_prediction import (
    PositionMeasurement, PositionPredictor, grasp_measurement,
)
from perception_mpc.estimation.uncertainty import PoseSensor, noise_shape
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.experiment import create_episode


def tool_pose(model, scratch, joints):
    """Robot FK only: no object, equality, contact, or plant MjData reads."""
    scratch.qpos[:7] = joints
    mujoco.mj_kinematics(model, scratch)
    site = model.site("grasp_site").id
    return scratch.site_xpos[site].copy(), scratch.site_xmat[site].reshape(3, 3).copy()


def anchored_tool_forecast(current_position, current_rotation, plan_position,
                           plan_rotation, future_plan_position, future_plan_rotation):
    """Carry current transform error through the predetermined command schedule."""
    rotation_error = current_rotation @ plan_rotation.T
    return (current_position + rotation_error @ (future_plan_position-plan_position),
            rotation_error @ future_plan_rotation)


def record_held_plant(task, settings, sensor_settings, grasp_seed, time_scale):
    offset = np.random.default_rng(grasp_seed).normal(0, settings["grasp_prior_std_m"], 3)
    model, data, scene, reference, steps = create_episode(task, grasp_offset_hand_m=offset)
    scratch = mujoco.MjData(model)
    obj = model.body("object").id
    cameras = [model.camera(name).id for name in sensor_settings["cameras"]]
    previous = data.cam_xpos[cameras].copy()
    frames = []
    count = int(np.floor(settings["held_reference_duration_s"]*time_scale/task["control_period"]))+1
    for tick in range(count):
        now = tick*task["control_period"]
        observation = {"joint_position": data.qpos[:7].copy(), "joint_velocity": data.qvel[:7].copy()}
        command, phase = reference.command(now/time_scale, observation)
        if phase in ("release", "retreat", "settle"):
            raise ValueError("Diagnostic must end before release")
        tool_position, tool_rotation = tool_pose(model, scratch, observation["joint_position"])
        plan_position, plan_rotation = tool_pose(model, scratch, command[:7])
        positions = data.cam_xpos[cameras].copy()
        frames.append({
            "time": now, "joint_position": observation["joint_position"],
            "tool_position": tool_position, "tool_rotation": tool_rotation,
            "plan_position": plan_position, "plan_rotation": plan_rotation,
            "position": data.xpos[obj].copy(), "rotation": data.xmat[obj].reshape(3, 3).copy(),
            "camera_positions": positions, "camera_rotations": data.cam_xmat[cameras].reshape(-1, 3, 3).copy(),
            "camera_speeds": np.linalg.norm(positions-previous, axis=1)/task["control_period"],
            "fovy": model.cam_fovy[cameras].copy(),
        })
        previous = positions
        data.ctrl[:] = command
        for _ in range(steps):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if not np.isfinite(data.qpos).all() or any(w.number for w in data.warning):
            raise RuntimeError("Invalid hidden-grasp plant trajectory")
    deflection = [np.linalg.norm(f["position"]-f["tool_position"]-f["tool_rotation"]@offset) for f in frames]
    return frames, scene, {"reset_offset_hand_m": offset.tolist(),
                           "max_weld_deflection_m": float(max(deflection)),
                           "rms_weld_deflection_m": float(np.sqrt(np.mean(np.square(deflection))))}


def scenario_settings(base, study, scenario):
    if scenario not in ("nominal", "delay", "noise", "dropout", "combined"):
        raise ValueError(f"Unknown scenario: {scenario}")
    return {**base,
            "degradation_interval_s": study["noise_interval_s"] if scenario in ("noise", "combined") else [0, 0],
            "degradation_std_multiplier": study["noise_std_multiplier"],
            "dropout_interval_s": study["dropout_interval_s"] if scenario in ("dropout", "combined") else [0, 0],
            "camera_delay_s": study["camera_delay_s"] if scenario in ("delay", "combined") else 0.}


def make_measurements(frames, scene, settings, sensor_seed):
    sensor = PoseSensor(settings, sensor_seed)
    measurements = []
    for frame in frames:
        batch = []
        for i, name in enumerate(settings["cameras"]):
            obs = sensor.observe(frame["time"], name, frame["position"], frame["rotation"],
                                 frame["camera_positions"][i], frame["camera_rotations"][i],
                                 frame["camera_speeds"][i], frame["fovy"][i],
                                 scene["camera"]["width"]/scene["camera"]["height"])
            if obs is not None:
                position = obs.world_pose()[0]
                # Same public geometric R for both filters; hidden multiplier is
                # used only by PoseSensor. Geometry is evaluated at noisy pose.
                r = noise_shape(position, obs.camera_position_world, obs.camera_rotation_world,
                                obs.camera_speed, obs.fovy, settings)[:3, :3]
                batch.append(PositionMeasurement(name, frame["time"], position, r))
        measurements.append(batch)
    return measurements


def compare(frames, measurements, study, delay, metadata, regime_settings, motion_model=None):
    dt = study["control_period_s"]
    delay_ticks = int(np.ceil(delay/dt-1e-9))
    first = frames[0]
    filters = {name: PositionPredictor(name, first["tool_position"], first["tool_rotation"], study)
               for name in ("world_cv", "grasp_motion")}
    replay = {name: FixedLagPoseEstimator(filt, study["replay_lag_s"]) for name, filt in filters.items()}
    rows = []
    threshold = float(chi2.ppf(.95, 3))
    newest_capture = None
    for tick, frame in enumerate(frames):
        capture_tick = tick-delay_ticks
        batch = measurements[capture_tick] if capture_tick >= 0 else []
        if batch:
            newest_capture = max(obs.capture_time_s for obs in batch)
        local = [grasp_measurement(obs, frames[capture_tick]["tool_position"], frames[capture_tick]["tool_rotation"])
                 for obs in batch]
        replay["world_cv"].update(frame["time"], batch)
        replay["grasp_motion"].update(frame["time"], local)
        age = None if newest_capture is None else frame["time"]-newest_capture
        age_bucket = "no_delivery" if age is None else ("under_0.1" if age < .1-1e-8 else (
            "0.1_to_0.6" if age < .6-1e-8 else "at_least_0.6"))
        noisy = regime_settings["degradation_interval_s"][0] <= frame["time"] < regime_settings["degradation_interval_s"][1]
        dropout = regime_settings["dropout_interval_s"][0] <= frame["time"] < regime_settings["dropout_interval_s"][1]
        regime = "noise_dropout" if noisy and dropout else ("noise" if noisy else ("dropout" if dropout else "nominal"))
        for horizon in [0., *study["prediction_horizons_s"]]:
            offset = round(horizon/dt)
            if offset < 0 or not np.isclose(offset*dt, horizon):
                raise ValueError("Horizons must be nonnegative tick multiples")
            if tick+offset >= len(frames):
                continue
            future = frames[tick+offset]
            # Only predetermined command FK is read from the future frame here.
            p, r = anchored_tool_forecast(frame["tool_position"], frame["tool_rotation"],
                                         frame["plan_position"], frame["plan_rotation"],
                                         future["plan_position"], future["plan_rotation"])
            floor = study["future_motion_std_m"] if offset else study["encoder_position_std_m"]
            forecasts = {name: filt.forecast(horizon, p, r, floor) for name, filt in filters.items()}
            if motion_model is not None:
                mean, covariance = filters["grasp_motion"].forecast(horizon, p, r, study["encoder_position_std_m"])
                forecasts["grasp_calibrated"] = (mean, covariance + motion_model.covariance(
                    horizon, p-frame["tool_position"], frame["tool_rotation"]))
            forecasts["encoder_prior"] = (p, r @ np.diag(np.square(study["grasp_prior_std_m"])) @ r.T + floor**2*np.eye(3))
            for name, (mean, covariance) in forecasts.items():
                error = future["position"]-mean  # evaluator only, after prediction
                nees = float(error @ np.linalg.solve(covariance, error))
                row = {**metadata, "mode": name, "origin_time_s": frame["time"], "horizon_s": horizon,
                       "regime_evaluator_only": regime, "last_capture_age_s": age, "age_bucket": age_bucket,
                       "squared_error_m2": float(error@error), "position_nees": nees,
                       "covered_95": nees <= threshold,
                       "within_tolerance": np.linalg.norm(error) <= study["localization_tolerance_m"]}
                row.update({f"prediction_{axis}_m": float(mean[i]) for i, axis in enumerate("xyz")})
                row.update({f"error_{axis}_m": float(error[i]) for i, axis in enumerate("xyz")})
                row.update({f"cov_{i}{j}_m2": float(covariance[i, j]) for i in range(3) for j in range(3)})
                rows.append(row)
    return rows, {name: wrapper.diagnostics() for name, wrapper in replay.items()}


def summarize(rows, keys):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[key] for key in keys)].append(row)
    result = []
    for values, group in groups.items():
        bias = np.array([np.mean([r[f"error_{axis}_m"] for r in group]) for axis in "xyz"])
        result.append({**dict(zip(keys, values)), "samples": len(group),
                       "position_rmse_m": float(np.sqrt(np.mean([r["squared_error_m2"] for r in group]))),
                       "bias_xyz_m": bias.tolist(), "bias_norm_m": float(np.linalg.norm(bias)),
                       "coverage_95": float(np.mean([r["covered_95"] for r in group])),
                       "within_tolerance_fraction": float(np.mean([r["within_tolerance"] for r in group]))})
    return result


def write_csv(path, rows):
    if not rows:
        return
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run(study, output):
    if len(study["grasp_seeds"]) != len(study["sensor_seeds"]):
        raise ValueError("Grasp and sensor seed lists must form pairs")
    if study["camera_delay_s"] >= study["replay_lag_s"]:
        raise ValueError("Replay lag must exceed camera delay")
    output.mkdir(parents=True, exist_ok=False)
    hashes = source_hashes(["docs/GRASP_PREDICTION_SPEC.md"])
    snapshot_sources(hashes, output/"source_snapshot")
    task = json.loads((CONFIG_DIR/"task_config.json").read_text())
    task["control_period"] = study["control_period_s"]
    base = json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    manifest = {"study": study, "task": task, "sensor_base": base, "source_sha256": hashes,
                "scope": "held-object position prediction; no MPC or placement comparison"}
    (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    rows, plant_reports, replay_reports = [], [], []
    for grasp_seed, sensor_seed in zip(study["grasp_seeds"], study["sensor_seeds"]):
        for scale in study["motion_time_scales"]:
            trial = output/f"grasp_{grasp_seed}_motion_{scale}"
            trial.mkdir()
            frames, scene, plant_report = record_held_plant(task, study, base, grasp_seed, scale)
            np.savez_compressed(trial/"plant_truth_evaluator_only.npz",
                                **{key: np.array([f[key] for f in frames]) for key in frames[0]})
            plant_reports.append({"grasp_seed": grasp_seed, "motion_time_scale": scale, **plant_report})
            for scenario in study["scenarios"]:
                sensor = scenario_settings(base, study, scenario)
                measurements = make_measurements(frames, scene, sensor, sensor_seed)
                observations = [{"capture_time_s": obs.capture_time_s, "camera": obs.camera,
                                 **{f"position_{a}_m": float(obs.position[i]) for i, a in enumerate("xyz")},
                                 **{f"cov_{i}{j}_m2": float(obs.covariance[i, j]) for i in range(3) for j in range(3)}}
                                for batch in measurements for obs in batch]
                write_csv(trial/f"{scenario}_observations.csv", observations)
                metadata = {"grasp_seed": grasp_seed, "sensor_seed": sensor_seed,
                            "motion_time_scale": scale, "scenario": scenario}
                comparison, diagnostics = compare(frames, measurements, study, sensor["camera_delay_s"], metadata, sensor)
                rows.extend(comparison)
                replay_reports.append({**metadata, "diagnostics": diagnostics})
            print(f"Recorded grasp {grasp_seed}, motion scale {scale}; max weld deflection {plant_report['max_weld_deflection_m']*1000:.2f} mm", flush=True)
    write_csv(output/"predictions.csv", rows)
    report = {"scope": manifest["scope"], "plant_diagnostics": plant_reports, "replay_diagnostics": replay_reports,
              "aggregate": summarize(rows, ["scenario", "mode", "horizon_s"]),
              "by_trial": summarize(rows, ["grasp_seed", "sensor_seed", "motion_time_scale", "scenario", "mode", "horizon_s"]),
              "by_regime": summarize(rows, ["scenario", "mode", "horizon_s", "regime_evaluator_only"]),
              "by_age": summarize(rows, ["scenario", "mode", "horizon_s", "age_bucket"])}
    (output/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, default=CONFIG_DIR/"grasp_prediction_config.json")
    parser.add_argument("--output", type=Path, default=ROOT/"outputs/runs/uncertain_grasp_prediction_v1")
    args = parser.parse_args()
    run(json.loads(args.settings.read_text()), args.output)
    print(f"Report: {args.output/'report.json'}")
