"""Audit retired-seed manipulation recordings without rerunning any policy."""
import gzip
import json
from pathlib import Path

import numpy as np
from scipy.stats import chi2

from perception_mpc.estimation.uncertainty import noise_shape
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.simulation.replay import RecordedEpisode


LEVELS = (.5, .8, .9, .95, .99)
WINDOWS = dict(baseline=(1., 4.), noise=(4., 7.), outage=(5., 6.2), recovery=(7., 8.5))


def window_metrics(rows, start, end):
    selected = [r for r in rows if r["held"] and start - 1e-8 <= r["time_s"] < end - 1e-8]
    if not selected:
        return dict(updates=0, coverage=None, rmse_mm=None, mean_nees=None,
                    mean_95_volume_mm3=None)
    return dict(updates=len(selected), first_time_s=selected[0]["time_s"],
                last_time_s=selected[-1]["time_s"],
                coverage={str(level): float(np.mean([r["nees"] <= chi2.ppf(level, 3) for r in selected]))
                          for level in LEVELS},
                rmse_mm=float(np.sqrt(np.mean([r["squared_error_m2"] for r in selected])) * 1000),
                mean_nees=float(np.mean([r["nees"] for r in selected])),
                mean_95_volume_mm3=float(np.mean([r["volume_95_mm3"] for r in selected])))


def nominal_passes(score, minimum_clearance_m, threshold=.001):
    return bool(score["physical_task_success"] and score["optimizer_rejections"] == 0
                and score["optimizer_calls"] > 0 and minimum_clearance_m >= threshold)


def analyze_episode(directory, condition, pipeline, effective, sensor_seed, activity_threshold=.001):
    directory = Path(directory)
    load = lambda name: json.loads((directory / name).read_text())
    episode = RecordedEpisode(directory / "recording")
    replay_audit = episode.audit()
    if not replay_audit["passed"]:
        raise ValueError("Independent physics replay failed")
    model = episode.model
    object_id = model.body("object").id
    settings = effective["evaluator_sensor_settings"][condition]
    score = load("episode_score.json")
    result = load("result.json")
    belief = load("belief.json")
    pause = load("pause.json")
    joint = load("joint_policy.json")
    optimizer = load("optimizer.json")
    if len(pause) != len(episode.updates):
        raise ValueError("Missing hold/reacquisition logs")
    if not belief or not joint:
        raise ValueError("Missing controller belief or prediction records")
    required = {"estimation_covariance", "object_constraint_tightening_m", "constraint_slack_m",
                "measurement_noise_variance_scale", "predicted_object_covariances"}
    if any(not required <= set(row) for row in belief if row["held"]):
        raise ValueError("Incomplete covariance/constraint logs")
    if pipeline.startswith("D") and any(abs(v) > 1e-12 for r in belief
                                        for row in r["object_constraint_tightening_m"] for v in row):
        raise ValueError("Deterministic controller unexpectedly applies Gaussian backoffs")
    rng = np.random.default_rng(sensor_seed)
    rows = []
    max_draw_error = max_truth_error = 0.
    minimum_eigenvalue = float("inf")
    natural_misses = scheduled_misses = 0
    previous_camera_positions = None
    for tick, update in enumerate(episode.updates):
        now = update["simulation_time_s"]
        if abs(now - tick * effective["task"]["control_period"]) > 1e-8:
            raise ValueError("Non-contiguous capture tick log")
        index = int(np.searchsorted(episode.times, now + 1e-9, side="right") - 1)
        if index < 0 or abs(episode.times[index] - now) > 1e-8:
            raise ValueError("Missing evaluator state at observation time")
        data = episode.restore(index)
        if np.max(np.abs(data.qpos[:7] - update["joint_position"])) > 1e-9:
            raise ValueError("Observation/state alignment mismatch")
        truth = data.xpos[object_id].copy()
        camera_positions = [data.cam_xpos[model.camera(name).id].copy() for name in settings["cameras"]]
        if previous_camera_positions is None:
            previous_camera_positions = camera_positions
        dropped = settings["dropout_interval_s"][0] - 1e-8 <= now < settings["dropout_interval_s"][1] - 1e-8
        noisy = settings["degradation_interval_s"][0] - 1e-8 <= now < settings["degradation_interval_s"][1] - 1e-8
        multiplier = settings["degradation_std_multiplier"] if noisy else 1.
        frames = update["observations"]
        if len(frames) != len(settings["cameras"]):
            raise ValueError("Missing capture/camera indices")
        for camera_index, (name, frame) in enumerate(zip(settings["cameras"], frames)):
            standard = rng.standard_normal(6)
            cid = model.camera(name).id
            position = camera_positions[camera_index]
            rotation = data.cam_xmat[cid].reshape(3, 3)
            local = rotation.T @ (truth - position)
            tangent = np.tan(np.deg2rad(model.cam_fovy[cid]) / 2)
            aspect = effective["scene"]["camera"]["width"] / effective["scene"]["camera"]["height"]
            visible = (-local[2] > .01 and abs(local[1]) < -local[2] * tangent
                       and abs(local[0]) < -local[2] * tangent * aspect)
            if (frame is not None) != bool(visible and not dropped):
                raise ValueError("Camera availability disagrees with scheduled outage/geometric FoV")
            scheduled_misses += int(dropped)
            natural_misses += int(not dropped and not visible)
            if frame is None:
                continue
            if frame["camera"] != name or abs(frame["capture_time_s"] - now) > 1e-8:
                raise ValueError("Unexpected camera identity or delay")
            speed = np.linalg.norm(position - previous_camera_positions[camera_index]) / effective["task"]["control_period"]
            covariance = noise_shape(truth, position, rotation, speed, model.cam_fovy[cid], settings)
            recovered = (np.asarray(frame["position_camera"]) - local) / (np.sqrt(np.diag(covariance)[:3]) * multiplier)
            max_draw_error = max(max_draw_error, float(np.max(np.abs(recovered - standard[:3]))))
            max_truth_error = max(max_truth_error, float(np.max(np.abs(position - frame["camera_position_world"]))))
        previous_camera_positions = camera_positions
        mean = np.asarray(update["estimate_position"])
        covariance = np.asarray(update["estimate_covariance"])[:3, :3]
        if mean.shape != (3,) or covariance.shape != (3, 3) or not np.isfinite(mean).all() or not np.isfinite(covariance).all():
            raise ValueError("Invalid posterior logging")
        eigenvalue = float(np.linalg.eigvalsh((covariance + covariance.T) / 2).min())
        minimum_eigenvalue = min(minimum_eigenvalue, eigenvalue)
        if eigenvalue <= 0:
            raise ValueError("Non-positive posterior covariance")
        error = mean - truth
        rows.append(dict(time_s=now, held=update["phase"] in ("lift", "transfer", "lower"),
                         phase=update["phase"], applied=update["applied"],
                         observations=sum(f is not None for f in frames),
                         posterior_position_m=mean.tolist(), posterior_covariance_m2=covariance.tolist(),
                         truth_position_m_evaluator_only=truth.tolist(), error_m=error.tolist(),
                         squared_error_m2=float(error @ error), nees=float(error @ np.linalg.solve(covariance, error)),
                         volume_95_mm3=float(4 * np.pi / 3 * chi2.ppf(.95, 3)**1.5 * np.sqrt(np.linalg.det(covariance)) * 1e9)))
    if max_draw_error > 1e-8 or max_truth_error > 1e-10:
        raise ValueError("Paired tick/camera noise draw or extrinsic reconstruction mismatch")
    clearance = score["geometric_clearance"]["minimum"]["distance_m"]
    strict_success = bool(score["physical_task_success"] and clearance >= 0.)
    slacks = {name: [] for name in ("object_obstacle", "hand_obstacle", "table", "ceiling")}
    for record in belief:
        if not record["candidate_accepted"]:
            continue
        for name, values in record["constraint_slack_m"].items():
            slacks[name].extend(np.asarray(values).ravel().tolist())
    constraint_activity = {name: dict(values=len(values), minimum_m=min(values) if values else None,
                                    active_values=sum(value <= activity_threshold for value in values))
                           for name, values in slacks.items()}
    with gzip.open(directory / "calibration_updates.json.gz", "wt") as stream:
        json.dump(rows, stream, allow_nan=False)
    summary = dict(condition=condition, pipeline=pipeline, engineering_only=True,
                   strict_physical_success=strict_success, legacy_physical_success=score["physical_task_success"],
                   completed=score["completed"], placed=score["placed"], valid_passage=score["valid_passage"],
                   placement_error_xy_mm=score["placement_error_xy_mm"], duration_s=score["duration_s"],
                   minimum_forbidden_clearance_mm=clearance * 1000,
                   optimizer_calls=score["optimizer_calls"], optimizer_rejections=score["optimizer_rejections"],
                   optimizer_timing=score["optimizer"], update_timing=score["main_loop_update"],
                   offline_compute_budget_success=score["offline_compute_budget_compliant_task_success"],
                   observation_hold_updates=score["observation_hold_updates"],
                   failure_reasons=score["failure_reasons"], termination_reason=result.get("controller_termination_reason"),
                   fault_exposure=score["fault_exposure"],
                   availability=dict(scheduled_missing_frames=scheduled_misses, natural_fov_missing_frames=natural_misses),
                   held_calibration={name: window_metrics(rows, *window) for name, window in WINDOWS.items()},
                   constraint_activity=constraint_activity,
                   maximum_recorded_margin_mm=max(v for r in belief for m in r["object_constraint_tightening_m"] for v in m) * 1000,
                   audit=dict(passed=True, replay=replay_audit, minimum_position_covariance_eigenvalue=minimum_eigenvalue,
                              maximum_standard_noise_draw_error=max_draw_error, maximum_camera_extrinsic_error_m=max_truth_error,
                              updates=len(rows), belief_records=len(belief), prediction_records=len(joint),
                              optimizer_records=len(optimizer)),
                   scope="One retired seed; held world-position covariance includes encoder floor; descriptive coverage only")
    write_json(directory / "admission_analysis.json", summary)
    return summary
