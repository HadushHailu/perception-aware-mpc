"""Fit/calibrate tool-motion covariance, then evaluate on disjoint fresh trials."""
import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from perception_mpc.estimation.motion_covariance import MotionErrorCovariance
from perception_mpc.experiments.compare_grasp_prediction import (
    anchored_tool_forecast, compare, make_measurements, record_held_plant,
    scenario_settings, summarize, write_csv,
)
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources


def forecast_tool_at(frames, tick, offset):
    current, future = frames[tick], frames[tick+offset]
    return anchored_tool_forecast(current["tool_position"], current["tool_rotation"],
                                  current["plan_position"], current["plan_rotation"],
                                  future["plan_position"], future["plan_rotation"])


def motion_records(frames, horizons, dt, metadata):
    """Offline supervised targets use encoders only, with no object-pose reads."""
    records = []
    for horizon in horizons:
        offset = round(horizon/dt)
        if offset < 1 or not np.isclose(offset*dt, horizon):
            raise ValueError("Motion horizons must be positive tick multiples")
        for tick in range(len(frames)-offset):
            current, future = frames[tick], frames[tick+offset]
            predicted_position, predicted_rotation = forecast_tool_at(frames, tick, offset)
            error = current["tool_rotation"].T @ (future["tool_position"]-predicted_position)
            angle = Rotation.from_matrix(future["tool_rotation"] @ predicted_rotation.T).as_rotvec()
            records.append({**metadata, "origin_time_s": current["time"], "horizon_s": horizon,
                            "planned_displacement_m": float(np.linalg.norm(predicted_position-current["tool_position"])),
                            "error_local_m": error.tolist(), "rotation_error_rad": float(np.linalg.norm(angle))})
    return records


def score_motion(records, model):
    groups = defaultdict(list)
    threshold = float(chi2.ppf(.95, 3))
    for row in records:
        h = row["horizon_s"]
        covariance = model.covariance(h, np.array([row["planned_displacement_m"], 0., 0.]), np.eye(3))
        error = np.asarray(row["error_local_m"])
        sample = {"error": error, "covered": error @ np.linalg.solve(covariance, error) <= threshold,
                  "trace": float(np.trace(covariance)), "rotation_error_rad": row["rotation_error_rad"]}
        for label in ("all", str(model.bin_index(row["planned_displacement_m"]))):
            groups[(row["split"], h, label)].append(sample)
    result = []
    for (split, horizon, motion_bin), group in groups.items():
        errors = np.asarray([r["error"] for r in group])
        result.append({"split": split, "horizon_s": horizon, "motion_bin": motion_bin, "samples": len(group),
                       "position_rmse_m": float(np.sqrt(np.mean(np.sum(errors**2, axis=1)))),
                       "bias_local_m": errors.mean(axis=0).tolist(),
                       "coverage_95": float(np.mean([r["covered"] for r in group])),
                       "mean_covariance_trace_m2": float(np.mean([r["trace"] for r in group])),
                       "rotation_rmse_rad": float(np.sqrt(np.mean([r["rotation_error_rad"]**2 for r in group])))})
    return result


def decompose_object_errors(frames, predictions, dt):
    """Evaluation only: exact vector decomposition with cross terms retained."""
    result = []
    for row in predictions:
        if row["mode"] not in ("grasp_motion", "grasp_calibrated"):
            continue
        tick, offset = round(row["origin_time_s"]/dt), round(row["horizon_s"]/dt)
        current, future = frames[tick], frames[tick+offset]
        p, rotation = forecast_tool_at(frames, tick, offset)
        true_offset = current["tool_rotation"].T @ (current["position"]-current["tool_position"])
        mean = np.array([row[f"prediction_{a}_m"] for a in "xyz"])
        components = {
            "tool_translation": future["tool_position"]-p,
            "tool_rotation": (future["tool_rotation"]-rotation) @ true_offset,
            "grasp_change": future["position"]-future["tool_position"]-future["tool_rotation"] @ true_offset,
            "grasp_estimation": p+rotation @ true_offset-mean,
        }
        total = future["position"]-mean
        if not np.allclose(sum(components.values()), total, atol=1e-12, rtol=0):
            raise RuntimeError("Object-error decomposition does not sum to total")
        item = {key: row[key] for key in ("grasp_seed", "sensor_seed", "motion_time_scale", "scenario",
                                         "mode", "origin_time_s", "horizon_s")}
        for name, value in {**components, "total": total}.items():
            item.update({f"{name}_{a}_m": float(value[i]) for i, a in enumerate("xyz")})
            item[f"{name}_squared_m2"] = float(value@value)
        item["cross_terms_m2"] = float(total@total-sum(v@v for v in components.values()))
        result.append(item)
    return result


def summarize_decomposition(rows):
    groups = defaultdict(list)
    for row in rows:
        if row["mode"] == "grasp_calibrated":
            groups[(row["scenario"], row["horizon_s"])].append(row)
    return [{"scenario": scenario, "horizon_s": horizon, "samples": len(group),
             **{f"{name}_rms_m": float(np.sqrt(np.mean([r[f"{name}_squared_m2"] for r in group])))
                for name in ("tool_translation", "tool_rotation", "grasp_change", "grasp_estimation", "total")},
             "mean_cross_terms_m2": float(np.mean([r["cross_terms_m2"] for r in group]))}
            for (scenario, horizon), group in groups.items()]


def summarize_covariance(rows, keys):
    summaries = summarize(rows, keys)
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[key] for key in keys)].append(row)
    for summary in summaries:
        group = groups[tuple(summary[key] for key in keys)]
        summary["mean_covariance_trace_m2"] = float(np.mean([
            sum(r[f"cov_{i}{i}_m2"] for i in range(3)) for r in group]))
    return summaries


def save_motion_csv(path, records):
    rows = []
    for record in records:
        row = {k: v for k, v in record.items() if k != "error_local_m"}
        row.update({f"error_local_{a}_m": value for a, value in zip("xyz", record["error_local_m"])})
        rows.append(row)
    write_csv(path, rows)


def validate_splits(settings):
    seeds = [set(settings[name]["grasp_seeds"]) for name in ("fit", "calibration", "validation")]
    if any(not values for values in seeds) or any(seeds[i] & seeds[j] for i in range(3) for j in range(i)):
        raise ValueError("Fit, calibration and validation grasp seeds must be nonempty and disjoint")
    for name in ("fit", "calibration", "validation"):
        scales = settings[name]["motion_time_scales"]
        if not scales or not np.isfinite(scales).all() or min(scales) <= 0:
            raise ValueError("Positive finite motion scales required")
    if len(settings["validation"]["grasp_seeds"]) != len(settings["validation"]["sensor_seeds"]):
        raise ValueError("Validation requires paired grasp and camera seeds")


def run(settings, output):
    validate_splits(settings)
    output.mkdir(parents=True, exist_ok=False)
    study = json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())
    task = json.loads((CONFIG_DIR/"task_config.json").read_text())
    task["control_period"] = study["control_period_s"]
    base = json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    hashes = source_hashes(["docs/MOTION_CALIBRATION_SPEC.md", "tests/test_motion_covariance.py"])
    snapshot_sources(hashes, output/"source_snapshot")
    manifest = {"settings": settings, "predictor_settings": study, "task": task, "sensor_base": base,
                "source_sha256": hashes, "scope": "offline covariance calibration; MPC unchanged"}
    (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    records, plants, model, predictions, decompositions, replay_reports = [], [], None, [], [], []
    for split in ("fit", "calibration", "validation"):
        split_records = []
        for index, grasp_seed in enumerate(settings[split]["grasp_seeds"]):
            for scale in settings[split]["motion_time_scales"]:
                trial = output/split/f"grasp_{grasp_seed}_motion_{scale}"
                trial.mkdir(parents=True)
                frames, scene, plant_report = record_held_plant(task, study, base, grasp_seed, scale)
                np.savez_compressed(trial/"plant_truth_evaluator_only.npz",
                                    **{key: np.array([f[key] for f in frames]) for key in frames[0]})
                metadata = {"split": split, "grasp_seed": grasp_seed, "motion_time_scale": scale}
                plants.append({**metadata, **plant_report})
                split_records.extend(motion_records(frames, study["prediction_horizons_s"], study["control_period_s"], metadata))
                if split == "validation":
                    sensor_seed = settings[split]["sensor_seeds"][index]
                    for scenario in study["scenarios"]:
                        sensor = scenario_settings(base, study, scenario)
                        measurements = make_measurements(frames, scene, sensor, sensor_seed)
                        observation_rows = [{"capture_time_s": obs.capture_time_s, "camera": obs.camera,
                                             **{f"position_{a}_m": float(obs.position[i]) for i, a in enumerate("xyz")},
                                             **{f"cov_{i}{j}_m2": float(obs.covariance[i, j]) for i in range(3) for j in range(3)}}
                                            for batch in measurements for obs in batch]
                        write_csv(trial/f"{scenario}_observations.csv", observation_rows)
                        condition = {**metadata, "sensor_seed": sensor_seed, "scenario": scenario}
                        rows, replay = compare(frames, measurements, study, sensor["camera_delay_s"], condition, sensor, model)
                        predictions.extend(rows)
                        decompositions.extend(decompose_object_errors(frames, rows, study["control_period_s"]))
                        replay_reports.append({**condition, "diagnostics": replay})
        records.extend(split_records)
        save_motion_csv(output/f"{split}_motion_errors.csv", split_records)
        if split == "fit":
            model = MotionErrorCovariance.fit(split_records, study["prediction_horizons_s"], settings["displacement_edges_m"],
                                              settings["motion_covariance_floor_std_m"], settings["minimum_bin_samples"])
            (output/"fitted_model.json").write_text(json.dumps(model.to_dict(), indent=2)+"\n")
        elif split == "calibration":
            model.calibrate(split_records, settings["target_coverage"], settings["minimum_bin_samples"])
            (output/"calibrated_model.json").write_text(json.dumps(model.to_dict(), indent=2)+"\n")
            manifest["frozen_model_sha256"] = hashlib.sha256((output/"calibrated_model.json").read_bytes()).hexdigest()
            (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
        print(f"Completed {split}: {len(split_records)} tool-motion errors", flush=True)
    if model.to_dict() != json.loads((output/"calibrated_model.json").read_text()):
        raise RuntimeError("Model changed during validation")
    write_csv(output/"predictions.csv", predictions)
    write_csv(output/"object_error_components.csv", decompositions)
    report = {"scope": manifest["scope"], "tool_motion": score_motion(records, model),
              "aggregate": summarize_covariance(predictions, ["scenario", "mode", "horizon_s"]),
              "by_trial": summarize_covariance(predictions, ["grasp_seed", "sensor_seed", "motion_time_scale", "scenario", "mode", "horizon_s"]),
              "by_regime": summarize_covariance(predictions, ["scenario", "mode", "horizon_s", "regime_evaluator_only"]),
              "by_age": summarize_covariance(predictions, ["scenario", "mode", "horizon_s", "age_bucket"]),
              "error_decomposition": summarize_decomposition(decompositions),
              "plant_diagnostics": plants, "replay_diagnostics": replay_reports}
    (output/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, default=CONFIG_DIR/"motion_calibration_config.json")
    parser.add_argument("--output", type=Path, default=ROOT/"outputs/runs/motion_covariance_calibration_v1")
    args = parser.parse_args()
    run(json.loads(args.settings.read_text()), args.output)
    print(f"Report: {args.output/'report.json'}")
