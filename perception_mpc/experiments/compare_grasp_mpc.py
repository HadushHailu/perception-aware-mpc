"""Paired unknown-grasp placement/collision pilot; no calibrated safety claim."""
import argparse
import hashlib
import json
import traceback
from pathlib import Path

import numpy as np

from perception_mpc.experiments.compare_grasp_prediction import scenario_settings, write_csv
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.experiment import run as run_episode


def episode_metrics(result, directory, metadata):
    optimizer_path = directory/"optimizer.json"
    optimizations = json.loads(optimizer_path.read_text()) if optimizer_path.exists() else []
    optimizations = [r for r in optimizations if r.get("kind", "optimizer") == "optimizer"]
    timings = [r["solve_s"] for r in optimizations]
    events = result.get("collision_events", [])
    return {**metadata, "success": result.get("success", False),
            "task_success": result.get("task_success", result.get("success", False)),
            "placed": result.get("placed", False), "completed": result.get("completed", False),
            "collision": result.get("collision"), "numerical_failure": result.get("numerical_failure", False),
            "placement_error_xy_mm": None if "placement_error_xy_m" not in result else result["placement_error_xy_m"]*1000,
            "duration_s": result.get("duration_s"), "optimizer_failures": result.get("optimizer", {}).get("failures"),
            "optimizer_solves": result.get("optimizer", {}).get("solves"),
            "deadline_misses": result.get("optimizer", {}).get("deadline_misses"),
            "mean_compute_ms": result.get("optimizer", {}).get("solve_mean_ms"),
            "p95_compute_ms": float(np.quantile(timings, .95)*1000) if timings else None,
            "max_penetration_mm": -1000*min([e["min_distance_m"] for e in events], default=0.),
            "observation_hold_updates": result.get("observation_hold_updates", 0),
            "estimation_rmse_mm": None if result.get("position_estimation_rmse_m") is None else result["position_estimation_rmse_m"]*1000,
            "max_tightening_mm": None if result.get("tightening_max_m") is None else result["tightening_max_m"]*1000,
            "result_path": str(directory.relative_to(ROOT)) if directory.is_relative_to(ROOT) else str(directory)}


def summarize(records):
    groups = {}
    for record in records:
        groups.setdefault((record["scenario"], record["controller"]), []).append(record)
    summaries = []
    for (scenario, method), group in groups.items():
        summary = {"scenario": scenario, "controller": method, "runs": len(group),
                   "strict_successes": sum(r["success"] for r in group),
                   "physical_task_successes": sum(r["task_success"] for r in group),
                   "precision_placements": sum(r["placed"] for r in group),
                   "collision_runs": sum(r["collision"] is True for r in group),
                   "unknown_collision_outcomes": sum(r["collision"] is None for r in group),
                   "numerical_failures": sum(r["numerical_failure"] for r in group)}
        for metric in ("placement_error_xy_mm", "duration_s", "mean_compute_ms", "p95_compute_ms", "estimation_rmse_mm", "max_tightening_mm"):
            values = [r[metric] for r in group if r[metric] is not None]
            summary[metric+"_mean"] = float(np.mean(values)) if values else None
            summary[metric+"_valid_runs"] = len(values)
        for metric in ("optimizer_failures", "optimizer_solves", "deadline_misses"):
            summary[metric+"_total"] = sum(r[metric] or 0 for r in group)
        summary["max_penetration_mm"] = max(r["max_penetration_mm"] for r in group)
        summaries.append(summary)
    return summaries


def save_report(output, records):
    report = {"scope": "empirical placement and collision comparison; heuristic covariance margins, no safety guarantee",
              "runs": records, "summary": summarize(records),
              "encoder_reference_reuse": "Three encoder runs referenced across sensing conditions; not independent repeated episodes"}
    (output/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    write_csv(output/"runs.csv", records)
    write_csv(output/"summary.csv", report["summary"])
    return report


def run_study(settings, output, resume=False):
    if len(settings["grasp_seeds"]) != len(settings["sensor_seeds"]) or not settings["grasp_seeds"]:
        raise ValueError("Nonempty paired grasp and sensor seeds required")
    if len(set(settings["grasp_seeds"])) != len(settings["grasp_seeds"]):
        raise ValueError("Repeated grasp seeds are not independent trials")
    allowed = {"belief-paused", "belief-grasp-fixed", "belief-grasp-calibrated"}
    if not set(settings["methods"]) <= allowed:
        raise ValueError("Unknown method")
    task = json.loads((CONFIG_DIR/"task_config.json").read_text())
    task.update(name=settings["study"], control_period=settings["control_period_s"],
                timeout_seconds=settings["timeout_seconds"], placement_tolerance_xy_m=settings["placement_tolerance_xy_m"])
    predictor = json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())
    base = json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    base["process_force_std_n"] = settings["process_force_std_n"]
    nmpc = json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
    risk = json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    model_path = ROOT/settings["motion_covariance_model"]
    model = json.loads(model_path.read_text())
    hashes = source_hashes(["docs/GRASP_MPC_SPEC.md", "tests/test_grasp_mpc.py", settings["motion_covariance_model"]])
    manifest = {"settings": settings, "task": task, "sensor_base": base, "nmpc": nmpc,
                "predictor": predictor, "risk": risk, "motion_model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
                "source_sha256": hashes}
    if output.exists():
        if not resume or not (output/"manifest.json").is_file() or json.loads((output/"manifest.json").read_text()) != manifest:
            raise RuntimeError("Output exists or manifest/source changed; use a fresh directory")
    else:
        output.mkdir(parents=True)
        (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
        snapshot_sources(hashes, output/"source_snapshot")
    records = []
    jobs = [("encoder_reference", "nmpc", i) for i in range(len(settings["grasp_seeds"]))]
    jobs += [(scenario, method, i) for scenario in settings["scenarios"]
             for i in range(len(settings["grasp_seeds"])) for method in settings["methods"]]
    for number, (scenario, method, index) in enumerate(jobs, 1):
        grasp_seed, sensor_seed = settings["grasp_seeds"][index], settings["sensor_seeds"][index]
        directory = output/scenario/f"grasp_{grasp_seed}"/method
        result_path = directory/"result.json"
        sensor = scenario_settings(base, predictor, "nominal" if scenario == "encoder_reference" else scenario)
        offset = np.random.default_rng(grasp_seed).normal(0, predictor["grasp_prior_std_m"], 3)
        print(f"START {number}/{len(jobs)} {scenario} {method} grasp={grasp_seed}", flush=True)
        if resume and result_path.is_file():
            result = json.loads(result_path.read_text())
        else:
            try:
                result = run_episode(task, directory, controller=method, nmpc_settings=nmpc,
                                     uncertainty_settings=sensor, sensor_seed=sensor_seed, risk_settings=risk,
                                     grasp_offset_hand_m=offset, grasp_prediction_settings=predictor,
                                     motion_covariance_model=model if method == "belief-grasp-calibrated" else None)
            except Exception as error:
                directory.mkdir(parents=True, exist_ok=True)
                result = {"success": False, "task_success": False, "numerical_failure": True, "exception": str(error)}
                result_path.write_text(json.dumps(result, indent=2)+"\n")
                (directory/"traceback.txt").write_text(traceback.format_exc())
        record = episode_metrics(result, directory, {"scenario": scenario, "controller": method,
                                 "grasp_seed": grasp_seed, "sensor_seed": sensor_seed})
        records.append(record)
        save_report(output, records)
        print(f"DONE {number}/{len(jobs)} strict={record['success']} physical={record['task_success']} "
              f"collision={record['collision']} error_mm={record['placement_error_xy_mm']} rejected={record['optimizer_failures']}", flush=True)
    return save_report(output, records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, default=CONFIG_DIR/"grasp_mpc_study_config.json")
    parser.add_argument("--output", type=Path, default=ROOT/"outputs/runs/unknown_grasp_mpc_v1")
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    run_study(json.loads(args.settings.read_text()), args.output, args.resume)
