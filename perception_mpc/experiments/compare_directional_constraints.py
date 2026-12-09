"""Projection-only paired Gaussian-directional versus spectral-buffer pilot."""
import argparse
import hashlib
import json
import traceback
from pathlib import Path

import numpy as np

from perception_mpc.experiments.compare_grasp_mpc import episode_metrics, summarize
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings, write_csv
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.experiment import run as run_episode


def projection_metrics(directory, result):
    path = directory/"belief.json"
    beliefs = json.loads(path.read_text()) if path.exists() else []
    actual, envelopes = [], []
    for record in beliefs:
        if not record["held"]:
            continue
        margins = np.asarray(record["object_constraint_tightening_m"])
        envelope = np.broadcast_to(np.asarray(record["spectral_envelope_m"])[:, None], margins.shape)
        if not np.isfinite(margins).all() or np.any(margins < -1e-12) or np.any(margins > envelope+1e-9):
            raise RuntimeError("Recorded projected margin exceeds its spectral envelope")
        actual.append(margins)
        envelopes.append(envelope)
    metrics = {key: None for key in ("mean_actual_margin_mm", "mean_obstacle_margin_mm", "mean_table_margin_mm",
                                   "mean_spectral_envelope_mm", "actual_to_spectral_ratio")}
    if actual:
        actual, envelopes = np.concatenate(actual), np.concatenate(envelopes)
        metrics.update(mean_actual_margin_mm=float(actual.mean()*1000),
                       mean_obstacle_margin_mm=float(actual[:, :-1].mean()*1000),
                       mean_table_margin_mm=float(actual[:, -1].mean()*1000),
                       mean_spectral_envelope_mm=float(envelopes.mean()*1000),
                       actual_to_spectral_ratio=float(actual.sum()/envelopes.sum()))
    metrics["object_path_length_m"] = result.get("object_path_length_m")
    return metrics


def make_report(records):
    summaries = summarize(records)
    extra = ("mean_actual_margin_mm", "mean_obstacle_margin_mm", "mean_table_margin_mm",
             "mean_spectral_envelope_mm", "actual_to_spectral_ratio", "object_path_length_m")
    for summary in summaries:
        group = [r for r in records if (r["scenario"], r["controller"]) == (summary["scenario"], summary["controller"])]
        for key in extra:
            values = [r[key] for r in group if r[key] is not None]
            summary[key+"_mean"] = float(np.mean(values)) if values else None
    matched = {}
    for row in records:
        matched.setdefault((row["scenario"], row["grasp_seed"]), {})[row["controller"]] = row
    pairs = []
    for (scenario, seed), methods in matched.items():
        if not {"belief-grasp-calibrated", "belief-grasp-directional"} <= methods.keys():
            continue
        spectral, directional = methods["belief-grasp-calibrated"], methods["belief-grasp-directional"]
        pair = {"scenario": scenario, "grasp_seed": seed,
                "spectral_success": spectral["success"], "directional_success": directional["success"],
                "spectral_collision": spectral["collision"], "directional_collision": directional["collision"]}
        for key in ("placement_error_xy_mm", "mean_compute_ms", "mean_actual_margin_mm", "object_path_length_m"):
            pair[key+"_directional_minus_spectral"] = (directional[key]-spectral[key]
                if directional[key] is not None and spectral[key] is not None else None)
        pairs.append(pair)
    return {"scope": "projection-only comparison at the same nominal risk; Gaussian approximation, not validated safety probabilities",
            "runs": records, "summary": summaries, "paired_differences": pairs}


def save_report(output, records):
    report = make_report(records)
    (output/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    for name, rows in (("runs.csv", records), ("summary.csv", report["summary"]), ("pairs.csv", report["paired_differences"])):
        write_csv(output/name, rows)
    return report


def run_study(settings, output, resume=False):
    if (not settings["grasp_seeds"] or len(settings["grasp_seeds"]) != len(settings["sensor_seeds"])
            or len(set(settings["grasp_seeds"])) != len(settings["grasp_seeds"])):
        raise ValueError("Unique paired grasp and camera seeds required")
    if settings["methods"] != ["belief-grasp-calibrated", "belief-grasp-directional"]:
        raise ValueError("Comparison must contain the matched spectral and directional methods")
    task = json.loads((CONFIG_DIR/"task_config.json").read_text())
    task.update(name=settings["study"], control_period=settings["control_period_s"],
                timeout_seconds=settings["timeout_seconds"], placement_tolerance_xy_m=settings["placement_tolerance_xy_m"])
    predictor = json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())
    base = json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    base["process_force_std_n"] = settings["process_force_std_n"]
    nmpc = json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
    risk = json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    risk["horizon_risk_budget"] = settings["horizon_risk_budget"]
    model_path = ROOT/settings["motion_covariance_model"]
    model = json.loads(model_path.read_text())
    hashes = source_hashes(["docs/DIRECTIONAL_CONSTRAINTS_SPEC.md", "tests/test_directional_constraints.py", settings["motion_covariance_model"]])
    manifest = {"settings": settings, "task": task, "predictor": predictor, "sensor_base": base,
                "nmpc": nmpc, "risk": risk, "source_sha256": hashes,
                "motion_model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest()}
    if output.exists():
        if not resume or not (output/"manifest.json").is_file() or json.loads((output/"manifest.json").read_text()) != manifest:
            raise RuntimeError("Output exists or manifest/source changed; use a fresh directory")
    else:
        output.mkdir(parents=True)
        (output/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
        snapshot_sources(hashes, output/"source_snapshot")
    records = []
    jobs = [(scenario, index, method) for scenario in settings["scenarios"]
            for index in range(len(settings["grasp_seeds"])) for method in settings["methods"]]
    for number, (scenario, index, method) in enumerate(jobs, 1):
        seed, sensor_seed = settings["grasp_seeds"][index], settings["sensor_seeds"][index]
        directory = output/scenario/f"grasp_{seed}"/method
        path = directory/"result.json"
        sensor = scenario_settings(base, predictor, scenario)
        offset = np.random.default_rng(seed).normal(0, predictor["grasp_prior_std_m"], 3)
        print(f"START {number}/{len(jobs)} {scenario} {method} grasp={seed}", flush=True)
        if resume and path.is_file():
            result = json.loads(path.read_text())
        else:
            try:
                result = run_episode(task, directory, controller=method, nmpc_settings=nmpc, uncertainty_settings=sensor,
                                     sensor_seed=sensor_seed, risk_settings=risk, grasp_offset_hand_m=offset,
                                     grasp_prediction_settings=predictor, motion_covariance_model=model)
            except Exception as error:
                directory.mkdir(parents=True, exist_ok=True)
                result = {"success": False, "task_success": False, "numerical_failure": True, "exception": str(error)}
                path.write_text(json.dumps(result, indent=2)+"\n")
                (directory/"traceback.txt").write_text(traceback.format_exc())
        row = episode_metrics(result, directory, {"scenario": scenario, "controller": method,
                              "grasp_seed": seed, "sensor_seed": sensor_seed})
        row.update(projection_metrics(directory, result))
        records.append(row)
        save_report(output, records)
        print(f"DONE {number}/{len(jobs)} success={row['success']} collision={row['collision']} "
              f"error_mm={row['placement_error_xy_mm']} rejected={row['optimizer_failures']} "
              f"margin_ratio={row['actual_to_spectral_ratio']}", flush=True)
    return save_report(output, records)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, default=CONFIG_DIR/"directional_comparison_config.json")
    parser.add_argument("--output", type=Path, default=ROOT/"outputs/runs/directional_constraints_v1")
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    run_study(json.loads(args.settings.read_text()), args.output, args.resume)
