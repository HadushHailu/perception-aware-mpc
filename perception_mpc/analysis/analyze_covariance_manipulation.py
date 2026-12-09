"""Paired application evaluation; never substitutes time samples for seed blocks."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.stats import beta

from perception_mpc.analysis.manipulation_statistics import binomial_interval, bootstrap_weights, paired_binary, paired_continuous
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.run_covariance_manipulation_study import load_frozen
from perception_mpc.simulation.recording import sha256


def aggregate_window(rows, window, weights):
    selected = [row["diagnostics"]["windows"][window] for row in rows]
    eligible = [r["complete_window"] and r["metrics"] is not None for r in selected]
    keys = next((list(r["metrics"]) for r in selected if r["metrics"] is not None), [])
    metrics = {}
    for name in keys:
        values = [r["metrics"][name] if good else None for r, good in zip(selected, eligible)]
        present = next((v for v in values if v is not None), None)
        if present is None:
            continue
        if isinstance(present, list):
            valid = [v for v in values if v is not None]
            metrics[name] = dict(estimate=np.mean(valid, axis=0).tolist(), descriptive=True)
        else:
            metric = "RMSE_mm" if name == "mean_squared_error_m2" else name
            array = [v if v is not None else np.nan for v in values]
            metrics[metric] = paired_continuous([array], [1.], weights, rmse=name == "mean_squared_error_m2")
    return dict(complete_seed_blocks=sum(eligible), total_seed_blocks=len(rows),
                updates_by_seed=[r["updates"] for r in selected], metrics=metrics)


def analyze_rows(frozen, rows):
    config, cases = frozen["config"], frozen["cases"]
    expected = {case["case_id"] for case in cases}
    if len(rows) != 240 or len({row["case_id"] for row in rows}) != 240 or {r["case_id"] for r in rows} != expected:
        raise ValueError("One complete 240-case evaluation is required")
    for case in cases:
        row = next(r for r in rows if r["case_id"] == case["case_id"])
        if any(row[key] != case[key] for key in ("condition", "pipeline", "pair_index", "grasp_seed", "sensor_seed")):
            raise ValueError("Case metadata differs from frozen pairing")
    settings = config["analysis"]
    weights = bootstrap_weights(20, settings["bootstrap_draws"], settings["bootstrap_seed"])
    groups, cells, reliability = {}, [], []
    for condition in config["conditions"]:
        for pipeline in config["pipelines"]:
            group = sorted([r for r in rows if r["condition"] == condition and r["pipeline"] == pipeline], key=lambda r: r["pair_index"])
            if [r["pair_index"] for r in group] != list(range(20)):
                raise ValueError("Missing/duplicate independent seed blocks")
            groups[condition, pipeline] = group
            successes = sum(bool(r["strict_physical_success"]) for r in group)
            failures = 20 - successes
            cells.append(dict(condition=condition, pipeline=pipeline, seed_blocks=20,
                strict_successes=successes, strict_success_proportion=successes / 20,
                strict_success_interval95=binomial_interval(successes, 20),
                failure_probability_one_sided_upper95=float(beta.ppf(.95, failures + 1, 20 - failures)) if failures < 20 else 1.,
                completed=sum(r["completed"] for r in group), legacy_successes=sum(r["legacy_physical_success"] for r in group),
                optimizer_rejections=sum(r["optimizer_rejections"] for r in group),
                final_placement_errors_mm=[r["placement_error_xy_mm"] for r in group],
                all_minimum_clearances_mm=[r["minimum_forbidden_clearance_mm"] for r in group],
                actual_durations_s=[r["duration_s"] for r in group],
                fault_exposure_by_seed=[r["fault_exposure"] for r in group],
                constraint_activity_by_seed=[r["constraint_activity"] for r in group],
                optimizer_timing_by_seed=[r["optimizer_timing"] for r in group],
                command_update_timing_by_seed=[r["update_timing"] for r in group],
                hold_updates_by_seed=[r["observation_hold_updates"] for r in group],
                margin_windows_by_seed=[r.get("margin_windows") for r in group],
                backend_build_s_by_seed=[r.get("backend_build_s") for r in group],
                passage_timing_by_seed=[r.get("passage") for r in group],
                phase_and_age_by_seed=[dict(pair_index=r["pair_index"], phases=r["diagnostics"]["phases"], observation_age=r["diagnostics"]["observation_age"]) for r in group],
                windows={window: aggregate_window(group, window, weights) for window in settings["windows"]}))
            for axis in range(3):
                for number in range(5):
                    bins = [next(b for b in r["diagnostics"]["all_held"]["reliability"] if b["axis"] == axis and b["bin"] == number)
                            if r["diagnostics"]["all_held"]["reliability"] else dict(updates=0, squared_error_sum_m2=0., variance_sum_m2=0.) for r in group]
                    counts = np.asarray([b["updates"] for b in bins])
                    squared = np.asarray([b["squared_error_sum_m2"] for b in bins])
                    variance = np.asarray([b["variance_sum_m2"] for b in bins])
                    denominator = weights @ counts
                    usable = denominator > 0
                    entry = dict(condition=condition, pipeline=pipeline, axis=axis, bin=number,
                        samples=int(counts.sum()), represented_seed_blocks=int(np.count_nonzero(counts)),
                        sparse=np.count_nonzero(counts) < settings["variance_reliability_bins"]["minimum_represented_seed_blocks"])
                    if counts.sum():
                        entry.update(RMSE_mm=float(1000 * np.sqrt(squared.sum() / counts.sum())),
                            RMV_mm=float(1000 * np.sqrt(variance.sum() / counts.sum())),
                            RMSE_interval95=np.quantile(1000 * np.sqrt((weights[usable] @ squared) / denominator[usable]), [.025, .975]).tolist(),
                            RMV_interval95=np.quantile(1000 * np.sqrt((weights[usable] @ variance) / denominator[usable]), [.025, .975]).tolist(),
                            usable_bootstrap_draws=int(usable.sum()))
                    reliability.append(entry)
    contrasts = []
    for condition in config["conditions"]:
        for first, second in (("G-A", "G-F"), ("D-A", "D-F")):
            a, b = groups[condition, first], groups[condition, second]
            binary = paired_binary([r["strict_physical_success"] for r in a], [r["strict_physical_success"] for r in b])
            metrics = dict(strict_success_probability=binary)
            for key in ("placement_error_xy_mm", "minimum_forbidden_clearance_mm", "duration_s"):
                arrays = [[r[key] if r["completed"] and r[key] is not None else np.nan for r in g] for g in (a, b)]
                metrics[key + "_paired_completed"] = paired_continuous(arrays, [1., -1.], weights)
            for key in ("observation_hold_updates", "optimizer_rejections"):
                metrics[key] = paired_continuous([[r[key] for r in g] for g in (a, b)], [1., -1.], weights)
            for window in settings["windows"]:
                for key in ("mean_squared_error_m2", "coverage_0.95", "mean_seed_absolute_coverage95_error", "mean_NEES", "mean_volume95_mm3"):
                    arrays = []
                    for group in (a, b):
                        array = []
                        for r in group:
                            value = r["diagnostics"]["windows"][window]
                            array.append(value["metrics"][key] if value["complete_window"] and value["metrics"] is not None else np.nan)
                        arrays.append(array)
                    name = "RMSE_mm" if key == "mean_squared_error_m2" else key
                    metrics[window + "__" + name] = paired_continuous(arrays, [1., -1.], weights, rmse=key == "mean_squared_error_m2")
            contrasts.append(dict(condition=condition, comparison=first + "_minus_" + second, metrics=metrics))
    primary = next(c["metrics"]["strict_success_probability"] for c in contrasts if c["condition"] == "S2" and c["comparison"] == "G-A_minus_G-F")
    interaction = []
    for condition in config["conditions"]:
        groups4 = [groups[condition, p] for p in ("G-A", "G-F", "D-A", "D-F")]
        arrays = [[float(r["strict_physical_success"]) for r in group] for group in groups4]
        value = paired_continuous(arrays, [1., -1., -1., 1.], weights)
        value["bootstrap_interval_may_be_degenerate_and_does_not_establish_certainty"] = True
        interaction.append(dict(condition=condition, strict_success_interaction=value))
    return dict(study_id=config["study_id"], status="complete", independent_seed_pairs=20, robot_episodes=240,
                application_primary_S2_GA_minus_GF=primary, cells=cells, secondary_contrasts=contrasts,
                descriptive_interactions=interaction, reliability=reliability,
                statistical_scope="Whole paired seed blocks; secondary intervals descriptive; calibration and physical outcomes distinct",
                completed_estimator_results_replaced=False)


def analyze(directory):
    directory = Path(directory)
    frozen = load_frozen(directory)
    if json.loads((directory / "STATUS.json").read_text())["status"] != "evaluation_collected_analysis_pending":
        raise ValueError("Complete frozen collection required before inference")
    ledger = json.loads((directory / "ledger.json").read_text())
    if len(ledger) != 240 or any(row["status"] != "completed" for row in ledger):
        raise ValueError("Incomplete evaluation ledger")
    rows = []
    for case in ledger:
        path = directory / "episodes" / case["case_id"]
        if sha256(path / "case_summary.json") != case["summary_sha256"] or sha256(path / "calibration_updates.json.gz") != case["posterior_updates_sha256"]:
            raise ValueError("Evaluation case checksum mismatch")
        rows.append(json.loads((path / "case_summary.json").read_text()))
    result = analyze_rows(frozen, rows)
    result["frozen_sha256"] = sha256(directory / "frozen.json")
    write_json(directory / "analysis.json", result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    result = analyze(parser.parse_args().directory)
    print(json.dumps(result["application_primary_S2_GA_minus_GF"], indent=2))
