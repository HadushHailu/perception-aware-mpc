"""Recompute frozen calibration-study metrics and paired block uncertainty."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.stats import chi2

from perception_mpc.experiments.run_covariance_estimator_study import load_frozen, write_json
from perception_mpc.simulation.recording import sha256


def score_arrays(error, covariance):
    if not np.isfinite(error).all() or not np.isfinite(covariance).all():
        raise ValueError("Nonfinite scoring input")
    if not np.allclose(covariance, covariance.swapaxes(-1, -2), atol=1e-14):
        raise ValueError("Nonsymmetric covariance")
    lower = np.linalg.cholesky(covariance)
    white = np.linalg.solve(lower, error[..., None])[..., 0]
    nees = np.sum(white**2, axis=-1)
    logdet = 2 * np.log(np.diagonal(lower, axis1=-2, axis2=-1)).sum(axis=-1)
    return dict(nees=nees, white=white, squared_error=np.sum(error**2, axis=-1), logdet=logdet,
                nll=.5 * (3 * np.log(2 * np.pi) + logdet + nees),
                volume_mm3=(4 * np.pi / 3) * chi2.ppf(.95, 3)**1.5 * np.exp(.5 * logdet) * 1e9,
                variance=np.diagonal(covariance, axis1=-2, axis2=-1))


def bootstrap_weights(seed_count, draws, seed):
    return np.random.default_rng(seed).multinomial(seed_count, np.full(seed_count, 1 / seed_count), size=draws) / seed_count


def interval(values, confidence=.95):
    return np.quantile(values, [(1 - confidence) / 2, (1 + confidence) / 2]).tolist()


def paired_absolute_coverage_contrast(first, second, weights, target=.95):
    """Absolute error BEFORE averaging independent seed-window coverages."""
    differences = np.abs(np.asarray(first) - target) - np.abs(np.asarray(second) - target)
    return dict(estimate=float(np.mean(differences)), interval95=interval(weights @ differences),
                convention="mean_paired_seed_absolute_coverage_errors")


def first_sustained(times, values, start, end, lower, upper, count):
    valid = (times >= start) & (times < end) & (values >= lower) & (values <= upper)
    for index in np.flatnonzero((times >= start) & (times < end)):
        if index + count <= len(times) and times[index + count - 1] < end and valid[index:index + count].all():
            return dict(time_s=float(times[index]), delay_s=float(times[index] - start), censored=False)
    return dict(time_s=None, delay_s=None, censored=True, observation_limit_s=float(end - start))


def analyze(folder):
    folder = Path(folder)
    frozen = load_frozen(folder)
    status = json.loads((folder / "STATUS.json").read_text())
    if status["status"] != "evaluation_collected_analysis_pending":
        raise ValueError("Requires the one complete frozen evaluation")
    hashes = json.loads((folder / "raw_sha256.json").read_text())
    ledger = json.loads((folder / "ledger.json").read_text())
    if len(hashes) != 300 or any(row["status"] != "completed" for row in ledger):
        raise ValueError("Incomplete case ledger")
    selected_keys = ("mean", "covariance", "truth", "nis", "nis_dimension", "runtime_s", "noise_scale", "observation_age_s")
    blocks = {key: [] for key in selected_keys}
    for seed in frozen["seeds"]:
        relative = f"raw/seed_{seed}.npz"
        if sha256(folder / relative) != hashes[relative]:
            raise ValueError("Raw checksum mismatch")
        with np.load(folder / relative, allow_pickle=False) as arrays:
            if not arrays["valid"].all():
                raise ValueError("Incomplete posterior record")
            for key in selected_keys:
                blocks[key].append(arrays[key])
    data = {key: np.stack(values) for key, values in blocks.items()}
    config = frozen["config"]
    times = np.round(np.arange(120) * config["period_s"], 10)
    analysis = config["analysis"]
    weights = bootstrap_weights(300, analysis["bootstrap_draws"], analysis["bootstrap_seed"])
    levels = analysis["coverage_levels"]
    thresholds = {str(level): chi2.ppf(level, 3) for level in levels}
    summaries, curves, reliability, recovery = [], [], [], []
    primary_coverages = {}
    for ci, condition in enumerate(config["conditions"]):
        for mi, method in enumerate(config["methods"]):
            error = data["mean"][:, ci, mi] - data["truth"][:, ci]
            covariance = data["covariance"][:, ci, mi]
            scores = score_arrays(error, covariance)
            covers = {level: scores["nees"] <= threshold for level, threshold in thresholds.items()}
            marginal95 = covers["0.95"].mean(axis=0)
            median_scale = np.median(data["noise_scale"][:, ci, mi], axis=0)
            curves.append(dict(condition=condition, method=method, time_s=times.tolist(),
                coverage={level: value.mean(axis=0).tolist() for level, value in covers.items()},
                rmse_mm=(1000 * np.sqrt(scores["squared_error"].mean(axis=0))).tolist(),
                mean_NEES=scores["nees"].mean(axis=0).tolist(),
                mean_volume95_mm3=scores["volume_mm3"].mean(axis=0).tolist(), median_noise_scale=median_scale.tolist()))
            for window, (start, end) in config["windows"].items():
                mask = (times >= start) & (times < end)
                values = {"coverage_" + level: value[:, mask].mean(axis=1) for level, value in covers.items()}
                values.update(mean_seed_abs_coverage95_error=np.abs(covers["0.95"][:, mask].mean(axis=1) - .95),
                    squared_error_m2=scores["squared_error"][:, mask].mean(axis=1),
                    mean_NEES=scores["nees"][:, mask].mean(axis=1), mean_logdet_P=scores["logdet"][:, mask].mean(axis=1),
                    Gaussian_NLL=scores["nll"][:, mask].mean(axis=1), volume95_mm3=scores["volume_mm3"][:, mask].mean(axis=1),
                    update_mean_ms=data["runtime_s"][:, ci, mi, mask].mean(axis=1) * 1000,
                    observation_age_mean_s=data["observation_age_s"][:, ci, mask].mean(axis=1))
                for axis in range(3):
                    white = scores["white"][:, mask, axis]
                    values[f"white_mean_{axis}"] = white.mean(axis=1)
                    values[f"directional_normalized_MSE_{axis}"] = (error[:, mask, axis]**2 / scores["variance"][:, mask, axis]).mean(axis=1)
                    values[f"directional_coverage95_{axis}"] = (error[:, mask, axis]**2 / scores["variance"][:, mask, axis] <= chi2.ppf(.95, 1)).mean(axis=1)
                    for other in range(axis, 3):
                        values[f"white_second_moment_{axis}_{other}"] = (white * scores["white"][:, mask, other]).mean(axis=1)
                nis_mask = mask & (data["nis_dimension"][0, ci, mi] > 0)
                if nis_mask.any():
                    values["pre_adaptation_NIS"] = data["nis"][:, ci, mi, nis_mask].mean(axis=1)
                names = list(values)
                matrix = np.column_stack([values[name] for name in names])
                resampled = weights @ matrix
                metrics = {}
                for column, name in enumerate(names):
                    original, distribution = matrix[:, column].mean(), resampled[:, column]
                    if name == "squared_error_m2":
                        name, original, distribution = "RMSE_mm", 1000 * np.sqrt(original), 1000 * np.sqrt(distribution)
                    metrics[name] = dict(estimate=float(original), interval95=interval(distribution))
                metrics["marginal_absolute_coverage95_error"] = dict(estimate=float(abs(metrics["coverage_0.95"]["estimate"] - .95)),
                    interval95=interval(np.abs(resampled[:, names.index("coverage_0.95")] - .95)))
                row = dict(condition=condition, method=method, window=window, independent_seed_blocks=300,
                    ticks_per_seed=int(mask.sum()), metrics=metrics,
                    descriptive_NEES_quantiles=dict(zip(["0.05", "0.5", "0.95", "0.99"], np.quantile(scores["nees"][:, mask], [.05, .5, .95, .99]).tolist())),
                    update_p95_ms=float(np.percentile(data["runtime_s"][:, ci, mi, mask], 95) * 1000),
                    NIS_available_ticks_per_seed=int(nis_mask.sum()))
                summaries.append(row)
                if condition == "S2" and window == "noise":
                    primary_coverages[method] = covers["0.95"][:, mask].mean(axis=1)
            for origin in analysis["coverage_recovery_origins_s"]:
                if origin == 6.2 and condition != "S2":
                    continue
                if origin == 7. and condition == "S0":
                    continue
                band = analysis["recovery_coverage_band"]
                recovery.append(dict(condition=condition, method=method, quantity="marginal_95_percent_coverage_return_to_band",
                    origin_s=origin, result=first_sustained(times, marginal95, origin, 12., *band, analysis["recovery_consecutive_ticks"])))
            if condition != "S0":
                recovery.append(dict(condition=condition, method=method, quantity="median_noise_scale_response", origin_s=4.,
                    result=first_sustained(times, median_scale, 4., 7., analysis["noise_scale_response_threshold"], float("inf"), 1)))
                recovery.append(dict(condition=condition, method=method, quantity="median_noise_scale_return", origin_s=7.,
                    result=first_sustained(times, median_scale, 7., 12., 0., analysis["noise_scale_return_threshold"], 1)))
            scored = times >= 1.
            for axis in range(3):
                edges = np.asarray(frozen["variance_bin_internal_edges_by_axis"][axis])
                bin_ids = np.searchsorted(edges, scores["variance"][:, :, axis], side="right")
                for number in range(config["variance_bins"]["number_of_bins"]):
                    mask = (bin_ids == number) & scored[None, :]
                    counts = mask.sum(axis=1)
                    count = int(counts.sum())
                    seeds = int(np.count_nonzero(counts))
                    entry = dict(condition=condition, method=method, axis=axis, bin=number, samples=count,
                                 represented_seed_blocks=seeds, sparse=seeds < 30)
                    if count:
                        squared = (error[:, :, axis]**2 * mask).sum(axis=1)
                        variance = (scores["variance"][:, :, axis] * mask).sum(axis=1)
                        entry.update(RMSE_mm=float(1000 * np.sqrt(squared.sum() / count)),
                                     RMV_mm=float(1000 * np.sqrt(variance.sum() / count)))
                        denominators = weights @ counts
                        usable = denominators > 0
                        entry["RMSE_interval95"] = interval(1000 * np.sqrt((weights[usable] @ squared) / denominators[usable]))
                        entry["RMV_interval95"] = interval(1000 * np.sqrt((weights[usable] @ variance) / denominators[usable]))
                    reliability.append(entry)
    contrasts = {}
    for name, first, second in [("primary_A-P_minus_F-N", "A-P", "F-N"), ("secondary_A-P_minus_F-D", "A-P", "F-D"),
                                ("secondary_A-VB_minus_F-N", "A-VB", "F-N"), ("secondary_A-P_minus_A-VB", "A-P", "A-VB")]:
        contrasts[name] = paired_absolute_coverage_contrast(primary_coverages[first], primary_coverages[second], weights)
    report = dict(study_id=config["study_id"], status="complete", frozen_receipt_sha256=sha256(folder / "frozen.json"),
        counts=dict(seed_blocks=300, streams=900, filter_evaluations=3600, posterior_updates=432000, robot_episodes=0, MPC_calls=0),
        primary_and_secondary_S2_noise_contrasts=contrasts, window_summaries=summaries, recovery=recovery,
        bootstrap=dict(draws=10000, seed=analysis["bootstrap_seed"], unit="whole_paired_seed_block", confidence=.95),
        scientific_scope="Synthetic matched-model posterior position calibration only; no image inference or manipulation result",
        no_parameter_or_seed_extension=True, all_cases_accounted=True)
    write_json(folder / "analysis.json", report)
    write_json(folder / "curves.json", curves)
    write_json(folder / "reliability.json", reliability)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    report = analyze(args.folder)
    print(json.dumps(dict(counts=report["counts"], contrasts=report["primary_and_secondary_S2_noise_contrasts"]), indent=2))


if __name__ == "__main__":
    main()
