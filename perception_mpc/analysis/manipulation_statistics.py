"""Frozen paired inference and complete-window covariance scoring conventions."""
import numpy as np
from scipy.stats import beta, chi2

from perception_mpc.analysis.analyze_covariance_study import score_arrays


def binomial_interval(successes, count, confidence=.95):
    if type(successes) is not int or type(count) is not int or not 0 <= successes <= count or count == 0:
        raise ValueError("A nonempty binomial count is required")
    alpha = 1 - confidence
    return [float(beta.ppf(alpha / 2, successes, count - successes + 1)) if successes else 0.,
            float(beta.ppf(1 - alpha / 2, successes + 1, count - successes)) if successes < count else 1.]


def paired_binary(first, second, confidence=.95):
    """First minus second; retain uncertainty even with zero discordant pairs."""
    first, second = np.asarray(first), np.asarray(second)
    if first.ndim != 1 or first.shape != second.shape or not len(first) or not np.isin(first, [0, 1]).all() or not np.isin(second, [0, 1]).all():
        raise ValueError("Nonempty aligned binary pairs are required")
    n = len(first)
    first_only = int(np.sum((first == 1) & (second == 0)))
    second_only = int(np.sum((first == 0) & (second == 1)))
    simultaneous_confidence = 1 - (1 - confidence) / 2
    plus = binomial_interval(first_only, n, simultaneous_confidence)
    minus = binomial_interval(second_only, n, simultaneous_confidence)
    return dict(estimate=float(np.mean(first.astype(int) - second.astype(int))), interval95=[plus[0] - minus[1], plus[1] - minus[0]],
                pairs=n, matched_counts=dict(both_success=int(np.sum((first == 1) & (second == 1))),
                    both_failure=int(np.sum((first == 0) & (second == 0))),
                    first_only_success=first_only, second_only_success=second_only),
                interval_method="Bonferroni simultaneous Clopper-Pearson discordance bounds")


def bootstrap_weights(count, draws, seed):
    return np.random.default_rng(seed).multinomial(count, np.full(count, 1 / count), size=draws) / count


def paired_continuous(arrays, coefficients, weights, *, rmse=False):
    """Recompute each eligible group statistic inside whole-block resamples."""
    arrays = np.asarray(arrays, dtype=float)
    coefficients = np.asarray(coefficients, dtype=float)
    if arrays.ndim != 2 or arrays.shape[0] != len(coefficients) or arrays.shape[1] != weights.shape[1]:
        raise ValueError("Aligned per-seed statistics and bootstrap blocks required")
    eligible = np.isfinite(arrays).all(axis=0)
    denominator = weights @ eligible
    usable = denominator > 0
    if not eligible.any():
        return dict(estimate=None, interval95=None, eligible_seed_blocks=0, usable_bootstrap_draws=0)
    matrix = np.where(eligible[None, :], arrays, 0.)
    original = matrix.sum(axis=1) / eligible.sum()
    distribution = (weights[usable] @ matrix.T) / denominator[usable, None]
    if rmse:
        if np.min(original) < 0 or np.min(distribution) < 0:
            raise ValueError("RMSE input must be squared error")
        original, distribution = 1000 * np.sqrt(original), 1000 * np.sqrt(distribution)
    contrasts = distribution @ coefficients
    return dict(estimate=float(original @ coefficients), interval95=np.quantile(contrasts, [.025, .975]).tolist(),
                eligible_seed_blocks=int(eligible.sum()), usable_bootstrap_draws=int(usable.sum()))


def summarize_positions(rows, edges, period=.1, window=None):
    """World-position diagnostics; time samples are not independent seed trials."""
    selected = [r for r in rows if r["held"] and r["time_s"] >= 1. - 1e-8
                and (window is None or window[0] - 1e-8 <= r["time_s"] < window[1] - 1e-8)]
    expected = None if window is None else np.arange(round((window[1] - window[0]) / period)) * period + window[0]
    times = np.asarray([r["time_s"] for r in selected])
    complete = bool(expected is not None and len(times) == len(expected) and np.allclose(times, expected, atol=1e-8, rtol=0))
    if not selected:
        return dict(updates=0, complete_window=complete, expected_updates=None if expected is None else len(expected), metrics=None, reliability=[])
    mean = np.asarray([r["posterior_position_m"] for r in selected])
    truth = np.asarray([r["truth_position_m_evaluator_only"] for r in selected])
    covariance = np.asarray([r["posterior_covariance_m2"] for r in selected])
    error = mean - truth
    scores = score_arrays(error, covariance)
    metrics = {"coverage_" + str(level): float(np.mean(scores["nees"] <= chi2.ppf(level, 3))) for level in (.5, .8, .9, .95, .99)}
    metrics.update(mean_squared_error_m2=float(scores["squared_error"].mean()),
                   mean_NEES=float(scores["nees"].mean()), mean_volume95_mm3=float(scores["volume_mm3"].mean()),
                   mean_logdet_P=float(scores["logdet"].mean()), mean_Gaussian_NLL=float(scores["nll"].mean()),
                   mean_seed_absolute_coverage95_error=abs(metrics["coverage_0.95"] - .95))
    white = scores["white"]
    metrics["whitened_mean"] = white.mean(axis=0).tolist()
    metrics["whitened_second_moment"] = (white.T @ white / len(white)).tolist()
    metrics["directional_normalized_MSE"] = (error**2 / scores["variance"]).mean(axis=0).tolist()
    metrics["directional_coverage95"] = (error**2 / scores["variance"] <= chi2.ppf(.95, 1)).mean(axis=0).tolist()
    bins = []
    for axis in range(3):
        identifiers = np.searchsorted(edges[axis], scores["variance"][:, axis], side="right")
        for number in range(5):
            mask = identifiers == number
            bins.append(dict(axis=axis, bin=number, updates=int(mask.sum()),
                             squared_error_sum_m2=float(np.sum(error[mask, axis]**2)),
                             variance_sum_m2=float(np.sum(scores["variance"][mask, axis]))))
    return dict(updates=len(selected), expected_updates=None if expected is None else len(expected),
                complete_window=complete, metrics=metrics, reliability=bins)


def case_diagnostics(rows, config, edges):
    windows = {name: summarize_positions(rows, edges, window=window) for name, window in config["analysis"]["windows"].items()}
    phases = {phase: summarize_positions([r for r in rows if r["phase"] == phase], edges) for phase in ("lift", "transfer", "lower")}
    strata = {name: [] for name in ("current", "age_0.1_to_0.5", "age_0.5_or_more", "never_observed")}
    last = None
    for row in rows:
        if row["observations"]:
            last = row["time_s"]
        age = None if last is None else max(0., row["time_s"] - last)
        name = "never_observed" if age is None else ("current" if age < .1 - 1e-8 else ("age_0.1_to_0.5" if age < .5 - 1e-8 else "age_0.5_or_more"))
        strata[name].append(row)
    return dict(windows=windows, all_held=summarize_positions(rows, edges), phases=phases,
                observation_age={name: summarize_positions(group, edges) for name, group in strata.items()})
