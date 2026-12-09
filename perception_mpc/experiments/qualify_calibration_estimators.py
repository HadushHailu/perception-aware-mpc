"""Bounded estimator engineering qualification; no robot or MPC execution."""
import argparse
from fractions import Fraction
import gzip
import json
from pathlib import Path
import time

import numpy as np
from scipy.stats import binomtest, chi2

from perception_mpc.estimation.calibration_estimators import CalibrationEstimator, fit_fixed_scale, vb_linear_update
from perception_mpc.estimation.grasp_prediction import PositionMeasurement
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes
from perception_mpc.simulation.recording import json_value


def synthetic_stream(config, predictor, condition, seed):
    """Evaluator-side generator; all conditions consume identical random draws."""
    if condition not in ("S0", "S1", "S2"):
        raise ValueError("Use an explicit S0/S1/S2 qualification condition")
    motion_seed, sensor_seed = np.random.SeedSequence(seed).spawn(2)
    motion, sensor = np.random.default_rng(motion_seed), np.random.default_rng(sensor_seed)
    truth = motion.normal(0., predictor["grasp_prior_std_m"], 3)
    dt, nominal = config["period_s"], config["nominal_position_std_m"]
    for tick in range(round(config["duration_s"] / dt)):
        now = round(tick * dt, 10)
        if tick:
            truth += motion.normal(0., predictor["offset_diffusion_m_sqrt_s"] * np.sqrt(dt), 3)
        scale = 4. if condition != "S0" and 4. <= now < 7. else 1.
        noise = sensor.normal(0., nominal, (2, 3)) * scale
        batch = [] if condition == "S2" and 5. <= now < 6.2 else [
            PositionMeasurement(name, now, truth + error, np.eye(3) * nominal**2)
            for name, error in zip(config["camera_names"], noise)]
        yield now, batch, truth.copy()


def equation_fixture():
    path = ROOT / "tests/fixtures/vb_2009_scalar_update.json"
    fixture = json.loads(path.read_text())
    inputs = [np.array(fixture[key]) for key in ("mean", "covariance", "design", "observed", "alpha_prior", "beta_prior")]
    maximum = 0.
    for count, label in [(1, "one_iteration"), (2, "two_iterations")]:
        expected = [float(Fraction(fixture[label][key])) for key in ("mean", "covariance", "alpha", "beta", "used_variance")]
        actual = vb_linear_update(*inputs, count)
        maximum = max(maximum, float(np.max(np.abs([a.flat[0] for a in actual] - np.array(expected)))))
    return dict(passed=maximum < 1e-13, maximum_absolute_error=maximum,
                provenance="independent_hand_derived_scalar_fixture_not_author_program_output")


def qualify(config_path, output):
    config_path, output = Path(config_path), Path(output)
    config = json.loads(config_path.read_text())
    if config["methods"] != list(CalibrationEstimator.METHODS):
        raise ValueError("Declare the complete four-estimator qualification set")
    if config["period_s"] != config["vb"]["period_s"] or config["period_s"] != .1 or config["duration_s"] != 12.:
        raise ValueError("This qualification uses a declared 100 ms, twelve-second protocol")
    predictor_source = json.loads((CONFIG_DIR / "grasp_prediction_config.json").read_text())
    keys = ("grasp_prior_std_m", "offset_diffusion_m_sqrt_s", "cv_acceleration_psd_m2_s3", "cv_velocity_prior_std_m_s")
    predictor = {key: predictor_source[key] for key in keys}
    predictor["measurement_noise_adaptation"] = config["adaptation"]
    output.mkdir(parents=True, exist_ok=False)
    write = lambda name, value: (output / name).write_text(json.dumps(value, indent=2, default=json_value, allow_nan=False) + "\n")
    write("STATUS.json", dict(status="in_progress", robot_episodes=0, MPC_calls=0))
    hashes = source_hashes(["tests/test_calibration_estimators.py", "tests/fixtures/vb_2009_scalar_update.json"])
    write("manifest.json", dict(config=config, public_predictor=predictor, source_sha256=hashes,
                               development_and_qualification_only=True, evaluation_protocol_amended=False))
    try:
        pairs = []
        development = config["development_fit"]
        for index in range(development["independent_seed_blocks"]):
            for condition in development["conditions"]:
                pairs.extend(batch for _, batch, _ in synthetic_stream(config, predictor, condition, development["seed_base"] + index) if len(batch) == 2)
        fitted = fit_fixed_scale(pairs, config["adaptation"]["variance_scale_bounds"])
        write("fixed_development_fit.json", fitted)
        levels = config["nominal_sanity"]["coverage_levels"]
        thresholds = {str(level): chi2.ppf(level, 3) for level in levels}
        timing = {method: [] for method in config["methods"]}
        minimum_eigenvalue = {method: float("inf") for method in config["methods"]}

        def execute(condition, seed):
            filters = {method: CalibrationEstimator(method, predictor, config["camera_names"],
                       fixed_scale=fitted["variance_scale"], vb_settings=config["vb"]) for method in config["methods"]}
            rows = []
            for now, batch, truth in synthetic_stream(config, predictor, condition, seed):
                for method, estimator in filters.items():
                    started = time.perf_counter()
                    row = estimator.step(now, batch)
                    timing[method].append(time.perf_counter() - started)
                    covariance = row["position_covariance"]
                    smallest = float(np.linalg.eigvalsh(covariance).min())
                    minimum_eigenvalue[method] = min(minimum_eigenvalue[method], smallest)
                    if smallest <= 0 or not np.isfinite(covariance).all() or not np.isfinite(row["position_mean"]).all():
                        raise ValueError("Nonfinite estimate or non-positive-definite posterior")
                    error = row["position_mean"] - truth
                    nees = float(error @ np.linalg.solve(covariance, error))
                    row.update(method=method, seed=seed, condition=condition, evaluator_only=dict(
                        nees=nees, squared_error_m2=float(error @ error), logdet_P=float(np.linalg.slogdet(covariance)[1]),
                        coverage={level: bool(nees <= threshold) for level, threshold in thresholds.items()}))
                    rows.append(row)
            return rows

        finals = []
        nominal = config["nominal_sanity"]
        for index in range(nominal["independent_seed_blocks"]):
            rows = execute("S0", nominal["seed_base"] + index)
            finals.extend(rows[-len(config["methods"]):])
        nominal_summary = {}
        for method in config["methods"]:
            selected = [r["evaluator_only"] for r in finals if r["method"] == method]
            coverage = {}
            for level in levels:
                count = sum(r["coverage"][str(level)] for r in selected)
                test = binomtest(count, len(selected), level)
                interval = test.proportion_ci(confidence_level=.99, method="exact")
                coverage[str(level)] = dict(covered=count, independent_samples=len(selected),
                    frequency=count / len(selected), two_sided_binomial_p=float(test.pvalue),
                    exact_99_percent_interval=[float(interval.low), float(interval.high)])
            nominal_summary[method] = dict(coverage=coverage, mean_nees=float(np.mean([r["nees"] for r in selected])),
                rms_error_mm=float(1000 * np.sqrt(np.mean([r["squared_error_m2"] for r in selected]))),
                mean_logdet_P=float(np.mean([r["logdet_P"] for r in selected])))
        fault_rows, structural = [], []
        for condition in config["fault_interface_check"]["conditions"]:
            rows = execute(condition, config["fault_interface_check"]["seed"])
            fault_rows.extend(rows)
            if condition != "S2":
                continue
            for method in config["methods"]:
                lookup = {r["time_s"]: r for r in rows if r["method"] == method}
                before, end = lookup[4.9], lookup[6.1]
                expected = before["position_covariance"] + np.eye(3) * predictor["offset_diffusion_m_sqrt_s"]**2 * 1.2
                covariance_error = float(np.max(np.abs(end["position_covariance"] - expected)))
                mean_error = float(np.max(np.abs(end["position_mean"] - before["position_mean"])))
                missing = sum(r["observations"] == 0 for r in lookup.values())
                passed = covariance_error < 1e-13 and mean_error < 1e-13 and missing == 12 and lookup[6.2]["observations"] == 2
                structural.append(dict(method=method, passed=passed, outage_ticks=missing,
                                       Q_propagation_maximum_error=covariance_error, unobserved_mean_change=mean_error))
        fixture = equation_fixture()
        reference_pass = all(row["two_sided_binomial_p"] >= .01 for row in nominal_summary["F-N"]["coverage"].values())
        passed = fixture["passed"] and reference_pass and all(r["passed"] for r in structural)
        report = dict(status="estimator_engineering_checks_passed" if passed else "estimator_engineering_check_failed",
            qualification_passed=passed, equation_fixture=fixture, nominal_generator_reference_sanity_passed=reference_pass,
            fixed_development_fit=fitted, nominal_final_posterior_summary=nominal_summary,
            fault_interface_checks=structural, minimum_posterior_eigenvalue=minimum_eigenvalue,
            runtime_ms={m: dict(mean=float(np.mean(t) * 1000), p95=float(np.percentile(t, 95) * 1000), updates=len(t)) for m, t in timing.items()},
            counts=dict(development_streams=development["independent_seed_blocks"] * len(development["conditions"]),
                        nominal_streams=nominal["independent_seed_blocks"], fault_streams=len(config["fault_interface_check"]["conditions"]),
                        filter_evaluations=(nominal["independent_seed_blocks"] + len(config["fault_interface_check"]["conditions"])) * len(config["methods"]),
                        robot_episodes=0, MPC_calls=0, parameter_searches=0),
            scientific_performance_used_as_acceptance_gate=False,
            known_R_reference_sanity_is_generator_check=True,
            calibrated_posterior_or_superiority_established=False,
            scope="Independent implementation, interface and model-matched synthetic sanity checks; not a reproduction of published benchmark results or frozen study evaluation",
            evaluation_protocol_amended=False, controller_code_changed=False)
        write("report.json", report)
        write("nominal_final_samples.json", finals)
        with gzip.open(output / "fault_samples.json.gz", "wt") as stream:
            json.dump(fault_rows, stream, default=json_value, allow_nan=False)
        write("STATUS.json", dict(status=report["status"], robot_episodes=0, MPC_calls=0))
        return report
    except Exception as error:
        write("STATUS.json", dict(status="qualification_error", error=f"{type(error).__name__}: {error}", robot_episodes=0, MPC_calls=0))
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG_DIR / "covariance_estimator_qualification_v1.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = qualify(args.config, args.output)
    print(json.dumps(report, indent=2))
    if not report["qualification_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
