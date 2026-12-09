"""Freeze and execute the finite estimator-only calibration study."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

import numpy as np

from perception_mpc.estimation.calibration_estimators import CalibrationEstimator
from perception_mpc.experiments.prepare_fixed_base_study import seed_values
from perception_mpc.experiments.qualify_calibration_estimators import synthetic_stream
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.recording import json_value, sha256


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, default=json_value, allow_nan=False) + "\n")


def validate_protocol(config):
    if (config["study_id"] != "covariance_estimator_study_v2"
            or config["methods"] != list(CalibrationEstimator.METHODS)
            or config["conditions"] != ["S0", "S1", "S2"]
            or (config["independent_seed_blocks"], config["streams"], config["filter_evaluations"]) != (300, 900, 3600)
            or (config["period_s"], config["duration_s"], config["nominal_position_std_m"]) != (.1, 12., .003)
            or config["robot_episodes"] != 0 or config["MPC_calls"] != 0):
        raise ValueError("Scope changes require a new protocol version")
    if config["faults"] != dict(noise_std_multiplier=4., noise_interval_s=[4., 7.],
                                 S2_both_camera_outage_s=[5., 6.2], camera_delay_s=0., external_force_std_n=0.):
        raise ValueError("Faults must match the frozen synthetic generator")
    if config["analysis"]["bootstrap_draws"] != 10000 or config["analysis"]["append_seeds_or_retune_after_outcomes"]:
        raise ValueError("Invalid analysis/stopping convention")
    if type(config["seed_base"]) is not int or config["seed_base"] < 0:
        raise ValueError("Invalid seed base")


def audit_seeds(config, config_path, root=ROOT):
    """rg-prefilter JSON history, then inspect seed-bearing fields exactly."""
    seeds = set(range(config["seed_base"], config["seed_base"] + config["independent_seed_blocks"]))
    prefix = os.path.commonprefix([str(min(seeds)), str(max(seeds))])
    directories = [name for name in ("configs", "results", "outputs") if (root / name).is_dir()]
    result = subprocess.run(["rg", "-l", "-F", prefix, "--glob", "*.json", *directories], cwd=root,
                            capture_output=True, text=True, check=False)
    if result.returncode not in (0, 1):
        raise RuntimeError("Seed-history search failed: " + result.stderr)
    overlaps, inspected = [], 0
    for name in result.stdout.splitlines():
        path = root / name
        if path.resolve() == config_path.resolve():
            continue
        old = json.loads(path.read_text())
        inspected += 1
        overlap = sorted(seeds & seed_values(old))
        if overlap:
            overlaps.append(dict(path=name, seeds=overlap))
    return dict(passed=not overlaps, overlaps=overlaps, candidate_prefix=prefix,
                matching_history_JSON_files_inspected=inspected, scope=directories,
                limitation="Recorded JSON seed fields only; implicit ranges, external runs and non-JSON history are not proven fresh")


def verify_sources(frozen, root=ROOT):
    changed = [name for name, digest in frozen["source_sha256"].items()
               if not (root / name).is_file() or sha256(root / name) != digest]
    if changed:
        raise ValueError("Frozen inputs changed: " + ", ".join(changed))


def development_bin_edges(config, predictor, vb, fixed_scale):
    """Use only retired development streams, without changing estimator settings."""
    settings = config["variance_bins"]
    values = []
    for index in range(settings["development_seed_blocks"]):
        for condition in config["conditions"]:
            filters = [CalibrationEstimator(method, predictor, config["camera_names"], fixed_scale=fixed_scale,
                       vb_settings=vb) for method in config["methods"]]
            for now, batch, _ in synthetic_stream(config, predictor, condition, settings["development_seed_base"] + index):
                for estimator in filters:
                    row = estimator.step(now, batch)
                    if now >= 1.:
                        values.append(np.diag(row["position_covariance"]))
    quantiles = np.arange(1, settings["number_of_bins"]) / settings["number_of_bins"]
    edges = np.quantile(np.asarray(values), quantiles, axis=0).T
    if np.any(np.diff(edges, axis=1) <= 0):
        raise ValueError("Development bin edges are not distinct; stop before evaluation")
    return edges.tolist()


def prepare(config_path, output):
    config_path, output = Path(config_path), Path(output)
    config = json.loads(config_path.read_text())
    validate_protocol(config)
    if output.exists():
        raise FileExistsError(output)
    audit = audit_seeds(config, config_path)
    if not audit["passed"]:
        raise ValueError("Evaluation seeds overlap history: " + json.dumps(audit))
    qualification = json.loads((ROOT / config["qualification_manifest"]).read_text())
    report = json.loads((ROOT / config["qualification_report"]).read_text())
    fitted = json.loads((ROOT / config["fixed_development_fit"]).read_text())
    if not report["qualification_passed"] or fitted["variance_scale"] != report["fixed_development_fit"]["variance_scale"]:
        raise ValueError("Invalid qualification/development receipts")
    predictor, vb = qualification["public_predictor"], qualification["config"]["vb"]
    edges = development_bin_edges(config, predictor, vb, fitted["variance_scale"])
    extra = [config["protocol_document"], config["qualification_manifest"], config["qualification_report"],
             config["fixed_development_fit"], "tests/test_covariance_study.py", "tests/test_calibration_estimators.py"]
    hashes = source_hashes(extra)
    if sha256(config_path) != hashes.get(str(config_path.resolve().relative_to(ROOT))):
        raise ValueError("Protocol must be a hashed in-repository configuration")
    seeds = list(range(config["seed_base"], config["seed_base"] + config["independent_seed_blocks"]))
    frozen = dict(config=config, public_predictor=predictor, vb=vb, fixed_variance_scale=fitted["variance_scale"],
                  variance_bin_internal_edges_by_axis=edges, seeds=seeds, seed_audit=audit, source_sha256=hashes,
                  execution_admitted=True, robot_execution_admitted=False, evaluation_data_collected=False,
                  development_bin_filter_replays=48)
    output.mkdir(parents=True, exist_ok=False)
    write_json(output / "frozen.json", frozen)
    (output / "frozen.sha256").write_text(sha256(output / "frozen.json") + "\n")
    snapshot_sources(hashes, output / "source_snapshot")
    write_json(output / "ledger.json", [dict(seed=seed, status="unattempted", completed_conditions=[]) for seed in seeds])
    write_json(output / "STATUS.json", dict(status="prepared_not_run", completed_streams=0, completed_filter_evaluations=0,
                                            robot_episodes=0, MPC_calls=0))
    return frozen


def load_frozen(output):
    output = Path(output)
    if sha256(output / "frozen.json") != (output / "frozen.sha256").read_text().strip():
        raise ValueError("Frozen receipt checksum mismatch")
    frozen = json.loads((output / "frozen.json").read_text())
    validate_protocol(frozen["config"])
    verify_sources(frozen)
    return frozen


def run(output):
    import time
    if any(os.environ.get(name) != "1" for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")):
        raise ValueError("Set BLAS/OpenMP threads to one before process startup")
    output = Path(output)
    frozen = load_frozen(output)
    status = json.loads((output / "STATUS.json").read_text())
    if status["status"] != "prepared_not_run":
        raise ValueError("This version does not repeat or automatically resume evaluation")
    config, predictor = frozen["config"], frozen["public_predictor"]
    ledger = json.loads((output / "ledger.json").read_text())
    raw = output / "raw"
    raw.mkdir(exist_ok=False)
    write_json(output / "STATUS.json", dict(status="running", completed_streams=0, completed_filter_evaluations=0))
    completed, files = 0, {}
    tick_count = round(config["duration_s"] / config["period_s"])
    for index, seed in enumerate(frozen["seeds"]):
        arrays = dict(mean=np.zeros((3, 4, tick_count, 3)), covariance=np.zeros((3, 4, tick_count, 3, 3)),
                      truth=np.zeros((3, tick_count, 3)), measured=np.zeros((3, tick_count, 2, 3)),
                      available=np.zeros((3, tick_count, 2), dtype=bool), valid=np.zeros((3, 4, tick_count), dtype=bool),
                      nis=np.zeros((3, 4, tick_count)), nis_dimension=np.zeros((3, 4, tick_count), dtype=np.uint8),
                      runtime_s=np.zeros((3, 4, tick_count)), noise_scale=np.zeros((3, 4, tick_count)),
                      vb_alpha=np.zeros((3, tick_count, 2, 3)), vb_beta=np.zeros((3, tick_count, 2, 3)),
                      observation_age_s=np.zeros((3, tick_count)))
        ledger[index]["status"] = "running"
        try:
            for ci, condition in enumerate(config["conditions"]):
                filters = {method: CalibrationEstimator(method, predictor, config["camera_names"],
                           fixed_scale=frozen["fixed_variance_scale"], vb_settings=frozen["vb"]) for method in config["methods"]}
                last_observed = 0.
                for tick, (now, batch, truth) in enumerate(synthetic_stream(config, predictor, condition, seed)):
                    arrays["truth"][ci, tick] = truth
                    if batch:
                        last_observed = now
                    arrays["observation_age_s"][ci, tick] = now - last_observed
                    for obs in batch:
                        camera = config["camera_names"].index(obs.camera)
                        arrays["measured"][ci, tick, camera] = obs.position
                        arrays["available"][ci, tick, camera] = True
                    shift = (index + ci + tick) % 4
                    order = config["methods"][shift:] + config["methods"][:shift]
                    for method in order:
                        mi = config["methods"].index(method)
                        started = time.perf_counter()
                        row = filters[method].step(now, batch)
                        elapsed = time.perf_counter() - started
                        mean, covariance = row["position_mean"], row["position_covariance"]
                        if not np.isfinite(mean).all() or not np.isfinite(covariance).all() or np.linalg.eigvalsh(covariance).min() <= 0:
                            raise ValueError("Invalid posterior")
                        for key, value in (("mean", mean), ("covariance", covariance), ("runtime_s", elapsed),
                                           ("nis", row["predictive_nis"] or 0.), ("nis_dimension", row["predictive_nis_dimension"])):
                            arrays[key][ci, mi, tick] = value
                        if method == "A-VB":
                            parameters = row["noise_parameters"]
                            alpha = np.array([parameters[c]["alpha"] for c in config["camera_names"]])
                            beta = np.array([parameters[c]["beta"] for c in config["camera_names"]])
                            arrays["vb_alpha"][ci, tick], arrays["vb_beta"][ci, tick] = alpha, beta
                            arrays["noise_scale"][ci, mi, tick] = np.mean(beta / alpha)
                        else:
                            arrays["noise_scale"][ci, mi, tick] = row["variance_scale"]
                        arrays["valid"][ci, mi, tick] = True
                ledger[index]["completed_conditions"].append(condition)
                completed += 1
            path = raw / f"seed_{seed}.npz"
            np.savez_compressed(path, **arrays)
            files[str(path.relative_to(output))] = sha256(path)
            ledger[index]["status"] = "completed"
            write_json(output / "ledger.json", ledger)
            write_json(output / "STATUS.json", dict(status="running", completed_streams=completed,
                       completed_filter_evaluations=completed * 4, robot_episodes=0, MPC_calls=0))
            if (index + 1) % 25 == 0:
                verify_sources(frozen)
                print(f"Completed {index + 1}/300 seed blocks ({completed * 4}/3600 filters)", flush=True)
        except Exception as error:
            np.savez_compressed(raw / f"seed_{seed}_partial.npz", **arrays)
            ledger[index].update(status="failed", error=f"{type(error).__name__}: {error}")
            write_json(output / "ledger.json", ledger)
            write_json(output / "STATUS.json", dict(status="failed", error=ledger[index]["error"],
                       completed_streams=completed, completed_filter_evaluations=completed * 4, robot_episodes=0, MPC_calls=0))
            raise
    verify_sources(frozen)
    write_json(output / "raw_sha256.json", files)
    write_json(output / "STATUS.json", dict(status="evaluation_collected_analysis_pending", completed_streams=completed,
               completed_filter_evaluations=completed * 4, robot_episodes=0, MPC_calls=0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "run"))
    parser.add_argument("--config", type=Path, default=CONFIG_DIR / "covariance_estimator_study_v2.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.action == "prepare":
        frozen = prepare(args.config, args.output)
        print(json.dumps(dict(status="prepared_not_run", streams=900, filter_evaluations=3600,
                              seed_audit=frozen["seed_audit"], bins=frozen["variance_bin_internal_edges_by_axis"]), indent=2))
    else:
        run(args.output)


if __name__ == "__main__":
    main()
