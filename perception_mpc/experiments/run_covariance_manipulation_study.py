"""Prepare or execute exactly one admitted, paired 240-episode evaluation."""
import argparse
import copy
import gzip
import json
import os
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np

from perception_mpc.analysis.analyze_covariance_admission import analyze_episode
from perception_mpc.analysis.manipulation_statistics import case_diagnostics
from perception_mpc.experiments.prepare_covariance_setup import effective_setup, write_json
from perception_mpc.experiments.prepare_fixed_base_study import seed_values
from perception_mpc.experiments.run_covariance_admission import now, verify_frozen as verify_admission, verify_prior
from perception_mpc.experiments.run_covariance_estimator_study import verify_sources
from perception_mpc.paths import ROOT, CONFIG_DIR
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.experiment import run as run_episode
from perception_mpc.simulation.recording import sha256


def validate_protocol(config):
    if (config["study_id"] != "covariance_manipulation_study_v1"
            or config["independent_seed_pairs"] != 20 or config["maximum_robot_episodes"] != 240
            or config["pipelines"] != ["D-F", "D-A", "G-F", "G-A"] or config["conditions"] != ["S0", "S1", "S2"]
            or (config["grasp_seed_base"], config["sensor_seed_base"]) != (770000000, 770000100)
            or config["analysis"]["bootstrap_seed"] != 880000101
            or config["analysis"]["bootstrap_draws"] != 10000
            or config["analysis"]["confidence_level"] != .95
            or config["analysis"]["coverage_levels"] != [.5, .8, .9, .95, .99]
            or config["analysis"]["windows"] != dict(baseline=[1., 4.], noise=[4., 7.], outage=[5., 6.2], recovery=[7., 8.5])
            or config["analysis"]["variance_reliability_bins"]["number"] != 5
            or config["analysis"]["variance_reliability_bins"]["minimum_represented_seed_blocks"] != 10
            or config["analysis"]["application_primary_contrast"] != "S2_G-A_minus_G-F_strict_physical_success_probability"
            or config["case_order"] != "condition_then_pair_with_pipeline_rotation_by_pair_plus_condition_index"
            or config["execution"]["mode"] != "offline_physics_paused_during_solves"
            or config["execution"]["render_during_solves"] or not config["execution"]["record_every_physics_step"]
            or config["execution"]["threads"] != 1 or config["execution"]["automatic_resume"]
            or config["execution"]["retry_scientific_failures"] or config["execution"]["stop_on_nominal_scientific_failure"]
            or config["analysis"]["append_seeds_or_retune_after_results"] or config["changes_allowed_after_freeze"]):
        raise ValueError("Scope changes require a new protocol version")


def build_cases(config):
    validate_protocol(config)
    pairs = [dict(pair_index=i, grasp_seed=config["grasp_seed_base"] + i,
                  sensor_seed=config["sensor_seed_base"] + i) for i in range(20)]
    cases = []
    for ci, condition in enumerate(config["conditions"]):
        for pair in pairs:
            shift = (pair["pair_index"] + ci) % 4
            methods = config["pipelines"][shift:] + config["pipelines"][:shift]
            for order, pipeline in enumerate(methods):
                cases.append(dict(case_id=f"{condition}_p{pair['pair_index'] + 1:02d}_{pipeline}",
                    condition=condition, pipeline=pipeline, order_in_block=order, **pair))
    return pairs, cases


def audit_seeds(config, config_path, root=ROOT):
    pairs, _ = build_cases(config)
    candidates = {p[key] for p in pairs for key in ("grasp_seed", "sensor_seed")} | {config["analysis"]["bootstrap_seed"]}
    directories = [name for name in ("configs", "results", "outputs") if (root / name).is_dir()]
    command = ["rg", "--no-ignore", "--hidden", "-z", "-l", "-F", "-e", "770000", "-e", "880000101",
               "--glob", "*.json", "--glob", "*.json.gz", *directories]
    found = subprocess.run(command, cwd=root, capture_output=True, text=True, check=False)
    if found.returncode not in (0, 1):
        raise RuntimeError("Seed history search failed: " + found.stderr)
    overlaps, unreadable, inspected = [], [], {}
    for name in sorted(found.stdout.splitlines()):
        path = root / name
        if path.resolve() == config_path.resolve():
            continue
        try:
            if path.suffix == ".gz":
                with gzip.open(path, "rt") as stream:
                    old = json.load(stream)
            else:
                old = json.loads(path.read_text())
            inspected[name] = sha256(path)
            overlap = sorted(candidates & seed_values(old))
            if overlap:
                overlaps.append(dict(path=name, seeds=overlap))
        except (OSError, UnicodeError, ValueError) as error:
            unreadable.append(dict(path=name, error=repr(error)))
    return dict(passed=not overlaps and not unreadable, overlaps=overlaps, unreadable=unreadable,
                candidate_seed_count=len(candidates), command=command,
                matched_history_files_sha256=inspected,
                limitation="Recorded JSON/JSON.gz seed-bearing fields, including ignored local outputs; implicit ranges and unrecorded/external runs are not proven fresh")


def verify_archive(directory):
    inventory = json.loads((directory / "artifact_sha256.json").read_text())
    for name, digest in inventory.items():
        if sha256(directory / name) != digest:
            raise ValueError("Prior archive changed: " + name)
    return dict(passed=True, files=len(inventory), inventory_sha256=sha256(directory / "artifact_sha256.json"))


def admission_edges(archive):
    values = []
    for condition in ("S0", "S1", "S2"):
        for pipeline in ("D-F", "D-A", "G-F", "G-A"):
            with gzip.open(archive / condition / pipeline / "calibration_updates.json.gz", "rt") as stream:
                rows = json.load(stream)
            values.extend(np.diag(r["posterior_covariance_m2"]) for r in rows if r["held"] and r["time_s"] >= 1.)
    edges = np.quantile(values, [.2, .4, .6, .8], axis=0).T
    if edges.shape != (3, 4) or np.any(np.diff(edges, axis=1) <= 0):
        raise ValueError("Retired development variance bins are not distinct")
    return edges.tolist(), len(values)


def storage_check(config, output, remaining=240):
    free = shutil.disk_usage(output if output.exists() else output.parent).free
    required = config["execution"]["minimum_free_reserve_bytes"] + remaining * config["execution"]["estimated_storage_bytes_per_case"]
    if free < required:
        raise OSError(f"Insufficient storage: free={free}, required={required}")
    return dict(free_bytes=free, required_bytes=required, passed=True)


def prepare(config_path, output):
    config_path, output = Path(config_path), Path(output)
    if output.exists():
        raise FileExistsError(output)
    config = json.loads(config_path.read_text())
    pairs, cases = build_cases(config)
    seed_audit = audit_seeds(config, config_path)
    if not seed_audit["passed"]:
        raise ValueError("Seed history overlap or unreadable matching file: " + json.dumps(seed_audit))
    admission_archive, admission_raw = ROOT / config["admission_archive"], ROOT / config["admission_raw"]
    archive_receipt = verify_archive(admission_archive)
    admitted = verify_admission(admission_raw)
    completion = json.loads((admission_archive / "COMPLETION.json").read_text())
    if completion["status"] != "admission_passed" or completion["strict_physical_successes"] != 12 or not completion["independent_audit_passed"]:
        raise ValueError("All twelve engineering admission cases must pass first")
    effective = effective_setup(json.loads((ROOT / config["planning_manifest"]).read_text()))
    if effective != admitted["effective"]:
        raise ValueError("Scene, faults or effective controller settings differ from admission")
    estimator_receipt = verify_prior(ROOT / config["estimator_archive"])
    edges, retired_updates = admission_edges(admission_archive)
    storage = storage_check(config, output)
    extras = [str(config_path.resolve().relative_to(ROOT)), config["protocol_document"],
              config["admission_archive"] + "/COMPLETION.json", config["admission_archive"] + "/frozen.json",
              config["admission_archive"] + "/artifact_sha256.json", "tests/test_covariance_manipulation_study.py"]
    for condition in config["conditions"]:
        for pipeline in config["pipelines"]:
            extras.append(f"{config['admission_archive']}/{condition}/{pipeline}/calibration_updates.json.gz")
    hashes = source_hashes(extras)
    frozen = dict(prepared_at_utc=now(), config=config, seed_pairs=pairs, cases=cases,
                  effective=effective, motion_model=admitted["motion_model"],
                  variance_bin_internal_edges_world_axes=edges, retired_admission_bin_updates=retired_updates,
                  seed_audit=seed_audit, admission_integrity=archive_receipt, estimator_integrity=estimator_receipt,
                  storage=storage, source_sha256=hashes, execution_admitted=True,
                  evaluation_data_collected=False, robot_episodes_started=0, MPC_calls=0,
                  admission_frozen_sha256=completion["frozen_sha256"])
    output.mkdir(parents=True, exist_ok=False)
    write_json(output / "frozen.json", frozen)
    (output / "frozen.sha256").write_text(sha256(output / "frozen.json") + "\n")
    snapshot_sources(hashes, output / "source_snapshot")
    write_json(output / "seed_pairs.json", pairs)
    write_json(output / "ledger.json", [{**case, "status": "unattempted"} for case in cases])
    write_json(output / "STATUS.json", dict(status="prepared_not_run", robot_episodes_started=0,
               robot_episodes_completed=0, MPC_calls=0, maximum_robot_episodes=240))
    return frozen


def load_frozen(output):
    output = Path(output)
    if sha256(output / "frozen.json") != (output / "frozen.sha256").read_text().strip():
        raise ValueError("Frozen evaluation receipt checksum mismatch")
    frozen = json.loads((output / "frozen.json").read_text())
    validate_protocol(frozen["config"])
    pairs, cases = build_cases(frozen["config"])
    if frozen["seed_pairs"] != pairs or frozen["cases"] != cases:
        raise ValueError("Frozen seed pairs/cases changed")
    verify_sources(frozen)
    return frozen


def execute(output):
    output = Path(output)
    frozen = load_frozen(output)
    config, effective = frozen["config"], frozen["effective"]
    if any(os.environ.get(key) != "1" for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")):
        raise ValueError("Use one BLAS/OpenMP thread from runtime startup")
    storage_check(config, output)
    if json.loads((output / "STATUS.json").read_text())["status"] != "prepared_not_run":
        raise ValueError("No repeated or automatic resumed execution")
    with (output / "execution_started.json").open("x") as stream:
        json.dump(dict(started_at_utc=now(), frozen_sha256=sha256(output / "frozen.json")), stream)
    ledger = [{**case, "status": "unattempted"} for case in frozen["cases"]]
    report = dict(status="running", completed_cases=0, maximum_robot_episodes=240, runs=[])
    started = time.perf_counter()
    for index, case in enumerate(ledger):
        began = False
        try:
            load_frozen(output)
            storage_check(config, output, 240 - index)
            case.update(status="started", started_at_utc=now())
            write_json(output / "ledger.json", ledger)
            write_json(output / "STATUS.json", dict(status="running", robot_episodes_started=index + 1, robot_episodes_completed=len(report["runs"]), current_case=case["case_id"]))
            print("EVALUATION", index + 1, "/240", case["case_id"], flush=True)
            pipeline = effective["pipelines"][case["pipeline"]]
            directory = output / "episodes" / case["case_id"]
            wall = time.perf_counter()
            began = True
            run_episode(copy.deepcopy(effective["task"]), directory, controller="belief-grasp-joint-directional",
                nmpc_settings=copy.deepcopy(effective["control"]), uncertainty_settings=copy.deepcopy(effective["evaluator_sensor_settings"][case["condition"]]),
                sensor_seed=case["sensor_seed"], risk_settings=copy.deepcopy(effective["risk"]), pause_settings=copy.deepcopy(effective["pause"]),
                joint_directional_settings={**copy.deepcopy(effective["joint"]), "comparison_mode": pipeline["comparison_mode"]},
                grasp_offset_hand_m=np.random.default_rng(case["grasp_seed"]).normal(0., pipeline["predictor"]["grasp_prior_std_m"], 3),
                grasp_prediction_settings=copy.deepcopy(pipeline["predictor"]), motion_covariance_model=copy.deepcopy(frozen["motion_model"]),
                scene_config=copy.deepcopy(effective["scene"]), record=True)
            row = analyze_episode(directory, case["condition"], case["pipeline"], effective, case["sensor_seed"])
            with gzip.open(directory / "calibration_updates.json.gz", "rt") as stream:
                updates = json.load(stream)
            raw_result = json.loads((directory / "result.json").read_text())
            belief = json.loads((directory / "belief.json").read_text())
            margin_windows = {}
            for name, (start, end) in config["analysis"]["windows"].items():
                margins = [max(v for stage in r["object_constraint_tightening_m"] for v in stage) * 1000
                           for r in belief if r["held"] and start - 1e-8 <= r["time_s"] < end - 1e-8]
                margin_windows[name] = dict(planning_updates=len(margins), mean_max_margin_mm=float(np.mean(margins)) if margins else None,
                                           largest_margin_mm=max(margins) if margins else None)
            row.update(case_id=case["case_id"], pair_index=case["pair_index"], grasp_seed=case["grasp_seed"], sensor_seed=case["sensor_seed"],
                       engineering_only=False, scope="Frozen fresh-seed application evaluation; paired block is the inference unit",
                       diagnostics=case_diagnostics(updates, config, frozen["variance_bin_internal_edges_world_axes"]),
                       passage=raw_result["passage"], margin_windows=margin_windows,
                       backend_build_s=raw_result.get("joint_backend_build_s"), backend_template_build_s=raw_result.get("joint_backend_template_build_s"),
                       wall_s=time.perf_counter() - wall)
            write_json(directory / "case_summary.json", row)
            case.update(status="completed", finished_at_utc=now(), summary_sha256=sha256(directory / "case_summary.json"),
                        posterior_updates_sha256=sha256(directory / "calibration_updates.json.gz"))
            report["runs"].append(row)
            report["completed_cases"] = len(report["runs"])
            write_json(output / "ledger.json", ledger)
            write_json(output / "report.json", report)
            print("DONE", case["case_id"], "strict_success=", row["strict_physical_success"], "rejections=", row["optimizer_rejections"], flush=True)
        except Exception as error:
            case.update(status="infrastructure_or_integrity_failure" if began else "unattempted", error=repr(error))
            report.update(status="infrastructure_or_integrity_failure", error=repr(error))
            write_json(output / "ledger.json", ledger)
            break
    else:
        report["status"] = "evaluation_collected_analysis_pending"
    try:
        source_integrity = bool(load_frozen(output))
    except (ValueError, OSError) as error:
        source_integrity = False
        report.update(status="infrastructure_or_integrity_failure", error=repr(error))
    report.update(wall_s=time.perf_counter() - started, robot_episodes_started=sum(c["status"] != "unattempted" for c in ledger),
                  finished_at_utc=now(), fresh_seed_pairs=20, source_integrity_verified=source_integrity)
    write_json(output / "report.json", report)
    write_json(output / "STATUS.json", {k: v for k, v in report.items() if k != "runs"})
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "verify", "run"))
    parser.add_argument("--config", type=Path, default=CONFIG_DIR / "covariance_manipulation_study_v1.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.config, args.output) if args.action == "prepare" else (load_frozen(args.output) if args.action == "verify" else execute(args.output))
    print(json.dumps(dict(status=result.get("status", "frozen_verified"), cases=len(result.get("cases", result.get("runs", []))),
                          evaluation_data_collected=result.get("evaluation_data_collected", result.get("completed_cases", 0) > 0)), indent=2))
    if args.action == "run" and result["status"] != "evaluation_collected_analysis_pending":
        raise SystemExit(1)
