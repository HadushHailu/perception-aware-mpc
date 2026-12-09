"""One-shot, at-most-twelve retired-seed Franka admission; no optimizer changes."""
import argparse
import copy
from datetime import datetime, timezone
import gzip
import json
import os
from pathlib import Path
import platform
import time

import mujoco
import numpy as np

from perception_mpc.analysis.analyze_covariance_admission import analyze_episode, nominal_passes
from perception_mpc.analysis.replay_calibration_setup import captured_observations
from perception_mpc.controllers.joint_directional_mpc import JointDirectionalNMPC
from perception_mpc.estimation.calibration_estimators import CalibrationEstimator, camera_batch_to_grasp
from perception_mpc.experiments.prepare_covariance_setup import effective_setup, write_json
from perception_mpc.paths import ROOT, CONFIG_DIR
from perception_mpc.provenance import snapshot_sources, source_hashes
from perception_mpc.simulation.experiment import create_episode, run
from perception_mpc.simulation.recording import sha256


def now():
    return datetime.now(timezone.utc).isoformat()


def verify_prior(directory):
    """Check the completed estimator archive and its frozen source inputs."""
    directory = Path(directory)
    inventory = json.loads((directory / "artifact_sha256.json").read_text())
    for name, digest in inventory.items():
        if sha256(directory / name) != digest:
            raise ValueError("Frozen estimator artifact changed: " + name)
    frozen = json.loads((directory / "frozen.json").read_text())
    for name, digest in frozen["source_sha256"].items():
        if sha256(ROOT / name) != digest:
            raise ValueError("Earlier frozen estimator source changed: " + name)
    completion = json.loads((directory / "COMPLETION.json").read_text())
    if completion["status"] != "complete" or not completion["independent_audit_passed"]:
        raise ValueError("Requires completed estimator comparison")
    return dict(passed=True, checked_artifacts=len(inventory),
                frozen_sha256=sha256(directory / "frozen.json"),
                artifact_inventory_sha256=sha256(directory / "artifact_sha256.json"))


def validate_config(config):
    expected = [[condition, pipeline] for condition in ("S0", "S1", "S2")
                for pipeline in ("D-F", "D-A", "G-F", "G-A")]
    if (config["case_order"] != expected or config["maximum_robot_episodes"] != 12
            or (config["grasp_seed"], config["sensor_seed"]) != (901, 1001)
            or config["fresh_evaluation_allowed"] or config["retry_failed_cases"]
            or config["solver_or_geometry_changes_allowed"]
            or not config["stop_after_first_nominal_admission_failure"]):
        raise ValueError("Admission budget, order or scope changed")


def preflight(effective, motion):
    """Instantiate four controllers and replay existing observations, no solves."""
    setup = ROOT / "results/covariance_calibration_setup_v1"
    public = json.loads((setup / "effective_public_settings.json").read_text())
    for key in ("scene", "control", "joint", "risk", "pause", "pipelines", "public_sensor_settings"):
        if public[key] != effective[key]:
            raise ValueError("Prepared fixture differs from admission settings: " + key)
    model, _, scene, reference, _ = create_episode(effective["task"], scene_config=effective["scene"])
    maximum_mean_error = maximum_covariance_error = maximum_scale_error = 0.
    instantiated = {}
    for condition in ("S0", "S1", "S2"):
        with gzip.open(setup / "sensor_wiring" / condition / "public_observations.json.gz", "rt") as stream:
            frames = json.load(stream)
        for name, pipeline in effective["pipelines"].items():
            policy = JointDirectionalNMPC(model, scene, reference, effective["task"]["control_period"],
                copy.deepcopy(effective["control"]), copy.deepcopy(effective["public_sensor_settings"]),
                copy.deepcopy(effective["risk"]), copy.deepcopy(pipeline["predictor"]),
                "calibrated", copy.deepcopy(motion), constraint_mode="directional",
                joint_settings={**copy.deepcopy(effective["joint"]), "comparison_mode": pipeline["comparison_mode"]})
            estimator = CalibrationEstimator("A-P" if name.endswith("A") else "F-N",
                pipeline["predictor"], effective["public_sensor_settings"]["cameras"])
            if policy.n != 3 or policy.expected_camera_delay_s != 0 or policy.delivery_delay_steps != 0:
                raise ValueError("Instantiated horizon/delay differs from protocol")
            forbidden = {"degradation_interval_s", "degradation_std_multiplier", "dropout_interval_s", "process_force_seed"}
            if forbidden & (set(policy.public_noise) | set(policy.predictor_settings)):
                raise ValueError("Hidden simulator settings entered controller assumptions")
            for row in frames:
                observation = dict(joint_position=np.asarray(row["joint_position"]),
                                   joint_velocity=np.asarray(row["joint_velocity"]),
                                   camera_observations=captured_observations(row["camera_observations"]))
                elapsed = row["arrival_time_s"]
                policy.update_estimate(elapsed, observation)
                position, rotation = policy.geometry(observation["joint_position"])[:2]
                batch = camera_batch_to_grasp(observation["camera_observations"], position, rotation, policy.public_noise)
                diagnostic = estimator.step(elapsed, batch)
                maximum_mean_error = max(maximum_mean_error, float(np.max(np.abs(policy.grasp_filter.x - diagnostic["position_mean"]))))
                maximum_covariance_error = max(maximum_covariance_error, float(np.max(np.abs(policy.grasp_filter.P - diagnostic["position_covariance"]))))
                maximum_scale_error = max(maximum_scale_error, abs(policy.grasp_filter.measurement_noise_scale - diagnostic["variance_scale"]))
            instantiated[name] = dict(mode=policy.joint_settings["comparison_mode"],
                adaptive=policy.grasp_filter.noise_adaptation_enabled, horizon=policy.n,
                delay_s=policy.expected_camera_delay_s, backend_built=policy.backend is not None,
                solver_iterations=policy.joint_settings["max_iterations"],
                solver_cpu_limit_s=policy.joint_settings["max_cpu_time_s"])
    if max(maximum_mean_error, maximum_covariance_error, maximum_scale_error) > 1e-12:
        raise ValueError("Qualified estimator and instantiated controller filter disagree")
    old = ROOT / "results/common_model_pilot_v3/nominal/grasp_1201/deterministic"
    required = {"estimation_covariance", "constraint_slack_m", "object_constraint_tightening_m", "predicted_object_covariances"}
    with gzip.open(old / "belief.json.gz", "rt") as stream:
        old_belief = json.load(stream)
    if not all(required <= set(row) for row in old_belief if row["held"]):
        raise ValueError("Required legacy controller log fields are unavailable")
    with gzip.open(old / "recording/updates.json.gz", "rt") as stream:
        old_updates = json.load(stream)
    if not all({"estimate_position", "estimate_covariance", "observations", "joint_position"} <= set(row)
               for row in old_updates):
        raise ValueError("Required legacy recording fields are unavailable")
    return dict(passed=True, instantiated=instantiated, existing_stream_controller_replays=12,
                existing_stream_qualified_filter_replays=12, new_observation_streams=0,
                new_robot_episodes=0, MPC_calls=0, maximum_mean_discrepancy_m=maximum_mean_error,
                maximum_covariance_discrepancy_m2=maximum_covariance_error,
                maximum_scale_discrepancy=maximum_scale_error, legacy_logging_fields_verified=True,
                legacy_log_updates=len(old_updates), legacy_belief_records=len(old_belief))


def prepare(config_path, output):
    config_path, output = Path(config_path), Path(output)
    config = json.loads(config_path.read_text())
    validate_config(config)
    prior = verify_prior(ROOT / config["prior_estimator_results"])
    study = json.loads((ROOT / config["planning_manifest"]).read_text())
    effective = effective_setup(study)
    motion_path = "results/motion_covariance_calibration_v1/calibrated_model.json"
    motion = json.loads((ROOT / motion_path).read_text())
    checks = preflight(effective, motion)
    extra = [str(config_path.resolve().relative_to(ROOT)), config["planning_manifest"], config["protocol"], motion_path,
             "tests/test_covariance_admission.py", "results/covariance_calibration_setup_v1/effective_public_settings.json",
             "results/common_model_pilot_v3/nominal/grasp_1201/deterministic/belief.json.gz",
             "results/common_model_pilot_v3/nominal/grasp_1201/deterministic/recording/updates.json.gz"]
    for condition in ("S0", "S1", "S2"):
        extra.append(f"results/covariance_calibration_setup_v1/sensor_wiring/{condition}/public_observations.json.gz")
    hashes = source_hashes(extra)
    output.mkdir(parents=True, exist_ok=False)
    frozen = dict(prepared_at_utc=now(), config=config, effective=effective, motion_model=motion,
                  preflight=checks, prior_estimator_integrity=prior, source_sha256=hashes,
                  execution_admitted="retired_seed_admission_only", fresh_evaluation_admitted=False,
                  runtime=dict(python=platform.python_version(), mujoco=mujoco.__version__, numpy=np.__version__))
    write_json(output / "frozen.json", frozen)
    (output / "frozen.sha256").write_text(sha256(output / "frozen.json") + "\n")
    snapshot_sources(hashes, output / "source_snapshot")
    write_json(output / "STATUS.json", dict(status="prepared", robot_episodes_started=0, fresh_evaluation_started=False))
    return frozen


def verify_frozen(output):
    output = Path(output)
    if sha256(output / "frozen.json") != (output / "frozen.sha256").read_text().strip():
        raise ValueError("Frozen admission manifest checksum mismatch")
    frozen = json.loads((output / "frozen.json").read_text())
    validate_config(frozen["config"])
    for name, digest in frozen["source_sha256"].items():
        if sha256(ROOT / name) != digest:
            raise ValueError("Frozen admission input changed: " + name)
    return frozen


def execute(output):
    if any(os.environ.get(key) != "1" for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS")):
        raise ValueError("Use one BLAS/OpenMP thread from runtime startup")
    output = Path(output)
    frozen = verify_frozen(output)
    config, effective = frozen["config"], frozen["effective"]
    verify_prior(ROOT / config["prior_estimator_results"])
    # Exclusive creation prevents silently rerunning an interrupted or failed case.
    with (output / "execution_started.json").open("x") as stream:
        json.dump(dict(started_at_utc=now(), frozen_sha256=sha256(output / "frozen.json")), stream)
    rows = []
    ledger = [dict(condition=c, pipeline=p, status="not_started") for c, p in config["case_order"]]
    write_json(output / "ledger.json", ledger)
    report = dict(status="running", maximum_robot_episodes=12, runs=rows, fresh_evaluation_started=False,
                  solver_or_geometry_changes=0, estimator_parameter_searches=0)
    started = time.perf_counter()
    for index, entry in enumerate(ledger):
        verify_frozen(output)
        condition, name = entry["condition"], entry["pipeline"]
        entry.update(status="started", started_at_utc=now())
        write_json(output / "ledger.json", ledger)
        write_json(output / "STATUS.json", dict(status="running", current_case=[condition, name], robot_episodes_started=index + 1))
        print("ADMISSION", index + 1, "/12", condition, name, flush=True)
        pipeline = effective["pipelines"][name]
        directory = output / condition / name
        wall = time.perf_counter()
        try:
            run(copy.deepcopy(effective["task"]), directory, controller="belief-grasp-joint-directional",
                nmpc_settings=copy.deepcopy(effective["control"]),
                uncertainty_settings=copy.deepcopy(effective["evaluator_sensor_settings"][condition]),
                sensor_seed=config["sensor_seed"], risk_settings=copy.deepcopy(effective["risk"]),
                pause_settings=copy.deepcopy(effective["pause"]),
                joint_directional_settings={**copy.deepcopy(effective["joint"]), "comparison_mode": pipeline["comparison_mode"]},
                grasp_offset_hand_m=np.random.default_rng(config["grasp_seed"]).normal(0., pipeline["predictor"]["grasp_prior_std_m"], 3),
                grasp_prediction_settings=copy.deepcopy(pipeline["predictor"]),
                motion_covariance_model=copy.deepcopy(frozen["motion_model"]), scene_config=copy.deepcopy(effective["scene"]), record=True)
            row = analyze_episode(directory, condition, name, effective, config["sensor_seed"], config["activity_slack_threshold_m"])
            row["nominal_admission_passed"] = nominal_passes(json.loads((directory / "episode_score.json").read_text()),
                row["minimum_forbidden_clearance_mm"] / 1000., config["nominal_minimum_clearance_m"]) if condition == "S0" else None
            row["wall_s"] = time.perf_counter() - wall
            rows.append(row)
            entry.update(status="completed", finished_at_utc=now(), independent_audit_passed=True)
            write_json(output / "report.json", report)
            write_json(output / "ledger.json", ledger)
            print("DONE", condition, name, "strict_success=", row["strict_physical_success"],
                  "rejections=", row["optimizer_rejections"], "clearance_mm=", row["minimum_forbidden_clearance_mm"], flush=True)
            if condition == "S0" and not row["nominal_admission_passed"]:
                report["status"] = "nominal_admission_failed_extension_stopped"
                break
        except Exception as error:
            entry.update(status="infrastructure_or_integrity_failure", error=repr(error), finished_at_utc=now())
            report.update(status="infrastructure_or_integrity_failure", error=repr(error))
            write_json(output / "ledger.json", ledger)
            print("STOP", repr(error), flush=True)
            break
    else:
        report["status"] = "admission_passed"
    report.update(finished_at_utc=now(), wall_s=time.perf_counter() - started,
                  robot_episodes_started=sum(r["status"] != "not_started" for r in ledger),
                  robot_episodes_completed=len(rows), cases_not_started=sum(r["status"] == "not_started" for r in ledger),
                  prior_estimator_integrity=verify_prior(ROOT / config["prior_estimator_results"]),
                  frozen_input_integrity_verified=bool(verify_frozen(output)), fresh_evaluation_started=False)
    write_json(output / "report.json", report)
    write_json(output / "STATUS.json", {k: v for k, v in report.items() if k != "runs"})
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "run"))
    parser.add_argument("--config", type=Path, default=CONFIG_DIR / "covariance_manipulation_admission_v1.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.config, args.output) if args.action == "prepare" else execute(args.output)
    print(json.dumps(result.get("preflight", {k: v for k, v in result.items() if k != "runs"}), indent=2))
    if args.action == "run" and result["status"] != "admission_passed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
