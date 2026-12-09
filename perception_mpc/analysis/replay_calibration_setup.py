"""Replay saved Franka fixture observations through four estimators; no motion.

Encoder kinematics supplies capture-time tool transforms. Frozen object truth
is loaded separately for evaluator scores and never passed to an estimator.
This is a stationary interface check, not a manipulation/calibration experiment.
"""
import argparse
import gzip
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.stats import chi2

from perception_mpc.estimation.calibration_estimators import CalibrationEstimator, camera_batch_to_grasp
from perception_mpc.estimation.uncertainty import PoseObservation
from perception_mpc.provenance import source_hashes
from perception_mpc.simulation.recording import json_value, sha256


def captured_observations(rows):
    arrays = {"position_camera", "rotation_camera", "camera_position_world", "camera_rotation_world"}
    return [PoseObservation(**{key: np.asarray(value) if key in arrays else value for key, value in row.items()})
            if row is not None else None for row in rows]


def replay(setup, qualification, output):
    setup, qualification, output = Path(setup), Path(qualification), Path(output)
    public = json.loads((setup / "effective_public_settings.json").read_text())
    qualification_manifest = json.loads((qualification / "manifest.json").read_text())
    qualification_report = json.loads((qualification / "report.json").read_text())
    if not qualification_report["qualification_passed"]:
        raise ValueError("Requires completed estimator engineering qualification")
    original = json.loads((setup / "provenance.json").read_text())
    if sha256(setup / "model.mjb") != original["model_sha256"]:
        raise ValueError("Setup compiled-model checksum mismatch")
    model = mujoco.MjModel.from_binary_path(str(setup / "model.mjb"))
    kinematics = mujoco.MjData(model)
    site = model.site("grasp_site").id
    output.mkdir(parents=True, exist_ok=False)
    write = lambda name, value: (output / name).write_text(json.dumps(value, indent=2, default=json_value, allow_nan=False) + "\n")
    config = qualification_manifest["config"]
    predictor = qualification_manifest["public_predictor"]
    scale = qualification_report["fixed_development_fit"]["variance_scale"]
    inputs = {str(setup / "model.mjb"): sha256(setup / "model.mjb"),
              str(qualification / "report.json"): sha256(qualification / "report.json"),
              str(qualification / "manifest.json"): sha256(qualification / "manifest.json"),
              str(setup / "effective_public_settings.json"): sha256(setup / "effective_public_settings.json")}
    summary, records = {}, []
    for condition in ("S0", "S1", "S2"):
        directory = setup / "sensor_wiring" / condition
        inputs[str(directory / "public_observations.json.gz")] = sha256(directory / "public_observations.json.gz")
        inputs[str(directory / "evaluator_only.json")] = sha256(directory / "evaluator_only.json")
        with gzip.open(directory / "public_observations.json.gz", "rt") as stream:
            frames = json.load(stream)
        evaluator = json.loads((directory / "evaluator_only.json").read_text())
        truth = np.asarray(evaluator["frozen_object_position_world"])
        filters = {method: CalibrationEstimator(method, predictor, config["camera_names"], fixed_scale=scale,
                   vb_settings=config["vb"]) for method in config["methods"]}
        for frame in frames:
            # Public FK: only encoder arm joints and the named robot tool site.
            kinematics.qpos[:7] = frame["joint_position"]
            mujoco.mj_kinematics(model, kinematics)
            position, rotation = kinematics.site_xpos[site].copy(), kinematics.site_xmat[site].reshape(3, 3).copy()
            batch = camera_batch_to_grasp(captured_observations(frame["camera_observations"]),
                                          position, rotation, public["public_sensor_settings"])
            for method, estimator in filters.items():
                row = estimator.step(frame["arrival_time_s"], batch)
                # Scoring below is evaluator-only; world transform uses encoders.
                mean = position + rotation @ row["position_mean"]
                covariance = rotation @ row["position_covariance"] @ rotation.T
                error = mean - truth
                nees = float(error @ np.linalg.solve(covariance, error))
                eigenvalue = float(np.linalg.eigvalsh(covariance).min())
                if not np.isfinite(nees) or eigenvalue <= 0:
                    raise ValueError("Nonfinite replay score or non-positive covariance")
                records.append(dict(condition=condition, method=method, time_s=frame["arrival_time_s"],
                    observations=len(batch), position_mean_grasp=row["position_mean"], position_covariance_grasp=row["position_covariance"],
                    predictive_nis=row["predictive_nis"], predictive_nis_dimension=row["predictive_nis_dimension"],
                    evaluator_only=dict(position_error_mm=float(np.linalg.norm(error) * 1000), nees=nees,
                                        covered95=bool(nees <= chi2.ppf(.95, 3)), minimum_covariance_eigenvalue=eigenvalue)))
        summary[condition] = {}
        for method in filters:
            selected = [row for row in records if row["condition"] == condition and row["method"] == method]
            summary[condition][method] = dict(updates=len(selected), missing_capture_ticks=sum(row["observations"] == 0 for row in selected),
                minimum_covariance_eigenvalue=min(row["evaluator_only"]["minimum_covariance_eigenvalue"] for row in selected),
                final_position_error_mm=selected[-1]["evaluator_only"]["position_error_mm"],
                final_predictive_nis_dimension=selected[-1]["predictive_nis_dimension"])
    report = dict(status="stationary_camera_adapter_replay_passed", passed=True, summary=summary,
        original_sensing_streams=3, estimator_replays=12, estimator_updates=len(records),
        new_sensing_streams=0, robot_episodes=0, MPC_calls=0, source_sha256=source_hashes([]), input_sha256=inputs,
        scope="Saved frozen-pose Franka camera observations and public encoder kinematics; no trajectory, comparative significance or posterior calibration claim",
        fitted_scale_reused_from_separate_synthetic_development=True,
        state_truth_in_estimator_inputs=False, evaluation_protocol_amended=False)
    write("report.json", report)
    with gzip.open(output / "samples.json.gz", "wt") as stream:
        json.dump(records, stream, default=json_value, allow_nan=False)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("setup", type=Path)
    parser.add_argument("qualification", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = replay(args.setup, args.qualification, args.output)
    print(json.dumps({key: value for key, value in report.items() if key not in ("source_sha256", "input_sha256")}, indent=2))


if __name__ == "__main__":
    main()
