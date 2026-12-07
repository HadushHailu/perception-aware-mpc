"""Paired comparison of fresh versus delayed future covariance predictions."""

from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.paths import CONFIG_DIR
import hashlib
import json
from pathlib import Path
import shutil

from perception_mpc.paths import ROOT
from perception_mpc.experiments.compare_camera_failures import scenario_settings
from perception_mpc.simulation.experiment import run


def main():
    output=ROOT/"outputs/runs/delay_covariance_v1"
    output.mkdir(parents=True,exist_ok=True)
    load=lambda name:json.loads((CONFIG_DIR/name).read_text())
    task=load("joint_task_config.json")
    sensor=load("uncertainty_config.json")
    nmpc=load("nmpc_config.json");risk=load("belief_mpc_config.json")
    pause=load("dropout_pause_config.json")
    cases=[(scenario,seed) for scenario in ["delay_only","delay_noise_dropout"] for seed in [7,10]]
    methods=["fresh_prediction","delayed_prediction"]
    names=["compare_delay_covariance.py","delayed_covariance.py", "joint_mpc.py","DELAY_COVARIANCE_SPEC.md","delayed_estimator.py","simulation_sensors.py","uncertainty.py",
           "belief_mpc.py","nmpc.py","dropout_pause.py","experiment.py","build_scene.py",
           "compare_camera_failures.py","CAMERA_DELAY_SPEC.md"]
    manifest={"task":task,"sensor":sensor,"nmpc":nmpc,"risk":risk,"pause":pause,"cases":cases,
              "methods":methods,"expected_camera_delay_by_method_s":{"fresh_prediction":0.,"delayed_prediction":.3},"camera_delay_s":.3,"replay_lag_s":1.,"controller":"belief-paused",
              "source_hashes":source_hashes(names)}
    manifest=json.loads(json.dumps(manifest))
    path=output/"manifest.json"
    if path.exists() and json.loads(path.read_text())!=manifest:
        raise RuntimeError("Source or protocol changed: use a new study version")
    path.write_text(json.dumps(manifest,indent=2)+"\n")
    snapshot_sources(manifest["source_hashes"],output/"source_snapshot")
    records=[]
    for scenario,seed in cases:
        for method in methods:
            directory=output/scenario/f"seed_{seed}"/method
            noise=scenario_settings(sensor,"nominal_sensing" if scenario=="delay_only" else "noise_and_dropout",91+seed-7)
            noise.update(camera_delay_s=.3,replay_lag_s=1.,measurement_time_handling="replay")
            forecast_risk={**risk,"expected_camera_delay_s":0. if method=="fresh_prediction" else .3}
            print(f"START {scenario} seed={seed} {method}",flush=True)
            path=directory/"result.json"
            if path.exists():
                for name,expected in [("task_config.json",task),("uncertainty_config.json",noise),
                                      ("nmpc_config.json",nmpc),("belief_mpc_config.json",forecast_risk),("pause_config.json",pause)]:
                    if load_existing(directory/name)!=expected:raise RuntimeError("Episode config mismatch")
                result=load_existing(path)
            else:
                result=run(task,directory,controller="belief-paused",nmpc_settings=nmpc,
                           uncertainty_settings=noise,sensor_seed=seed,risk_settings=forecast_risk,pause_settings=pause)
            record={"scenario":scenario,"seed":seed,"covariance_forecast":method,
                    "success":result["success"],"task_success":result["task_success"],"collision":result["collision"],
                    "solver_failures":result["optimizer"]["failures"],"placement_error_mm":1000*result["placement_error_xy_m"],
                    "estimation_rmse_mm":1000*result["position_estimation_rmse_m"],"duration_s":result["duration_s"],
                    "hold_updates":result["observation_hold_updates"],"mean_solve_ms":result["optimizer"]["solve_mean_ms"],
                    "deadline_misses":result["optimizer"]["deadline_misses"],
                    "expected_camera_delay_s":result["expected_camera_delay_s"],
                    "timestamp_estimator":result.get("timestamp_estimator")}
            records.append(record)
            (output/"results.json").write_text(json.dumps(records,indent=2)+"\n")
            print(json.dumps(record),flush=True)


def load_existing(path):return json.loads(path.read_text())


if __name__=="__main__":main()
