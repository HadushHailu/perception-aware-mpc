"""One-change ablation: adaptive MPC versus the observation-loss pause policy."""

from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.paths import CONFIG_DIR
import hashlib
import json
from pathlib import Path

from perception_mpc.paths import ROOT
from perception_mpc.experiments.compare_camera_failures import scenario_settings
from perception_mpc.simulation.experiment import run


def main():
    baseline=ROOT/"outputs/runs/camera_failure_study"
    output=ROOT/"outputs/runs/dropout_pause_v1"
    output.mkdir(parents=True,exist_ok=True)
    task=json.loads((CONFIG_DIR/"task_config.json").read_text());task["control_period"]=.1
    sensor=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    nmpc=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
    risk=json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    pause=json.loads((CONFIG_DIR/"dropout_pause_config.json").read_text())
    cases=[("nominal_sensing",7)]+[("noise_and_dropout",seed) for seed in [7,8,9]]
    manifest={"task":task,"sensor":sensor,"nmpc":nmpc,"risk":risk,"pause":pause,"cases":cases,
              "source_hashes":source_hashes(["dropout_pause.py","belief_mpc.py","experiment.py","nmpc.py","uncertainty.py","compare_dropout_pause.py"])}
    manifest=json.loads(json.dumps(manifest))
    path=output/"manifest.json"
    if path.exists() and json.loads(path.read_text())!=manifest:
        raise RuntimeError("Pause study changed; choose a new version/output before rerunning")
    path.write_text(json.dumps(manifest,indent=2)+"\n")
    snapshot_sources(manifest["source_hashes"],output/"source_snapshot")
    results=[]
    for scenario,seed in cases:
        directory=output/scenario/f"seed_{seed}"/"belief-paused"
        old_directory=baseline/scenario/f"seed_{seed}"/"belief-adaptive"
        old=json.loads((old_directory/"result.json").read_text())
        noise=scenario_settings(sensor,scenario,91+seed-7)
        if json.loads((old_directory/"task_config.json").read_text())!=task or json.loads((old_directory/"uncertainty_config.json").read_text())!=noise:
            raise RuntimeError("Baseline task/sensor settings do not match")
        print(f"START {scenario} seed={seed}",flush=True)
        path=directory/"result.json"
        if path.exists():
            current=json.loads(path.read_text())
            if json.loads((directory/"task_config.json").read_text())!=task or json.loads((directory/"uncertainty_config.json").read_text())!=noise:
                raise RuntimeError("Existing pause episode has different configuration")
        else:
            current=run(task,directory,controller="belief-paused",nmpc_settings=nmpc,uncertainty_settings=noise,
                        sensor_seed=seed,risk_settings=risk,pause_settings=pause)
        row={"scenario":scenario,"seed":seed,"baseline_success":old["success"],"pause_success":current["success"],
             "baseline_collision":old["collision"],"pause_collision":current["collision"],
             "baseline_solver_failures":old["optimizer"]["failures"],"pause_solver_failures":current["optimizer"]["failures"],
             "baseline_placement_mm":old["placement_error_xy_m"]*1000,"pause_placement_mm":current["placement_error_xy_m"]*1000,
             "baseline_duration_s":old["duration_s"],"pause_duration_s":current["duration_s"],
             "hold_updates":current["observation_hold_updates"],
             "baseline_result_sha256":hashlib.sha256((old_directory/"result.json").read_bytes()).hexdigest()}
        results.append(row)
        (output/"paired_results.json").write_text(json.dumps(results,indent=2)+"\n")
        print(json.dumps(row),flush=True)


if __name__=="__main__":
    main()
