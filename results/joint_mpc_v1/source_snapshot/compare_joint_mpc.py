"""Matched-model ablation of covariance coupling inside the optimizer."""
import hashlib
import json
from pathlib import Path

from build_scene import ROOT
from compare_camera_failures import scenario_settings
from experiment import run


def main():
    output=ROOT/"outputs/joint_mpc_v1";output.mkdir(exist_ok=True)
    task=json.loads((ROOT/"task_config.json").read_text());task["control_period"]=.1
    sensor=json.loads((ROOT/"uncertainty_config.json").read_text())
    nmpc=json.loads((ROOT/"nmpc_config.json").read_text())
    risk=json.loads((ROOT/"belief_mpc_config.json").read_text())
    pause=json.loads((ROOT/"dropout_pause_config.json").read_text())
    joint=json.loads((ROOT/"joint_mpc_config.json").read_text())
    cases=[("nominal_sensing",7),("noise_and_dropout",7),("noise_and_dropout",10)]
    methods=["belief-joint-frozen","belief-joint"]
    manifest={"task":task,"sensor":sensor,"nmpc":nmpc,"risk":risk,"pause":pause,"joint":joint,"cases":cases,"methods":methods,
              "source_hashes":{name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in
                ["joint_mpc.py","belief_mpc.py","nmpc.py","uncertainty.py","experiment.py","dropout_pause.py","compare_joint_mpc.py"]}}
    manifest=json.loads(json.dumps(manifest))
    path=output/"manifest.json"
    if path.exists() and json.loads(path.read_text())!=manifest:
        raise RuntimeError("Joint study configuration/source changed; use a new study version")
    path.write_text(json.dumps(manifest,indent=2)+"\n")
    records=[]
    for scenario,seed in cases:
        for method in methods:
            directory=output/scenario/f"seed_{seed}"/method
            print(f"START {scenario} seed={seed} {method}",flush=True)
            noise=scenario_settings(sensor,scenario,91+seed-7)
            path=directory/"result.json"
            if path.exists():
                result=json.loads(path.read_text())
                for name,expected in [("task_config.json",task),("uncertainty_config.json",noise),("joint_mpc_config.json",joint)]:
                    if json.loads((directory/name).read_text())!=expected:
                        raise RuntimeError("Existing episode settings differ")
            else:
                result=run(task,directory,controller=method,nmpc_settings=nmpc,uncertainty_settings=noise,sensor_seed=seed,
                           risk_settings=risk,pause_settings=pause,joint_settings=joint)
            record={"scenario":scenario,"seed":seed,"controller":method,"success":result["success"],"task_success":result["task_success"],
                    "collision":result["collision"],"solver_failures":result["optimizer"]["failures"],
                    "placement_error_mm":1000*result["placement_error_xy_m"],"duration_s":result["duration_s"],
                    "mean_solve_ms":result["optimizer"]["solve_mean_ms"],"deadline_misses":result["optimizer"]["deadline_misses"],
                    "hold_updates":result["observation_hold_updates"]}
            records.append(record)
            (output/"results.json").write_text(json.dumps(records,indent=2)+"\n")
            print(json.dumps(record),flush=True)


if __name__=="__main__":main()
