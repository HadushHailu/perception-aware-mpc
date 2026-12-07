"""Matched-seed controlled noise/dropout study, with resumable complete runs."""

from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.paths import CONFIG_DIR
import argparse
import copy
import csv
import hashlib
import json
from pathlib import Path
import traceback

import numpy as np
from scipy.stats import chi2

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import run

SCENARIOS={
    "nominal_sensing":{"noise_multiplier":1.,"dropout":False},
    "noise_only":{"noise_multiplier":6.,"dropout":False},
    "dropout_only":{"noise_multiplier":1.,"dropout":True},
    "noise_and_dropout":{"noise_multiplier":6.,"dropout":True},
}
METHODS=["visual-nmpc","belief-fixed","belief-adaptive"]


def scenario_settings(base,scenario,force_seed):
    settings=copy.deepcopy(base)
    settings["degradation_std_multiplier"]=SCENARIOS[scenario]["noise_multiplier"]
    settings["degradation_interval_s"]=[4.,7.]
    settings["dropout_interval_s"]=[5.,6.2] if SCENARIOS[scenario]["dropout"] else [0.,0.]
    settings["process_force_seed"]=force_seed
    return settings


def metrics(directory,result,scenario,seed,controller):
    record={"scenario":scenario,"sensor_seed":seed,"controller":controller,"success":result.get("success",False),
            "task_success":result.get("task_success",result.get("success",False)),"collision":result.get("collision"),
            "numerical_failure":result.get("numerical_failure",False),"placement_error_mm":None,
            "optimizer_failures":result.get("optimizer",{}).get("failures"),
            "mean_compute_ms":result.get("optimizer",{}).get("solve_mean_ms"),
            "estimation_rmse_mm":None,"degraded_estimation_rmse_mm":None,"position_coverage_95":None,
            "max_tightening_mm":None,"dropout_frames":None}
    if "placement_error_xy_m" in result:
        record["placement_error_mm"]=1000*result["placement_error_xy_m"]
    path=directory/"belief_evaluation.json"
    if path.exists():
        rows=json.loads(path.read_text())
        if rows:
            record["estimation_rmse_mm"]=1000*float(np.sqrt(np.mean([r["position_error_m"]**2 for r in rows])))
            degraded=[r for r in rows if 4<=r["time_s"]<7]
            record["degraded_estimation_rmse_mm"]=1000*float(np.sqrt(np.mean([r["position_error_m"]**2 for r in degraded]))) if degraded else None
            record["position_coverage_95"]=float(np.mean([r["position_nees"]<=chi2.ppf(.95,3) for r in rows]))
    path=directory/"belief.json"
    if path.exists():
        beliefs=json.loads(path.read_text())
        if beliefs:
            record["max_tightening_mm"]=1000*max(max(r["tightening_m"]) for r in beliefs)
            record["dropout_frames"]=sum(r["observations"]==0 for r in beliefs)
    return record


def summarize(records):
    summaries=[]
    for scenario in list(SCENARIOS)+["encoder_reference"]:
        methods=METHODS if scenario!="encoder_reference" else ["nmpc"]
        for method in methods:
            group=[r for r in records if r["scenario"]==scenario and r["controller"]==method]
            if not group:
                continue
            item={"scenario":scenario,"controller":method,"runs":len(group),
                  "successful_runs":sum(r["success"] for r in group),"task_successful_runs":sum(r["task_success"] for r in group),
                  "numerical_failures":sum(r["numerical_failure"] for r in group),
                  "collision_runs":sum(r["collision"] is True for r in group)}
            for metric in ["placement_error_mm","estimation_rmse_mm","degraded_estimation_rmse_mm","position_coverage_95","max_tightening_mm","optimizer_failures","mean_compute_ms"]:
                values=[r[metric] for r in group if r[metric] is not None]
                item[metric+"_mean"]=float(np.mean(values)) if values else None
                item[metric+"_std"]=float(np.std(values,ddof=1)) if len(values)>1 else None
            summaries.append(item)
    return summaries


def write_records(output,records):
    (output/"runs.json").write_text(json.dumps(records,indent=2)+"\n")
    summaries=summarize(records)
    (output/"summary.json").write_text(json.dumps(summaries,indent=2)+"\n")
    for name,rows in [("runs.csv",records),("summary.csv",summaries)]:
        if rows:
            with (output/name).open("w") as stream:
                writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
                writer.writeheader();writer.writerows(rows)


def study(output,seeds,scenarios,methods,control_period):
    output.mkdir(parents=True,exist_ok=True)
    task=json.loads((CONFIG_DIR/"task_config.json").read_text())
    task["control_period"]=control_period
    base=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
    settings=json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
    risk=json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    manifest={"task":task,"sensor_base":base,"nmpc":settings,"risk":risk,"scenarios":SCENARIOS,
              "seeds":seeds,"selected_scenarios":scenarios,"methods":methods,
              "source_hashes":source_hashes(["experiment.py","belief_mpc.py","nmpc.py","uncertainty.py","simulation_sensors.py","compare_camera_failures.py"])}
    manifest_path=output/"manifest.json"
    if manifest_path.exists() and json.loads(manifest_path.read_text())!=manifest:
        raise RuntimeError("Study configuration/source changed; use a new output directory")
    manifest_path.write_text(json.dumps(manifest,indent=2)+"\n")
    snapshot_sources(manifest["source_hashes"],output/"source_snapshot")
    records=[]
    jobs=[(scenario,method,seed) for scenario in scenarios for seed in seeds for method in methods]
    # Encoder MPC does not use images: one reference per force seed suffices.
    jobs += [("encoder_reference","nmpc",seed) for seed in seeds]
    for index,(scenario,method,seed) in enumerate(jobs,1):
        directory=output/scenario/f"seed_{seed}"/method
        path=directory/"result.json"
        noise=scenario_settings(base,scenario if scenario in SCENARIOS else "nominal_sensing",base["process_force_seed"]+seed-seeds[0])
        if path.exists():
            result=json.loads(path.read_text())
            prefix="REUSED"
        else:
            print(f"START {index}/{len(jobs)} {scenario} {method} seed={seed}",flush=True)
            try:
                result=run(task,directory,controller=method,nmpc_settings=settings,uncertainty_settings=noise,
                           sensor_seed=seed,risk_settings=risk)
            except Exception as error:
                directory.mkdir(parents=True,exist_ok=True)
                result={"success":False,"task_success":False,"numerical_failure":True,"exception":str(error)}
                path.write_text(json.dumps(result,indent=2)+"\n")
                (directory/"traceback.txt").write_text(traceback.format_exc())
            prefix="DONE"
        record=metrics(directory,result,scenario,seed,method)
        records.append(record)
        write_records(output,records)
        print(f"{prefix} {index}/{len(jobs)} {scenario} {method} seed={seed} success={record['success']} error_mm={record['placement_error_mm']} solver_failures={record['optimizer_failures']}",flush=True)
    return summarize(records)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds",nargs="+",type=int,default=[7,8,9])
    parser.add_argument("--scenarios",nargs="+",choices=list(SCENARIOS),default=list(SCENARIOS))
    parser.add_argument("--methods",nargs="+",choices=METHODS,default=METHODS)
    parser.add_argument("--control-period",type=float,default=.1)
    parser.add_argument("--output",type=Path,default=ROOT/"outputs/runs/camera_failure_study")
    args=parser.parse_args()
    study(args.output,args.seeds,args.scenarios,args.methods,args.control_period)
