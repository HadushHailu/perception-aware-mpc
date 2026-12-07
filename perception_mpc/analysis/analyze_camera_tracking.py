"""Postprocess true held-object tracking error against the common reference.

This adds time-window metrics after the frozen primary study; it does not tune
controllers or modify the primary outcomes.
"""

from perception_mpc.paths import CONFIG_DIR
import csv
import json
from pathlib import Path

import mujoco
import numpy as np

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import ScriptedTransport


def analyze(directory):
    records=json.loads((directory/"runs.json").read_text())
    model=mujoco.MjModel.from_xml_path(str(ROOT/"models/scene.xml"))
    data=mujoco.MjData(model)
    index=model.site("grasp_site").id
    output=[]
    for record in records:
        path=directory/record["scenario"]/f"seed_{record['sensor_seed']}"/record["controller"]
        if not (path/"trajectory.csv").exists():
            continue
        saved_scene=json.loads((path/"scene_config.json").read_text())
        if saved_scene!=json.loads((CONFIG_DIR/"scene_config.json").read_text()):
            raise RuntimeError("Current scene differs from study; restore its scene before FK analysis")
        reference=ScriptedTransport(np.load(path/"joint_waypoints.npy"))
        rows=list(csv.DictReader((path/"trajectory.csv").open()))
        time=[]
        error=[]
        detailed=[]
        for row in rows:
            elapsed=float(row["time_s"])
            if elapsed>=9-1e-8:
                continue
            command,_=reference.command(elapsed,{"joint_position":np.zeros(7),"joint_velocity":np.zeros(7)})
            data.qpos[:7]=command[:7]
            mujoco.mj_kinematics(model,data)
            actual=np.array([float(row['object_'+s]) for s in ['x','y','z']])
            desired=data.site_xpos[index]
            norm=float(np.linalg.norm(actual-desired))
            time.append(elapsed);error.append(norm)
            detailed.append({"time_s":elapsed,"tracking_error_m":norm})
        time,error=np.asarray(time),np.asarray(error)
        result={"scenario":record["scenario"],"controller":record["controller"],"sensor_seed":record["sensor_seed"]}
        for label,start,end in [("held",0,9),("stress",4,7),("outage_window",5,6.2)]:
            mask=(time>=start-1e-8)&(time<end-1e-8)
            result[label+"_tracking_rmse_mm"]=float(1000*np.sqrt(np.mean(error[mask]**2))) if np.any(mask) else None
            result[label+"_tracking_max_mm"]=float(1000*np.max(error[mask])) if np.any(mask) else None
        output.append(result)
        (path/"tracking_evaluation_posthoc.json").write_text(json.dumps(detailed,indent=2)+"\n")
    aggregates=[]
    for scenario,controller in sorted({(r["scenario"],r["controller"]) for r in output}):
        group=[r for r in output if r["scenario"]==scenario and r["controller"]==controller]
        aggregates.append({"scenario":scenario,"controller":controller,"runs":len(group),
                           **{key+"_mean":float(np.mean([r[key] for r in group])) for key in group[0] if key.endswith("_mm")}})
    (directory/"tracking_runs_posthoc.json").write_text(json.dumps(output,indent=2)+"\n")
    (directory/"tracking_summary_posthoc.json").write_text(json.dumps(aggregates,indent=2)+"\n")
    with (directory/"tracking_summary_posthoc.csv").open("w") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(aggregates[0]));writer.writeheader();writer.writerows(aggregates)
    return aggregates


if __name__=="__main__":
    print(json.dumps(analyze(ROOT/"outputs/camera_failure_study"),indent=2))
