"""Predeclared paired passage-width stress test with activity instrumentation."""
import argparse
import hashlib
import json
import traceback
from pathlib import Path

import numpy as np

from perception_mpc.experiments.compare_directional_constraints import make_report, projection_metrics
from perception_mpc.experiments.compare_grasp_mpc import episode_metrics
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings, write_csv
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.experiment import run as run_episode, create_episode
from perception_mpc.simulation.passage_scene import passage_scene, passage_task, reset_wall_clearance


def activity_metrics(directory, tolerance):
    path=directory/"belief.json"
    rows=json.loads(path.read_text()) if path.exists() else []
    held=[r for r in rows if r["held"]]
    accepted=[r for r in held if r["candidate_accepted"]]
    result={"accepted_held_updates":len(accepted),"rejected_held_updates":len(held)-len(accepted)}
    for kind in ("object_obstacle","hand_obstacle","table","ceiling"):
        arrays=[np.asarray(r["constraint_slack_m"][kind]).ravel() for r in accepted]
        samples=np.concatenate(arrays) if arrays else np.array([])
        result[kind+"_eligible_nodes"]=len(samples)
        result[kind+"_active_nodes"]=int(np.sum(samples<=tolerance))
        result[kind+"_active_fraction"]=float(np.mean(samples<=tolerance)) if len(samples) else None
        result[kind+"_active_update_fraction"]=float(np.mean([np.any(a<=tolerance) for a in arrays])) if arrays else None
    return result


def passage_metrics(result):
    passage=result.get("passage",{})
    record={"valid_traversal":passage.get("valid_traversal"),"bypass_detected":passage.get("bypass_detected"),
            "success_without_passage_requirement":result.get("success_without_passage_requirement")}
    for name in ("minimum_object_wall_distance_m","minimum_inside_object_wall_distance_m","minimum_opening_footprint_clearance_m"):
        record[name.replace("_m","_mm")]=None if passage.get(name) is None else passage[name]*1000
    return record


def make_width_report(records):
    summaries,pairs=[],[]
    for width in dict.fromkeys(r["width_m"] for r in records):
        selected=[r for r in records if r["width_m"]==width]
        report=make_report(selected)
        for summary in report["summary"]:
            summary["width_m"]=width
            group=[r for r in selected if (r["scenario"],r["controller"])==(summary["scenario"],summary["controller"])]
            summary["valid_passage_runs"]=sum(r["valid_traversal"] is True for r in group)
            summary["bypass_runs"]=sum(r["bypass_detected"] is True for r in group)
            summary["unknown_passage_outcomes"]=sum(r["valid_traversal"] is None for r in group)
            for key in ("minimum_object_wall_distance_mm","minimum_inside_object_wall_distance_mm", "minimum_opening_footprint_clearance_mm"):
                values=[r[key] for r in group if r[key] is not None]
                summary[key+"_mean"]=float(np.mean(values)) if values else None
                summary[key+"_worst"]=float(min(values)) if values else None
            for kind in ("object_obstacle","hand_obstacle","table","ceiling"):
                eligible=sum(r[kind+"_eligible_nodes"] for r in group)
                summary[kind+"_eligible_nodes"]=eligible
                active=sum(r[kind+"_active_nodes"] for r in group)
                summary[kind+"_active_nodes"]=active
                summary[kind+"_active_fraction"]=active/eligible if eligible else None
            summary["accepted_held_updates"]=sum(r["accepted_held_updates"] for r in group)
            summary["rejected_held_updates"]=sum(r["rejected_held_updates"] for r in group)
            summaries.append(summary)
        pairs.extend({"width_m":width,**r} for r in report["paired_differences"])
    return {"scope":"matched passage geometry with activity and evaluator-only clearance; no calibrated risk guarantee",
            "runs":records,"summary":summaries,"paired_differences":pairs}


def save_report(output,records):
    report=make_width_report(records)
    (output/"report.json").write_text(json.dumps(report,indent=2)+"\n")
    for name,rows in (("runs.csv",records),("summary.csv",report["summary"]),("pairs.csv",report["paired_differences"])):
        write_csv(output/name,rows)
    return report


def run_study(settings,output,resume=False):
    if (not settings["grasp_seeds"] or len(settings["grasp_seeds"])!=len(settings["sensor_seeds"])
            or len(set(settings["grasp_seeds"]))!=len(settings["grasp_seeds"])):
        raise ValueError("Unique paired seeds required")
    if settings["methods"]!=["belief-grasp-calibrated","belief-grasp-directional"]:
        raise ValueError("Matched spectral and directional methods required")
    load=lambda name:json.loads((CONFIG_DIR/name).read_text())
    task=passage_task(load("task_config.json"),settings)
    predictor=load("grasp_prediction_config.json")
    base=load("uncertainty_config.json");base["process_force_std_n"]=settings["process_force_std_n"]
    nmpc=load("nmpc_config.json");risk=load("belief_mpc_config.json");risk["horizon_risk_budget"]=settings["horizon_risk_budget"]
    scenes={str(width):passage_scene(load("scene_config.json"),width,settings) for width in settings["widths_m"]}
    model_path=ROOT/settings["motion_covariance_model"];model=json.loads(model_path.read_text())
    hashes=source_hashes(["docs/PASSAGE_WIDTH_SPEC.md","tests/test_passage_study.py",settings["motion_covariance_model"]])
    manifest={"settings":settings,"task":task,"scenes":scenes,"predictor":predictor,"sensor_base":base,
              "nmpc":nmpc,"risk":risk,"source_sha256":hashes,
              "motion_model_sha256":hashlib.sha256(model_path.read_bytes()).hexdigest()}
    if output.exists():
        if not resume or not (output/"manifest.json").is_file() or json.loads((output/"manifest.json").read_text())!=manifest:
            raise RuntimeError("Output exists or manifest/source changed; use a fresh directory")
    else:
        output.mkdir(parents=True);(output/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
        snapshot_sources(hashes,output/"source_snapshot")
    # Validate actual seeded resets before either method moves. This is fixture
    # validation, not a selection based on policy outcomes.
    preflight=[]
    for width in settings["widths_m"]:
        for seed in settings["grasp_seeds"]:
            offset=np.random.default_rng(seed).normal(0,predictor["grasp_prior_std_m"],3)
            plant,state,_,_,_=create_episode(task,grasp_offset_hand_m=offset,scene_config=scenes[str(width)])
            row={"width_m":width,"grasp_seed":seed,**reset_wall_clearance(plant,state)}
            preflight.append(row)
    (output/"reset_preflight.json").write_text(json.dumps(preflight,indent=2)+"\n")
    if any(r["minimum_robot_wall_distance_m"]<settings["initial_robot_wall_clearance_m"] or
           r["minimum_object_wall_distance_m"]<0 for r in preflight):
        raise RuntimeError("Invalid fixture: reset wall clearance failed; no policy episodes started")
    records=[]
    jobs=[(width,scenario,index,method) for width in settings["widths_m"] for scenario in settings["scenarios"]
          for index in range(len(settings["grasp_seeds"])) for method in settings["methods"]]
    for number,(width,scenario,index,method) in enumerate(jobs,1):
        seed,sensor_seed=settings["grasp_seeds"][index],settings["sensor_seeds"][index]
        directory=output/f"width_{width:.3f}"/scenario/f"grasp_{seed}"/method;path=directory/"result.json"
        sensor=scenario_settings(base,predictor,scenario)
        offset=np.random.default_rng(seed).normal(0,predictor["grasp_prior_std_m"],3)
        print(f"START {number}/{len(jobs)} width={width} {scenario} {method} grasp={seed}",flush=True)
        if resume and path.is_file():result=json.loads(path.read_text())
        else:
            try:
                result=run_episode(task,directory,controller=method,nmpc_settings=nmpc,uncertainty_settings=sensor,
                                   sensor_seed=sensor_seed,risk_settings=risk,grasp_offset_hand_m=offset,
                                   grasp_prediction_settings=predictor,motion_covariance_model=model,scene_config=scenes[str(width)])
            except Exception as error:
                directory.mkdir(parents=True,exist_ok=True)
                result={"success":False,"task_success":False,"numerical_failure":True,"exception":str(error)}
                path.write_text(json.dumps(result,indent=2)+"\n");(directory/"traceback.txt").write_text(traceback.format_exc())
        row=episode_metrics(result,directory,{"width_m":width,"scenario":scenario,"controller":method,"grasp_seed":seed,"sensor_seed":sensor_seed})
        row.update(projection_metrics(directory,result));row.update(passage_metrics(result))
        row.update(activity_metrics(directory,settings["active_constraint_tolerance_m"]))
        records.append(row);save_report(output,records)
        print(f"DONE {number}/{len(jobs)} strict={row['success']} passage={row['valid_traversal']} "
              f"collision={row['collision']} error_mm={row['placement_error_xy_mm']} rejected={row['optimizer_failures']}",flush=True)
    return save_report(output,records)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings",type=Path,default=CONFIG_DIR/"passage_study_config.json")
    parser.add_argument("--output",type=Path,default=ROOT/"outputs/runs/passage_width_v2")
    parser.add_argument("--resume",action="store_true");args=parser.parse_args()
    run_study(json.loads(args.settings.read_text()),args.output,args.resume)
