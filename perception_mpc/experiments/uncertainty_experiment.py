"""Matched-observation filter benchmark on a MuJoCo transport trajectory.

Control remains the scripted transport policy. This isolates uncertainty-model
behavior before integrating the proposed models into stochastic NMPC.
"""

from perception_mpc.paths import CONFIG_DIR
import argparse
import csv
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.estimation.uncertainty import PoseSensor,PoseFilter


def record_plant(task,settings):
    m,d,scene,policy,steps=create_episode(task)
    obj=m.body("object").id
    cameras=[m.camera(name).id for name in settings["cameras"]]
    previous=np.array([d.cam_xpos[i].copy() for i in cameras])
    frames=[]
    force_rng=np.random.default_rng(settings["process_force_seed"])
    count=round(min(task["timeout_seconds"],policy.times[-1])/task["control_period"])
    for tick in range(count):
        elapsed=tick*task["control_period"]
        active=settings["process_force_interval_s"][0]<=elapsed<settings["process_force_interval_s"][1]
        force=force_rng.normal(0,settings["process_force_std_n"],3) if active else np.zeros(3)
        positions=np.array([d.cam_xpos[i].copy() for i in cameras])
        frames.append({"time":elapsed,"position":d.xpos[obj].copy(),"rotation":d.xmat[obj].reshape(3,3).copy(),
                       "camera_positions":positions,"camera_rotations":np.array([d.cam_xmat[i].reshape(3,3).copy() for i in cameras]),
                       "camera_speeds":np.linalg.norm(positions-previous,axis=1)/task["control_period"],
                       "fovy":m.cam_fovy[cameras].copy(),"force_for_next_interval_n":force.copy()})
        previous=positions
        command,phase=policy.command(elapsed,{"joint_position":d.qpos[:7],"joint_velocity":d.qvel[:7]})
        d.ctrl[:]=command
        d.xfrc_applied[obj,:3]=force
        if phase in ["release","retreat","settle"]:
            d.eq_active[m.equality("transport_grasp").id]=0
        for _ in range(steps):
            mujoco.mj_step(m,d)
        mujoco.mj_forward(m,d)
        if not np.isfinite(d.qpos).all() or any(w.number for w in d.warning):
            raise RuntimeError("Invalid plant trajectory")
    return frames,scene


def benchmark(frames,scene,settings,seeds,output):
    output.mkdir(parents=True,exist_ok=True)
    rows=[]
    future_rows=[]
    periods=np.diff([frame["time"] for frame in frames])
    dt=float(periods[0])
    if not np.allclose(periods,dt):
        raise ValueError("Benchmark requires equally spaced frames")
    thresholds={dimension:float(chi2.ppf(.95,dimension)) for dimension in [3,6]}
    for seed in seeds:
        sensor=PoseSensor(settings,seed)
        # Each estimator replays exactly the same observations and camera geometry.
        measurements=[]
        for f in frames:
            measurements.append([sensor.observe(f["time"],name,f["position"],f["rotation"],f["camera_positions"][i],
                                 f["camera_rotations"][i],f["camera_speeds"][i],f["fovy"][i],scene["camera"]["width"]/scene["camera"]["height"])
                                 for i,name in enumerate(settings["cameras"])])
        observed=np.array([[o is not None for o in sample] for sample in measurements])
        camera_positions=np.full((len(frames),len(settings["cameras"]),3),np.nan)
        camera_rotations=np.full((len(frames),len(settings["cameras"]),3,3),np.nan)
        for tick,sample in enumerate(measurements):
            for i,observation in enumerate(sample):
                if observation is not None:
                    camera_positions[tick,i]=observation.position_camera
                    camera_rotations[tick,i]=observation.rotation_camera
        np.savez_compressed(output/f"observations_seed_{seed}.npz",observed=observed,
                            object_position_camera=camera_positions,object_rotation_camera=camera_rotations)
        for mode in PoseFilter.MODES:
            estimator=PoseFilter(settings,mode)
            for tick,(frame,observations) in enumerate(zip(frames,measurements)):
                if tick:
                    estimator.predict(dt)
                innovation_stats=[]
                for obs in observations:
                    if obs is not None:
                        nis=estimator.update(obs)
                        if nis is not None:
                            innovation_stats.append(nis)
                if not estimator.initialized:
                    continue
                error=frame["position"]-estimator.position
                angle=Rotation.from_matrix(frame["rotation"]@estimator.rotation.T).as_rotvec()
                indices=[0,1,2,6,7,8]
                pose_covariance=estimator.P[np.ix_(indices,indices)]
                pose_error=np.r_[error,angle]
                nees_position=float(error@np.linalg.solve(estimator.P[:3,:3],error))
                nees_pose=float(pose_error@np.linalg.solve(pose_covariance,pose_error))
                start,end=settings["degradation_interval_s"]
                regime="degraded" if start<=frame["time"]<end else "nominal"
                dropout=settings["dropout_interval_s"][0]<=frame["time"]<settings["dropout_interval_s"][1]
                rows.append({"seed":seed,"mode":mode,"time_s":frame["time"],"regime_evaluator_only":regime,
                             "dropout_evaluator_only":dropout,"observations":sum(o is not None for o in observations),
                             "observed_cameras":"|".join(o.camera for o in observations if o is not None),
                             "position_squared_error_m2":float(error@error),"orientation_squared_error_rad2":float(angle@angle),
                             "position_covariance_trace_m2":float(np.trace(estimator.P[:3,:3])),
                             "position_nees":nees_position,"pose_nees":nees_pose,
                             "position_covered_95":nees_position<=thresholds[3],"pose_covered_95":nees_pose<=thresholds[6],
                             "innovation_nis_mean":float(np.mean(innovation_stats)) if innovation_stats else None,
                             "measurement_scale_mean":float(np.mean(list(estimator.scales.values()))) if estimator.scales else 1.})
                # Open-loop physical-state forecast: no future camera observations,
                # simulator truth or future regime labels enter these predictions.
                # This is not a closed-loop tracking covariance.
                for horizon in settings["prediction_horizons_s"]:
                    offset=round(horizon/dt)
                    if not np.isclose(offset*dt,horizon) or offset<1:
                        raise ValueError("Forecast horizons must be positive frame multiples")
                    if tick+offset>=len(frames):
                        continue
                    covariance=estimator.P.copy()
                    f,q=estimator.transition(dt)
                    for _ in range(offset):
                        covariance=f@covariance@f.T+q
                    predicted=estimator.position+estimator.velocity*horizon
                    future_error=frames[tick+offset]["position"]-predicted
                    nees=float(future_error@np.linalg.solve(covariance[:3,:3],future_error))
                    future_rows.append({"seed":seed,"mode":mode,"origin_time_s":frame["time"],"horizon_s":horizon,
                                        "squared_error_m2":float(future_error@future_error),"position_nees":nees,
                                        "covered_95":nees<=thresholds[3]})
    summaries=[]
    for seed in seeds:
        for mode in PoseFilter.MODES:
            for regime in ["nominal","degraded"]:
                samples=[r for r in rows if r["seed"]==seed and r["mode"]==mode and r["regime_evaluator_only"]==regime]
                if not samples:
                    continue
                nis=[r["innovation_nis_mean"] for r in samples if r["innovation_nis_mean"] is not None]
                summaries.append({"seed":seed,"mode":mode,"regime":regime,"frames":len(samples),
                                  "position_rmse_m":float(np.sqrt(np.mean([r["position_squared_error_m2"] for r in samples]))),
                                  "orientation_rmse_rad":float(np.sqrt(np.mean([r["orientation_squared_error_rad2"] for r in samples]))),
                                  "position_coverage_95":float(np.mean([r["position_covered_95"] for r in samples])),
                                  "pose_coverage_95":float(np.mean([r["pose_covered_95"] for r in samples])),
                                  "mean_position_nees":float(np.mean([r["position_nees"] for r in samples])),
                                  "mean_innovation_nis":float(np.mean(nis)) if nis else None})
    def save_csv(name,records):
        if not records:
            return
        with (output/name).open("w") as stream:
            writer=csv.DictWriter(stream,fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
    save_csv("estimation.csv",rows)
    save_csv("forecasts.csv",future_rows)
    save_csv("summary.csv",summaries)
    report={"description":"Matched-observation pose-estimation diagnostic; not PAS-MPC or a stochastic controller comparison",
            "seeds":seeds,"summaries":summaries,"settings":settings,"scene":scene}
    report["aggregate_by_regime"]=[]
    for mode in PoseFilter.MODES:
        for regime in ["nominal","degraded"]:
            group=[row for row in summaries if row["mode"]==mode and row["regime"]==regime]
            if group:
                report["aggregate_by_regime"].append({"mode":mode,"regime":regime,"sensor_seeds":len(group),
                    **{metric:float(np.mean([r[metric] for r in group])) for metric in
                       ["position_rmse_m","orientation_rmse_rad","position_coverage_95","pose_coverage_95"]}})
    (output/"report.json").write_text(json.dumps(report,indent=2)+"\n")
    np.savez_compressed(output/"plant_truth_evaluator_only.npz",time=np.array([f["time"] for f in frames]),
                        position=np.array([f["position"] for f in frames]),rotation=np.array([f["rotation"] for f in frames]),
                        camera_positions=np.array([f["camera_positions"] for f in frames]),
                        camera_rotations=np.array([f["camera_rotations"] for f in frames]),
                        camera_speeds=np.array([f["camera_speeds"] for f in frames]),
                        fovy=np.array([f["fovy"] for f in frames]),
                        force_for_next_interval_n=np.array([f["force_for_next_interval_n"] for f in frames]))
    return summaries


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds",type=int,default=3)
    parser.add_argument("--settings",type=Path,default=CONFIG_DIR/"uncertainty_config.json")
    parser.add_argument("--output",type=Path,default=ROOT/"outputs/runs/uncertainty")
    args=parser.parse_args()
    if args.seeds<1:
        parser.error("--seeds must be positive")
    settings=json.loads(args.settings.read_text())
    task=json.loads((CONFIG_DIR/"task_config.json").read_text())
    frames,scene=record_plant(task,settings)
    summaries=benchmark(frames,scene,settings,list(range(settings["seed"],settings["seed"]+args.seeds)),args.output)
    (args.output/"task_config.json").write_text(json.dumps(task,indent=2)+"\n")
    print(json.dumps(summaries,indent=2))
