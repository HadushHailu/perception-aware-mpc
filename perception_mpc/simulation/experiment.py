"""MuJoCo transport with scripted, encoder-based, or belief-based MPC control.

The default adaptive MPC pauses when all camera observations are missing.
Simulator truth is confined to reset, synthetic sensing, and evaluation.
"""

from perception_mpc.paths import CONFIG_DIR
import argparse
import json
import time
from pathlib import Path

import mujoco
import numpy as np

from perception_mpc.paths import ROOT
from perception_mpc.simulation.build_scene import build


def solve_ik(model, reference, position, rotation, initial):
    """Damped geometric Jacobian IK with fixed tool orientation and joint limits."""
    d = mujoco.MjData(model)
    d.qpos[:] = reference.qpos
    d.qpos[:7] = initial
    site = model.site("grasp_site").id
    jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for _ in range(400):
        mujoco.mj_forward(model, d)
        current = d.site_xmat[site].reshape(3, 3)
        rotation_error = .5 * sum(np.cross(current[:,i], rotation[:,i]) for i in range(3))
        error = np.r_[position-d.site_xpos[site], rotation_error]
        if np.linalg.norm(error[:3]) < .0005 and np.linalg.norm(error[3:]) < .002:
            return d.qpos[:7].copy()
        mujoco.mj_jacSite(model, d, jp, jr, site)
        jac = np.vstack([jp[:,:7], jr[:,:7]])
        delta = jac.T @ np.linalg.solve(jac @ jac.T + .0001*np.eye(6), error)
        delta *= min(1, .12/max(np.max(np.abs(delta)), 1e-12))
        d.qpos[:7] = np.clip(d.qpos[:7]+delta, model.jnt_range[:7,0]+.01, model.jnt_range[:7,1]-.01)
    raise RuntimeError(f"IK failed at {position.tolist()}; residual={error.tolist()}")


class ScriptedTransport:
    """Feedforward trajectory: lift, transfer, lower, release, retreat, settle."""
    def __init__(self, joint_waypoints):
        self.q = joint_waypoints
        self.times = np.array([0, 2, 6, 9, 9.5, 11.5, 14.0])
        self.phases = ["lift", "transfer", "lower", "release", "retreat", "settle"]

    def command(self, elapsed, observation):
        # Observation contains encoders only; no simulator object pose or truth.
        assert set(observation) == {"joint_position", "joint_velocity"}
        segment = min(np.searchsorted(self.times[1:], elapsed, side="right"), len(self.times)-2)
        alpha = np.clip((elapsed-self.times[segment])/(self.times[segment+1]-self.times[segment]), 0, 1)
        blend = alpha**3 * (10-15*alpha+6*alpha**2)
        target = (1-blend)*self.q[segment]+blend*self.q[segment+1]
        return np.r_[target, 255 if elapsed >= 9 else 160], self.phases[segment]


def create_episode(task):
    if task["timeout_seconds"] <= 0 or task["object_mass_scale"] <= 0:
        raise ValueError("Timeout and mass scale must be positive")
    path, config = build()
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    period_steps = round(task["control_period"]/m.opt.timestep)
    if period_steps < 1 or not np.isclose(period_steps*m.opt.timestep, task["control_period"]):
        raise ValueError("Control period must be a positive multiple of the physics timestep")
    table_z = config["table"]["height"]
    start = np.r_[config["object"]["position_xy"], table_z+task["start_object_height_above_table"]]
    high_z = table_z+max(o["size"][2] for o in config["obstacles"])+task["clearance_above_obstacles"]+config["object"]["size"][2]/2
    target_xy = config["target"]["position_xy"]
    low = np.r_[target_xy, table_z+config["object"]["size"][2]/2+.002]
    positions = [start, np.r_[start[:2],high_z], np.r_[target_xy,high_z], low, low,
                 np.r_[target_xy,high_z], np.r_[target_xy,high_z]]
    rotation = np.diag([1., -1., -1.])
    waypoints = []
    initial = d.qpos[:7].copy()
    for p in positions:
        initial = solve_ik(m, d, p, rotation, initial)
        waypoints.append(initial)
    d.qpos[:7] = waypoints[0]
    d.qpos[7:9] = .025
    mujoco.mj_forward(m, d)
    # Place the object exactly at the tool grasp frame before activating weld.
    hand = m.body("hand").id
    site = m.site("grasp_site").id
    adr = m.jnt_qposadr[m.joint("object_free").id]
    d.qpos[adr:adr+3] = d.site_xpos[site]
    d.qpos[adr+3:adr+7] = d.xquat[hand]
    d.eq_active[m.equality("transport_grasp").id] = 1
    m.body_mass[m.body("object").id] *= task["object_mass_scale"]
    m.body_inertia[m.body("object").id] *= task["object_mass_scale"]
    mujoco.mj_setConst(m, mujoco.MjData(m))
    d.ctrl[:] = np.r_[waypoints[0], 160]
    mujoco.mj_forward(m, d)
    return m, d, config, ScriptedTransport(waypoints), period_steps


def run(task, output, viewer_enabled=False, controller="scripted", nmpc_settings=None,
        uncertainty_settings=None,sensor_seed=7,risk_settings=None,pause_settings=None,joint_settings=None):
    m, d, config, policy, steps = create_episode(task)
    belief_controller=controller.startswith("belief-") or controller=="visual-nmpc"
    if belief_controller:
        uncertainty_settings=uncertainty_settings or json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        risk_settings=risk_settings or json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    if controller == "nmpc" or belief_controller:
        from perception_mpc.controllers.nmpc import KinematicNMPC
        nmpc_settings = nmpc_settings or json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        if belief_controller:
            from perception_mpc.controllers.belief_mpc import BeliefNMPC
            if controller in ["belief-joint","belief-joint-frozen"]:
                from perception_mpc.controllers.joint_mpc import JointBeliefNMPC
                joint_settings=joint_settings or json.loads((CONFIG_DIR/"joint_mpc_config.json").read_text())
                policy=JointBeliefNMPC(m,config,policy,task["control_period"],nmpc_settings,uncertainty_settings,
                                      risk_settings,joint_settings,freeze=controller=="belief-joint-frozen")
            else:
                policy=BeliefNMPC(m,config,policy,task["control_period"],nmpc_settings,uncertainty_settings,
                                  "visual" if controller=="visual-nmpc" else ("adaptive" if controller=="belief-paused" else controller.removeprefix("belief-")),risk_settings)
            if controller in ["belief-paused","belief-joint","belief-joint-frozen"]:
                from perception_mpc.controllers.dropout_pause import DropoutPauseController
                pause_settings=pause_settings or json.loads((CONFIG_DIR/"dropout_pause_config.json").read_text())
                policy=DropoutPauseController(policy,pause_settings)
        else:
            policy = KinematicNMPC(m,config,policy,task["control_period"],nmpc_settings)
    elif controller != "scripted":
        raise ValueError(f"Unknown controller: {controller}")
    output.mkdir(parents=True, exist_ok=True)
    sensors=None
    if uncertainty_settings is not None:
        from perception_mpc.simulation.simulation_sensors import SimulationSensors
        sensors=SimulationSensors(m,d,config,uncertainty_settings,sensor_seed)
    uncertainty_rows=[]
    object_id = m.body("object").id
    grasp_id = m.equality("transport_grasp").id
    obj_adr = m.jnt_qposadr[m.joint("object_free").id]
    obj_dof = m.jnt_dofadr[m.joint("object_free").id]
    obstacles = {m.body(o["name"]).id for o in config["obstacles"]}
    robot_bodies = {m.body("link"+str(i)).id for i in range(8)} | {m.body(n).id for n in ["hand","left_finger","right_finger","wrist_camera_mount"]}
    table_id = m.geom("table_top").id
    viewer = None
    if viewer_enabled:
        from mujoco import viewer as viewer_module
        viewer = viewer_module.launch_passive(m, d)
        viewer.cam.lookat[:] = [.15,0,1.05]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.4, 135, -25
    rows, events = [], {}
    path_length = 0.
    previous = d.xpos[object_id].copy()
    aborted = False
    tick = 0
    paused_controller=controller in ["belief-paused","belief-joint","belief-joint-frozen"]
    def finished():
        return policy.finished_at(d.time) if paused_controller else d.time>=policy.times[-1]-1e-8
    try:
        while d.time<task["timeout_seconds"]-1e-9 and not finished():
            wall = time.perf_counter()
            if viewer is not None and not viewer.is_running():
                aborted = True
                break
            observation = {"joint_position": d.qpos[:7].copy(), "joint_velocity": d.qvel[:7].copy()}
            elapsed=tick*task["control_period"]
            force=np.zeros(3)
            if sensors is not None:
                measurements=sensors.observations(m,d,elapsed,task["control_period"])
                force=sensors.apply_disturbance(d,elapsed)
                if belief_controller:
                    observation["camera_observations"]=measurements
            command, phase = policy.command(tick*task["control_period"], observation)
            if belief_controller and policy.filter.initialized:
                error=policy.filter.position-d.xpos[object_id]
                uncertainty_rows.append({"time_s":elapsed,"position_error_m":float(np.linalg.norm(error)),
                                         "position_nees":float(error@np.linalg.solve(policy.filter.P[:3,:3],error)),
                                         "force_n":force.tolist()})
            compute_seconds = time.perf_counter()-wall
            d.ctrl[:] = command
            if phase in ["release", "retreat", "settle"]:
                d.eq_active[grasp_id] = 0
            for _ in range(steps):
                mujoco.mj_step(m, d)
                # Refresh derived poses so evaluation corresponds to the new state.
                mujoco.mj_forward(m, d)
                if not np.isfinite(d.qpos).all() or any(w.number for w in d.warning):
                    raise RuntimeError("Simulation became nonfinite or emitted a MuJoCo warning")
                position = d.xpos[object_id].copy()
                path_length += float(np.linalg.norm(position-previous))
                previous = position
                for contact in d.contact:
                    ga, gb = int(contact.geom1), int(contact.geom2)
                    a, b = int(m.geom_bodyid[ga]), int(m.geom_bodyid[gb])
                    obstacle_contact = (a in obstacles and b in robot_bodies|{object_id}) or (b in obstacles and a in robot_bodies|{object_id})
                    table_contact = (ga == table_id and b in robot_bodies-{m.body("link0").id}) or (gb == table_id and a in robot_bodies-{m.body("link0").id})
                    if (obstacle_contact or table_contact) and contact.dist < -task["collision_penetration_tolerance_m"]:
                        pair = tuple(sorted((ga,gb)))
                        events.setdefault(pair, {"first_time_s": float(d.time), "bodies": [m.body(a).name,m.body(b).name], "min_distance_m": 0.})
                        events[pair]["min_distance_m"] = min(events[pair]["min_distance_m"], float(contact.dist))
            progress=policy.reference_progress(d.time) if paused_controller else float(d.time)
            rows.append([float(d.time), phase, *d.qpos[:7].tolist(), *d.qpos[obj_adr:obj_adr+7].tolist(), compute_seconds,progress])
            tick += 1
            if viewer is not None:
                viewer.sync()
                time.sleep(max(0, task["control_period"]-(time.perf_counter()-wall)))
    finally:
        if viewer is not None:
            viewer.close()
    target = np.r_[config["target"]["position_xy"], config["table"]["height"]+config["object"]["size"][2]/2]
    error = d.xpos[object_id]-target
    linear_speed = float(np.linalg.norm(d.qvel[obj_dof:obj_dof+3]))
    angular_speed = float(np.linalg.norm(d.qvel[obj_dof+3:obj_dof+6]))
    # Require the full oriented box footprint inside the target, not only its center.
    half_extent = np.abs(d.xmat[object_id].reshape(3,3)) @ (np.array(config["object"]["size"])/2)
    inside = bool(np.all(np.abs(error[:2])+half_extent[:2] <= np.array(config["target"]["size_xy"])/2))
    placed = inside and np.linalg.norm(error[:2]) <= task["placement_tolerance_xy_m"] and abs(error[2]) <= task["placement_tolerance_z_m"] and linear_speed <= task["settled_linear_speed_m_s"] and angular_speed <= task["settled_angular_speed_rad_s"]
    completed = not aborted and finished()
    report = {"task":task["name"], "controller":controller if belief_controller else ("kinematic_nmpc" if controller == "nmpc" else "scripted_joint_trajectory"), "ideal_initial_grasp":True,
              "success":bool(completed and placed and not events), "completed":bool(completed), "placed":bool(placed),
              "collision":bool(events), "collision_events":list(events.values()), "duration_s":float(d.time),
              "placement_error_xy_m":float(np.linalg.norm(error[:2])), "placement_error_z_m":float(abs(error[2])),
              "object_linear_speed_m_s":linear_speed, "object_angular_speed_rad_s":angular_speed,
              "object_path_length_m":path_length, "mujoco_version":mujoco.__version__,
              "command_compute_mean_ms":float(np.mean([r[-2] for r in rows])*1000) if rows else None}
    report["robot_source"] = json.loads((ROOT/"vendor/franka_emika_panda/UPSTREAM.json").read_text())
    if controller == "nmpc" or belief_controller:
        records = policy.records
        optimizations=[r for r in records if r.get("kind","optimizer")=="optimizer"]
        timings = [r["solve_s"] for r in optimizations]
        failures = sum(not r["accepted"] for r in optimizations)
        report["optimizer"] = {"solves":len(optimizations),"failures":failures,
                               "solve_mean_ms":float(np.mean(timings)*1000) if timings else None,
                               "solve_max_ms":float(np.max(timings)*1000) if timings else None,
                               "deadline_misses":sum(t>task["control_period"] for t in timings)}
        report["controller_valid"] = failures == 0
        report["task_success"] = report["success"]
        report["success"] = report["success"] and report["controller_valid"]
        (output/"optimizer.json").write_text(json.dumps(records,indent=2)+"\n")
        (output/"nmpc_config.json").write_text(json.dumps(nmpc_settings,indent=2)+"\n")
    if uncertainty_settings is not None:
        report["disturbed_scenario"]=True
        report["sensor_seed"]=sensor_seed
        (output/"sensor_delivery.json").write_text(json.dumps(sensors.delivery_records,indent=2)+"\n")
        (output/"uncertainty_config.json").write_text(json.dumps(uncertainty_settings,indent=2)+"\n")
    if belief_controller:
        report["belief_model"]="linear position output-feedback surrogate; covariance frozen within each solve"
        report["expected_camera_delay_s"]=policy.expected_camera_delay_s
        report["covariance_delivery_delay_steps"]=policy.delivery_delay_steps
        report["covariance_initial_inflight_frames"]="omitted"
        report["measurement_time_handling"]=uncertainty_settings.get("measurement_time_handling","replay")
        if policy.timestamp_estimator is not None:
            report["timestamp_estimator"]=policy.timestamp_estimator.diagnostics()
        report["horizon_risk_budget"]=risk_settings["horizon_risk_budget"]
        report["position_estimation_rmse_m"]=float(np.sqrt(np.mean([r["position_error_m"]**2 for r in uncertainty_rows]))) if uncertainty_rows else None
        margins=[max(r["tightening_m"]) for r in policy.belief_records]
        report["tightening_max_m"]=max(margins) if margins else None
        (output/"belief.json").write_text(json.dumps(policy.belief_records,indent=2)+"\n")
        (output/"belief_evaluation.json").write_text(json.dumps(uncertainty_rows,indent=2)+"\n")
        (output/"belief_mpc_config.json").write_text(json.dumps(risk_settings,indent=2)+"\n")
    if controller in ["belief-joint","belief-joint-frozen"]:
        report["belief_model"]="action-dependent covariance single shooting with analytical sensitivities" if controller=="belief-joint" else "matched joint-model ablation with covariance frozen within solve"
        report["covariance_coupled_inside_solve"]=controller=="belief-joint"
        (output/"joint_mpc_config.json").write_text(json.dumps(joint_settings,indent=2)+"\n")
    if paused_controller:
        report["observation_hold_updates"]=sum(r["paused"] for r in policy.pause_records)
        report["reference_progress_s"]=policy.reference_progress(d.time)
        (output/"pause.json").write_text(json.dumps(policy.pause_records,indent=2)+"\n")
        (output/"pause_config.json").write_text(json.dumps(pause_settings,indent=2)+"\n")
    np.save(output/"joint_waypoints.npy", np.asarray(policy.q))
    import csv
    with (output/"trajectory.csv").open("w") as f:
        writer=csv.writer(f)
        writer.writerow(["time_s","phase"]+[f"q{i}" for i in range(1,8)]+["object_x","object_y","object_z","object_qw","object_qx","object_qy","object_qz","command_compute_s","reference_time_s"])
        writer.writerows(rows)
    (output/"result.json").write_text(json.dumps(report,indent=2)+"\n")
    (output/"task_config.json").write_text(json.dumps(task,indent=2)+"\n")
    (output/"scene_config.json").write_text(json.dumps(config,indent=2)+"\n")
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--viewer",action="store_true")
    p.add_argument("--task",type=Path,default=CONFIG_DIR/"task_config.json")
    p.add_argument("--controller",choices=["scripted","nmpc","visual-nmpc","belief-fixed","belief-adaptive","belief-predictive","belief-paused","belief-joint","belief-joint-frozen"],default="belief-paused",
                   help="Controller to run (default: %(default)s); belief-adaptive retains the unpaused research baseline")
    p.add_argument("--uncertain",action="store_true",help="Apply the same noisy-sensing/disturbed scenario to any controller")
    p.add_argument("--sensor-seed",type=int,default=7)
    p.add_argument("--nmpc-config",type=Path,default=CONFIG_DIR/"nmpc_config.json")
    p.add_argument("--output",type=Path)
    args=p.parse_args()
    name="nominal_transport" if args.controller=="scripted" else args.controller+"_transport"
    if args.uncertain:
        name+="_uncertain"
    output=args.output or ROOT/"outputs/runs"/name
    uncertainty=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text()) if args.uncertain else None
    result=run(json.loads(args.task.read_text()),output,args.viewer,args.controller,json.loads(args.nmpc_config.read_text()),uncertainty,args.sensor_seed)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["success"] else 1)


if __name__ == "__main__":
    main()
