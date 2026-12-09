"""MuJoCo transport with scripted, encoder-based, or belief-based MPC control.

The default adaptive MPC pauses when all camera observations are missing.
Simulator truth is confined to reset, synthetic sensing, and evaluation.
"""

from perception_mpc.simulation.placement_support import support_height, stack_score
from perception_mpc.paths import CONFIG_DIR
import argparse
import json
import time
import fcntl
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
    def __init__(self, joint_waypoints, times=None, phases=None):
        self.q = joint_waypoints
        self.times = np.array([0, 2, 6, 9, 9.5, 11.5, 14.0] if times is None else times, dtype=float)
        self.phases = ["lift", "transfer", "lower", "release", "retreat", "settle"] if phases is None else list(phases)
        if (len(self.times)!=len(self.q) or len(self.phases)!=len(self.times)-1
                or not np.isfinite(self.times).all() or self.times[0]!=0 or np.any(np.diff(self.times)<=0)):
            raise ValueError("Trajectory times, phases and joint waypoints must agree")
        if "release" not in self.phases or not np.isclose(self.times[self.phases.index("release")],9.):
            raise ValueError("The current gripper policy requires release at reference time 9 s")

    def command(self, elapsed, observation):
        # Observation contains encoders only; no simulator object pose or truth.
        assert set(observation) == {"joint_position", "joint_velocity"}
        segment = min(np.searchsorted(self.times[1:], elapsed, side="right"), len(self.times)-2)
        alpha = np.clip((elapsed-self.times[segment])/(self.times[segment+1]-self.times[segment]), 0, 1)
        blend = alpha**3 * (10-15*alpha+6*alpha**2)
        target = (1-blend)*self.q[segment]+blend*self.q[segment+1]
        return np.r_[target, 255 if elapsed >= 9 else 160], self.phases[segment]


def create_episode(task, *, grasp_offset_hand_m=None, scene_config=None):
    """Reset the plant; optional grasp displacement is evaluator-only.

    The displacement is relative to grasp_site, expressed in hand axes. It is
    applied to both the free object and weld target, never returned in scene
    configuration or used to generate the nominal joint trajectory.
    """
    offset = np.zeros(3) if grasp_offset_hand_m is None else np.asarray(grasp_offset_hand_m, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("Grasp displacement must be a finite three-vector")
    if task["timeout_seconds"] <= 0 or task["object_mass_scale"] <= 0:
        raise ValueError("Timeout and mass scale must be positive")
    (ROOT/'models').mkdir(exist_ok=True)
    with (ROOT/'models/.scene_build.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        path, config = build(config=scene_config)
        m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    period_steps = round(task["control_period"]/m.opt.timestep)
    if period_steps < 1 or not np.isclose(period_steps*m.opt.timestep, task["control_period"]):
        raise ValueError("Control period must be a positive multiple of the physics timestep")
    table_z = config["table"]["height"]
    start = np.r_[config["object"]["position_xy"], table_z+task["start_object_height_above_table"]]
    high_z = table_z+max((o["size"][2] for o in config["obstacles"]), default=0.)+task["clearance_above_obstacles"]+config["object"]["size"][2]/2
    if "transport_height_above_table" in task:
        high_z=table_z+task["transport_height_above_table"]
    target_xy = config["target"]["position_xy"]
    low = np.r_[target_xy, support_height(config)+config["object"]["size"][2]/2+.002]
    via=[np.r_[xy,high_z] for xy in task.get("transfer_via_xy",[])]
    positions = [start, np.r_[start[:2],high_z], *via, np.r_[target_xy,high_z], low, low,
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
    # Keep the nominal controller reference independent of the hidden reset.
    hand = m.body("hand").id
    site = m.site("grasp_site").id
    adr = m.jnt_qposadr[m.joint("object_free").id]
    d.qpos[adr:adr+3] = d.site_xpos[site] + d.xmat[hand].reshape(3, 3) @ offset
    d.qpos[adr+3:adr+7] = d.xquat[hand]
    grasp = m.equality("transport_grasp").id
    # MuJoCo weld data: anchor[0:3], relative translation[3:6], quaternion[6:10].
    m.eq_data[grasp, 3:6] += offset
    d.eq_active[grasp] = 1
    m.body_mass[m.body("object").id] *= task["object_mass_scale"]
    m.body_inertia[m.body("object").id] *= task["object_mass_scale"]
    mujoco.mj_setConst(m, mujoco.MjData(m))
    d.ctrl[:] = np.r_[waypoints[0], 160]
    mujoco.mj_forward(m, d)
    return m, d, config, ScriptedTransport(waypoints,task.get("reference_times_s"),task.get("reference_phases")), period_steps


def run(task, output, viewer_enabled=False, controller="scripted", nmpc_settings=None,
        uncertainty_settings=None,sensor_seed=7,risk_settings=None,pause_settings=None,joint_settings=None,
        grasp_offset_hand_m=None,grasp_prediction_settings=None,motion_covariance_model=None,scene_config=None,feasibility_settings=None,reference_settings=None,joint_directional_settings=None,record=False,deadline_settings=None):
    if deadline_settings is not None and controller not in ['scripted','nmpc','belief-grasp-directional','belief-grasp-joint-directional','belief-grasp-author-of']:
        raise ValueError('Deadline admission currently supports scripted, nmpc, grasp-directional, joint-directional and author-OF controllers')
    m, d, config, policy, steps = create_episode(task,grasp_offset_hand_m=grasp_offset_hand_m,scene_config=scene_config)
    grasp_controller=controller in ["belief-grasp-fixed","belief-grasp-calibrated","belief-grasp-directional","belief-grasp-feasible","belief-grasp-feasible-solver","belief-grasp-author-of","belief-grasp-joint-directional"]
    belief_controller=controller.startswith("belief-") or controller=="visual-nmpc"
    if belief_controller:
        uncertainty_settings=uncertainty_settings or json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())
        risk_settings=risk_settings or json.loads((CONFIG_DIR/"belief_mpc_config.json").read_text())
    if controller == "nmpc" or belief_controller:
        from perception_mpc.controllers.nmpc import KinematicNMPC
        nmpc_settings = nmpc_settings or json.loads((CONFIG_DIR/"nmpc_config.json").read_text())
        if belief_controller:
            from perception_mpc.controllers.belief_mpc import BeliefNMPC
            if grasp_controller:
                from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
                grasp_prediction_settings=grasp_prediction_settings or json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())
                if controller!="belief-grasp-fixed" and motion_covariance_model is None:
                    motion_covariance_model=json.loads((ROOT/"results/motion_covariance_calibration_v1/calibrated_model.json").read_text())
                policy_class=GraspMotionNMPC
                extra={}
                if controller=="belief-grasp-joint-directional":
                    from perception_mpc.controllers.joint_directional_mpc import JointDirectionalNMPC
                    policy_class=JointDirectionalNMPC
                    joint_directional_settings=joint_directional_settings or json.loads((CONFIG_DIR/'joint_directional_config.json').read_text())
                    extra['joint_settings']=joint_directional_settings
                if controller=="belief-grasp-author-of":
                    from perception_mpc.benchmarks.franka_output_feedback import FrankaOutputFeedback
                    policy_class=FrankaOutputFeedback
                    reference_settings=reference_settings or json.loads((CONFIG_DIR/"franka_reference_config.json").read_text())
                    extra["reference_settings"]=reference_settings
                if controller in ["belief-grasp-feasible","belief-grasp-feasible-solver"]:
                    from perception_mpc.controllers.feasible_grasp_mpc import FeasibleGraspNMPC
                    policy_class=FeasibleGraspNMPC
                    feasibility_settings=dict(feasibility_settings or json.loads((CONFIG_DIR/"feasibility_config.json").read_text()))
                    feasibility_settings["arm_envelope"]=controller=="belief-grasp-feasible"
                    extra["feasibility_settings"]=feasibility_settings
                policy=policy_class(m,config,policy,task["control_period"],nmpc_settings,uncertainty_settings,
                                      risk_settings,grasp_prediction_settings,"fixed" if controller=="belief-grasp-fixed" else "calibrated",motion_covariance_model,
                                      constraint_mode="directional" if controller in ["belief-grasp-directional","belief-grasp-feasible","belief-grasp-feasible-solver","belief-grasp-author-of","belief-grasp-joint-directional"] else "spectral",**extra)
                if controller in ["belief-grasp-author-of","belief-grasp-joint-directional"]:policy.build_backend()
            elif controller in ["belief-joint","belief-joint-frozen"]:
                from perception_mpc.controllers.joint_mpc import JointBeliefNMPC
                joint_settings=joint_settings or json.loads((CONFIG_DIR/"joint_mpc_config.json").read_text())
                policy=JointBeliefNMPC(m,config,policy,task["control_period"],nmpc_settings,uncertainty_settings,
                                      risk_settings,joint_settings,freeze=controller=="belief-joint-frozen")
            else:
                policy=BeliefNMPC(m,config,policy,task["control_period"],nmpc_settings,uncertainty_settings,
                                  "visual" if controller=="visual-nmpc" else ("adaptive" if controller=="belief-paused" else controller.removeprefix("belief-")),risk_settings)
            if controller in ["belief-paused","belief-joint","belief-joint-frozen"] or grasp_controller:
                from perception_mpc.controllers.dropout_pause import DropoutPauseController
                pause_settings=pause_settings or json.loads((CONFIG_DIR/"dropout_pause_config.json").read_text())
                policy=DropoutPauseController(policy,pause_settings)
        else:
            policy = KinematicNMPC(m,config,policy,task["control_period"],nmpc_settings)
    elif controller != "scripted":
        raise ValueError(f"Unknown controller: {controller}")
    if deadline_settings is not None:
        from perception_mpc.controllers.deadline import DeadlineController
        policy=DeadlineController(policy,task['control_period'],d.ctrl.copy(),policy.phases[0] if controller=='scripted' else policy.reference.phases[0],deadline_settings)
    output.mkdir(parents=True, exist_ok=True)
    sensors=None
    if uncertainty_settings is not None:
        from perception_mpc.simulation.simulation_sensors import SimulationSensors
        sensors=SimulationSensors(m,d,config,uncertainty_settings,sensor_seed)
    uncertainty_rows=[]
    truth_history={};evaluated_estimate_times=set()
    object_id = m.body("object").id
    grasp_id = m.equality("transport_grasp").id
    obj_adr = m.jnt_qposadr[m.joint("object_free").id]
    obj_dof = m.jnt_dofadr[m.joint("object_free").id]
    obstacles = {m.body(o["name"]).id for o in config["obstacles"]}
    robot_bodies = {m.body("link"+str(i)).id for i in range(8)} | {m.body(n).id for n in ["hand","left_finger","right_finger","wrist_camera_mount"]}
    table_id = m.geom("table_top").id
    passage=None
    if "passage" in config:
        from perception_mpc.simulation.passage_evaluation import PassageEvaluation
        passage=PassageEvaluation(m,d,config)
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
    recorder=None
    recording_status='interrupted'
    if record:
        from perception_mpc.simulation.recording import EpisodeRecorder
        recorder=EpisodeRecorder(output/'recording',m,d,dict(controller=controller,task=task,scene=config,sensor_seed=sensor_seed,
                                 uncertainty_settings=uncertainty_settings,grasp_offset_hand_m_evaluator_only=grasp_offset_hand_m,
                                 execution_regime='deadline-aware wall-paced physics with asynchronous planning' if deadline_settings is not None else 'offline closed loop; physics pauses during controller solve',
                                 deadline_settings=deadline_settings,controller_settings=dict(nmpc=nmpc_settings,risk=risk_settings,pause=pause_settings,joint=joint_settings,
                                 joint_directional=joint_directional_settings,reference=reference_settings,feasibility=feasibility_settings,
                                 grasp_prediction=grasp_prediction_settings,motion_covariance=motion_covariance_model)))
    paused_controller=controller in ["belief-paused","belief-joint","belief-joint-frozen"] or grasp_controller or deadline_settings is not None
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
            if deadline_settings is not None:truth_history[round(elapsed,8)]=d.xpos[object_id].copy()
            force=np.zeros(3)
            if sensors is not None:
                measurements=sensors.observations(m,d,elapsed,task["control_period"])
                force=sensors.apply_disturbance(d,elapsed)
                if belief_controller:
                    observation["camera_observations"]=measurements
            command, phase = policy.command(tick*task["control_period"], observation)
            if getattr(policy,"terminated",False):
                if recorder is not None:recorder.update(elapsed,observation,command,phase,time.perf_counter()-wall,policy,False,measurements if sensors is not None else [])
                aborted=True
                break
            if belief_controller and policy.filter.initialized:
                estimate_time=elapsed if deadline_settings is None else policy.estimate_time_s
                truth=d.xpos[object_id] if deadline_settings is None else truth_history.get(round(estimate_time,8))
                if truth is not None and estimate_time not in evaluated_estimate_times:
                    error=policy.filter.position-truth
                    uncertainty_rows.append({"time_s":estimate_time,"evaluation_arrival_time_s":elapsed,"estimate_age_s":elapsed-estimate_time,"position_error_m":float(np.linalg.norm(error)),
                                         "position_nees":float(error@np.linalg.solve(policy.filter.P[:3,:3],error)),
                                         "force_n":force.tolist()})
                    evaluated_estimate_times.add(estimate_time)
            compute_seconds = time.perf_counter()-wall
            d.ctrl[:] = command
            if phase in ["release", "retreat", "settle"]:
                d.eq_active[grasp_id] = 0
            if deadline_settings is not None:policy.mark_applied(elapsed)
            if recorder is not None:recorder.update(elapsed,observation,command,phase,compute_seconds,policy,True,measurements if sensors is not None else [])
            if recorder is not None:recorder.capture(d,'command',tick,phase)
            for _ in range(steps):
                mujoco.mj_step(m, d)
                # Refresh derived poses so evaluation corresponds to the new state.
                mujoco.mj_forward(m, d)
                if not np.isfinite(d.qpos).all() or any(w.number for w in d.warning):
                    raise RuntimeError("Simulation became nonfinite or emitted a MuJoCo warning")
                if passage is not None:
                    passage.update(m,d)
                position = d.xpos[object_id].copy()
                path_length += float(np.linalg.norm(position-previous))
                previous = position
                for contact in d.contact:
                    ga, gb = int(contact.geom1), int(contact.geom2)
                    a, b = int(m.geom_bodyid[ga]), int(m.geom_bodyid[gb])
                    obstacle_contact = (a in obstacles and b in robot_bodies|{object_id}) or (b in obstacles and a in robot_bodies|{object_id})
                    table_contact = (ga == table_id and b in robot_bodies-{m.body("link0").id}) or (gb == table_id and a in robot_bodies-{m.body("link0").id})
                    support_id = m.body("placement_support").id if config.get("placement_support") else -1
                    support_contact = (a == support_id and b in robot_bodies) or (b == support_id and a in robot_bodies)
                    if (obstacle_contact or table_contact or support_contact) and contact.dist < -task["collision_penetration_tolerance_m"]:
                        pair = tuple(sorted((ga,gb)))
                        events.setdefault(pair, {"first_time_s": float(d.time), "bodies": [m.body(a).name,m.body(b).name], "min_distance_m": 0.})
                        events[pair]["min_distance_m"] = min(events[pair]["min_distance_m"], float(contact.dist))
                if recorder is not None:recorder.capture(d,'physics',tick,phase)
                if deadline_settings is not None:policy.pace(float(d.time))
            progress=policy.reference_progress(d.time) if paused_controller else float(d.time)
            rows.append([float(d.time), phase, *d.qpos[:7].tolist(), *d.qpos[obj_adr:obj_adr+7].tolist(), compute_seconds,progress])
            tick += 1
            if viewer is not None:
                viewer.sync()
                time.sleep(max(0, task["control_period"]-(time.perf_counter()-wall)))
        recording_status='aborted' if aborted else 'loop_finished'
    finally:
        if deadline_settings is not None:policy.close(float(d.time))
        if viewer is not None:
            viewer.close()
        if recorder is not None:recorder.finish(recording_status)
    target = np.r_[config["target"]["position_xy"], support_height(config)+config["object"]["size"][2]/2]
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
    if config.get("placement_support"):
        report['stack_evaluation'] = stack_score(m, d, config, task)
        report['placed'] = bool(report['placed'] and report['stack_evaluation']['passed'])
        report['success'] = bool(report['success'] and report['stack_evaluation']['passed'])
    report["grasp_displacement_known_to_controller"]=grasp_offset_hand_m is None
    if deadline_settings is not None:
        report['execution']=policy.execution_report()
        report['numerical_failure']=policy.error is not None
        (output/'deadline_jobs.json').write_text(json.dumps(policy.jobs,indent=2)+'\n')
        (output/'execution.json').write_text(json.dumps(policy.execution_records,indent=2)+'\n')
        (output/'deadline_config.json').write_text(json.dumps(deadline_settings,indent=2)+'\n')
    if recorder is not None:
        report['recording']={'directory':'recording','schema_version':1,'controller_timing_excludes_capture':True,
                             'execution_regime':recorder.metadata['execution_regime'],'capture_wall_s':recorder.capture_wall_s}
    if passage is not None:
        report["passage"]=passage.report()
        report["success_without_passage_requirement"]=report["success"]
        report["success"]=report["success"] and report["passage"]["valid_traversal"]
    if grasp_offset_hand_m is not None:
        report["grasp_offset_hand_m_evaluator_only"]=np.asarray(grasp_offset_hand_m).tolist()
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
    if grasp_controller:
        report["belief_model"]="local grasp position filtering; frozen object-prediction covariance clearance heuristic"
        report["future_camera_updates_assumed"]=False
        report["covariance_initial_inflight_frames"]="no future acquisitions forecast; actual delivered frames replayed"
        report["motion_covariance_mode"]=policy.covariance_mode
        report["constraint_mode"]=policy.constraint_mode
        report["chance_constraint_scope"]="object/obstacle and object/table surrogates; deterministic hand constraints unchanged"
        report["invalid_capture_motion"]=policy.invalid_capture_motion
        report["covariance_risk_guarantee"]=False
        (output/"grasp_prediction_config.json").write_text(json.dumps(grasp_prediction_settings,indent=2)+"\n")
        if motion_covariance_model is not None:
            (output/"motion_covariance_model.json").write_text(json.dumps(motion_covariance_model,indent=2)+"\n")
    if controller=="belief-grasp-joint-directional":
        comparison_mode=joint_directional_settings.get('comparison_mode','joint')
        report.update(belief_model='Joint motion/feedback/delayed-grasp covariance optimization; exact encoders; Gaussian linearization',
                      covariance_coupled_inside_solve=True,future_camera_updates_assumed=True,feedback_gains_optimized=True,
                      future_camera_delivery_delay_steps=policy.delivery_delay_steps,
                      future_inflight_measurements='Not credited; new candidate captures only',
                      covariance_initial_inflight_frames='Not credited; new candidate captures update only after predicted delivery',
                      feedback_parameterization=joint_directional_settings.get('feedback_parameterization','full_joint'),
                      obstacle_representation=joint_directional_settings.get('obstacle_representation','sdf'),
                      future_input_risk_budget=joint_directional_settings['input_risk_budget'],
                      controller_termination_reason=policy.termination_reason,
                      future_dropout_schedule_known=False,constraint_mode='joint_directional_gaussian_state_and_input_margins',
                      chance_constraint_scope='Local linearized object/wall and object/table Gaussian proxies plus future input Gaussian proxies; no calibrated collision guarantee',
                      joint_backend_build_s=policy.backend_build_s,joint_backend_template_build_s=policy.backend_template_build_s,
                      uncertainty_prediction_scope='Markov first-horizon empirical joint-process approximation with candidate speed scaling; not the frozen full-horizon table')
        report['comparison_mode']=comparison_mode
        if comparison_mode!='joint':
            report.update(belief_model='Shared-model '+comparison_mode+' ablation; common current mean estimator',
                covariance_coupled_inside_solve=False,feedback_gains_optimized=False,
                future_camera_updates_assumed=comparison_mode=='frozen_gaussian',
                constraint_mode='deterministic' if comparison_mode=='deterministic' else 'frozen_directional_gaussian_state_and_input_margins')
            if comparison_mode=='deterministic':
                report['chance_constraint_scope']='No Gaussian backoffs; deterministic mean constraints with common current estimator'
                report['future_input_risk_budget']=None
                report['uncertainty_prediction_scope']='Predictive covariance zeroed for deterministic ablation; current estimator remains active'
        (output/'joint_policy.json').write_text(json.dumps(policy.joint_records,indent=2)+'\n')
        (output/'joint_directional_config.json').write_text(json.dumps(joint_directional_settings,indent=2)+'\n')
    if grasp_controller and policy.grasp_filter is not None and policy.grasp_filter.noise_adaptation_enabled:
        report['measurement_noise_adaptation']={
            'method':'synchronized independent-camera difference; shared variance scale',
            'settings':policy.predictor_settings['measurement_noise_adaptation'],
            'held_final_variance_scale':policy.grasp_filter.measurement_noise_scale,
            'free_final_variance_scale':policy.free_filter.measurement_noise_scale,
            'paired_capture_updates':len(policy.grasp_filter.noise_adaptation_records),
            'shared_prediction_model_supports_current_scale':controller=='belief-grasp-joint-directional',
            'future_joint_predictions_use_current_scale':controller=='belief-grasp-joint-directional' and joint_directional_settings.get('comparison_mode','joint')!='deterministic'}
        (output/'noise_adaptation.json').write_text(json.dumps({
            'grasp':policy.grasp_filter.noise_adaptation_records,
            'world_cv':policy.free_filter.noise_adaptation_records},indent=2)+'\n')
    if controller=="belief-grasp-author-of":
        report["belief_model"]="Published output-feedback planner adapted to Franka; shared project current estimator/pause/release continuation"
        report["chance_constraint_scope"]="Author expected object/wall and object/table violation penalties; shared deterministic joint/hand/ceiling constraints"
        report["future_camera_updates_assumed"]=True
        report["reference_future_delay_model"]="Instantaneous geometrically available future measurements; current delayed data uses shared timestamp replay; hidden faults are not predicted"
        report["reference_process_model"]="Independent repetitions of frozen first-horizon tool-error covariance mapped to joint space; not the original full horizon table"
        report["reference_backend_build_s"]=policy.backend_build_s
        report["reference_backend_template_build_s"]=policy.backend_template_build_s
        report["horizon_risk_budget_applied"]=False
        report["constraint_mode"]="author_expected_violation_penalties"
        report["reference_adaptation"]=True
        report["reference_variance_transcription"]=reference_settings.get('variance_slacks','eliminated')
        (output/"author_optimizer.json").write_text(json.dumps(policy.author_records,indent=2)+"\n")
        (output/"reference_config.json").write_text(json.dumps(reference_settings,indent=2)+"\n")
    if controller in ["belief-grasp-feasible","belief-grasp-feasible-solver"]:
        report["controller_termination_reason"]=policy.termination_reason
        report["raw_solver_failures"]=sum(r.get("raw_solver_failures",0) for r in policy.records)
        report["recovery_updates"]=sum(r["mode"] not in ["none","observation_hold"] for r in policy.recovery_records)
        report["release_blocked_updates"]=sum(r.get("release_blocked",False) for r in policy.recovery_records)
        report["arm_collision_envelope"]=bool(feasibility_settings["arm_envelope"])
        report["kinematic_guard_is_safety_certificate"]=False
        (output/"recovery.json").write_text(json.dumps(policy.recovery_records,indent=2)+"\n")
        (output/"feasibility_config.json").write_text(json.dumps(feasibility_settings,indent=2)+"\n")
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
    if recorder is not None:
        from perception_mpc.analysis.whole_arm_clearance import analyze
        clearance = analyze(output/'recording', output/'clearance')
        report['whole_arm_clearance'] = {'summary': 'clearance/summary.json',
            'minimum_distance_m': clearance['minimum']['distance_m'],
            'evaluated_after_execution': True}
    (output/"result.json").write_text(json.dumps(report,indent=2)+"\n")
    (output/"task_config.json").write_text(json.dumps(task,indent=2)+"\n")
    (output/"scene_config.json").write_text(json.dumps(config,indent=2)+"\n")
    from perception_mpc.analysis.episode_score import score_episode
    (output/'episode_score.json').write_text(json.dumps(score_episode(output),indent=2)+'\n')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--viewer",action="store_true")
    p.add_argument('--record',action='store_true',help='Save evaluator-only full-state replay and observation provenance; render separately')
    p.add_argument('--deadline-config',type=Path,help='Opt into asynchronous wall-paced deadline execution')
    p.add_argument("--task",type=Path,default=CONFIG_DIR/"task_config.json")
    p.add_argument("--controller",choices=["scripted","nmpc","visual-nmpc","belief-fixed","belief-adaptive","belief-predictive","belief-paused","belief-joint","belief-joint-frozen","belief-grasp-fixed","belief-grasp-calibrated","belief-grasp-directional","belief-grasp-feasible","belief-grasp-feasible-solver","belief-grasp-author-of","belief-grasp-joint-directional"],default="belief-paused",
                   help="Controller to run (default: %(default)s); belief-adaptive retains the unpaused research baseline")
    p.add_argument("--uncertain",action="store_true",help="Apply the same noisy-sensing/disturbed scenario to any controller")
    p.add_argument("--sensor-seed",type=int,default=7)
    p.add_argument("--nmpc-config",type=Path,default=CONFIG_DIR/"nmpc_config.json")
    p.add_argument('--joint-directional-config',type=Path,default=CONFIG_DIR/'joint_directional_config.json')
    p.add_argument("--grasp-seed",type=int,help="Evaluator-only hidden grasp draw from the declared prior")
    p.add_argument("--output",type=Path)
    args=p.parse_args()
    name="nominal_transport" if args.controller=="scripted" else args.controller+"_transport"
    if args.uncertain:
        name+="_uncertain"
    output=args.output or ROOT/"outputs/runs"/name
    uncertainty=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text()) if args.uncertain else None
    offset=None
    if args.grasp_seed is not None:
        prior=json.loads((CONFIG_DIR/"grasp_prediction_config.json").read_text())["grasp_prior_std_m"]
        offset=np.random.default_rng(args.grasp_seed).normal(0,prior,3)
    result=run(json.loads(args.task.read_text()),output,args.viewer,args.controller,json.loads(args.nmpc_config.read_text()),uncertainty,args.sensor_seed,
               grasp_offset_hand_m=offset,joint_directional_settings=json.loads(args.joint_directional_config.read_text()) if args.controller=='belief-grasp-joint-directional' else None,record=args.record,
               deadline_settings=json.loads(args.deadline_config.read_text()) if args.deadline_config else None)
    print(json.dumps(result,indent=2))
    raise SystemExit(0 if result["success"] else 1)


if __name__ == "__main__":
    main()
