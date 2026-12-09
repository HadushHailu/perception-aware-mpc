"""Prepare and inspect the calibration fixture; never runs MPC or study episodes.

The engineering check holds one reset pose for one simulated second. Separate
sensor-wiring checks replay twelve seconds of capture timestamps at that frozen
pose. They do not estimate calibration or execute a manipulation trajectory.
"""
import argparse
import copy
from dataclasses import asdict
import gzip
import json
import os
from pathlib import Path

import mujoco
import numpy as np

from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator
from perception_mpc.paths import CONFIG_DIR, ROOT
from perception_mpc.provenance import source_hashes
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.simulation.passage_scene import passage_scene, passage_task
from perception_mpc.simulation.recording import json_value, sha256
from perception_mpc.simulation.simulation_sensors import SimulationSensors


PUBLIC_SENSOR_KEYS = (
    "cameras", "position_std_m", "rotation_std_rad", "distance_reference_m",
    "distance_weight", "speed_weight", "edge_weight", "acceleration_std_m_s2",
    "angular_acceleration_std_rad_s2", "adaptation_rate", "adaptation_scale_bounds",
    "camera_delay_s",
)
PUBLIC_PREDICTOR_KEYS = (
    "grasp_prior_std_m", "offset_diffusion_m_sqrt_s", "cv_acceleration_psd_m2_s3",
    "cv_velocity_prior_std_m_s", "encoder_position_std_m", "future_motion_std_m",
    "localization_tolerance_m", "replay_lag_s",
)


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, default=json_value, allow_nan=False) + "\n")


def effective_setup(study, root=ROOT):
    """Resolve explicit conditions without the historical combined/delay alias."""
    load = lambda name: json.loads((root / "configs" / name).read_text())
    if [c["id"] for c in study["conditions"]] != ["S0", "S1", "S2"]:
        raise ValueError("Expected the declared S0/S1/S2 setup")
    fixed = study["proposed_fixed_settings"]
    if fixed["external_force_std_n"] != 0:
        raise ValueError("This setup excludes external force disturbances")
    passage = load("passage_study_config.json")
    scene = passage_scene(load("scene_config.json"), fixed["passage_width_m"], passage)
    task = passage_task(load("task_config.json"), passage)
    task.update(name="covariance_calibration_setup_v1", control_period=fixed["control_period_s"],
                timeout_seconds=fixed["task_timeout_s"], placement_tolerance_xy_m=fixed["placement_xy_tolerance_m"])
    control = load("nmpc_config.json")
    control["horizon_steps"] = fixed["horizon_steps"]
    joint = load("joint_directional_config.json")
    joint.update(max_iterations=fixed["optimizer_max_iterations"], max_cpu_time_s=fixed["optimizer_max_cpu_s"])
    risk = load("belief_mpc_config.json")
    risk["horizon_risk_budget"] = fixed["nominal_risk_allocation_parameter"]
    pause = load("dropout_pause_config.json")
    pause["reacquisition_frames"] = fixed["reacquisition_frames"]
    predictor_source = load("grasp_prediction_config.json")
    predictor = {key: copy.deepcopy(predictor_source[key]) for key in PUBLIC_PREDICTOR_KEYS}
    predictor["camera_delay_s"] = 0.
    pipelines = {}
    for pipeline in study["pipelines"]:
        if pipeline["mode"] not in ("deterministic", "frozen_gaussian"):
            raise ValueError("Joint belief optimization is outside this setup")
        candidate = copy.deepcopy(predictor)
        candidate["measurement_noise_adaptation"] = dict(
            enabled=pipeline["adaptive_measurement_noise"], rate=fixed["adaptation_rate"],
            variance_scale_bounds=fixed["adaptation_variance_scale_bounds"])
        pipelines[pipeline["id"]] = dict(comparison_mode=pipeline["mode"], predictor=candidate)
    sensors = {}
    for condition in study["conditions"]:
        if condition["camera_delay_s"] != 0:
            raise ValueError("Camera delay requires a separate study")
        for field in ("noise_interval_s", "dropout_interval_s"):
            interval = np.asarray(condition[field], dtype=float)
            if interval.shape != (2,) or not np.isfinite(interval).all() or not 0 <= interval[0] <= interval[1] <= 12:
                raise ValueError("Invalid sensing interval for the twelve-second wiring check")
        multiplier = float(condition["noise_std_multiplier"])
        if not np.isfinite(multiplier) or multiplier < 1:
            raise ValueError("Invalid noise standard-deviation multiplier")
        settings = load("uncertainty_config.json")
        settings.update(camera_delay_s=0., process_force_std_n=0.,
                        degradation_interval_s=condition["noise_interval_s"],
                        degradation_std_multiplier=multiplier,
                        dropout_interval_s=condition["dropout_interval_s"])
        sensors[condition["id"]] = settings
    nominal, noisy, outage = (sensors[name] for name in ("S0", "S1", "S2"))
    if (nominal["degradation_std_multiplier"] != 1 or nominal["dropout_interval_s"] != [0., 0.]
            or noisy["dropout_interval_s"] != [0., 0.]
            or any(noisy[key] != outage[key] for key in ("degradation_std_multiplier", "degradation_interval_s"))):
        raise ValueError("S0 must be nominal; S1/S2 must share noise and differ only by the S2 outage")
    public = {key: copy.deepcopy(sensors["S0"][key]) for key in PUBLIC_SENSOR_KEYS}
    if any({key: s[key] for key in PUBLIC_SENSOR_KEYS} != public for s in sensors.values()):
        raise ValueError("Public sensor assumptions must be identical across conditions")
    return dict(scene=scene, task=task, control=control, joint=joint, risk=risk,
                pause=pause, pipelines=pipelines, public_sensor_settings=public,
                evaluator_sensor_settings=sensors)


def sensor_wiring(model, data, effective, output, seed=1001):
    """Test exact matched draws and half-open fault boundaries at a frozen pose."""
    period = effective["task"]["control_period"]
    count = round(12. / period)
    if period <= 0 or not np.isclose(count * period, 12.):
        raise ValueError("Capture period must divide twelve seconds")
    truth = data.xpos[model.body("object").id].copy()
    times = np.round(np.arange(count) * period, 10)
    streams, summary = {}, {}
    for name, settings in effective["evaluator_sensor_settings"].items():
        sensor = SimulationSensors(model, data, effective["scene"], settings, seed)
        batches, rows = [], []
        for now in times:
            batch = sensor.observations(model, data, float(now), period)
            expected_drop = settings["dropout_interval_s"][0] <= now < settings["dropout_interval_s"][1]
            present = [o for o in batch if o is not None]
            if len(present) != (0 if expected_drop else len(settings["cameras"])):
                raise ValueError(f"{name}: unexpected camera availability at {now}s")
            if any(abs(o.capture_time_s - now) > 1e-9 for o in present):
                raise ValueError("Unexpected capture delay")
            batches.append(batch)
            rows.append(dict(arrival_time_s=float(now), joint_position=data.qpos[:7].copy(),
                             joint_velocity=data.qvel[:7].copy(),
                             camera_observations=[asdict(o) if o is not None else None for o in batch]))
        streams[name] = batches
        summary[name] = dict(capture_ticks=count, received_observations=sum(o is not None for b in batches for o in b),
                             outage_ticks=sum(all(o is None for o in b) for b in batches), delay_s=sensor.delay)
        directory = output / "sensor_wiring" / name
        directory.mkdir(parents=True)
        with gzip.open(directory / "public_observations.json.gz", "wt") as stream:
            json.dump(rows, stream, default=json_value, allow_nan=False)
        write_json(directory / "evaluator_only.json", dict(
            frozen_object_position_world=truth, frozen_plant_time_s=float(data.time),
            settings=settings, sensor_seed=seed, sensor_timestamps_are_not_robot_trajectory_time=True))
    max_error = 0.
    noisy_settings = effective["evaluator_sensor_settings"]["S1"]
    outage_settings = effective["evaluator_sensor_settings"]["S2"]
    for index, now in enumerate(times):
        for baseline, noisy in zip(streams["S0"][index], streams["S1"][index]):
            start, end = noisy_settings["degradation_interval_s"]
            multiplier = noisy_settings["degradation_std_multiplier"] if start <= now < end else 1.
            error = (noisy.world_pose()[0] - truth) - multiplier * (baseline.world_pose()[0] - truth)
            max_error = max(max_error, float(np.max(np.abs(error))))
        start, end = outage_settings["dropout_interval_s"]
        if not start <= now < end:
            for first, second in zip(streams["S1"][index], streams["S2"][index]):
                max_error = max(max_error, float(np.max(np.abs(first.position_camera - second.position_camera))))
    if max_error > 1e-12:
        raise ValueError("Matched sensor draws or declared noise multiplier disagree")
    return dict(passed=True, conditions=summary, maximum_matched_position_error_m=max_error,
                timestamps_s=[0., float(times[-1])], synthetic_streams=3,
                scope="Frozen-pose sensor wiring only; no calibration estimate or manipulation outcome")


def hold_fixture(model, data, scene, seconds=1.):
    """A stationary actuator hold; geometry checks use the existing evaluator."""
    initial = data.qpos[:7].copy()
    hand = model.body("hand").id
    site = model.site("grasp_site").id
    obj = model.body("object").id
    offset = data.xmat[hand].reshape(3, 3).T @ (data.xpos[obj] - data.site_xpos[site])
    evaluator = ClearanceEvaluator(model, [o["name"] for o in scene["obstacles"]])
    rows = evaluator.measure(data)
    initial_minimum = min(rows, key=lambda r: r["distance_m"])
    minimum = initial_minimum
    drift = slip = 0.
    steps = round(seconds / model.opt.timestep)
    for index in range(steps):
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            raise ValueError("Nonfinite fixture state")
        drift = max(drift, float(np.max(np.abs(data.qpos[:7] - initial))))
        relative = data.xmat[hand].reshape(3, 3).T @ (data.xpos[obj] - data.site_xpos[site])
        slip = max(slip, float(np.linalg.norm(relative - offset)))
        if (index + 1) % 50 == 0 or index == steps - 1:
            candidate = min(evaluator.measure(data), key=lambda r: r["distance_m"])
            if candidate["distance_m"] < minimum["distance_m"]:
                minimum = candidate
    warnings = {mujoco.mjtWarning(i).name: int(w.number) for i, w in enumerate(data.warning) if w.number}
    fixed_base = model.body_parentid[model.body("link0").id] == 0 and model.body_jntnum[model.body("link0").id] == 0
    weld_active = bool(data.eq_active[model.equality("transport_grasp").id])
    passed = fixed_base and weld_active and not warnings and drift <= .05 and slip <= .005 and minimum["distance_m"] >= .001
    return dict(passed=bool(passed), simulated_seconds=float(data.time), fixed_base=bool(fixed_base),
                grasp_weld_active=weld_active, maximum_arm_drift_rad=drift, maximum_grasp_offset_change_m=slip,
                initial_minimum_forbidden_clearance=initial_minimum, sampled_minimum_forbidden_clearance=minimum,
                clearance_sampling_period_s=50 * model.opt.timestep, queried_geometry_pairs=len(evaluator.pairs),
                contact_exclusions=["base-table mount", "object-table support", "robot-object grasp", "self-collision", "floor and table legs"],
                warnings=warnings, scope="One stationary fixture check; no trajectory, MPC, admission or evaluation episode")


def render_setup(model, data, scene, output):
    from PIL import Image, ImageDraw, ImageFont
    width, height = scene["camera"]["width"], scene["camera"]["height"]
    views = ("overview", "top", "wrist_rgbd")
    canvas = Image.new("RGB", (width * 3, height + 60), (20, 25, 32))
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 16)
    except OSError:
        font = ImageFont.load_default()
    pixels = {}
    with mujoco.Renderer(model, height=height, width=width) as renderer:
        for index, name in enumerate(views):
            renderer.update_scene(data, camera=name)
            picture = Image.fromarray(renderer.render())
            picture.save(output / f"{name}.png")
            canvas.paste(picture, (index * width, 0))
            draw.text((index * width + 8, height + 4), name, font=font, fill="white")
        renderer.enable_segmentation_rendering()
        for name in ("overview", "wrist_rgbd"):
            renderer.update_scene(data, camera=name)
            segments = renderer.render()
            visible = (segments[:, :, 0] == model.geom("object_geom").id) & (segments[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM))
            pixels[name] = int(visible.sum())
        renderer.disable_segmentation_rendering()
        model.vis.map.znear = scene["camera"]["near"] / model.stat.extent
        model.vis.map.zfar = scene["camera"]["far"] / model.stat.extent
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera="wrist_rgbd")
        depth = renderer.render().copy()
        if not np.isfinite(depth).all() or depth.min() <= 0:
            raise ValueError("Invalid rendered wrist depth")
        np.save(output / "wrist_depth_m.npy", depth)
    draw.text((8, height + 30), "MuJoCo fixture preview | held object | synthetic pose sensing; rendered images are not estimator inputs", font=font, fill=(255, 210, 100))
    canvas.save(output / "setup_views.png")
    return dict(passed=all(count >= 50 for count in pixels.values()), object_visible_pixels=pixels,
                preview="setup_views.png", depth="wrist_depth_m.npy", renderer_backend=os.environ.get("MUJOCO_GL", "default"),
                image_based_estimation=False, scope="Rendered visibility at one held pose; sensor uses geometric FoV, not image occlusion inference")


def prepare(study_path, output, render=True):
    study_path, output = Path(study_path), Path(output)
    effective = effective_setup(json.loads(study_path.read_text()))
    output.mkdir(parents=True, exist_ok=False)
    report = dict(status="in_progress", execution_admitted=False, manipulation_episodes=0,
                  MPC_calls=0, physics_fixture_checks=0, sensor_wiring_streams=0)
    write_json(output / "report.json", report)
    try:
        public = {k: v for k, v in effective.items() if k != "evaluator_sensor_settings"}
        write_json(output / "effective_public_settings.json", public)
        write_json(output / "evaluator_sensor_settings.json", effective["evaluator_sensor_settings"])
        model, data, scene, _, _ = create_episode(effective["task"], scene_config=effective["scene"])
        report["physics_fixture_checks"] = 1
        report["physics"] = hold_fixture(model, data, scene)
        if not report["physics"]["passed"]:
            raise ValueError("Stationary fixture check failed; inspect report.json")
        report["sensors"] = sensor_wiring(model, data, effective, output)
        report["sensor_wiring_streams"] = 3
        report["rendering"] = render_setup(model, data, scene, output) if render else dict(status="not_requested", passed=None)
        if render and not report["rendering"]["passed"]:
            raise ValueError("Rendered object visibility check failed")
        mujoco.mj_saveModel(model, str(output / "model.mjb"))
        spec = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        state = np.empty(mujoco.mj_stateSize(model, spec))
        mujoco.mj_getState(model, data, state, spec)
        np.savez_compressed(output / "held_state.npz", state=state, state_spec=spec)
        assets = [str(p.relative_to(ROOT)) for p in (ROOT / "vendor/franka_emika_panda").rglob("*") if p.is_file()]
        hashes = source_hashes(assets + ["tests/test_covariance_setup.py", "requirements-franka-benchmark.txt"])
        hashes[str(study_path.resolve().relative_to(ROOT))] = sha256(study_path)
        write_json(output / "provenance.json", dict(mujoco_version=mujoco.__version__, source_sha256=hashes,
                   model_sha256=sha256(output / "model.mjb"), state_sha256=sha256(output / "held_state.npz")))
        report.update(status="setup_checks_passed", mujoco_version=mujoco.__version__,
                      scope="Stationary setup and sensor wiring only; estimator baselines and full closed-loop completion remain unvalidated")
    except Exception as error:
        report.update(status="setup_check_failed", error=f"{type(error).__name__}: {error}")
        write_json(output / "report.json", report)
        raise
    write_json(output / "report.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", type=Path, default=CONFIG_DIR / "covariance_calibration_study_v1.json")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--skip-render", action="store_true", help="Check physics/sensor wiring without an OpenGL context")
    args = parser.parse_args()
    if not args.skip_render:
        os.environ.setdefault("MUJOCO_GL", "egl")
    report = prepare(args.study, args.output, render=not args.skip_render)
    print(json.dumps(report, indent=2, default=json_value))


if __name__ == "__main__":
    main()
