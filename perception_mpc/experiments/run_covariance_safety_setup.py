"""Finite retired-seed geometry, fault-overlap and margin-response validation."""
import argparse
import copy
from datetime import datetime, timezone
import json
import os
from pathlib import Path

import mujoco
import numpy as np

from perception_mpc.analysis.analyze_covariance_admission import analyze_episode
from perception_mpc.analysis.replay_calibration_setup import captured_observations
from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator
from perception_mpc.controllers.joint_directional_mpc import JointDirectionalNMPC
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.run_covariance_manipulation_study import load_frozen, verify_archive
from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.experiment import create_episode, run
from perception_mpc.simulation.recording import sha256
from perception_mpc.simulation.replay import RecordedEpisode


def read(path):
    return json.loads(Path(path).read_text())


def now():
    return datetime.now(timezone.utc).isoformat()


def validate(config):
    order = [[c, p] for c in ('S0', 'S1', 'S2') for p in ('G-F', 'G-A')]
    if (config['maximum_robot_episodes'] != 6 or config['case_order'] != order
            or (config['grasp_seed'], config['sensor_seed']) != (770000002, 770000102)
            or config['retry_failed_cases'] or config['fresh_evaluation_allowed']
            or config['automatic_geometry_or_solver_search'] or not config['stop_on_nominal_failure']
            or not config['stop_before_fault_runs_if_margin_replay_fails']
            or config['margin_only_replay']['maximum_probes'] != 2
            or config['margin_only_replay']['object_forecast_covariance_scales'] != [1., 4.]):
        raise ValueError('Finite setup-validation scope changed')


def effective_settings(config, base):
    effective = copy.deepcopy(base['effective'])
    scene, task = effective['scene'], effective['task']
    task['name'] = config['study_id']
    scene['object']['position_xy'] = config['start_object_xy_m']
    task['transfer_via_xy'] = config['transfer_via_xy_m']
    task['transport_height_above_table'] = config['transport_height_above_table_m']
    scene['workspace']['object_center_max_z_m'] = scene['table']['height'] + config['object_center_ceiling_above_table_m']
    width, center = config['passage_width_m'], scene['passage']['center_x_m']
    for obstacle, sign in zip(scene['obstacles'], [-1, 1]):
        obstacle['position_xy'][0] = center + sign * (width / 2 + obstacle['size'][0] / 2)
    scene['passage']['width_m'] = width
    effective['joint']['gripper_geometry'] = config['gripper_geometry']
    for condition in ('S0', 'S1', 'S2'):
        sensor = effective['evaluator_sensor_settings'][condition]
        sensor['degradation_interval_s'] = config['noise_interval_s'] if condition != 'S0' else [0., 0.]
        sensor['degradation_std_multiplier'] = config['noise_std_multiplier'] if condition != 'S0' else 1.
        sensor['dropout_interval_s'] = config['dropout_interval_s'] if condition == 'S2' else [0., 0.]
    return effective


def footprint(data, model, scene):
    body = model.body('object').id
    position = data.xpos[body]
    extent = np.abs(data.xmat[body].reshape(3, 3)) @ (np.array(scene['object']['size']) / 2)
    gate = scene['passage']
    return dict(position_m=position.tolist(), extent_m=extent.tolist(),
        overlaps_passage=bool(position[1] + extent[1] >= gate['entry_y_m'] and position[1] - extent[1] <= gate['exit_y_m']),
        center_before_exit=bool(position[1] < gate['exit_y_m']),
        below_wall_top=bool(position[2] + extent[2] <= gate['wall_top_z_m'] + 1e-9))


def kinematic_preflight(config, effective, output):
    predictor = effective['pipelines']['G-F']['predictor']
    offset = np.random.default_rng(config['grasp_seed']).normal(0., predictor['grasp_prior_std_m'], 3)
    model, data, scene, reference, _ = create_episode(effective['task'], grasp_offset_hand_m=offset, scene_config=effective['scene'])
    evaluator = ClearanceEvaluator(model, [o['name'] for o in scene['obstacles']])
    hand, site = model.body('hand').id, model.site('grasp_site').id
    address = model.jnt_qposadr[model.joint('object_free').id]
    minimum, onset, trace = None, None, []
    for stamp in np.round(np.arange(301) * .02, 10):
        data.qpos[:7] = reference.command(float(stamp), dict(joint_position=data.qpos[:7], joint_velocity=np.zeros(7)))[0][:7]
        data.time = stamp
        mujoco.mj_forward(model, data)
        data.qpos[address:address + 3] = data.site_xpos[site] + data.xmat[hand].reshape(3, 3) @ offset
        data.qpos[address + 3:address + 7] = data.xquat[hand]
        mujoco.mj_forward(model, data)
        closest = min(evaluator.measure(data), key=lambda r: r['distance_m'])
        if minimum is None or closest['distance_m'] < minimum['distance_m']:
            minimum = closest
        trace.append(dict(time_s=float(stamp), minimum_clearance_m=closest['distance_m'], **footprint(data, model, scene)))
        if abs(stamp - config['dropout_interval_s'][0]) < 1e-9:
            onset = footprint(data, model, scene)
    passed = bool(minimum['distance_m'] >= config['nominal_minimum_clearance_m'] and onset
                  and onset['overlaps_passage'] and onset['center_before_exit'] and onset['below_wall_top'])
    result = dict(passed=passed, minimum=minimum, outage_onset=onset, samples=len(trace),
        robot_episodes=0, optimizer_calls=0, scope='Kinematic reference with retired grasp offset; not dynamic validation')
    write_json(output / 'kinematic_trace.json', trace)
    write_json(output / 'kinematic_preflight.json', result)
    return result


def prepare(config_path, output):
    config_path, output = Path(config_path), Path(output)
    config = read(config_path)
    validate(config)
    base = load_frozen(ROOT / config['base_frozen_directory'])
    prior = verify_archive(ROOT / config['completed_archive'])
    effective = effective_settings(config, base)
    output.mkdir(parents=True, exist_ok=False)
    preflight = kinematic_preflight(config, effective, output)
    extras = [str(config_path.resolve().relative_to(ROOT)), config['protocol_document'], 'tests/test_covariance_safety_setup.py']
    hashes = source_hashes(extras)
    frozen = dict(config=config, effective=effective, motion_model=base['motion_model'],
        base_frozen_sha256=sha256(ROOT / config['base_frozen_directory'] / 'frozen.json'),
        prior_archive_integrity=prior, kinematic_preflight=preflight, prepared_at_utc=now(), source_sha256=hashes)
    write_json(output / 'frozen.json', frozen)
    (output / 'frozen.sha256').write_text(sha256(output / 'frozen.json') + '\n')
    snapshot_sources(hashes, output / 'source_snapshot')
    write_json(output / 'STATUS.json', dict(status='prepared' if preflight['passed'] else 'kinematic_gate_failed', robot_episodes=0))
    return frozen


def verify(output):
    if sha256(output / 'frozen.json') != (output / 'frozen.sha256').read_text().strip():
        raise ValueError('Setup freeze checksum changed')
    frozen = read(output / 'frozen.json')
    validate(frozen['config'])
    for name, digest in frozen['source_sha256'].items():
        if sha256(ROOT / name) != digest:
            raise ValueError('Frozen setup source changed: ' + name)
    load_frozen(ROOT / frozen['config']['base_frozen_directory'])
    return frozen


def nominal_passes(row, config):
    return bool(row['strict_physical_success'] and row['optimizer_rejections'] == 0
                and row['minimum_forbidden_clearance_mm'] >= config['nominal_minimum_clearance_m'] * 1000)


def episode_diagnostics(directory, condition, effective, config):
    belief = read(directory / 'belief.json')
    active = [r for r in belief if r['held'] and r['candidate_accepted']
              and np.min(r['constraint_slack_m']['object_obstacle']) <= config['activity_slack_threshold_m']]
    episode = RecordedEpisode(directory / 'recording')
    result = read(directory / 'result.json')
    settings = effective['evaluator_sensor_settings'][condition]
    noisy_occupancy, noisy_before_entry = [], 0
    entry = next((r['time_s'] for r in result['passage']['crossings'] if r['plane'] == 'entry'), None)
    for update in episode.updates:
        stamp = update['simulation_time_s']
        if not settings['degradation_interval_s'][0] <= stamp < settings['degradation_interval_s'][1]:
            continue
        if not any(o is not None for o in update['observations']):
            continue
        index = max(0, np.searchsorted(episode.times, stamp + 1e-9, side='right') - 1)
        shape = footprint(episode.restore(int(index)), episode.model, effective['scene'])
        if shape['overlaps_passage']:
            noisy_occupancy.append(stamp)
        noisy_before_entry += int(entry is not None and stamp < entry)
    onset = None
    if condition == 'S2':
        index = max(0, np.searchsorted(episode.times, config['dropout_interval_s'][0] + 1e-9, side='right') - 1)
        onset = footprint(episode.restore(int(index)), episode.model, effective['scene'])
    return dict(active_obstacle_planning_updates=len(active), active_times_s=[r['time_s'] for r in active],
        noisy_observation_updates_before_entry=noisy_before_entry,
        noisy_observation_updates_overlapping_passage=noisy_occupancy, outage_onset=onset,
        fault_overlap_passed=bool(condition == 'S0' or (noisy_before_entry and noisy_occupancy and
            (condition != 'S2' or (onset['overlaps_passage'] and onset['center_before_exit'] and onset['below_wall_top'])))))


def margin_only_replay(directory, frozen, output):
    effective, config = frozen['effective'], frozen['config']
    beliefs = read(directory / 'belief.json')
    selected = next((r for r in beliefs if r['held'] and r['candidate_accepted'] and
        np.min(r['constraint_slack_m']['object_obstacle']) <= config['activity_slack_threshold_m']), None)
    if selected is None:
        result = dict(passed=False, optimizer_probes=0, reason='No active nominal object/obstacle update')
        write_json(output / 'margin_only_replay.json', result)
        return result
    updates = read(directory / 'recording/updates.json')
    uid = next(i for i, r in enumerate(updates) if abs(r['simulation_time_s'] - selected['time_s']) < 1e-8)
    model, _, scene, reference, _ = create_episode(effective['task'], scene_config=effective['scene'])
    pipeline = effective['pipelines']['G-F']
    policy = JointDirectionalNMPC(model, scene, reference, effective['task']['control_period'],
        copy.deepcopy(effective['control']), copy.deepcopy(effective['public_sensor_settings']),
        copy.deepcopy(effective['risk']), copy.deepcopy(pipeline['predictor']), 'calibrated', frozen['motion_model'],
        constraint_mode='directional', joint_settings={**effective['joint'], 'comparison_mode': 'frozen_gaussian'})
    for update in updates[:uid + 1]:
        policy.reference_elapsed = update['reference_time_s']
        policy.physical_phase = update['phase']
        policy.update_estimate(update['simulation_time_s'], dict(joint_position=np.array(update['joint_position']),
            joint_velocity=np.array(update['joint_velocity']), camera_observations=captured_observations(update['observations'])))
    if np.max(np.abs(policy.filter.P - updates[uid]['estimate_covariance'])) > 1e-12:
        raise ValueError('Replay posterior differs from saved posterior')
    if np.max(np.abs(policy.filter.position - updates[uid]['estimate_position'])) > 1e-12:
        raise ValueError('Replay mean differs from saved mean')
    record = read(directory / 'joint_policy.json')[updates[uid]['joint_policy_record_index']]
    guess = np.asarray(record['frozen_forecast_controls']).ravel()
    policy.build_backend()
    q0 = np.asarray(updates[uid]['joint_position'])
    parameters = np.asarray(policy.policy_parameters(q0, updates[uid]['reference_time_s'], guess)[0]).ravel()
    n, size, backend = policy.n, policy.graph['state_size'], policy.backend
    base = 63 * (n + 1) + 16 + 8 * len(scene['obstacles']) * n
    start = base + size * size * (n + 1) + 49 * n
    stop = start + 9 * n
    if len(parameters) != stop + 70 * n + 3 * n:
        raise ValueError('Frozen parameter packing changed')
    seed = np.r_[guess, np.tile((np.eye(3) * effective['risk']['tracking_feedback_gain_s_inv']).reshape(-1, order='F'), n - 1)]
    seed = np.clip(seed, backend['lower'] * backend['scale'], backend['upper'] * backend['scale'])
    probes, changed = [], []
    for factor in config['margin_only_replay']['object_forecast_covariance_scales']:
        supplied = parameters.copy()
        supplied[start:stop] *= factor
        changed.append(supplied)
        write_json(output / 'margin_only_progress.json', dict(status='probe_started', covariance_scale=factor,
            optimizer_probes_started=len(changed), completed_probes=probes))
        solution = backend['solver'](x0=seed / backend['scale'], p=supplied,
            lbx=backend['lower'], ubx=backend['upper'], lbg=-np.inf, ubg=0.)
        physical = np.asarray(solution['x']).ravel() * backend['scale']
        constraints = np.asarray(backend['constraints'](physical, supplied)).ravel()
        forecast = backend['forecast'](policy=physical, parameters=supplied)
        means = np.asarray(forecast['means'])
        positions = [policy.geometry(means[:7, k])[0] + policy.geometry(means[:7, k])[1] @ policy.grasp_filter.x for k in range(1, n + 1)]
        violation = max(0., float(constraints.max()), float(np.max(backend['lower'] - physical / backend['scale'])),
                        float(np.max(physical / backend['scale'] - backend['upper'])))
        probes.append(dict(covariance_scale=factor, solver_converged=bool(backend['solver'].stats()['success']),
            return_status=backend['solver'].stats()['return_status'], maximum_constraint_violation=violation,
            finite=bool(np.isfinite(physical).all() and np.isfinite(constraints).all()),
            policy=physical.tolist(), predicted_object_positions_m=np.asarray(positions).tolist(),
            margins_m=np.asarray(forecast['margins']).tolist()))
        write_json(output / 'margin_only_progress.json', dict(status='probe_completed',
            optimizer_probes_started=len(changed), completed_probes=probes))
    samples = [seed] + [np.array(p['policy']) for p in probes]
    objective_difference = max(abs(float(backend['objective'](x, changed[0])) - float(backend['objective'](x, changed[1]))) for x in samples)
    normal_change = float(np.max(np.abs(np.asarray(probes[0]['predicted_object_positions_m'])[:, 0] - np.asarray(probes[1]['predicted_object_positions_m'])[:, 0])))
    outside_unchanged = np.array_equal(np.r_[changed[0][:start], changed[0][stop:]], np.r_[changed[1][:start], changed[1][stop:]])
    passed = bool(all(p['solver_converged'] and p['finite'] and p['maximum_constraint_violation'] <= effective['control']['feasibility_tolerance'] for p in probes)
        and objective_difference <= 1e-12 and outside_unchanged and normal_change >= config['margin_only_replay']['minimum_predicted_normal_position_change_m'])
    result = dict(passed=passed, optimizer_probes=2, robot_episodes=0, selected_time_s=selected['time_s'],
        selected_recorded_update_id=uid, identical_other_parameters=outside_unchanged,
        maximum_objective_difference_at_shared_vectors=objective_difference,
        maximum_predicted_object_x_change_m=normal_change, probes=probes,
        scope='Synthetic constraint-margin-only intervention; mean, objective and all other forecasts fixed')
    np.savez_compressed(output / 'margin_only_inputs.npz', low_parameters=changed[0], high_parameters=changed[1],
        identical_initial_guess=seed, joint_position=q0, local_grasp_mean=policy.grasp_filter.x,
        lower_bounds=backend['lower'], upper_bounds=backend['upper'], decision_scale=backend['scale'])
    write_json(output / 'margin_only_replay.json', result)
    return result


def execute(output):
    output = Path(output)
    frozen = verify(output)
    config, effective = frozen['config'], frozen['effective']
    if not frozen['kinematic_preflight']['passed']:
        raise ValueError('Kinematic gate failed')
    if any(os.environ.get(k) != '1' for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS')):
        raise ValueError('Run with one BLAS/OpenMP thread')
    with (output / 'execution_started.json').open('x') as stream:
        json.dump(dict(started_at_utc=now(), frozen_sha256=sha256(output / 'frozen.json')), stream)
    ledger = [dict(condition=c, pipeline=p, status='not_started') for c, p in config['case_order']]
    report = dict(status='running', robot_episodes_started=0, robot_episodes_completed=0,
        maximum_robot_episodes=6, retired_seed_only=True, fresh_evaluation_allowed=False, runs=[])
    write_json(output / 'ledger.json', ledger)
    for index, case in enumerate(ledger):
        verify(output)
        condition, name = case['condition'], case['pipeline']
        if index == 2:
            try:
                intervention = margin_only_replay(output / 'episodes/S0_G-F', frozen, output)
            except Exception as error:
                report.update(status='margin_replay_integrity_or_execution_failure', error=repr(error))
                break
            if not intervention['passed']:
                report['status'] = 'margin_response_gate_failed'
                break
        case['status'] = 'started'
        report['robot_episodes_started'] += 1
        write_json(output / 'ledger.json', ledger)
        write_json(output / 'STATUS.json', {k: v for k, v in report.items() if k != 'runs'})
        print('SETUP', index + 1, '/6', condition, name, flush=True)
        pipeline = effective['pipelines'][name]
        directory = output / 'episodes' / (condition + '_' + name)
        try:
            offset = np.random.default_rng(config['grasp_seed']).normal(0., pipeline['predictor']['grasp_prior_std_m'], 3)
            run(copy.deepcopy(effective['task']), directory, controller='belief-grasp-joint-directional',
                nmpc_settings=copy.deepcopy(effective['control']),
                uncertainty_settings=copy.deepcopy(effective['evaluator_sensor_settings'][condition]),
                sensor_seed=config['sensor_seed'], risk_settings=copy.deepcopy(effective['risk']),
                pause_settings=copy.deepcopy(effective['pause']),
                joint_directional_settings={**copy.deepcopy(effective['joint']), 'comparison_mode': 'frozen_gaussian'},
                grasp_offset_hand_m=offset, grasp_prediction_settings=copy.deepcopy(pipeline['predictor']),
                motion_covariance_model=copy.deepcopy(frozen['motion_model']), scene_config=copy.deepcopy(effective['scene']), record=True)
            row = analyze_episode(directory, condition, name, effective, config['sensor_seed'], config['activity_slack_threshold_m'])
            row['setup_diagnostics'] = episode_diagnostics(directory, condition, effective, config)
            row['nominal_gate_passed'] = nominal_passes(row, config) if condition == 'S0' else None
            write_json(directory / 'setup_analysis.json', row)
            report['runs'].append(row)
            report['robot_episodes_completed'] += 1
            case.update(status='completed', summary_sha256=sha256(directory / 'setup_analysis.json'))
            print('DONE', condition, name, 'strict=', row['strict_physical_success'], 'clearance_mm=', row['minimum_forbidden_clearance_mm'],
                  'active_updates=', row['setup_diagnostics']['active_obstacle_planning_updates'], flush=True)
            write_json(output / 'ledger.json', ledger)
            write_json(output / 'report.json', report)
            if condition == 'S0' and not row['nominal_gate_passed']:
                report['status'] = 'nominal_gate_failed'
                break
            if row['optimizer_rejections']:
                report['status'] = 'numerical_gate_failed'
                break
        except Exception as error:
            case.update(status='integrity_or_execution_failure', error=repr(error))
            report.update(status='integrity_or_execution_failure', error=repr(error))
            write_json(output / 'ledger.json', ledger)
            break
    else:
        ready = all(r['setup_diagnostics']['fault_overlap_passed'] and
            r['setup_diagnostics']['active_obstacle_planning_updates'] >= config['minimum_active_obstacle_planning_updates'] for r in report['runs'])
        report['status'] = 'setup_validation_passed' if ready else 'fault_overlap_or_activity_gate_failed'
    report.update(finished_at_utc=now(), source_integrity_verified=bool(verify(output)),
        prior_archive_integrity=verify_archive(ROOT / config['completed_archive']), additional_evaluation_episodes=0)
    write_json(output / 'report.json', report)
    write_json(output / 'STATUS.json', {k: v for k, v in report.items() if k != 'runs'})
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['prepare', 'run'])
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/covariance_safety_setup_v1.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.config, args.output) if args.action == 'prepare' else execute(args.output)
    print(json.dumps(result.get('kinematic_preflight', {k: v for k, v in result.items() if k != 'runs'}), indent=2))
    if args.action == 'run' and result['status'] != 'setup_validation_passed':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
