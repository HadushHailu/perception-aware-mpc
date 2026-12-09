"""One-shot wider-passage payload validation; no solver or geometry search."""
import argparse
import copy
import itertools
import json
import os
from pathlib import Path

import mujoco
import numpy as np

from perception_mpc.controllers.gripper_geometry import make_gripper_geometry
from perception_mpc.experiments import run_covariance_safety_setup as first
from perception_mpc.experiments.run_covariance_safety_setup_v2 import bind_adapter
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.run_covariance_manipulation_study import load_frozen, verify_archive
from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.recording import sha256


def validate(config):
    if (config['maximum_robot_episodes'] != 3
            or config['case_order'] != [['S0', 'G-F'], ['S2', 'G-F'], ['S2', 'G-A']]
            or (config['grasp_seed'], config['sensor_seed']) != (770000002, 770000102)
            or config['passage_width_m'] != .22 or config['object_size_m'] != [.14, .05, .06]
            or config['retry_failed_cases'] or config['automatic_geometry_or_solver_search']
            or config['fresh_evaluation_allowed'] or not config['stop_on_any_numerical_or_nominal_failure']
            or config['margin_only_replay']['maximum_probes'] != 2
            or config['margin_only_replay']['object_forecast_covariance_scales'] != [1., 4.]):
        raise ValueError('Bounded payload setup scope changed')


def effective_settings(config, base):
    effective = first.effective_settings(config, base)
    effective['scene']['object']['size'] = config['object_size_m']
    effective['scene']['target']['size_xy'] = config['target_size_xy_m']
    effective['joint']['geometry_acceptance_adapter'] = 'consistent_frozen_gripper_planes_v2'
    return effective


def preflight(config, effective, output):
    offset = np.random.default_rng(config['grasp_seed']).normal(
        0., effective['pipelines']['G-F']['predictor']['grasp_prior_std_m'], 3)
    model, data, scene, reference, _ = first.create_episode(effective['task'],
        grasp_offset_hand_m=offset, scene_config=effective['scene'])
    evaluator = first.ClearanceEvaluator(model, [o['name'] for o in scene['obstacles']])
    envelope, metadata = make_gripper_geometry(model)
    hand, site = model.body('hand').id, model.site('grasp_site').id
    address = model.jnt_qposadr[model.joint('object_free').id]
    weld = model.equality('transport_grasp').id
    minimum, gripper_min, onset, released_pose = None, None, None, None
    trace = []
    # No integration or solver: reference geometry through retreat and settle.
    for stamp in np.round(np.arange(701) * .02, 10):
        data.qpos[:7] = reference.command(float(stamp), dict(
            joint_position=data.qpos[:7], joint_velocity=np.zeros(7)))[0][:7]
        data.time = stamp
        mujoco.mj_forward(model, data)
        if stamp <= 9.:
            data.qpos[address:address + 3] = data.site_xpos[site] + data.xmat[hand].reshape(3, 3) @ offset
            data.qpos[address + 3:address + 7] = data.xquat[hand]
            released_pose = data.qpos[address:address + 7].copy()
        else:
            data.qpos[address:address + 7] = released_pose
            data.eq_active[weld] = 0
        mujoco.mj_forward(model, data)
        rows = evaluator.measure(data)
        closest = min(rows, key=lambda r: r['distance_m'])
        gripper = min((r for r in rows if r['group'] == 'gripper' and r['environment'] == 'obstacle'),
                      key=lambda r: r['distance_m'])
        if minimum is None or closest['distance_m'] < minimum['distance_m']:
            minimum = closest
        if gripper_min is None or gripper['distance_m'] < gripper_min['distance_m']:
            gripper_min = gripper
        shape = first.footprint(data, model, scene)
        trace.append(dict(time_s=float(stamp), minimum_clearance_m=closest['distance_m'],
                          gripper_wall_clearance_m=gripper['distance_m'], **shape))
        if abs(stamp - config['dropout_interval_s'][0]) < 1e-9:
            vertices = np.asarray(envelope(data.qpos[:7]))
            xmin, xmax = shape['position_m'][0] - shape['extent_m'][0], shape['position_m'][0] + shape['extent_m'][0]
            onset = dict(**shape, payload_protrusion_beyond_gripper_x_m=[
                float(vertices[0].min() - xmin), float(xmax - vertices[0].max())])
    # Inspect full endpoint travel at outage onset using native collision meshes.
    # Prismatic range endpoints bound opening geometry; this is not a grasp test.
    sample = trace[int(round(config['dropout_interval_s'][0] / .02))]
    data.qpos[:7] = reference.command(config['dropout_interval_s'][0], dict(
        joint_position=data.qpos[:7], joint_velocity=np.zeros(7)))[0][:7]
    data.time = config['dropout_interval_s'][0]
    endpoint_min = float('inf')
    for endpoints in itertools.product([0, 1], repeat=2):
        for j, endpoint in zip([model.joint('finger_joint1').id, model.joint('finger_joint2').id], endpoints):
            data.qpos[model.jnt_qposadr[j]] = model.jnt_range[j, endpoint]
        mujoco.mj_forward(model, data)
        endpoint_min = min(endpoint_min, min(r['distance_m'] for r in evaluator.measure(data)
            if r['group'] == 'gripper' and r['environment'] == 'obstacle'))
    passed = bool(minimum['distance_m'] >= config['nominal_minimum_clearance_m']
        and gripper_min['distance_m'] >= config['minimum_reference_gripper_wall_clearance_m']
        and endpoint_min >= config['minimum_reference_gripper_wall_clearance_m']
        and onset['overlaps_passage'] and onset['center_before_exit'] and onset['below_wall_top']
        and min(onset['payload_protrusion_beyond_gripper_x_m']) >= .01)
    result = dict(passed=passed, samples=len(trace), minimum=minimum,
        minimum_gripper_wall=gripper_min, finger_endpoint_minimum_at_outage_m=endpoint_min,
        outage_onset=onset, gripper_envelope_vertices=metadata['vertex_count'],
        grasp_dimension_m=scene['object']['size'][1],
        object_planning_sphere_radius_m=float(np.linalg.norm(scene['object']['size']) / 2),
        robot_episodes=0, optimizer_calls=0,
        scope='Reference geometry only; ideal held object until release then static; no dynamics or grasp validation')
    write_json(output / 'kinematic_trace.json', trace)
    write_json(output / 'kinematic_preflight.json', result)
    return result


def prepare(config_path, output):
    config_path, output = Path(config_path), Path(output)
    config = first.read(config_path)
    validate(config)
    base = load_frozen(ROOT / config['base_frozen_directory'])
    effective = effective_settings(config, base)
    previous = {}
    for name in config['previous_setup_directories']:
        path = ROOT / name
        previous[name] = dict(frozen_sha256=sha256(path / 'frozen.json'), report_sha256=sha256(path / 'report.json'))
    output.mkdir(parents=True, exist_ok=False)
    geometry = preflight(config, effective, output)
    hashes = source_hashes([str(config_path.resolve().relative_to(ROOT)), config['protocol_document'],
        'tests/test_covariance_payload_setup.py', 'tests/test_consistent_envelope.py',
        'tests/fixtures/covariance_gripper_acceptance_v1.json'])
    frozen = dict(config=config, effective=effective, motion_model=base['motion_model'],
        kinematic_preflight=geometry, previous_receipts=previous,
        base_frozen_sha256=sha256(ROOT / config['base_frozen_directory'] / 'frozen.json'),
        prior_archive_integrity=verify_archive(ROOT / config['completed_archive']),
        prepared_at_utc=first.now(), source_sha256=hashes)
    write_json(output / 'frozen.json', frozen)
    (output / 'frozen.sha256').write_text(sha256(output / 'frozen.json') + '\n')
    snapshot_sources(hashes, output / 'source_snapshot')
    write_json(output / 'STATUS.json', dict(status='prepared' if geometry['passed'] else 'kinematic_gate_failed', robot_episodes_started=0))
    return frozen


def verify(output):
    if sha256(output / 'frozen.json') != (output / 'frozen.sha256').read_text().strip():
        raise ValueError('Payload setup checksum changed')
    frozen = first.read(output / 'frozen.json')
    validate(frozen['config'])
    for name, digest in frozen['source_sha256'].items():
        if sha256(ROOT / name) != digest:
            raise ValueError('Payload setup source changed: ' + name)
    for name, receipt in frozen['previous_receipts'].items():
        for filename in ['frozen', 'report']:
            if sha256(ROOT / name / (filename + '.json')) != receipt[filename + '_sha256']:
                raise ValueError('Retained earlier setup changed')
    load_frozen(ROOT / frozen['config']['base_frozen_directory'])
    return frozen


def nominal_passes(row, config):
    hand = row['constraint_activity']['hand_obstacle']
    return bool(first.nominal_passes(row, config)
        and row['setup_diagnostics']['active_obstacle_planning_updates'] >= config['minimum_active_obstacle_planning_updates']
        and hand['minimum_m'] is not None and hand['minimum_m'] > config['activity_slack_threshold_m'])


def execute(output):
    output = Path(output)
    frozen = verify(output)
    config, effective = frozen['config'], frozen['effective']
    if not frozen['kinematic_preflight']['passed']:
        raise ValueError('Kinematic gate failed')
    if any(os.environ.get(k) != '1' for k in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS']):
        raise ValueError('Use one BLAS/OpenMP thread')
    with (output / 'execution_started.json').open('x') as stream:
        json.dump(dict(started_at_utc=first.now(), frozen_sha256=sha256(output / 'frozen.json')), stream)
    ledger = [dict(condition=c, pipeline=p, status='not_started') for c, p in config['case_order']]
    report = dict(status='running', robot_episodes_started=0, robot_episodes_completed=0,
        maximum_robot_episodes=3, optimizer_probe_limit=2, fresh_evaluation_allowed=False, runs=[])
    write_json(output / 'ledger.json', ledger)
    with bind_adapter():
        for index, case in enumerate(ledger):
            verify(output)
            condition, name = case['condition'], case['pipeline']
            try:
                if index == 1:
                    probe = first.margin_only_replay(output / 'episodes/S0_G-F', frozen, output)
                    if not probe['passed']:
                        report['status'] = 'margin_response_gate_failed'
                        break
                case['status'] = 'started'
                report['robot_episodes_started'] += 1
                write_json(output / 'ledger.json', ledger)
                write_json(output / 'STATUS.json', {k: v for k, v in report.items() if k != 'runs'})
                print('PAYLOAD SETUP', index + 1, '/3', condition, name, flush=True)
                pipeline = effective['pipelines'][name]
                directory = output / 'episodes' / (condition + '_' + name)
                directory.mkdir(parents=True, exist_ok=False)
                adapter = 'perception_mpc/controllers/consistent_envelope_mpc.py'
                write_json(directory / 'controller_adapter.json', dict(class_name='ConsistentEnvelopeNMPC',
                    source=adapter, sha256=sha256(ROOT / adapter), binding='Scoped injection, restored on exit'))
                offset = np.random.default_rng(config['grasp_seed']).normal(0., pipeline['predictor']['grasp_prior_std_m'], 3)
                first.run(copy.deepcopy(effective['task']), directory, controller='belief-grasp-joint-directional',
                    nmpc_settings=copy.deepcopy(effective['control']),
                    uncertainty_settings=copy.deepcopy(effective['evaluator_sensor_settings'][condition]),
                    sensor_seed=config['sensor_seed'], risk_settings=copy.deepcopy(effective['risk']),
                    pause_settings=copy.deepcopy(effective['pause']),
                    joint_directional_settings={**copy.deepcopy(effective['joint']), 'comparison_mode': 'frozen_gaussian'},
                    grasp_offset_hand_m=offset, grasp_prediction_settings=copy.deepcopy(pipeline['predictor']),
                    motion_covariance_model=copy.deepcopy(frozen['motion_model']),
                    scene_config=copy.deepcopy(effective['scene']), record=True)
                row = first.analyze_episode(directory, condition, name, effective, config['sensor_seed'], config['activity_slack_threshold_m'])
                row['setup_diagnostics'] = first.episode_diagnostics(directory, condition, effective, config)
                row['nominal_gate_passed'] = nominal_passes(row, config) if condition == 'S0' else None
                write_json(directory / 'setup_analysis.json', row)
                report['runs'].append(row)
                report['robot_episodes_completed'] += 1
                case.update(status='completed', summary_sha256=sha256(directory / 'setup_analysis.json'))
                print('DONE', condition, name, 'nominal_gate=', row['nominal_gate_passed'],
                    'clearance_mm=', row['minimum_forbidden_clearance_mm'], 'rejections=', row['optimizer_rejections'], flush=True)
                write_json(output / 'ledger.json', ledger)
                write_json(output / 'report.json', report)
                if row['optimizer_rejections'] or (condition == 'S0' and not row['nominal_gate_passed']):
                    report['status'] = 'numerical_or_nominal_gate_failed'
                    break
                if condition != 'S0' and not row['setup_diagnostics']['fault_overlap_passed']:
                    report['status'] = 'fault_overlap_gate_failed'
                    break
            except Exception as error:
                if case['status'] == 'started':
                    case.update(status='integrity_or_execution_failure', error=repr(error))
                report.update(status='integrity_or_execution_failure', error=repr(error))
                break
        else:
            ready = all(r['setup_diagnostics']['active_obstacle_planning_updates'] >= config['minimum_active_obstacle_planning_updates']
                for r in report['runs'])
            report['status'] = 'setup_validation_passed' if ready else 'object_activity_gate_failed'
    report.update(finished_at_utc=first.now(), source_integrity_verified=bool(verify(output)),
        prior_archive_integrity=verify_archive(ROOT / config['completed_archive']), additional_fresh_evaluation_episodes=0)
    write_json(output / 'ledger.json', ledger)
    write_json(output / 'report.json', report)
    write_json(output / 'STATUS.json', {k: v for k, v in report.items() if k != 'runs'})
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['prepare', 'run'])
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/covariance_payload_setup_v3.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.config, args.output) if args.action == 'prepare' else execute(args.output)
    print(json.dumps(result.get('kinematic_preflight', {k: v for k, v in result.items() if k != 'runs'}), indent=2))
    if args.action == 'run' and result['status'] != 'setup_validation_passed':
        raise SystemExit(1)
