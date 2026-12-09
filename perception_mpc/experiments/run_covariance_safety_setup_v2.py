"""Four-case, one-shot continuation after a retained geometry-certificate failure."""
import argparse
from contextlib import contextmanager
import copy
import json
import os
from pathlib import Path
from unittest.mock import patch

import numpy as np

from perception_mpc.controllers.consistent_envelope_mpc import ConsistentEnvelopeNMPC
from perception_mpc.experiments import run_covariance_safety_setup as first
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.run_covariance_manipulation_study import load_frozen, verify_archive
from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.recording import sha256


@contextmanager
def bind_adapter():
    # The legacy simulator imports its policy class at episode construction.
    # Bind only within this explicit new experiment; restore both names on exit.
    with patch('perception_mpc.controllers.joint_directional_mpc.JointDirectionalNMPC', ConsistentEnvelopeNMPC), \
         patch.object(first, 'JointDirectionalNMPC', ConsistentEnvelopeNMPC):
        yield


def validate(config):
    if (config['maximum_robot_episodes'] != 4 or config['case_order'] != [[c, p] for c in ['S0', 'S2'] for p in ['G-F', 'G-A']]
            or (config['grasp_seed'], config['sensor_seed']) != (770000002, 770000102)
            or config['retry_failed_cases'] or config['automatic_geometry_or_solver_search']
            or config['fresh_evaluation_allowed'] or not config['stop_on_any_numerical_or_nominal_failure']
            or config['margin_only_replay']['maximum_probes'] != 2):
        raise ValueError('Four-case continuation scope changed')


def prepare(config_path, output):
    config_path, output = Path(config_path), Path(output)
    config = first.read(config_path)
    validate(config)
    previous = ROOT / config['previous_setup_directory']
    first.verify(previous)
    prior_report = first.read(previous / 'report.json')
    if prior_report['status'] != 'nominal_gate_failed' or prior_report['robot_episodes_started'] != 1:
        raise ValueError('Requires exactly the retained one-episode version-1 failure')
    base = load_frozen(ROOT / config['base_frozen_directory'])
    effective = first.effective_settings(config, base)
    effective['joint']['geometry_acceptance_adapter'] = 'consistent_frozen_gripper_planes_v2'
    output.mkdir(parents=True, exist_ok=False)
    preflight = first.kinematic_preflight(config, effective, output)
    extras = [str(config_path.resolve().relative_to(ROOT)), config['protocol_document'],
              'tests/test_consistent_envelope.py', 'tests/test_covariance_safety_setup.py',
              'tests/test_covariance_safety_setup_v2.py',
              'tests/fixtures/covariance_gripper_acceptance_v1.json']
    hashes = source_hashes(extras)
    frozen = dict(config=config, effective=effective, motion_model=base['motion_model'], kinematic_preflight=preflight,
        previous_report_sha256=sha256(previous / 'report.json'), previous_frozen_sha256=sha256(previous / 'frozen.json'),
        previous_robot_episodes=1, prepared_at_utc=first.now(), source_sha256=hashes,
        prior_archive_integrity=verify_archive(ROOT / config['completed_archive']))
    write_json(output / 'frozen.json', frozen)
    (output / 'frozen.sha256').write_text(sha256(output / 'frozen.json') + '\n')
    snapshot_sources(hashes, output / 'source_snapshot')
    write_json(output / 'STATUS.json', dict(status='prepared' if preflight['passed'] else 'kinematic_gate_failed', robot_episodes_started=0))
    return frozen


def verify(output):
    if sha256(output / 'frozen.json') != (output / 'frozen.sha256').read_text().strip():
        raise ValueError('Version-2 freeze checksum changed')
    frozen = first.read(output / 'frozen.json')
    validate(frozen['config'])
    for name, digest in frozen['source_sha256'].items():
        if sha256(ROOT / name) != digest:
            raise ValueError('Version-2 source changed: ' + name)
    previous = ROOT / frozen['config']['previous_setup_directory']
    first.verify(previous)
    if sha256(previous / 'report.json') != frozen['previous_report_sha256']:
        raise ValueError('Retained failed run changed')
    load_frozen(ROOT / frozen['config']['base_frozen_directory'])
    return frozen


def execute(output):
    output = Path(output)
    frozen = verify(output)
    config, effective = frozen['config'], frozen['effective']
    if not frozen['kinematic_preflight']['passed']:
        raise ValueError('Kinematic preflight failed')
    if any(os.environ.get(k) != '1' for k in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS']):
        raise ValueError('Use one BLAS/OpenMP thread')
    with (output / 'execution_started.json').open('x') as stream:
        json.dump(dict(started_at_utc=first.now(), frozen_sha256=sha256(output / 'frozen.json')), stream)
    ledger = [dict(condition=c, pipeline=p, status='not_started') for c, p in config['case_order']]
    report = dict(status='running', robot_episodes_started=0, robot_episodes_completed=0,
        maximum_robot_episodes=4, previous_failed_robot_episodes=1, maximum_combined_robot_episodes=5,
        fresh_evaluation_allowed=False, runs=[])
    write_json(output / 'ledger.json', ledger)
    with bind_adapter():
        for index, case in enumerate(ledger):
            verify(output)
            condition, name = case['condition'], case['pipeline']
            try:
                if index == 2:
                    intervention = first.margin_only_replay(output / 'episodes/S0_G-F', frozen, output)
                    if not intervention['passed']:
                        report['status'] = 'margin_response_gate_failed'
                        break
                case['status'] = 'started'
                report['robot_episodes_started'] += 1
                write_json(output / 'ledger.json', ledger)
                write_json(output / 'STATUS.json', {k: v for k, v in report.items() if k != 'runs'})
                print('SETUP V2', index + 1, '/4', condition, name, flush=True)
                pipeline = effective['pipelines'][name]
                directory = output / 'episodes' / (condition + '_' + name)
                directory.mkdir(parents=True, exist_ok=False)
                write_json(directory / 'controller_adapter.json', dict(class_name='ConsistentEnvelopeNMPC',
                    source=config['controller_adapter'], sha256=sha256(ROOT / config['controller_adapter']),
                    binding='Scoped policy-class injection; restored after execution'))
                offset = np.random.default_rng(config['grasp_seed']).normal(0., pipeline['predictor']['grasp_prior_std_m'], 3)
                first.run(copy.deepcopy(effective['task']), directory, controller='belief-grasp-joint-directional',
                    nmpc_settings=copy.deepcopy(effective['control']), uncertainty_settings=copy.deepcopy(effective['evaluator_sensor_settings'][condition]),
                    sensor_seed=config['sensor_seed'], risk_settings=copy.deepcopy(effective['risk']), pause_settings=copy.deepcopy(effective['pause']),
                    joint_directional_settings={**copy.deepcopy(effective['joint']), 'comparison_mode': 'frozen_gaussian'},
                    grasp_offset_hand_m=offset, grasp_prediction_settings=copy.deepcopy(pipeline['predictor']),
                    motion_covariance_model=copy.deepcopy(frozen['motion_model']), scene_config=copy.deepcopy(effective['scene']), record=True)
                row = first.analyze_episode(directory, condition, name, effective, config['sensor_seed'], config['activity_slack_threshold_m'])
                row['setup_diagnostics'] = first.episode_diagnostics(directory, condition, effective, config)
                row['nominal_gate_passed'] = first.nominal_passes(row, config) if condition == 'S0' else None
                write_json(directory / 'setup_analysis.json', row)
                report['runs'].append(row)
                report['robot_episodes_completed'] += 1
                case.update(status='completed', summary_sha256=sha256(directory / 'setup_analysis.json'))
                print('DONE', condition, name, 'strict=', row['strict_physical_success'], 'clearance_mm=', row['minimum_forbidden_clearance_mm'],
                      'active_updates=', row['setup_diagnostics']['active_obstacle_planning_updates'], flush=True)
                write_json(output / 'ledger.json', ledger)
                write_json(output / 'report.json', report)
                if row['optimizer_rejections'] or (condition == 'S0' and not row['nominal_gate_passed']):
                    report['status'] = 'numerical_or_nominal_gate_failed'
                    break
            except Exception as error:
                if case['status'] == 'started':
                    case.update(status='integrity_or_execution_failure', error=repr(error))
                report.update(status='integrity_or_execution_failure', error=repr(error))
                break
        else:
            ready = all(r['setup_diagnostics']['fault_overlap_passed'] and
                r['setup_diagnostics']['active_obstacle_planning_updates'] >= config['minimum_active_obstacle_planning_updates'] for r in report['runs'])
            report['status'] = 'setup_validation_passed' if ready else 'fault_overlap_or_activity_gate_failed'
    report.update(finished_at_utc=first.now(), source_integrity_verified=bool(verify(output)),
        prior_archive_integrity=verify_archive(ROOT / config['completed_archive']), additional_fresh_evaluation_episodes=0)
    write_json(output / 'ledger.json', ledger)
    write_json(output / 'report.json', report)
    write_json(output / 'STATUS.json', {k: v for k, v in report.items() if k != 'runs'})
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['prepare', 'run'])
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/covariance_safety_setup_v2.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = prepare(args.config, args.output) if args.action == 'prepare' else execute(args.output)
    print(json.dumps(result.get('kinematic_preflight', {k: v for k, v in result.items() if k != 'runs'}), indent=2))
    if args.action == 'run' and result['status'] != 'setup_validation_passed':
        raise SystemExit(1)
