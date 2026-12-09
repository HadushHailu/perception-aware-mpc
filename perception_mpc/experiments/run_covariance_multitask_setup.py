"""Bounded three-task setup preparation and nominal admission, no fault batch."""
import argparse
import copy
import json
from pathlib import Path

import mujoco
import numpy as np

from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.recording import sha256
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.simulation.placement_support import stack_score
from perception_mpc.simulation.experiment import create_episode, run
from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator, analyze
from perception_mpc.experiments.run_covariance_safety_setup_v2 import bind_adapter


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def settings(base, config, name):
    e = copy.deepcopy(base)
    if name not in config['tasks']:
        raise ValueError('Unknown task')
    if name != 'passage':
        e['scene'].pop('passage', None)
        e['scene']['obstacles'] = []
        e['task']['name'] = 'covariance_'+name+'_setup_v1'
        if name == 'precision':
            e['scene']['target']['size_xy'] = config['precision_target_size_xy_m']
            e['task']['placement_tolerance_xy_m'] = config['precision_tolerance_xy_m']
        else:
            e['scene']['placement_support'] = dict(position_xy=e['scene']['target']['position_xy'],
                size=config['support_size_m'], mass=config['support_mass_kg'])
            e['scene']['target']['size_xy'] = config['support_size_m'][:2]
    noise = e['evaluator_sensor_settings']['S2']
    if name != 'passage':
        noise['degradation_interval_s'] = config['new_task_noise_interval_s']
        noise['dropout_interval_s'] = config['new_task_outage_interval_s']
    nominal = copy.deepcopy(e['evaluator_sensor_settings']['S0'])
    noise_only, outage_only = copy.deepcopy(noise), copy.deepcopy(noise)
    noise_only['dropout_interval_s'] = [0., 0.]
    outage_only['degradation_interval_s'] = [0., 0.]
    outage_only['degradation_std_multiplier'] = 1.
    e['evaluator_sensor_settings'] = dict(nominal=nominal, noise_only=noise_only,
                                         outage_only=outage_only, combined=noise)
    return e


def preflight(e, threshold):
    model, data, scene, reference, _ = create_episode(e['task'], scene_config=e['scene'])
    evaluator = ClearanceEvaluator(model, [o['name'] for o in scene['obstacles']])
    site, hand = model.site('grasp_site').id, model.body('hand').id
    adr = model.jnt_qposadr[model.joint('object_free').id]
    minimum, released = None, None
    for stamp in np.arange(701)*.02:
        command, phase = reference.command(float(stamp), dict(joint_position=data.qpos[:7], joint_velocity=np.zeros(7)))
        data.qpos[:7], data.time = command[:7], stamp
        data.qpos[7:9] = .04 if stamp >= 9. else .025
        mujoco.mj_forward(model, data)
        if stamp <= 9.:
            released = np.r_[data.site_xpos[site], data.xquat[hand]]
        data.qpos[adr:adr+7] = released
        data.eq_active[model.equality('transport_grasp').id] = stamp < 9.
        mujoco.mj_forward(model, data)
        row = min(evaluator.measure(data), key=lambda r: r['distance_m'])
        if minimum is None or row['distance_m'] < minimum['distance_m']:
            minimum = row
    return dict(passed=minimum['distance_m'] >= threshold, minimum=minimum, samples=701,
                scope='Reference only, zero hidden offset, no dynamics or optimization')


def prepare(output):
    config = read(ROOT/'configs/covariance_multitask_setup_v1.json')
    base = read(ROOT/config['base_frozen'])
    output.mkdir(parents=True, exist_ok=False)
    effective = {n: settings(base['effective'], config, n) for n in config['tasks']}
    gates = {n: preflight(e, config['minimum_reference_clearance_m']) for n, e in effective.items()}
    hashes = source_hashes(['docs/COVARIANCE_MULTITASK_PROTOCOL_V1.md', 'tests/test_covariance_multitask.py'])
    frozen = dict(config=config, effective=effective, preflight=gates,
                  motion_model=base['motion_model'], base_sha256=sha256(ROOT/config['base_frozen']),
                  source_sha256=hashes, mujoco_version=mujoco.__version__)
    write(output/'frozen.json', frozen)
    (output/'frozen.sha256').write_text(sha256(output/'frozen.json')+'\n')
    snapshot_sources(hashes, output/'source_snapshot')
    print(json.dumps(gates, indent=2), flush=True)


def verify(output):
    if sha256(output/'frozen.json') != (output/'frozen.sha256').read_text().strip():
        raise ValueError('Frozen configuration changed')
    f = read(output/'frozen.json')
    if f['config']['comparison_batch_enabled'] or f['config']['retry_or_replace_seed']:
        raise ValueError('Admission scope changed')
    if mujoco.__version__ != f['mujoco_version']:
        raise ValueError('Runtime changed')
    for name, digest in f['source_sha256'].items():
        if sha256(ROOT/name) != digest:
            raise ValueError('Source changed: '+name)
    return f


def execute(output):
    f = verify(output)
    with (output/'execution_started.json').open('x') as stream:
        json.dump(dict(maximum_episodes=4), stream)
    config, rows, blocked = f['config'], [], set()
    for task, method in config['nominal_case_order']:
        verify(output)
        if task in blocked or not f['preflight'][task]['passed']:
            rows.append(dict(task=task, method=method, status='skipped_task_gate'))
            write(output/'report.json', rows)
            continue
        e = copy.deepcopy(f['effective'][task])
        directory = output/'episodes'/(task+'_'+method)
        directory.mkdir(parents=True, exist_ok=False)
        offset = np.random.default_rng(config['grasp_seed']).normal(
            0., e['pipelines'][method]['predictor']['grasp_prior_std_m'], 3)
        print('NOMINAL', task, method, flush=True)
        write(directory/'started.json', dict(task=task, method=method, grasp_seed=config['grasp_seed'], sensor_seed=config['sensor_seed']))
        try:
            with bind_adapter():
                report = run(e['task'], directory, controller='belief-grasp-joint-directional',
                    nmpc_settings=e['control'], uncertainty_settings=e['evaluator_sensor_settings']['nominal'],
                    sensor_seed=config['sensor_seed'], risk_settings=e['risk'], pause_settings=e['pause'],
                    joint_directional_settings={**e['joint'], 'comparison_mode':'frozen_gaussian'},
                    grasp_offset_hand_m=offset, grasp_prediction_settings=e['pipelines'][method]['predictor'],
                    motion_covariance_model=f['motion_model'], scene_config=e['scene'], record=True)
            clearance = analyze(directory/'recording', directory/'whole_arm_clearance')
            stability = None
            if task == 'stack':
                replay = RecordedEpisode(directory/'recording')
                physics = replay.metadata['sample_kinds']['physics']
                indices = np.flatnonzero((replay.times >= replay.times[-1]-1.+1e-9)
                                         & (replay.arrays['kinds'] == physics))
                scores = [stack_score(replay.model,replay.restore(int(i)),e['scene'],e['task']) for i in indices]
                stability = dict(window_s=1., samples=len(scores),
                    passed=bool(len(scores) >= 499 and all(s['passed'] for s in scores)))
                write(directory/'stack_stability.json', stability)
            passed = bool((stability is None or stability['passed']) and report['success'] and report['optimizer']['failures'] == 0
                          and clearance['minimum']['distance_m'] >= 0.)
            row = dict(task=task, method=method, status='passed' if passed else 'nominal_gate_failed',
                       result=report, minimum_clearance=clearance['minimum'], stack_stability=stability)
        except Exception as error:
            row = dict(task=task, method=method, status='execution_failed', error=repr(error))
        rows.append(row)
        if row['status'] != 'passed':
            blocked.add(task)
        write(output/'report.json', rows)
        print(task, method, row['status'], flush=True)
    verify(output)
    write(output/'completion.json', dict(status='nominal_admission_finished', cases=rows,
        comparison_batch_run=False, claim='Development setup checks only; no multi-task efficacy evidence'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['prepare', 'run'])
    parser.add_argument('--output', type=Path, default=ROOT/'outputs/covariance_multitask_setup_v1')
    args = parser.parse_args()
    (prepare if args.mode == 'prepare' else execute)(args.output)


if __name__ == '__main__':
    main()
