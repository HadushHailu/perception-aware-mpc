"""Four combined-fault development cases, gated by nominal covariance-only probes."""
import argparse
import copy
import json
from pathlib import Path
import numpy as np
import mujoco
from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.recording import sha256
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.simulation.placement_support import stack_score
from perception_mpc.simulation.experiment import run
from perception_mpc.analysis.whole_arm_clearance import analyze
from perception_mpc.experiments.run_covariance_safety_setup_v2 import bind_adapter
from perception_mpc.experiments.run_covariance_multitask_setup import read, write, verify as verify_nominal
from perception_mpc.analysis.probe_multitask_covariance_response import margin_only_replay
from perception_mpc.analysis.multitask_fault_exposure import exposure


def prepare(output):
    base=verify_nominal(ROOT/'outputs/covariance_multitask_setup_v1')
    output.mkdir(parents=True,exist_ok=False)
    base['source_sha256']=source_hashes(['docs/COVARIANCE_MULTITASK_FAULT_VALIDATION_V1.md'])
    base['parent_nominal_sha256']=sha256(ROOT/'outputs/covariance_multitask_setup_v1/frozen.json')
    base['stage']='combined_fault_validation'
    write(output/'frozen.json',base)
    (output/'frozen.sha256').write_text(sha256(output/'frozen.json')+'\n')
    snapshot_sources(base['source_sha256'],output/'source_snapshot')


def verify(output):
    if sha256(output/'frozen.json') != (output/'frozen.sha256').read_text().strip():
        raise ValueError('Frozen input changed')
    f=read(output/'frozen.json')
    for name,digest in f['source_sha256'].items():
        if sha256(ROOT/name)!=digest: raise ValueError('Source changed: '+name)
    if mujoco.__version__!=f['mujoco_version']: raise ValueError('Runtime changed')
    return f

def execute(output):
    f = verify(output)
    with (output/'execution_started.json').open('x') as stream:
        json.dump(dict(maximum_episodes=4), stream)
    config, rows, blocked = f['config'], [], set()
    for task in ['precision', 'stack']:
        folder=output/('probe_'+task)
        folder.mkdir(exist_ok=False)
        probe=margin_only_replay(ROOT/'outputs/covariance_multitask_setup_v1/episodes'/(task+'_G-F'),
            dict(effective=f['effective'][task], config={}, motion_model=f['motion_model']), folder)
        print('PROBE',task,probe['passed'],probe['maximum_predicted_object_z_change_m'],probe['executed_vertical_difference_m'],flush=True)
        if not probe['passed']:
            write(output/'completion.json',dict(status='probe_gate_failed',task=task,robot_episodes=0))
            return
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
        print('COMBINED', task, method, flush=True)
        write(directory/'started.json', dict(task=task, method=method, grasp_seed=config['grasp_seed'], sensor_seed=config['sensor_seed']))
        try:
            with bind_adapter():
                report = run(e['task'], directory, controller='belief-grasp-joint-directional',
                    nmpc_settings=e['control'], uncertainty_settings=e['evaluator_sensor_settings']['combined'],
                    sensor_seed=config['sensor_seed'], risk_settings=e['risk'], pause_settings=e['pause'],
                    joint_directional_settings={**e['joint'], 'comparison_mode':'frozen_gaussian'},
                    grasp_offset_hand_m=offset, grasp_prediction_settings=e['pipelines'][method]['predictor'],
                    motion_covariance_model=f['motion_model'], scene_config=e['scene'], record=True)
            replay = RecordedEpisode(directory/'recording')
            observed = exposure(replay)
            replay_check = replay.audit()
            write(directory/'exposure.json', observed)
            write(directory/'replay_check.json', replay_check)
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
            passed = bool((stability is None or stability['passed']) and observed['passed'] and replay_check['passed'] and report['success'] and report['optimizer']['failures'] == 0
                          and clearance['minimum']['distance_m'] >= 0.)
            row = dict(task=task, method=method, status='passed' if passed else 'scientific_gate_failed',
                       exposure=observed, replay_check=replay_check, result=report, minimum_clearance=clearance['minimum'], stack_stability=stability)
        except Exception as error:
            row = dict(task=task, method=method, status='execution_failed', error=repr(error))
        rows.append(row)
        if row['status'] == 'execution_failed':
            write(output/'report.json', rows)
            raise RuntimeError(row['error'])
        write(output/'report.json', rows)
        print(task, method, row['status'], flush=True)
    verify(output)
    write(output/'completion.json', dict(status='fault_validation_finished', cases=rows,
        comparison_batch_run=False, claim='Development setup checks only; no multi-task efficacy evidence'))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['prepare','run'])
    p.add_argument('--output',type=Path,default=ROOT/'outputs/covariance_multitask_fault_validation_v1')
    a=p.parse_args()
    (prepare if a.mode=='prepare' else execute)(a.output)

if __name__=='__main__': main()
