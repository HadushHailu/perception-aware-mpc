"""Three fresh nominal seed pairs, no retries or geometry/controller changes."""
import argparse
import copy
import json
import shutil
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
from perception_mpc.experiments.run_covariance_multitask_setup import read, write, verify as verify_setup


def prepare(output):
    config=read(ROOT/'configs/covariance_multitask_readiness_v1.json')
    base=verify_setup(ROOT/config['source_setup'])
    if config['seed_pairs']!=3 or config['maximum_robot_episodes']!=18 or config['retry_or_replace_seed']:
        raise ValueError('Readiness scope changed')
    cases=[]
    for pair in range(3):
        for ti,task in enumerate(config['tasks']):
            order=config['methods'] if (pair+ti)%2==0 else config['methods'][::-1]
            for method in order:
                cases.append(dict(case_id=f'p{pair:02d}_{task}_{method}',pair_index=pair,task=task,method=method,
                    grasp_seed=config['grasp_seed_base']+pair,sensor_seed=config['sensor_seed_base']+pair))
    if shutil.disk_usage(ROOT).free < config['minimum_free_reserve_bytes']+18*config['estimated_bytes_per_case']:
        raise RuntimeError('Insufficient free disk reserve')
    output.mkdir(parents=True,exist_ok=False)
    hashes=source_hashes(['docs/COVARIANCE_MULTITASK_READINESS_V1.md'])
    frozen=dict(config=config,cases=cases,effective=base['effective'],motion_model=base['motion_model'],
        source_sha256=hashes,mujoco_version=mujoco.__version__,parent_sha256=sha256(ROOT/config['source_setup']/'frozen.json'))
    write(output/'frozen.json',frozen)
    (output/'frozen.sha256').write_text(sha256(output/'frozen.json')+'\n')
    snapshot_sources(hashes,output/'source_snapshot')


def verify(output):
    if sha256(output/'frozen.json')!=(output/'frozen.sha256').read_text().strip():raise ValueError('Frozen input changed')
    f=read(output/'frozen.json')
    if mujoco.__version__!=f['mujoco_version']:raise ValueError('Runtime changed')
    for name,h in f['source_sha256'].items():
        if sha256(ROOT/name)!=h:raise ValueError('Source changed: '+name)
    if shutil.disk_usage(ROOT).free < f['config']['minimum_free_reserve_bytes']+f['config']['estimated_bytes_per_case']:
        raise RuntimeError('Disk reserve reached')
    return f

def execute(output):
    f = verify(output)
    with (output/'execution_started.json').open('x') as stream:
        json.dump(dict(maximum_episodes=18), stream)
    config, rows, blocked = f['config'], [], set()
    for case in f['cases']:
        task, method = case['task'], case['method']
        verify(output)
        e = copy.deepcopy(f['effective'][task])
        directory = output/'episodes'/case['case_id']
        directory.mkdir(parents=True, exist_ok=False)
        offset = np.random.default_rng(case['grasp_seed']).normal(
            0., e['pipelines'][method]['predictor']['grasp_prior_std_m'], 3)
        print('NOMINAL',case['case_id'],flush=True)
        write(directory/'started.json', dict(task=task, method=method, grasp_seed=case['grasp_seed'], sensor_seed=case['sensor_seed']))
        try:
            with bind_adapter():
                report = run(e['task'], directory, controller='belief-grasp-joint-directional',
                    nmpc_settings=e['control'], uncertainty_settings=e['evaluator_sensor_settings']['nominal'],
                    sensor_seed=case['sensor_seed'], risk_settings=e['risk'], pause_settings=e['pause'],
                    joint_directional_settings={**e['joint'], 'comparison_mode':'frozen_gaussian'},
                    grasp_offset_hand_m=offset, grasp_prediction_settings=e['pipelines'][method]['predictor'],
                    motion_covariance_model=f['motion_model'], scene_config=e['scene'], record=True)
            replay_check = RecordedEpisode(directory/'recording').audit()
            write(directory/'replay_check.json',replay_check)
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
            passed = bool((stability is None or stability['passed']) and replay_check['passed'] and report['success'] and report['optimizer']['failures'] == 0
                          and clearance['minimum']['distance_m'] >= 0.)
            row = dict(**case, status='passed' if passed else 'nominal_gate_failed',
                       replay_check=replay_check,result=report, minimum_clearance=clearance['minimum'], stack_stability=stability)
        except Exception as error:
            row = dict(**case, status='execution_failed', error=repr(error))
        rows.append(row)
        if row['status'] == 'execution_failed':
            write(output/'report.json',rows)
            raise RuntimeError(row['error'])
        write(output/'report.json', rows)
        print(task, method, row['status'], flush=True)
    verify(output)
    write(output/'completion.json', dict(status='readiness_passed' if all(r['status']=='passed' for r in rows) else 'readiness_failed', admission_passed=all(r['status']=='passed' for r in rows), cases=rows,
        comparison_batch_run=False, claim='Development setup checks only; no multi-task efficacy evidence'))


def main():
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['prepare','run'])
    p.add_argument('--output',type=Path,default=ROOT/'outputs/covariance_multitask_readiness_v1')
    a=p.parse_args();(prepare if a.mode=='prepare' else execute)(a.output)

if __name__=='__main__':main()
