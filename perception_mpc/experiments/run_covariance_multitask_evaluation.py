"""Frozen independent evaluation with verified lossless episode preservation."""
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
from perception_mpc.analysis.multitask_position_scoring import score_recording
from perception_mpc.analysis.lossless_episode_archive import pack_verified
from perception_mpc.experiments.run_covariance_safety_setup_v2 import bind_adapter
from perception_mpc.experiments.run_covariance_multitask_setup import read, write


def capacity_requirement(remaining,bytes_per_episode=40000000):
    # 40 MB is >20% above the qualified 32.814 MB representative archive.
    return 8000000000+remaining*bytes_per_episode+85000000


def prepare(output,archive_directory):
    from perception_mpc.experiments.run_covariance_multitask_readiness import verify as verify_readiness
    verify_readiness(ROOT/'outputs/covariance_multitask_readiness_v1')
    readiness=read(ROOT/'outputs/covariance_multitask_readiness_v1/completion.json')
    if not readiness.get('admission_passed') or len(readiness['cases'])!=18:
        raise ValueError('Nominal readiness gate not passed')
    config=read(ROOT/'configs/covariance_multitask_evaluation_v1.json')
    design=ROOT/'results/covariance_multitask_evaluation_design_v1'
    for name,digest in read(design/'design_sha256.json').items():
        actual=ROOT/('configs' if name.endswith('.json') else 'docs')/name
        if sha256(actual)!=digest:raise ValueError('Design changed: '+name)
    if not read(design/'archive_qualification.json')['verified'] or not read(design/'scoring_validation.json')['passed']:
        raise ValueError('Archive or scoring validation missing')
    archive_directory=Path(archive_directory).resolve()
    ancestor=archive_directory
    while not ancestor.exists():ancestor=ancestor.parent
    if shutil.disk_usage(ancestor).free < capacity_requirement(480):
        raise RuntimeError('Storage admission requires 27.285 GB free on the archive filesystem (30 GB recommended)')
    if shutil.disk_usage(output.parent).free < 8500000000:
        raise RuntimeError('Insufficient working-space reserve')
    base=read(ROOT/'outputs/covariance_multitask_setup_v1/frozen.json')
    output.mkdir(parents=True,exist_ok=False)
    archive_directory.mkdir(parents=True,exist_ok=False)
    (output/'summaries').mkdir()
    hashes=source_hashes(['docs/COVARIANCE_MULTITASK_EVALUATION_V1.md','tests/test_multitask_evaluation_design.py',
        'tests/test_lossless_episode_archive.py','tests/test_multitask_evaluation_launch.py'])
    frozen=dict(config=config,cases=config['cases'],effective=base['effective'],motion_model=base['motion_model'],
        source_sha256=hashes,mujoco_version=mujoco.__version__,archive_directory=str(archive_directory),
        readiness_sha256=sha256(ROOT/'outputs/covariance_multitask_readiness_v1/completion.json'),
        execution='sequential offline, one BLAS/OpenMP thread, physics paused during solves')
    write(output/'frozen.json',frozen)
    (output/'frozen.sha256').write_text(sha256(output/'frozen.json')+'\n')
    snapshot_sources(hashes,output/'source_snapshot')


def verify(output):
    if sha256(output/'frozen.json')!=(output/'frozen.sha256').read_text().strip():raise ValueError('Frozen input changed')
    f=read(output/'frozen.json')
    if mujoco.__version__!=f['mujoco_version']:raise ValueError('Runtime changed')
    import os
    if any(os.environ.get(k)!='1' for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']):raise ValueError('Thread settings changed')
    for name,h in f['source_sha256'].items():
        if sha256(ROOT/name)!=h:raise ValueError('Source changed: '+name)
    completed=len(read(output/'report.json')) if (output/'report.json').exists() else 0
    if shutil.disk_usage(f['archive_directory']).free < capacity_requirement(len(f['cases'])-completed):
        raise RuntimeError('Whole-study storage reserve no longer sufficient')
    if shutil.disk_usage(output).free < 8500000000:raise RuntimeError('Working-space reserve reached')
    return f

def execute(output):
    f = verify(output)
    with (output/'execution_started.json').open('x') as stream:
        json.dump(dict(maximum_episodes=480), stream)
    config, rows, blocked = f['config'], [], set()
    for case in f['cases']:
        task, method = case['task'], case['method']
        condition=case['condition']
        verify(output)
        e = copy.deepcopy(f['effective'][task])
        directory = output/'episodes'/case['case_id']
        directory.mkdir(parents=True, exist_ok=False)
        offset = np.random.default_rng(case['grasp_seed']).normal(
            0., e['pipelines'][method]['predictor']['grasp_prior_std_m'], 3)
        print('EVALUATION',case['case_id'],flush=True)
        write(directory/'started.json', dict(task=task, method=method, grasp_seed=case['grasp_seed'], sensor_seed=case['sensor_seed']))
        try:
            with bind_adapter():
                report = run(e['task'], directory, controller='belief-grasp-joint-directional',
                    nmpc_settings=e['control'], uncertainty_settings=e['evaluator_sensor_settings'][condition],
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
            window=[1.5,7.] if task=='passage' else [6.,9.]
            calibration=score_recording(directory/'recording',window)
            write(directory/'calibration_window.json',calibration)
            if not replay_check['passed']:
                raise RuntimeError('Physics replay integrity failed')
            row = dict(**case, calibration=calibration, status='passed'  if passed else 'scientific_failure',
                       replay_check=replay_check,result=report, minimum_clearance=clearance['minimum'], stack_stability=stability)
        except Exception as error:
            row = dict(**case, status='execution_failed', error=repr(error))
        if row['status'] != 'execution_failed':
            archive=Path(f['archive_directory'])/(case['case_id']+'.tar.gz')
            receipt=pack_verified(directory,archive)
            row['archive']=dict(path=str(archive),sha256=receipt['archive_sha256'],bytes=receipt['archive_bytes'])
            write(output/'summaries'/(case['case_id']+'.json'),row)
            # This directory was created exclusively above; exact copies of every
            # file are verified in the self-contained archive before removal.
            if directory.parent.resolve()!=(output/'episodes').resolve():raise ValueError('Unexpected cleanup path')
            shutil.rmtree(directory)
        rows.append(row)
        if row['status'] == 'execution_failed':
            write(output/'report.json',rows)
            raise RuntimeError(row['error'])
        write(output/'report.json', rows)
        print(task, method, row['status'], flush=True)
    verify(output)
    write(output/'completion.json', dict(status='evaluation_completed', cases=rows,
        comparison_batch_run=True, claim='Independent episodes complete; inferential analysis required'))


def main():
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['prepare','run'])
    p.add_argument('--output',type=Path,default=ROOT/'outputs/covariance_multitask_evaluation_v1')
    p.add_argument('--archive-directory',type=Path)
    a=p.parse_args()
    if a.mode=='prepare':
        if a.archive_directory is None:p.error('--archive-directory is required for prepare')
        prepare(a.output,a.archive_directory)
    else:execute(a.output)

if __name__=='__main__':main()
