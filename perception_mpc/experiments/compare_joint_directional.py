"""Retired-seed validation of joint directional motion/feedback/belief MPC.

Run short numerical gates before full manipulation episodes. Short gates never
count as placement trials. Existing baseline and published comparison archives
are preserved. This engineering diagnostic does not establish superiority.
"""
import argparse
import json
import os
from pathlib import Path
import numpy as np
from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.simulation.experiment import run
from perception_mpc.simulation.passage_scene import passage_scene,passage_task
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings,write_csv
from perception_mpc.experiments.compare_grasp_mpc import episode_metrics,summarize
from perception_mpc.experiments.compare_franka_literature import execution_metrics
from perception_mpc.experiments.compare_passage_widths import passage_metrics
from perception_mpc.benchmarks.messerer import verify_vendor,VENDOR


def run_study(settings,output,smoke_only=False):
    if any(os.environ.get(k)!='1' for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']):raise ValueError('Set one BLAS/OpenMP thread before importing runtime')
    if output.exists():raise FileExistsError('Choose a fresh output directory; archived data are never overwritten')
    if len(settings['grasp_seeds'])!=len(settings['sensor_seeds']) or not settings['grasp_seeds']:raise ValueError('Nonempty paired seeds required')
    load=lambda n:json.loads((CONFIG_DIR/n).read_text());passage=json.loads((ROOT/settings['passage_config']).read_text())
    task=passage_task(load('task_config.json'),passage);scene=passage_scene(load('scene_config.json'),settings['width_m'],passage)
    predictor=load('grasp_prediction_config.json');control=load('nmpc_config.json');risk=load('belief_mpc_config.json');risk['horizon_risk_budget']=passage['horizon_risk_budget']
    base=load('uncertainty_config.json');base['process_force_std_n']=0.;joint=json.loads((ROOT/settings['controller_config']).read_text())
    motion=json.loads((ROOT/passage['motion_covariance_model']).read_text());vendor=verify_vendor()
    extra=['tests/test_joint_directional_mpc.py','docs/JOINT_DIRECTIONAL_SPEC.md',passage['motion_covariance_model'],'requirements-franka-benchmark.txt','vendor/ofsmpc/UPSTREAM.json']
    extra.extend(str((VENDOR/name).relative_to(ROOT)) for name in vendor['files_sha256'])
    hashes=source_hashes(extra);manifest=dict(settings=settings,scope=settings['scope'],task=task,scene=scene,predictor=predictor,nmpc=control,risk=risk,sensor_base=base,joint=joint,source_sha256=hashes,vendor=vendor)
    output.mkdir(parents=True);(output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');snapshot_sources(hashes,output/'source_snapshot')
    def execute(scenario,seed,sensor_seed,method,directory,short=False):
        actual={**task,'timeout_seconds':settings['gate_duration_s']} if short else task
        return run(actual,directory,controller=method,nmpc_settings=control,uncertainty_settings=scenario_settings(base,predictor,scenario),sensor_seed=sensor_seed,
                   risk_settings=risk,grasp_offset_hand_m=np.random.default_rng(seed).normal(0,predictor['grasp_prior_std_m'],3),grasp_prediction_settings=predictor,
                   motion_covariance_model=motion,scene_config=scene,joint_directional_settings=joint)
    gate=[]
    for scenario in settings['scenarios']:
        directory=output/'gate'/scenario;print('GATE',scenario,flush=True)
        result=execute(scenario,901,1001,'belief-grasp-joint-directional',directory,True)
        records=json.loads((directory/'joint_policy.json').read_text())
        passed=len(records)>=settings['minimum_gate_joint_updates'] and not result['optimizer']['failures'] and not result['collision']
        passed=passed and all(r['accepted'] and r['solver_converged'] and r['parent_accepted'] and np.isfinite(r['constraint_violation'])
                              and r['constraint_violation']<=control['feasibility_tolerance'] and r['minimum_augmented_covariance_eigenvalue']>=-1e-8 for r in records)
        gate.append(dict(scenario=scenario,passed=passed,updates=len(records),rejections=result['optimizer']['failures']))
        (output/'gate_report.json').write_text(json.dumps(gate,indent=2)+'\n')
        if not passed:
            (output/'STATUS.json').write_text(json.dumps(dict(status='gate_failed',full_task_trials_started=False),indent=2)+'\n')
            return {'scope':settings['scope'],'gate':gate,'runs':[],'summary':[]}
    if smoke_only:
        (output/'STATUS.json').write_text(json.dumps(dict(status='gates_passed_smoke_only',full_task_trials_started=False),indent=2)+'\n')
        return {'scope':settings['scope'],'gate':gate,'runs':[],'summary':[]}
    rows=[]
    for scenario in settings['scenarios']:
        for index,(seed,sensor_seed) in enumerate(zip(settings['grasp_seeds'],settings['sensor_seeds'])):
            methods=settings['methods'] if (index+settings['scenarios'].index(scenario))%2==0 else settings['methods'][::-1]
            for method in methods:
                directory=output/scenario/f'grasp_{seed}'/method;print('FULL',scenario,seed,method,flush=True)
                result=execute(scenario,seed,sensor_seed,method,directory)
                row=episode_metrics(result,directory,dict(scenario=scenario,controller=method,grasp_seed=seed,sensor_seed=sensor_seed))
                row.update(passage_metrics(result));row.update(execution_metrics(result,directory,task['control_period']))
                row['joint_planning_calls']=len(json.loads((directory/'joint_policy.json').read_text())) if (directory/'joint_policy.json').exists() else 0
                rows.append(row);report=dict(scope=settings['scope'],gate=gate,runs=rows,summary=summarize(rows))
                (output/'report.json').write_text(json.dumps(report,indent=2)+'\n');write_csv(output/'runs.csv',rows);write_csv(output/'summary.csv',report['summary'])
                print('DONE strict=',row['success'],'task=',row['task_success'],'rejected=',row['optimizer_failures'],flush=True)
    (output/'STATUS.json').write_text(json.dumps(dict(status='finished',full_task_trials_started=True,finished_cases=len(rows)),indent=2)+'\n')
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--settings',type=Path,default=CONFIG_DIR/'joint_directional_validation_config.json')
    parser.add_argument('--output',type=Path,default=ROOT/'outputs/runs/joint_directional_validation_v3');parser.add_argument('--smoke-only',action='store_true')
    args=parser.parse_args();print(json.dumps(run_study(json.loads(args.settings.read_text()),args.output,args.smoke_only),indent=2))
