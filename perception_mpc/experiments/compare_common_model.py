"""Paired offline common-model ablations; retired gates precede fresh full tasks."""
import argparse
import copy
import json
import os
from pathlib import Path
import time
import numpy as np

from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.simulation.experiment import run
from perception_mpc.simulation.passage_scene import passage_scene,passage_task
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings


def paired_deltas(rows):
    pairs=[]
    keys=sorted({(r['scenario'],r['grasp_seed'],r['sensor_seed']) for r in rows})
    for scenario,grasp,sensor in keys:
        block={r['mode']:r for r in rows if (r['scenario'],r['grasp_seed'],r['sensor_seed'])==(scenario,grasp,sensor)}
        if 'frozen_gaussian' not in block:continue
        for other in ['deterministic','joint']:
            if other not in block:continue
            delta={key:block[other][key]-block['frozen_gaussian'][key] for key in
                ['physical_task_success','placement_error_xy_mm','minimum_clearance_mm','duration_s','optimizer_p95_ms']
                if block[other].get(key) is not None and block['frozen_gaussian'].get(key) is not None}
            pairs.append(dict(scenario=scenario,grasp_seed=grasp,sensor_seed=sensor,comparison=other+' minus frozen_gaussian',delta=delta))
    return pairs


def required_gate_duration(period,delay,reacquisition_frames,minimum_calls):
    """Include delayed initialization, the shared reacquisition guard and solves."""
    delay_ticks=int(np.ceil(delay/period-1e-9))
    return period*(delay_ticks+reacquisition_frames-1+minimum_calls)


def run_study(settings,output,gate_only=False):
    if any(os.environ.get(k)!='1' for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']):
        raise ValueError('Set one BLAS/OpenMP thread before runtime startup')
    if not settings['grasp_seeds'] or len(settings['grasp_seeds'])!=len(settings['sensor_seeds']):
        raise ValueError('Nonempty paired seed lists required')
    output=Path(output)
    load=lambda name:json.loads((CONFIG_DIR/name).read_text())
    passage=json.loads((ROOT/settings['passage_config']).read_text())
    task=passage_task(load('task_config.json'),passage)
    scene=passage_scene(load('scene_config.json'),settings['width_m'],passage)
    control=load('nmpc_config.json');control['horizon_steps']=settings['horizon_steps']
    joint=load('joint_directional_config.json');joint.update(max_cpu_time_s=settings['max_cpu_time_s'],max_iterations=settings['max_iterations'])
    joint.update(copy.deepcopy(settings.get('joint_overrides',{})))
    risk=load('belief_mpc_config.json');risk['horizon_risk_budget']=passage['horizon_risk_budget']
    predictor=load('grasp_prediction_config.json');base=load('uncertainty_config.json');base['process_force_std_n']=0.
    if settings.get('measurement_noise_adaptation'):
        predictor['measurement_noise_adaptation']=copy.deepcopy(settings['measurement_noise_adaptation'])
    if settings.get('spatial_quality_lane'):
        base['spatial_quality_lane']=copy.deepcopy(settings['spatial_quality_lane'])
    maximum_delay=max(scenario_settings(base,predictor,s)['camera_delay_s'] for s in settings['scenarios'])
    required=required_gate_duration(task['control_period'],maximum_delay,
        load('dropout_pause_config.json')['reacquisition_frames'],settings['gate_minimum_optimizer_calls'])
    if settings['gate_duration_s']<required-1e-9:
        raise ValueError(f'Gate must be at least {required:.3f} s to include delay, reacquisition and optimizer calls')
    output.mkdir(parents=True,exist_ok=False)
    motion=json.loads((ROOT/passage['motion_covariance_model']).read_text())
    extra=['tests/test_common_model.py','tests/test_joint_directional_mpc.py','docs/COMMON_MODEL_SPEC.md',passage['motion_covariance_model']]
    if predictor.get('measurement_noise_adaptation',{}).get('enabled',False):
        extra+=['tests/test_adaptive_noise.py','docs/ADAPTIVE_NOISE_SPEC.md']
    if settings.get('spatial_quality_lane'):
        extra+=['tests/test_information_choice.py','docs/INFORMATION_CHOICE_SPEC.md']
    if joint.get('gripper_geometry')=='convex_envelope':
        extra+=['tests/test_gripper_geometry.py','docs/GRIPPER_SOLVER_REPAIR.md']
    if joint.get('hessian_approximation')=='nominal-gauss-newton':extra+=['tests/test_joint_gauss_newton.py']
    hashes=source_hashes(extra)
    manifest=dict(settings=settings,scope=settings['scope'],task=task,scene=scene,control=control,joint=joint,risk=risk,
        predictor=predictor,sensor_base=base,motion=motion,source_sha256=hashes)
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');snapshot_sources(hashes,output/'source_snapshot')
    def execute(mode,scenario,grasp,sensor,directory,short=False):
        started=time.perf_counter()
        result=run({**task,'timeout_seconds':settings['gate_duration_s']} if short else copy.deepcopy(task),directory,
            controller='belief-grasp-joint-directional',nmpc_settings=copy.deepcopy(control),
            uncertainty_settings=scenario_settings(base,predictor,scenario),sensor_seed=sensor,
            risk_settings=copy.deepcopy(risk),joint_directional_settings={**joint,'comparison_mode':mode},
            grasp_offset_hand_m=np.random.default_rng(grasp).normal(0,predictor['grasp_prior_std_m'],3),
            grasp_prediction_settings=copy.deepcopy(predictor),motion_covariance_model=copy.deepcopy(motion),scene_config=copy.deepcopy(scene),record=True)
        score=json.loads((directory/'episode_score.json').read_text())
        row=dict(mode=mode,scenario=scenario,grasp_seed=grasp,sensor_seed=sensor,
            physical_task_success=score['physical_task_success'],optimizer_reliability_success=score['optimizer_reliability_success'],
            offline_compute_budget_compliant_task_success=score['offline_compute_budget_compliant_task_success'],
            optimizer_rejections=score['optimizer_rejections'],optimizer_calls=score['optimizer_calls'],
            placement_error_xy_mm=score['placement_error_xy_mm'],duration_s=score['duration_s'],
            minimum_clearance_mm=1000*score['geometric_clearance']['minimum']['distance_m'],
            optimizer_mean_ms=score['optimizer']['mean_ms'],optimizer_p95_ms=score['optimizer']['p95_ms'],
            failure_reasons=score['failure_reasons'],fault_exposure=score['fault_exposure'],
            backend_build_s=result['joint_backend_build_s'],wall_s=time.perf_counter()-started)
        return result,row
    gates=[];rows=[]
    for scenario in settings['scenarios']:
        for mode in settings['modes']:
            print('GATE',scenario,mode,flush=True)
            result,row=execute(mode,scenario,901,1001,output/'gate'/scenario/mode,True)
            passed=row['optimizer_calls']>=settings['gate_minimum_optimizer_calls'] and not row['optimizer_rejections'] and not result['collision']
            if settings.get('gate_require_task_success',False):passed=passed and row['physical_task_success']
            if 'gate_minimum_clearance_m' in settings:passed=passed and row['minimum_clearance_mm']>=1000*settings['gate_minimum_clearance_m']
            gates.append(dict(mode=mode,scenario=scenario,passed=passed,metrics=row))
            (output/'gate_report.json').write_text(json.dumps(gates,indent=2)+'\n')
            print('GATE DONE',mode,'passed=',passed,'p95_ms=',row['optimizer_p95_ms'],flush=True)
            if not passed and not settings.get('gate_continue_on_failure',False):
                (output/'STATUS.json').write_text(json.dumps(dict(status='gate_failed',full_task_trials_started=False),indent=2)+'\n')
                return dict(gates=gates,runs=rows)
    if any(not gate['passed'] for gate in gates):
        (output/'STATUS.json').write_text(json.dumps(dict(status='gate_failed',full_task_trials_started=False),indent=2)+'\n')
        return dict(gates=gates,runs=rows)
    if gate_only:
        (output/'STATUS.json').write_text(json.dumps(dict(status='gates_passed',full_task_trials_started=False),indent=2)+'\n')
        return dict(gates=gates,runs=rows)
    for sindex,scenario in enumerate(settings['scenarios']):
        for index,(grasp,sensor) in enumerate(zip(settings['grasp_seeds'],settings['sensor_seeds'])):
            modes=settings['modes'];shift=(index+sindex)%len(modes);order=modes[shift:]+modes[:shift]
            for mode in order:
                print('FULL',scenario,grasp,mode,flush=True)
                result,row=execute(mode,scenario,grasp,sensor,output/scenario/f'grasp_{grasp}'/mode)
                rows.append(row)
                (output/'report.json').write_text(json.dumps(dict(scope=settings['scope'],gates=gates,runs=rows,paired_deltas=paired_deltas(rows)),indent=2)+'\n')
                print('DONE',mode,'physical=',row['physical_task_success'],'rejected=',row['optimizer_rejections'],'xy_mm=',row['placement_error_xy_mm'],flush=True)
    (output/'STATUS.json').write_text(json.dumps(dict(status='finished',full_task_trials_started=True,finished_cases=len(rows)),indent=2)+'\n')
    return dict(gates=gates,runs=rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--settings',type=Path,default=CONFIG_DIR/'common_model_pilot_config.json')
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--gate-only',action='store_true')
    args=parser.parse_args();run_study(json.loads(args.settings.read_text()),args.output,args.gate_only)


if __name__=='__main__':main()
