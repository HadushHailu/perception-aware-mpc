"""Matched Franka pilot: project directional MPC vs published-planner adaptation."""
import argparse
import csv
import contextlib
import multiprocessing
import os
import queue
import time
import hashlib
import json
import platform
import subprocess
import traceback
from pathlib import Path
import casadi
import mujoco
import numpy as np
import scipy
from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.simulation.experiment import run,create_episode
from perception_mpc.simulation.passage_scene import passage_scene,passage_task,reset_wall_clearance
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings,write_csv
from perception_mpc.experiments.compare_grasp_mpc import episode_metrics,summarize
from perception_mpc.experiments.compare_passage_widths import passage_metrics
from perception_mpc.benchmarks.messerer import verify_vendor,VENDOR


def reference_metrics(directory):
    path=directory/'author_optimizer.json';records=json.loads(path.read_text()) if path.exists() else []
    return {'reference_calls':len(records),'reference_rejections':sum(not r['accepted'] for r in records),
            'reference_exceptions':sum(r['exception'] is not None for r in records),
            'minimum_augmented_covariance_eigenvalue':min((r['minimum_augmented_covariance_eigenvalue'] for r in records),default=None)}


def execution_metrics(result,directory,period):
    path=directory/'trajectory.csv';records=list(csv.DictReader(path.open())) if path.exists() else []
    misses=sum(float(r['command_compute_s'])>period for r in records)
    return {'applied_updates':len(records),'full_update_budget_misses':misses,
            'compute_compliant_strict_success':bool(result.get('success',False) and records and misses==0)}


def make_report(rows):
    measured=[r for r in rows if r.get('case_status','finished')=='finished']
    summaries=summarize(measured)
    for summary in summaries:
        group=[r for r in measured if (r['scenario'],r['controller'])==(summary['scenario'],summary['controller'])]
        for key in ['reference_calls','reference_rejections','reference_exceptions','incomplete_no_observed_collision','applied_updates','full_update_budget_misses','compute_compliant_strict_success']:
            summary[key+'_total']=sum(r[key] for r in group)
        summary['valid_passages']=sum(r['valid_traversal'] is True for r in group)
        errors=[r['placement_error_xy_mm'] for r in group if r['completed'] and r['placement_error_xy_mm'] is not None]
        summary['completed_placement_error_xy_mm_mean']=float(np.mean(errors)) if errors else None
        summary['completed_placement_error_valid_runs']=len(errors)
    bases={(r['scenario'],r['grasp_seed']):r for r in measured if r['controller']=='belief-grasp-directional'}
    pairs=[]
    for row in measured:
        if row['controller']!='belief-grasp-author-of':continue
        if (row['scenario'],row['grasp_seed']) not in bases:continue
        base=bases[row['scenario'],row['grasp_seed']]
        pairs.append({'scenario':row['scenario'],'grasp_seed':row['grasp_seed'],
                      'directional_strict_success':base['success'],'reference_strict_success':row['success'],
                      'directional_task_success':base['task_success'],'reference_task_success':row['task_success'],
                      'directional_completed':base['completed'],'reference_completed':row['completed'],
                      'directional_collision_observed':base['collision'],'reference_collision_observed':row['collision'],
                      'directional_rejections':base['optimizer_failures'],'reference_rejections':row['optimizer_failures']})
    return {'scope':'Shared Franka task with published output-feedback planner adaptation; not original-paper reproduction or established SOTA ranking. Nominal is the primary transfer check; combined faults are an extension.',
            'runs':rows,'summary':summaries,'pairs':pairs,
            'unfinished_cases':[r for r in rows if r.get('case_status','finished')!='finished']}


def save(output,rows):
    report=make_report(rows);(output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    for name,value in [('runs',rows),('summary',report['summary']),('pairs',report['pairs'])]:write_csv(output/(name+'.csv'),value)
    return report


def integration_precheck(output,manifest,motion):
    """Retired-seed numerical gate, before any held-out controller outcomes."""
    full_task=manifest.get('settings',{}).get('require_full_task_precheck',False)
    directory=output.with_name(output.name+'_precheck');task=dict(manifest['task'])
    if not full_task:task['timeout_seconds']=.5
    expected={'task':task,'scene':manifest['scene'],'reference':manifest['reference'],'source_sha256':manifest['source_sha256'],
              'grasp_seed':901,'sensor_seed':1001,'runtime':manifest['runtime']}
    if directory.exists():
        if not (directory/'manifest.json').exists() or json.loads((directory/'manifest.json').read_text())!=expected:raise RuntimeError('Precheck inputs changed; choose a fresh study output')
    else:
        directory.mkdir(parents=True);(directory/'manifest.json').write_text(json.dumps(expected,indent=2)+'\n')
        snapshot_sources(expected['source_sha256'],directory/'source_snapshot')
        offset=np.random.default_rng(901).normal(0,manifest['predictor']['grasp_prior_std_m'],3)
        print('PRECHECK retired grasp=901 nominal, '+('complete task required' if full_task else 'five sensor-driven commands'),flush=True)
        run(task,directory/'episode',controller='belief-grasp-author-of',nmpc_settings=manifest['nmpc'],
            uncertainty_settings=scenario_settings(manifest['sensor_base'],manifest['predictor'],'nominal'),sensor_seed=1001,
            risk_settings=manifest['risk'],grasp_offset_hand_m=offset,grasp_prediction_settings=manifest['predictor'],
            motion_covariance_model=motion,scene_config=manifest['scene'],reference_settings=manifest['reference'])
    result_path=directory/'episode/result.json';optimizer_path=directory/'episode/author_optimizer.json'
    if not result_path.exists() or not optimizer_path.exists():raise RuntimeError('Incomplete reference precheck; preserve diagnostic and use fresh output')
    result=json.loads(result_path.read_text());records=json.loads(optimizer_path.read_text())
    invalid=any(not r['accepted'] or not r['solver_converged'] or not np.isfinite(r['nlp_constraint_violation']) or r['nlp_constraint_violation']>manifest['nmpc']['feasibility_tolerance']
        or not np.isfinite(r['minimum_augmented_covariance_eigenvalue']) or r['minimum_augmented_covariance_eigenvalue'] < -1e-8
        or r['generic_author_covariance_residual'] is None or not np.isfinite(r['generic_author_covariance_residual']) or r['generic_author_covariance_residual']>1e-8 for r in records)
    wrong_length=not records if full_task else len(records)!=5
    if wrong_length or result['optimizer']['failures'] or result['collision'] or invalid or (full_task and not result.get('success',False)):
        raise RuntimeError('Reference integration gate failed; held-out comparison has not started')
    print('PRECHECK PASS: '+('complete strict task success' if full_task else 'five commands')+', converged, feasible, covariance-validated',flush=True)
    return {'directory':str(directory.relative_to(ROOT)) if directory.is_relative_to(ROOT) else str(directory),
            'result_sha256':hashlib.sha256(result_path.read_bytes()).hexdigest(),
            'author_optimizer_sha256':hashlib.sha256(optimizer_path.read_bytes()).hexdigest()}


def case_metrics(result,directory,scenario,seed,sensor_seed,method,period):
    row=episode_metrics(result,directory,{'scenario':scenario,'controller':method,'grasp_seed':seed,'sensor_seed':sensor_seed})
    row.update(passage_metrics(result));row.update(reference_metrics(directory));row.update(execution_metrics(result,directory,period))
    row.update(incomplete_no_observed_collision=not result.get('completed',False) and result.get('collision') is False,
        case_status=result.get('benchmark_case_status','finished'),
        backend_build_s=result.get('reference_backend_build_s',0.),object_path_length_m=result.get('object_path_length_m'),
        logical_cpu=result.get('benchmark_cpu_affinity',[None])[0])
    return row


def run_case(manifest,motion,output,scenario,seed,sensor_seed,method,resume):
    directory=output/scenario/f'grasp_{seed}'/method;path=directory/'result.json'
    print(f'START {scenario} grasp={seed} {method}',flush=True)
    directory.mkdir(parents=True,exist_ok=True)
    (directory/'STARTED.json').write_text(json.dumps({'scenario':scenario,'grasp_seed':seed,'sensor_seed':sensor_seed,'controller':method})+'\n')
    if resume and path.exists():result=json.loads(path.read_text())
    else:
        offset=np.random.default_rng(seed).normal(0,manifest['predictor']['grasp_prior_std_m'],3)
        try:
            result=run(manifest['task'],directory,controller=method,nmpc_settings=manifest['nmpc'],
                uncertainty_settings=scenario_settings(manifest['sensor_base'],manifest['predictor'],scenario),sensor_seed=sensor_seed,
                risk_settings=manifest['risk'],grasp_offset_hand_m=offset,grasp_prediction_settings=manifest['predictor'],motion_covariance_model=motion,
                scene_config=manifest['scene'],reference_settings=manifest['reference'])
        except Exception as error:
            directory.mkdir(parents=True,exist_ok=True);result={'benchmark_case_status':'execution_error','success':False,'task_success':False,'numerical_failure':True,'exception':str(error)}
            path.write_text(json.dumps(result,indent=2)+'\n');(directory/'traceback.txt').write_text(traceback.format_exc())
    if not resume or 'benchmark_cpu_affinity' not in result:
        result['benchmark_cpu_affinity']=sorted(os.sched_getaffinity(0));path.write_text(json.dumps(result,indent=2)+'\n')
    row=case_metrics(result,directory,scenario,seed,sensor_seed,method,manifest['task']['control_period'])
    print(f"DONE task={row['task_success']} strict={row['success']} collision={row['collision']} rejections={row['optimizer_failures']}",flush=True)
    return row


def pair_worker(manifest,motion,output,index,seed,sensor_seed,cpu,events,resume):
    try:
        os.sched_setaffinity(0,{cpu})
        with (output/f'worker_{seed}.log').open('a',buffering=1) as log,contextlib.redirect_stdout(log),contextlib.redirect_stderr(log):
            print(f'PINNED logical_cpu={cpu}',flush=True)
            for i,scenario in enumerate(manifest['settings']['scenarios']):
                methods=manifest['settings']['methods']
                if (i+index)%2:methods=methods[::-1]
                for method in methods:events.put(('row',run_case(manifest,motion,output,scenario,seed,sensor_seed,method,resume)))
    except BaseException:
        events.put(('worker_error',{'grasp_seed':seed,'traceback':traceback.format_exc()}))


def worker_cpus(count):
    available=sorted(os.sched_getaffinity(0));selected=[];seen=set();verified=True
    for cpu in available:
        folder=Path(f'/sys/devices/system/cpu/cpu{cpu}/topology')
        try:key=((folder/'physical_package_id').read_text().strip(),(folder/'core_id').read_text().strip())
        except OSError:verified=False;break
        if key not in seen:seen.add(key);selected.append(cpu)
        if len(selected)>=count:break
    if not verified:selected=available[::max(1,len(available)//count)][:count]
    return selected[:count],verified


def execute_pairs(manifest,motion,output,resume):
    settings=manifest['settings'];cpus=manifest['execution']['logical_cpus'];context=multiprocessing.get_context('fork');events=context.Queue()
    rows=[];processes=[];started=[];errors=[];total=len(settings['scenarios'])*len(settings['grasp_seeds'])*2
    if len(cpus)<len(settings['grasp_seeds']):raise RuntimeError('One isolated CPU per paired seed required for this pilot')
    for i,(seed,sensor_seed) in enumerate(zip(settings['grasp_seeds'],settings['sensor_seeds'])):
        process=context.Process(target=pair_worker,args=(manifest,motion,output,i,seed,sensor_seed,cpus[i],events,resume))
        process.start();processes.append(process);started.append(time.monotonic())
    ordering=lambda r:(settings['scenarios'].index(r['scenario']),settings['grasp_seeds'].index(r['grasp_seed']),settings['methods'].index(r['controller']))
    interrupted=False
    try:
        while len(rows)<total:
            try:
                kind,value=events.get(timeout=2.)
                if kind=='row':
                    rows.append(value);rows.sort(key=ordering);save(output,rows)
                    print(f"DONE {len(rows)}/{total} {value['scenario']} grasp={value['grasp_seed']} {value['controller']} strict={value['success']} task={value['task_success']} collision={value['collision']} rejections={value['optimizer_failures']}",flush=True)
                else:errors.append(value);print('WORKER ERROR',value,flush=True)
            except queue.Empty:
                for i,process in enumerate(processes):
                    if process.is_alive() and time.monotonic()-started[i]>settings['worker_timeout_s']:
                        process.terminate();process.join(5.)
                        if process.is_alive():process.kill();process.join()
                        errors.append({'grasp_seed':settings['grasp_seeds'][i],'traceback':'Worker resource timeout'})
                if not any(p.is_alive() for p in processes):break
    except KeyboardInterrupt:
        interrupted=True;errors.append({'traceback':'Study manually interrupted; unfinished cases excluded from outcome summaries'})
    finally:
        for process in processes:
            if len(rows)==total:process.join(5.)
            if process.is_alive():process.terminate()
            process.join()
    present={(r['scenario'],r['grasp_seed'],r['controller']) for r in rows}
    for scenario in settings['scenarios']:
        for seed,sensor_seed in zip(settings['grasp_seeds'],settings['sensor_seeds']):
            for method in settings['methods']:
                if (scenario,seed,method) in present:continue
                directory=output/scenario/f'grasp_{seed}'/method
                path=directory/'result.json'
                try:result=json.loads(path.read_text())
                except (OSError,json.JSONDecodeError):
                    result={'benchmark_case_status':'interrupted' if (directory/'STARTED.json').exists() else 'not_attempted',
                            'exception':'No finished episode result; excluded from outcome summaries; see worker_errors.json'}
                rows.append(case_metrics(result,directory,scenario,seed,sensor_seed,method,manifest['task']['control_period']))
    (output/'worker_errors.json').write_text(json.dumps(errors,indent=2)+'\n');rows.sort(key=ordering)
    (output/'STATUS.json').write_text(json.dumps({'status':'interrupted' if interrupted else 'incomplete' if any(r['case_status']!='finished' for r in rows) else 'finished',
                                                 'planned_cases':total,'finished_cases':sum(r['case_status']=='finished' for r in rows)},indent=2)+'\n')
    return save(output,rows)


def run_study(settings,output,resume=False):
    if any(os.environ.get(name)!='1' for name in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']):raise ValueError('Set OPENBLAS_NUM_THREADS=1 and OMP_NUM_THREADS=1 before importing this runtime')
    load=lambda name:json.loads((CONFIG_DIR/name).read_text())
    if settings['methods']!=['belief-grasp-directional','belief-grasp-author-of']:raise ValueError('Matched pair required')
    if len(settings['grasp_seeds'])!=len(settings['sensor_seeds']) or not settings['grasp_seeds'] or len(set(settings['grasp_seeds']))!=len(settings['grasp_seeds']):raise ValueError('Unique paired seeds required')
    passage=json.loads((ROOT/settings['passage_config']).read_text());task=passage_task(load('task_config.json'),passage);task['name']=settings['study']
    scene=passage_scene(load('scene_config.json'),settings['width_m'],passage);predictor=load('grasp_prediction_config.json')
    sensor=load('uncertainty_config.json');sensor['process_force_std_n']=0.
    risk=load('belief_mpc_config.json');risk['horizon_risk_budget']=passage['horizon_risk_budget'];nmpc=load('nmpc_config.json')
    reference=json.loads((ROOT/settings['reference_config']).read_text());model_path=ROOT/passage['motion_covariance_model'];motion=json.loads(model_path.read_text())
    vendor=verify_vendor();extra=['docs/FRANKA_LITERATURE_SPEC.md','tests/test_franka_reference.py','requirements-franka-benchmark.txt',passage['motion_covariance_model'],'vendor/ofsmpc/UPSTREAM.json']
    extra.extend(str((VENDOR/name).relative_to(ROOT)) for name in vendor['files_sha256'])
    hashes=source_hashes(extra)
    cpus,physical_verified=worker_cpus(len(settings['grasp_seeds']))
    manifest={'settings':settings,'task':task,'scene':scene,'sensor_base':sensor,'predictor':predictor,'risk':risk,'nmpc':nmpc,'reference':reference,
              'runtime':{'python':platform.python_version(),'numpy':np.__version__,'scipy':scipy.__version__,'mujoco':mujoco.__version__,'casadi':casadi.__version__,
                         'compiler':subprocess.run(['gcc','--version'],check=True,capture_output=True,text=True).stdout.splitlines()[0]},
              'vendor':vendor,'motion_model_sha256':hashlib.sha256(model_path.read_bytes()).hexdigest(),'source_sha256':hashes}
    if settings['workers']!=len(settings['grasp_seeds']):raise ValueError('This protocol uses one worker per seed pair')
    manifest['execution']={'workers':len(cpus),'logical_cpus':cpus,'distinct_physical_cores_verified':physical_verified,
        'mode':'forked seed pairs; methods serial within each pair; balanced method order; one BLAS/OpenMP thread per worker; shared scene build/load lock'}
    manifest['integration_precheck']=integration_precheck(output,manifest,motion)
    if output.exists():
        if not resume or not (output/'manifest.json').exists() or json.loads((output/'manifest.json').read_text())!=manifest:raise RuntimeError('Use fresh output or unchanged-manifest resume')
    else:
        output.mkdir(parents=True);(output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');snapshot_sources(hashes,output/'source_snapshot')
    preflight=[]
    for seed in settings['grasp_seeds']:
        offset=np.random.default_rng(seed).normal(0,predictor['grasp_prior_std_m'],3)
        m,d,_,_,_=create_episode(task,grasp_offset_hand_m=offset,scene_config=scene)
        preflight.append({'grasp_seed':seed,**reset_wall_clearance(m,d)})
    (output/'reset_preflight.json').write_text(json.dumps(preflight,indent=2)+'\n')
    if any(r['minimum_robot_wall_distance_m']<passage['initial_robot_wall_clearance_m'] or r['minimum_object_wall_distance_m']<0 for r in preflight):raise RuntimeError('Invalid reset geometry')
    return execute_pairs(manifest,motion,output,resume)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--settings',type=Path,default=CONFIG_DIR/'franka_literature_study_config.json')
    parser.add_argument('--output',type=Path,default=ROOT/'outputs/runs/franka_literature_v1');parser.add_argument('--resume',action='store_true');args=parser.parse_args()
    run_study(json.loads(args.settings.read_text()),args.output,args.resume)
