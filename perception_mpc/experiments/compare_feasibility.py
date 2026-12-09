"""Fresh paired feasibility pilot; keep strict outcomes and failed attempts."""
import argparse,json,hashlib,traceback
from pathlib import Path
import numpy as np
from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.simulation.experiment import run,create_episode
from perception_mpc.simulation.passage_scene import passage_scene,passage_task,reset_wall_clearance
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings,write_csv
from perception_mpc.experiments.compare_grasp_mpc import episode_metrics,summarize
from perception_mpc.experiments.compare_passage_widths import passage_metrics


def recovery_metrics(result,directory):
    path=directory/'optimizer.json';records=json.loads(path.read_text()) if path.exists() else []
    optimizations=[r for r in records if r.get('kind','optimizer')=='optimizer']
    return {'raw_stage_nonconvergences':sum(r.get('raw_solver_failures',not r['accepted']) for r in optimizations),
            'retry_updates':sum(any(s['stage']=='retry' for s in r.get('attempts',[])) for r in optimizations),
            'guard_rejections':sum(any(s.get('solver_converged',False) and not s.get('guard_passed',True) for s in r.get('attempts',[])) for r in optimizations),
            'recovery_updates':result.get('recovery_updates',0),'release_blocked_updates':result.get('release_blocked_updates',0),
            'termination_reason':result.get('controller_termination_reason'),
            'incomplete_no_observed_collision':not result.get('completed',False) and result.get('collision') is False,
            'arm_envelope':result.get('arm_collision_envelope',False)}


def make_report(rows):
    summaries=summarize(rows)
    for summary in summaries:
        group=[r for r in rows if (r['scenario'],r['controller'])==(summary['scenario'],summary['controller'])]
        for key in ['raw_stage_nonconvergences','retry_updates','guard_rejections','recovery_updates','release_blocked_updates','incomplete_no_observed_collision']:
            summary[key+'_total']=sum(r[key] for r in group)
        summary['termination_reasons']=[r['termination_reason'] for r in group if r['termination_reason']]
        summary['valid_passages']=sum(r['valid_traversal'] is True for r in group)
    pairs=[]
    baseline={(r['scenario'],r['grasp_seed']):r for r in rows if r['controller']=='belief-grasp-directional'}
    for row in rows:
        if row['controller']=='belief-grasp-directional' or (row['scenario'],row['grasp_seed']) not in baseline:continue
        base=baseline[row['scenario'],row['grasp_seed']]
        pairs.append({'scenario':row['scenario'],'grasp_seed':row['grasp_seed'],'controller':row['controller'],
                      'baseline_strict_success':base['success'],'candidate_strict_success':row['success'],
                      'baseline_completed':base['completed'],'candidate_completed':row['completed'],
                      'baseline_collision_observed':base['collision'],'candidate_collision_observed':row['collision'],
                      'baseline_rejected_solves':base['optimizer_failures'],'candidate_rejected_solves':row['optimizer_failures'],
                      'candidate_termination_reason':row['termination_reason']})
    return {'scope':'Feasibility/recovery pilot; original strict criterion retained; sampled kinematic guards are not safety certificates.',
            'runs':rows,'summary':summaries,'pairs':pairs}


def save(output,rows):
    report=make_report(rows);(output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    for name,values in [('runs',rows),('summary',report['summary']),('pairs',report['pairs'])]:write_csv(output/(name+'.csv'),values)
    return report


def run_study(settings,output,resume=False):
    load=lambda n:json.loads((CONFIG_DIR/n).read_text())
    if settings['methods']!=['belief-grasp-directional','belief-grasp-feasible-solver','belief-grasp-feasible']:raise ValueError('Matched baseline and two increments required')
    if len(settings['grasp_seeds'])!=len(settings['sensor_seeds']) or len(set(settings['grasp_seeds']))!=len(settings['grasp_seeds']):raise ValueError('Unique paired seeds required')
    passage=json.loads((ROOT/settings['passage_config']).read_text());task=passage_task(load('task_config.json'),passage);task['name']=settings['study']
    scene=passage_scene(load('scene_config.json'),settings['width_m'],passage)
    feasibility=json.loads((ROOT/settings['feasibility_config']).read_text());predictor=load('grasp_prediction_config.json')
    sensor=load('uncertainty_config.json');sensor['process_force_std_n']=0.
    risk=load('belief_mpc_config.json');risk['horizon_risk_budget']=passage['horizon_risk_budget'];nmpc=load('nmpc_config.json')
    model_path=ROOT/passage['motion_covariance_model'];motion=json.loads(model_path.read_text())
    hashes=source_hashes(['docs/FEASIBILITY_RECOVERY_SPEC.md','tests/test_feasible_grasp_mpc.py',passage['motion_covariance_model']])
    manifest={'settings':settings,'task':task,'scene':scene,'feasibility':feasibility,'predictor':predictor,'sensor_base':sensor,
              'risk':risk,'nmpc':nmpc,'motion_model_sha256':hashlib.sha256(model_path.read_bytes()).hexdigest(),'source_sha256':hashes}
    if output.exists():
        if not resume or not (output/'manifest.json').exists() or json.loads((output/'manifest.json').read_text())!=manifest:raise RuntimeError('Use fresh output or unchanged-manifest resume')
    else:
        output.mkdir(parents=True);(output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');snapshot_sources(hashes,output/'source_snapshot')
    preflight=[]
    for seed in settings['grasp_seeds']:
        offset=np.random.default_rng(seed).normal(0,predictor['grasp_prior_std_m'],3)
        model,data,_,_,_=create_episode(task,grasp_offset_hand_m=offset,scene_config=scene)
        preflight.append({'grasp_seed':seed,**reset_wall_clearance(model,data)})
    (output/'reset_preflight.json').write_text(json.dumps(preflight,indent=2)+'\n')
    if any(r['minimum_robot_wall_distance_m']<passage['initial_robot_wall_clearance_m'] or r['minimum_object_wall_distance_m']<0 for r in preflight):raise RuntimeError('Reset fixture invalid')
    rows=[];total=len(settings['methods'])*len(settings['scenarios'])*len(settings['grasp_seeds'])
    for scenario in settings['scenarios']:
        for seed,sensor_seed in zip(settings['grasp_seeds'],settings['sensor_seeds']):
            offset=np.random.default_rng(seed).normal(0,predictor['grasp_prior_std_m'],3)
            for method in settings['methods']:
                directory=output/scenario/f'grasp_{seed}'/method;path=directory/'result.json'
                print(f'START {len(rows)+1}/{total} {scenario} grasp={seed} {method}',flush=True)
                if resume and path.exists():result=json.loads(path.read_text())
                else:
                    try:
                        result=run(task,directory,controller=method,nmpc_settings=nmpc,uncertainty_settings=scenario_settings(sensor,predictor,scenario),
                            sensor_seed=sensor_seed,risk_settings=risk,grasp_offset_hand_m=offset,grasp_prediction_settings=predictor,
                            motion_covariance_model=motion,scene_config=scene,feasibility_settings=feasibility)
                    except Exception as error:
                        directory.mkdir(parents=True,exist_ok=True);result={'success':False,'task_success':False,'numerical_failure':True,'exception':str(error)}
                        path.write_text(json.dumps(result,indent=2)+'\n');(directory/'traceback.txt').write_text(traceback.format_exc())
                row=episode_metrics(result,directory,{'scenario':scenario,'controller':method,'grasp_seed':seed,'sensor_seed':sensor_seed})
                row.update(passage_metrics(result));row.update(recovery_metrics(result,directory));rows.append(row);save(output,rows)
                print(f"DONE {len(rows)}/{total} strict={row['success']} completed={row['completed']} collision={row['collision']} rejections={row['optimizer_failures']} termination={row['termination_reason']}",flush=True)
    return save(output,rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--settings',type=Path,default=CONFIG_DIR/'feasibility_study_config.json')
    parser.add_argument('--output',type=Path,default=ROOT/'outputs/runs/feasibility_recovery_v1');parser.add_argument('--resume',action='store_true');args=parser.parse_args()
    run_study(json.loads(args.settings.read_text()),args.output,args.resume)
