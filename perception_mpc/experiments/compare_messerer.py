"""Reproduce the author robot example and compare explicit clearance transfers."""
import argparse
import csv
import hashlib
import json
import platform
import traceback
from pathlib import Path

import casadi
import numpy as np
import scipy

from perception_mpc.benchmarks.messerer import (make_problem,make_solver,reset_solver,run_episode,
                                              episode_metrics,verify_vendor,VENDOR)
from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
def write_csv(path,rows):
    if not rows:return
    fields=list(dict.fromkeys(k for row in rows for k in row))
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(rows)



def json_value(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    raise TypeError(type(value).__name__)


def summarize(rows):
    summaries=[]
    for method in dict.fromkeys(r['method'] for r in rows):
        group=[r for r in rows if r['method']==method];n=len(group);safe=sum(r['safe_completed'] for r in group)
        z=1.959963984540054;p=safe/n;den=1+z*z/n
        center=(p+z*z/(2*n))/den;half=z*np.sqrt(p*(1-p)/n+z*z/(4*n*n))/den
        summary={'method':method,'runs':n,'completed':sum(r['complete'] for r in group),'safe_completed':safe,
                 'safe_completion_wilson_95':[max(0.,center-half),min(1.,center+half)],
                 'violation_observed_runs':sum(r['violation_observed'] for r in group),
                 'solver_failed_runs':sum(r['solver_failed'] for r in group),
                 'nonfinite_runs':sum(r['nonfinite'] for r in group),
                 'incomplete_physical_outcomes':sum(not r['complete'] for r in group),
                 'deadline_misses':sum(r['deadline_misses'] for r in group)}
        for key in ['minimum_rx_m','final_rx_m','final_abs_ry_m','position_estimation_rmse_m','task_cost',
                    'realized_penalized_cost','mean_solve_ms','p95_solve_ms']:
            # A short failed trajectory is not a cheap/good completed trajectory.
            values=[r[key] for r in group if r['complete'] and r[key] is not None]
            summary[key+'_mean_completed']=float(np.mean(values)) if values else None
            summary[key+'_valid_completed_runs']=len(values)
        summaries.append(summary)
    pairs=[]
    reference={r['seed']:r for r in rows if r['method']=='author_output_feedback'}
    for row in rows:
        if row['method'] not in ['of_project_spectral_xy','of_project_directional'] or row['seed'] not in reference:continue
        base=reference[row['seed']]
        pair={'seed':row['seed'],'method':row['method'],'safe_completion_difference':int(row['safe_completed'])-int(base['safe_completed']),
              'candidate_complete':row['complete'],'reference_complete':base['complete']}
        for key in ['task_cost','realized_penalized_cost','minimum_rx_m','mean_solve_ms']:
            pair[key+'_difference']=(row[key]-base[key]) if row['complete'] and base['complete'] else None
        pairs.append(pair)
    return {'scope':'Author setup reproduction and clearance-rule transfer; not full Franka controller superiority.',
            'runs':rows,'summary':summaries,'paired_differences':pairs}


def save_report(output,rows):
    report=summarize(rows);(output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    for name,values in [('runs',rows),('summary',report['summary']),('pairs',report['paired_differences'])]:write_csv(output/(name+'.csv'),values)
    return report


def run_study(settings,output,resume=False):
    allowed=['author_nominal','author_open_loop','author_output_feedback','of_project_spectral_xy','of_project_directional']
    if settings['methods']!=allowed or not settings['seeds'] or len(set(settings['seeds']))!=len(settings['seeds']):raise ValueError('Predeclared methods and unique seeds required')
    if settings['violation_tolerance_m']!=0. or not 0<settings['horizon_risk_budget']<1:
        raise ValueError('Primary reproduction uses exact rx<0 violation scoring and valid risk allocation')
    provenance=verify_vendor()
    if provenance['commit']!=settings['source_commit']:raise ValueError('Unexpected source commit')
    params,dynamics,measurement,ekf=make_problem()
    extras=['docs/MESSERER_BENCHMARK_SPEC.md','tests/test_messerer_benchmark.py','requirements-literature.txt','requirements-literature-lock.txt']
    extras += [str(p.relative_to(ROOT)) for p in VENDOR.rglob('*') if p.is_file() and '__pycache__' not in p.parts]
    hashes=source_hashes(extras)
    manifest=json.loads(json.dumps({'settings':settings,'author_params':params,'author_provenance':provenance,
              'source_sha256':hashes,'runtime':{'python':platform.python_version(),'numpy':np.__version__,
              'scipy':scipy.__version__,'casadi':casadi.__version__},
              'differences_from_paper':['Current pinned dependency versions; original code and parameters unchanged.',
              'Fresh paired seeds; seeded RNG replaces unspecified original random draws.',
              'Headless runner saves JSON and solver timing; no state-violation early stop.',
              'Experimental variants add hard state constraints to the original output-feedback NLP.']},default=json_value))
    if output.exists():
        if not resume or not (output/'manifest.json').is_file() or json.loads((output/'manifest.json').read_text())!=manifest:raise RuntimeError('Use a fresh output or resume identical manifest')
    else:
        output.mkdir(parents=True);(output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');snapshot_sources(hashes,output/'source_snapshot')
    solvers={}
    # Original example initializes every uncertainty-aware solver from nominal OCP.
    nominal=make_solver('author_nominal',params,dynamics,measurement)
    stationary=(np.repeat(params['x0bar'][:,None],params['N']+1,axis=1),np.zeros((params['nu'],params['N'])))
    reset_solver(nominal,params,stationary)
    if not nominal.solve():raise RuntimeError('Nominal initial OCP failed')
    warm=tuple(np.copy(x) for x in nominal.get_sol())
    solvers['author_nominal']=nominal
    for method in settings['methods'][1:]:solvers[method]=make_solver(method,params,dynamics,measurement,settings['horizon_risk_budget'])
    rows=[];total=len(settings['seeds'])*len(settings['methods'])
    for seed in settings['seeds']:
        rng=np.random.default_rng(seed)
        draws={'initial':rng.standard_normal(params['nw']).tolist(),
               'process':rng.standard_normal((settings['closed_loop_steps'],params['nw'])).tolist(),
               'measurement':rng.standard_normal((settings['closed_loop_steps'],params['nv'])).tolist()}
        drawpath=output/f'seed_{seed}'/'noise.json';drawpath.parent.mkdir(exist_ok=True);drawpath.write_text(json.dumps(draws,indent=2)+'\n')
        digest=hashlib.sha256(drawpath.read_bytes()).hexdigest()
        for method in settings['methods']:
            directory=output/f'seed_{seed}'/method;directory.mkdir(exist_ok=True);path=directory/'episode.json'
            print(f'START {len(rows)+1}/{total} seed={seed} {method}',flush=True)
            if resume and path.is_file():episode=json.loads(path.read_text())
            else:
                try:
                    initial=stationary if method=='author_nominal' else warm
                    reset_solver(solvers[method],params,initial)
                    episode=run_episode(solvers[method],params,dynamics,measurement,ekf,draws,settings['closed_loop_steps'])
                except Exception as error:
                    # Preserve the failure without inventing a safe completed trajectory.
                    episode={'status':'solver_failed','exception':str(error),'states':[(params['x0bar']+np.linalg.cholesky(params['P0bar'])@draws['initial']).tolist()],
                             'estimates':[params['x0bar'].tolist()],'covariances':[params['P0bar'].tolist()],'controls':[],'solves':[]}
                    (directory/'traceback.txt').write_text(traceback.format_exc())
                path.write_text(json.dumps(episode,indent=2,allow_nan=False)+'\n')
            row={'seed':seed,'method':method,'noise_sha256':digest,**episode_metrics(episode,params,settings['closed_loop_steps'])}
            rows.append(row);save_report(output,rows)
            print(f"DONE {len(rows)}/{total} complete={row['complete']} violation={row['violation_observed']} min_x={row['minimum_rx_m']:.4f} solve_ms={row['mean_solve_ms']}",flush=True)
    return save_report(output,rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--settings',type=Path,default=CONFIG_DIR/'messerer_comparison_config.json')
    parser.add_argument('--output',type=Path,default=ROOT/'outputs/runs/messerer_comparison_v1');parser.add_argument('--resume',action='store_true')
    args=parser.parse_args();run_study(json.loads(args.settings.read_text()),args.output,args.resume)
