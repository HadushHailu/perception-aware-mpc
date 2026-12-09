"""Frozen paired analysis for the 30-block payload study."""
import json
from pathlib import Path
import numpy as np
from perception_mpc.analysis.manipulation_statistics import bootstrap_weights,paired_continuous,paired_binary,binomial_interval
from perception_mpc.experiments.prepare_covariance_payload_evaluation import missing_coverage_error_bounds
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.simulation.recording import sha256


def analyze_rows(frozen,rows):
    expected={c['case_id']:c for c in frozen['cases']}
    if len(rows)!=120 or len({r['case_id'] for r in rows})!=120 or set(expected)!={r['case_id'] for r in rows}:raise ValueError('Complete unique 120-case dataset required')
    for r in rows:
        if any(r[k]!=expected[r['case_id']][k] for k in ['pair_index','grasp_seed','sensor_seed','pipeline','condition']):raise ValueError('Pair metadata mismatch')
    cfg=frozen['config']['analysis'];weights=bootstrap_weights(30,cfg['bootstrap_draws'],cfg['bootstrap_seed'])
    groups={(c,p):sorted([r for r in rows if r['condition']==c and r['pipeline']==p],key=lambda r:r['pair_index']) for c in ['S0','S2'] for p in ['G-F','G-A']}
    cells=[];contrasts=[]
    scalar_keys=['mean_squared_error_m2','coverage_0.5','coverage_0.8','coverage_0.9','coverage_0.95','coverage_0.99','mean_seed_absolute_coverage95_error','mean_NEES','mean_volume95_mm3','mean_logdet_P','mean_Gaussian_NLL']
    def array(group,window,key):return [r['windows'][window]['metrics'][key] if r['windows'][window]['complete_window'] and r['windows'][window]['metrics'] is not None else np.nan for r in group]
    for (condition,pipeline),g in groups.items():
        successes=sum(bool(r['strict_physical_success']) for r in g)
        windows={}
        for window in cfg['windows']:
            metrics={}
            for key in scalar_keys:
                a=array(g,window,key);metrics['RMSE_mm' if key=='mean_squared_error_m2' else key]=paired_continuous([a],[1],weights,rmse=key=='mean_squared_error_m2')
            directional={}
            for key in ['whitened_mean','whitened_second_moment','directional_normalized_MSE','directional_coverage95']:
                values=[r['windows'][window]['metrics'][key] for r in g if r['windows'][window]['complete_window'] and r['windows'][window]['metrics']]
                directional[key]=np.mean(values,axis=0).tolist() if values else None
            windows[window]=dict(metrics=metrics,descriptive_directional=directional,complete_pairs_individual=sum(r['windows'][window]['complete_window'] for r in g),updates_by_seed=[r['windows'][window]['updates'] for r in g])
        cells.append(dict(condition=condition,pipeline=pipeline,successes=successes,count=30,success_interval95=binomial_interval(successes,30),completed=sum(r['completed'] for r in g),
            optimizer_rejections=sum(r['optimizer_rejections'] for r in g),optimizer_calls=sum(r['optimizer_calls'] for r in g),
            exposure_passes=sum(r['exposure']['passed'] for r in g),windows=windows,
            mean_placement_mm=float(np.mean([r['placement_error_xy_mm'] for r in g if r['placement_error_xy_mm'] is not None])),
            all_minimum_clearances_mm=[r['minimum_forbidden_clearance_mm'] for r in g],
            all_duration_s=[r['duration_s'] for r in g],all_placement_error_mm=[r['placement_error_xy_mm'] for r in g]))
    for condition in ['S0','S2']:
        a,b=groups[condition,'G-A'],groups[condition,'G-F']
        effects=dict(success=paired_binary([r['strict_physical_success'] for r in a],[r['strict_physical_success'] for r in b]))
        for key in ['placement_error_xy_mm','minimum_forbidden_clearance_mm','duration_s']:
            values=[[r[key] if r['completed'] and r[key] is not None else np.nan for r in g] for g in [a,b]]
            effects[key]=paired_continuous(values,[1,-1],weights)
        for window in cfg['windows']:
            for key in scalar_keys:
                effects[window+'__'+('RMSE_mm' if key=='mean_squared_error_m2' else key)]=paired_continuous([array(g,window,key) for g in [a,b]],[1,-1],weights,rmse=key=='mean_squared_error_m2')
        exposed=[i for i in range(30) if a[i]['exposure']['passed'] and b[i]['exposure']['passed']]
        effects['exposed_pair_success_sensitivity']=paired_binary([a[i]['strict_physical_success'] for i in exposed],[b[i]['strict_physical_success'] for i in exposed]) if exposed else None
        effects['exposed_pair_indices']=exposed
        effects['coverage_missingness_bounds']=missing_coverage_error_bounds(array(a,'noise','mean_seed_absolute_coverage95_error'),array(b,'noise','mean_seed_absolute_coverage95_error'))
        contrasts.append(dict(condition=condition,effects=effects))
    s2=next(r['effects'] for r in contrasts if r['condition']=='S2')
    primary=s2['noise__mean_seed_absolute_coverage95_error']
    return dict(status='complete',robot_episodes=120,independent_pairs=30,cells=cells,contrasts=contrasts,primary=primary,
        primary_minimum_complete_pairs_passed=primary['eligible_seed_blocks']>=24,
        full_pair_missingness_bounds=s2['coverage_missingness_bounds'],application_primary=s2['success'],
        exposure_threshold_passed=len(s2['exposed_pair_indices'])>=24,
        optimizer_calls=sum(r['optimizer_calls'] for r in rows),optimizer_rejections=sum(r['optimizer_rejections'] for r in rows),
        failures=[dict(case_id=r['case_id'],reasons=r['failure_reasons'],minimum_clearance_mm=r['minimum_forbidden_clearance_mm'],duration_s=r['duration_s']) for r in rows if not r['strict_physical_success']],
        scope='Paired seed blocks; secondary intervals descriptive; missingness bounds are not confidence intervals')


def analyze(path):
    path=Path(path);frozen=json.loads((path/'frozen.json').read_text());ledger=json.loads((path/'ledger.json').read_text())
    if len(ledger)!=120 or any(r['status']!='completed' for r in ledger):raise ValueError('Incomplete collection')
    rows=[]
    for item in ledger:
        p=path/'episodes'/item['case_id']
        if sha256(p/'case_summary.json')!=item['summary_sha256'] or sha256(p/'calibration_updates.json.gz')!=item['posterior_sha256']:raise ValueError('Case checksum changed')
        rows.append(json.loads((p/'case_summary.json').read_text()))
    result=analyze_rows(frozen,rows);write_json(path/'analysis.json',result);return result

if __name__=='__main__':
    import sys
    result=analyze(sys.argv[1]);print(json.dumps({k:v for k,v in result.items() if k not in ['cells','contrasts','failures']},indent=2))
