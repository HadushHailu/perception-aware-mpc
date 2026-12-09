import json,hashlib,collections
from pathlib import Path
import numpy as np
from perception_mpc.analysis.manipulation_statistics import bootstrap_weights,paired_binary
from perception_mpc.analysis.multitask_statistics import contrast as paired_contrast
from functools import partial
def main():
    ROOT=Path.cwd(); src=ROOT/'outputs/covariance_multitask_evaluation_v1'; out=ROOT/'results/covariance_multitask_evaluation_analysis_v1';out.mkdir(exist_ok=True)
    rows=json.loads((src/'report.json').read_text()); frozen=json.loads((src/'frozen.json').read_text()); done=json.loads((src/'completion.json').read_text())
    assert done['status']=='evaluation_completed' and done['cases']==rows
    assert len(rows)==480 and [r['case_id'] for r in rows]==[r['case_id'] for r in frozen['cases']]
    assert len(set(r['case_id'] for r in rows))==480
    assert all(r['replay_check']['passed'] for r in rows)
    def digest(p):
     h=hashlib.sha256()
     with open(p,'rb') as f:
      for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
     return h.hexdigest()
    for r in rows:
     p=Path(r['archive']['path']);assert p.stat().st_size==r['archive']['bytes'];assert digest(p)==r['archive']['sha256'],str(p)
    print('All 480 archives verified',flush=True)
    weights=bootstrap_weights(30,10000,892000001)
    contrast=partial(paired_contrast, weights=weights)
    
    lookup={(r['task'],r['condition'],r['method'],r['pair_index']):r for r in rows}
    primary={};cells=[];missing=[]
    for task,conditions in [('passage',['nominal','noise_only','outage_only','combined']),('precision',['nominal','combined']),('stack',['nominal','combined'])]:
     for condition in conditions:
      f=[lookup[task,condition,'G-F',i] for i in range(30)];a=[lookup[task,condition,'G-A',i] for i in range(30)]
      def metric(rs,k):return [r['calibration']['metrics'][k] if r['calibration']['complete_window'] else np.nan for r in rs]
      coverage=contrast(metric(a,'absolute_coverage95_error'),metric(f,'absolute_coverage95_error'),1-.05/3 if condition=='combined' else .95)
      if condition=='combined':
       av=np.array(metric(a,'absolute_coverage95_error'));fv=np.array(metric(f,'absolute_coverage95_error'))
       lo=np.where(np.isfinite(av),av,0)-np.where(np.isfinite(fv),fv,.95)
       hi=np.where(np.isfinite(av),av,.95)-np.where(np.isfinite(fv),fv,0)
       primary[task]={**coverage,'evaluable':coverage['pairs']>=24,'all_30_missingness_bounds':[float(lo.mean()),float(hi.mean())]}
      c={'task':task,'condition':condition,'strict_protocol_success':paired_binary([r['status']=='passed' for r in a],[r['status']=='passed' for r in f]),'coverage_error':coverage}
      for method,rs in [('G-F',f),('G-A',a)]:
       c[method]={'episodes':30,'passed':sum(r['status']=='passed' for r in rs),'completed':sum(r['result']['completed'] for r in rs),'recorded_collision':sum(r['result']['collision'] for r in rs),'optimizer_rejections':sum(r['result']['optimizer']['failures'] for r in rs),'episodes_with_optimizer_rejections':sum(r['result']['optimizer']['failures']>0 for r in rs),'mean_command_ms':float(np.mean([r['result']['command_compute_mean_ms'] for r in rs]))}
      c['secondary_calibration']={k:contrast(metric(a,k),metric(f,k)) for k in ['mean_nees','rmse_mm','mean_volume95_mm3','mean_gaussian_nll']}
      c['coverage_levels']={m:{level:float(np.mean([r['calibration']['metrics']['coverage'][level] for r in rs if r['calibration']['complete_window']])) for level in ['0.5','0.8','0.9','0.95','0.99']} for m,rs in [('G-F',f),('G-A',a)]}
      eligible=[x['result']['completed'] and y['result']['completed'] for x,y in zip(a,f)]
      c['placement_error_mm_completed_pairs']=contrast([1000*r['result']['placement_error_xy_m'] if ok else np.nan for r,ok in zip(a,eligible)],[1000*r['result']['placement_error_xy_m'] if ok else np.nan for r,ok in zip(f,eligible)])
      c['minimum_forbidden_clearance_mm']=contrast([1000*r['minimum_clearance']['distance_m'] for r in a],[1000*r['minimum_clearance']['distance_m'] for r in f])
      cells.append(c)
    for r in rows:
     if not r['calibration']['complete_window']:missing.append({k:r[k] for k in ['case_id','calibration']}|{'termination':r['result'].get('controller_termination_reason')})
    fail=[]
    for r in rows:
     if r['status']=='passed':continue
     q=r['result'];fail.append({'case_id':r['case_id'],'task':r['task'],'condition':r['condition'],'method':r['method'],'completed':q['completed'],'placed':q['placed'],'collision':q['collision'],'optimizer_rejections':q['optimizer']['failures'],'termination':q.get('controller_termination_reason'),'placement_error_mm':1000*q['placement_error_xy_m'],'stack_final_second_passed':None if r['stack_stability'] is None else r['stack_stability']['passed']})
    result={'verification':{'episodes':480,'ordered_cases_match_freeze':True,'completion_matches_report':True,'physics_replay_all_passed':True,'archive_sha256_all_verified':True,'report_sha256':digest(src/'report.json'),'frozen_sha256':digest(src/'frozen.json')},'bootstrap':{'draws':10000,'seed':892000001,'unit':'whole seed block','primary_confidence':1-.05/3,'intervals':'percentile bootstrap, finite-sample approximate; secondary descriptive'},'primary':primary,'cells':cells,'missing_windows':missing,'failures':fail,'scope':'Frozen primary and aggregate application analysis. Phasewise raw-recording diagnostics, exposure audit, trajectories and media remain separate follow-up analyses.'}
    (out/'analysis.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    text=['# Independent multitask evaluation: primary and application results','', 'All 480 scheduled episodes completed; all archive SHA256 hashes and recorded physics replay checks verified. No new episodes were run.','', 'G-F = fixed measurement covariance; G-A = online adaptation. Negative primary differences favor adaptation. Intervals are approximate 98.3333% paired block-bootstrap percentile intervals (10,000 draws; seed 892000001), protecting three primary contrasts. Secondary intervals are descriptive.','', '| Task | Complete pairs | G-F absolute coverage error | G-A absolute coverage error | A−F (percentage points) | Adjusted interval (pp) |','|---|---:|---:|---:|---:|---|']
    for t,p in primary.items():text.append(f"| {t} | {p['pairs']} | {100*p['mean_G_F']:.2f}% | {100*p['mean_G_A']:.2f}% | {100*p['difference_A_minus_F']:.2f} | [{100*p['interval'][0]:.2f}, {100*p['interval'][1]:.2f}] |")
    text+=['','## All-case strict protocol success','', 'Includes task success, zero optimizer rejections, nonnegative forbidden clearance, and final-second stack score where applicable. It is stricter than merely completing the motion. Binary intervals use conservative simultaneous Clopper–Pearson discordance bounds and retain uncertainty with zero discordances.','', '| Task | Condition | G-F /30 | G-A /30 | A−F pp | 95% interval pp | A-only / F-only success |','|---|---|---:|---:|---:|---|---|']
    for c in cells:
     s=c['strict_protocol_success'];m=s['matched_counts'];text.append(f"| {c['task']} | {c['condition']} | {c['G-F']['passed']} | {c['G-A']['passed']} | {100*s['estimate']:.1f} | [{100*s['interval95'][0]:.1f}, {100*s['interval95'][1]:.1f}] | {m['first_only_success']} / {m['second_only_success']} |")
    text+=['','## Missingness and failures','',f"Incomplete calibration windows: {len(missing)}. Full case identifiers and failure records are in analysis.json. All-30 missingness bounds are bounds on the sample mean difference, not confidence intervals."]
    for t,p in primary.items():text.append(f"- {t}: all-30 missingness bounds {p['all_30_missingness_bounds']}; primary evaluable: {p['evaluable']}.")
    text += ['',f"Scientific failures: {len(fail)}; incomplete motions: {sum(not f['completed'] for f in fail)}; recorded collisions across all episodes: {sum(r['result']['collision'] for r in rows)}.",'','## Limits','',result['scope'],'','This fixed-base MuJoCo study uses an ideal initial grasp, synthetic sensing faults and offline closed-loop computation. It does not demonstrate real-time feasibility, real-camera robustness, calibrated collision probabilities, equivalence, or superiority to external published controllers. Better coverage error alone does not prove trustworthy uncertainty; inspect coverage levels, sharpness and log scores. Do not treat incomplete episodes as successful safety demonstrations.']
    text += ['', '## Interpretation', '',
        'Under combined faults, adaptation reduces absolute 95% coverage error in all three tasks, with every adjusted primary interval below zero. Passage has 29 complete pairs; its all-30 worst-case missingness bounds also remain negative.',
        '', 'This is correction of severe undercoverage toward conservative uncertainty, not exact calibration. Adaptive empirical 95% coverage is 99.81% for passage and 100% for precision and stacking. The adaptive ellipsoids are larger; RMSE and Gaussian negative log score also improve descriptively.',
        '', 'Combined-fault precision success increases from 6/30 to 18/30 (+40 percentage points; descriptive conservative 95% interval +3.9 to +64.9). This is a secondary result, not a multiplicity-adjusted primary success claim. Passage has no observed success change (27/30 each), which does not establish equivalence. Stacking increases from 24/30 to 28/30, but its interval includes zero.',
        '', 'Nominal precision success decreases from 25/30 to 23/30; no universal benefit is established. Precision and stacking share seeds and similar held-motion/sensing windows: their identical primary coverage-error values are not independent replications. Their NEES, RMSE and volume differ slightly.',
        '', 'Failure taxonomy: 48 precision placement failures; 10 stack placement failures; 8 passage placement failures; 8 passage early optimizer stops; 2 passage episodes placed successfully but failed the strict protocol because of optimizer rejections. These categories total 76. No recorded collisions occurred, but early stops preclude a general safety claim.',
        '', 'Of the 10 failed stack placements, 6 pass the final-second stability score and 4 fail it. A failed composite stability score alone does not establish collapse; raw support/contact diagnostics are needed for that distinction.',
        '', 'The present evidence supports task-dependent application benefit from the full adaptive pipeline. It does not isolate covariance margins from changed mean estimates. Full phasewise/exposure and mechanism analysis remains required before final paper claims.']
    (out/'REPORT.md').write_text('\n'.join(text)+'\n')
    print(json.dumps({'primary':primary,'success':[(c['task'],c['condition'],c['G-F']['passed'],c['G-A']['passed']) for c in cells],'missing':len(missing),'failures':len(fail)},indent=2))

if __name__ == "__main__":
    main()
