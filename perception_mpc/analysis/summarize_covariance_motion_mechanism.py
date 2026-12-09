"""Paired, descriptive diagnostics; independent unit is the frozen seed block."""
from pathlib import Path
import argparse, json, hashlib
import numpy as np
try:
 from perception_mpc.analysis.analyze_covariance_motion_mechanism import DEFAULT, verify_alignment
except ModuleNotFoundError:
 from analyze_covariance_motion_mechanism import DEFAULT, verify_alignment

def contrast(values):
 """Bootstrap independent block summaries, never individual time samples."""
 v=np.asarray(values,dtype=float);assert v.ndim==1 and len(v)>0 and np.isfinite(v).all()
 draws=np.random.default_rng(98173).integers(0,len(v),(10000,len(v)))
 ci=np.quantile(v[draws].mean(axis=1),[.025,.975])
 return dict(n_blocks=len(v),mean=float(v.mean()),median=float(np.median(v)),minimum=float(v.min()),maximum=float(v.max()),interval95=ci.tolist(),values=v.tolist())
def mean(x):return float(np.mean(x))
def norm(x):return np.linalg.norm(x,axis=-1)
def window_metrics(f,a,mask):
 out={};plans=mask&f['has_plan']&a['has_plan'];assert np.array_equal(f['has_plan'],a['has_plan'])
 out['ticks']=int(mask.sum());out['plans']=int(plans.sum());out['holds']=int((mask&a['paused']).sum())
 for metric,field in [('posterior_mean_separation_mm','posterior'),('command_target_separation_mm','command_tool'),('executed_next_tool_separation_mm','tool_next'),('executed_next_payload_separation_mm','payload_next')]:
  out[metric]=mean(norm(a[field][mask]-f[field][mask])*1000)
  out[metric.replace('_mm','_peak_mm')]=float(np.max(norm(a[field][mask]-f[field][mask])*1000))
 out['command_increment_separation_mm']=mean(norm((a['command_tool']-a['tool_start']-f['command_tool']+f['tool_start'])[mask])*1000)
 out['joint_target_separation_rad']=mean(norm(a['command_q'][mask]-f['command_q'][mask]))
 for method,d in [('F',f),('A',a)]:
  out['posterior_spread_'+method+'_mm']=mean(np.sqrt(np.trace(d['covariance'][mask],axis1=1,axis2=2))*1000)
  out['position_rmse_'+method+'_mm']=float(np.sqrt(np.mean(np.sum(d['error'][mask]**2,axis=1)))*1000)
  out['servo_target_error_'+method+'_mm']=mean(norm(d['command_tool'][mask]-d['tool_next'][mask])*1000)
  out['payload_clearance_min_'+method+'_mm']=float(d['payload_clearance'][mask].min())
  out['global_clearance_min_'+method+'_mm']=float(d['minimum_clearance'][mask].min())
 for field in ['payload_clearance','minimum_clearance']:
  out[field+'_mean_difference_mm']=mean(a[field][mask]-f[field][mask])
  out[field+'_minimum_difference_mm']=float(a[field][mask].min()-f[field][mask].min())
 if plans.any():
  out['planned_ticks_executed_next_tool_separation_mm']=mean(norm(a['tool_next'][plans]-f['tool_next'][plans])*1000)
  out['planned_ticks_executed_next_payload_separation_mm']=mean(norm(a['payload_next'][plans]-f['payload_next'][plans])*1000)
  out['margin_max_difference_mm']=mean(a['margin_max'][plans]-f['margin_max'][plans])
  for method,d in [('F',f),('A',a)]:
   out['margin_max_'+method+'_mm']=mean(d['margin_max'][plans])
   out['near_active_'+method+'_percent']=mean(d['slack_min'][plans]<=1.)*100
   out['near_active_'+method+'_count']=int(np.sum(d['slack_min'][plans]<=1.))
  for stage in range(3):
   out[f'plan_stage{stage+1}_tool_separation_mm']=mean(norm(a['plan_tool'][plans,stage]-f['plan_tool'][plans,stage])*1000)
   out[f'plan_stage{stage+1}_estimated_payload_separation_mm']=mean(norm(a['plan_estimated_payload'][plans,stage]-f['plan_estimated_payload'][plans,stage])*1000)
   out[f'margin_stage{stage+1}_difference_mm']=mean(a['margin_stage'][plans,stage]-f['margin_stage'][plans,stage])
  out['first_joint_velocity_separation_rad_s']=mean(norm(a['candidate_controls'][plans,0]-f['candidate_controls'][plans,0]))
 return out

def summarize(output):
 manifest=json.loads((output/'manifest.json').read_text());protocol=json.loads((output/'protocol.json').read_text())
 assert hashlib.sha256((output/'data.npz').read_bytes()).hexdigest()==manifest['data_sha256']
 data=np.load(output/'data.npz',allow_pickle=False);cases={r['case_id']:r for r in manifest['cases']};pairs=[];series={};hold=[]
 for condition in ['S0','S2']:
  time_metrics=[]
  for block in range(1,31):
   ids=[f'{condition}_p{block:02d}_G-{m}' for m in ['F','A']]
   f,a=[{key.split('__')[1]:data[key] for key in data.files if key.startswith(cid+'__')} for cid in ids]
   verify_alignment(f,a);assert np.array_equal(f['held'],a['held']);assert np.array_equal(f['has_plan'],a['has_plan'])
   # The first stage exactly equals the target actually applied at each optimized tick.
   plan=a['has_plan'];assert np.max(np.abs(a['plan_tool'][plan,0]-a['command_tool'][plan]))<1e-10
   assert np.max(np.abs(f['plan_tool'][plan,0]-f['command_tool'][plan]))<1e-10
   windows={}
   for name,(start,end) in protocol['windows'].items():
    mask=(a['time']>=start-1e-8)&(a['time']<end-1e-8)
    windows[name]=window_metrics(f,a,mask)
   for phase in ['lift','transfer','lower','release','retreat','settle']:
    mask=a['phase']==phase;assert mask.any();windows['phase_'+phase]=window_metrics(f,a,mask)
   pairs.append(dict(condition=condition,block=block,windows=windows,strict_success_F=cases[ids[0]]['strict_success'],strict_success_A=cases[ids[1]]['strict_success']))
   tm={'time':a['time'],'paused':a['paused'],'has_plan':plan,'margin_difference_mm':a['margin_max']-f['margin_max'],
       'posterior_mean_separation_mm':norm(a['posterior']-f['posterior'])*1000,'command_separation_mm':norm(a['command_tool']-f['command_tool'])*1000,
       'stage3_separation_mm':norm(a['plan_tool'][:,2]-f['plan_tool'][:,2])*1000,
       'tool_next_separation_mm':norm(a['tool_next']-f['tool_next'])*1000,'payload_next_separation_mm':norm(a['payload_next']-f['payload_next'])*1000,
       'payload_clearance_difference_mm':a['payload_clearance']-f['payload_clearance']}
   time_metrics.append(tm)
   if condition=='S2':
    indices=np.flatnonzero(a['paused']);assert np.array_equal(indices,np.arange(44,54))
    assert not plan[indices].any()
    h={'block':block,'start_s':4.4,'resume_s':5.4}
    for method,d in [('F',f),('A',a)]:
     assert np.max(np.abs(d['command_q'][indices]-d['command_q'][43]))<1e-12
     for obj in ['tool','payload']:
      h[f'{obj}_net_displacement_{method}_mm']=float(norm(d[obj+'_next'][53]-d[obj+'_start'][44])*1000)
     h[f'held_command_max_change_{method}_rad']=float(np.max(np.abs(d['command_q'][indices]-d['command_q'][43])))
    hold.append(h)
   # Reproduce saved margin summaries exactly before using new diagnostics.
   for d,cid in [(f,ids[0]),(a,ids[1])]:
    mask=(d['time']>=1.5-1e-8)&(d['time']<7-1e-8)&d['has_plan'];saved=cases[cid]['reported_margin_windows']['noise']
    assert mask.sum()==saved['accepted_plans']
    assert abs(np.mean(d['margin_max'][mask])-saved['mean_max_margin_mm'])<1e-10
    assert int(np.sum(d['slack_min'][mask]<=1))==saved['active_object_updates']
  series[condition]={k:np.array([v[k] for v in time_metrics]).tolist() for k in time_metrics[0]}
 aggregated={}
 for condition in ['S0','S2']:
  rows=[r for r in pairs if r['condition']==condition];aggregated[condition]={}
  for w in rows[0]['windows']:
   aggregated[condition][w]={key:contrast([r['windows'][w][key] for r in rows]) for key in rows[0]['windows'][w]}
 from collections import Counter
 minima={condition:{'geometry':dict(Counter(r['minimum_geometry'] for r in cases.values() if r['condition']==condition)),
                    'phase':dict(Counter(r['minimum_phase'] for r in cases.values() if r['condition']==condition))} for condition in ['S0','S2']}
 result={'scope':protocol['status'],'alignment_verified_pairs':len(pairs),'retained_failed_episodes':sum(not r['strict_success'] for r in cases.values()),'new_episodes':0,'new_optimizations':0,
         'statistics':'Descriptive 95% whole-block percentile bootstrap, 10,000 draws, seed 98173; no multiple-endpoint confirmatory claim. Norms are separations, not treatment benefits.',
         'aggregated':aggregated,'pairs':pairs,'hold':hold,'episode_minimum_locations':minima,
         'validation':{'all_saved_primary_margin_summaries_reproduced':True,'applied_targets_match_first_planned_stage':True,'time_phase_reference_and_guard_alignment_verified':True,'hold_commands_unchanged_within_method':True,'max_fk_error_m':max(r['fk_error_m'] for r in cases.values()),'source_files_verified':len(manifest['sources'])}}
 (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
 # JSON uses null for missing plans during holds and after release, never fictitious zero effects.
 def finite(x):
  if isinstance(x,dict):return {k:finite(v) for k,v in x.items()}
  if isinstance(x,list):return [finite(v) for v in x]
  if isinstance(x,float) and not np.isfinite(x):return None
  return x
 (output/'timeseries.json').write_text(json.dumps(finite(series),separators=(',',':'),allow_nan=False)+'\n')
 for w in ['primary','before_hold','hold','resumed','phase_transfer','phase_lower']:
  print('\nS2',w)
  for key in ['margin_max_difference_mm','plan_stage1_tool_separation_mm','plan_stage3_tool_separation_mm','command_target_separation_mm','executed_next_tool_separation_mm','executed_next_payload_separation_mm','payload_clearance_minimum_difference_mm']:
   x=aggregated['S2'][w].get(key)
   if x:print(key,round(x['mean'],6),[round(v,6) for v in x['interval95']])
 print('Minimum locations',minima)
 print('Hold displacement', {k:mean([h[k] for h in hold]) for k in hold[0] if 'displacement' in k})
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=DEFAULT);args=parser.parse_args();summarize(args.output)
