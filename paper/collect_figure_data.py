"""Extract figure data from the local frozen result archives; run only in the repository."""
from pathlib import Path
import json,gzip,hashlib
import numpy as np
root=Path(__file__).resolve().parent.parent
p=root/'results/covariance_payload_evaluation_complete_v1'
sources={}
def read(path,gz=False):
 sources[str(path.relative_to(root))]=hashlib.sha256(path.read_bytes()).hexdigest()
 with (gzip.open(path,'rt') if gz else path.open()) as f:return json.load(f)
a=read(p/'analysis.json');rows=read(p/'report.json')['runs'];s2=sorted([r for r in rows if r['condition']=='S2'],key=lambda r:(r['pair_index'],r['pipeline']))
assert len(s2)==60 and all(r['exposure']['passed'] for r in s2)
paired=[];passage=[]
for i in range(30):
 pair={r['pipeline']:r for r in s2 if r['pair_index']==i}
 assert set(pair)=={'G-F','G-A'}
 vals={m:100*pair[m]['windows']['noise']['metrics']['mean_seed_absolute_coverage95_error'] for m in pair}
 paired.append({'block':i+1,'fixed_error_pp':vals['G-F'],'adaptive_error_pp':vals['G-A'],'difference_pp':vals['G-A']-vals['G-F']})
 for m,r in pair.items():
  c={v['plane']:v['time_s'] for v in r['passage']['crossings']}
  assert r['windows']['noise']['complete_window'] and r['windows']['noise']['updates']==55
  assert len(r['exposure']['outage_missing_ticks_s'])==8 and r['exposure']['outage_onset']['overlaps_passage']
  passage.append({'block':i+1,'method':m,'center_entry_s':c['entry'],'center_exit_s':c['exit'],'footprint_overlap_at_outage_onset':True})
assert np.isclose(np.mean([r['difference_pp'] for r in paired]),a['primary']['estimate']*100,atol=1e-10)
timeseries={}
for m in ['G-F','G-A']:
 bytime={}
 for r in s2:
  if r['pipeline']!=m:continue
  for u in read(p/'episodes'/r['case_id']/'calibration_updates.json.gz',True):
   if u['held'] and u['time_s']<=8.5+1e-8:bytime.setdefault(round(u['time_s'],8),[]).append(u)
 timeseries[m]=[]
 for t,updates in sorted(bytime.items()):
  timeseries[m].append({'time_s':t,'rmse_mm':float(1000*np.sqrt(np.mean([u['squared_error_m2'] for u in updates]))),'sqrt_mean_trace_mm':float(1000*np.sqrt(np.mean([np.trace(u['posterior_covariance_m2']) for u in updates]))),'coverage95':float(np.mean([u['nees']<=7.814727903251179 for u in updates])),'blocks':len(updates)})
probe=read(root/'results/covariance_margin_check_v4/margin_only_replay.json')
gate=read(root/'results/covariance_margin_check_v4/mechanism_gate.json')
assert probe['passed'] and gate['passed'] and probe['optimizer_probes']==2
probes=[]
for v in probe['probes']:
 probes.append({'covariance_scale':v['covariance_scale'],'selected_wall_margins_mm':(1000*np.array(v['margins_m'])[gate['selected_obstacle']]).tolist(),'projected_positions_mm':(1000*np.array(v['predicted_object_positions_m'])@np.array(gate['normal'])).tolist()})
assert np.isclose(probes[1]['projected_positions_mm'][2]-probes[0]['projected_positions_mm'][2],1000*gate['signed_outward_position_change_m'])
data={'scope':'Saved evidence only; fresh comparison and retired-state probe kept separate. No new episodes or optimizations.', 'primary':{'estimate_pp':100*a['primary']['estimate'],'interval95_pp':[100*v for v in a['primary']['interval95']],'independent_blocks':30,'bootstrap_draws':10000},'paired_calibration':paired,'passage':passage,'timeseries':timeseries,'probe':{'time_s':probe['selected_time_s'],'selected_stage':gate['selected_stage']+1,'normal':gate['normal'],'signed_outward_change_mm':1000*gate['signed_outward_position_change_m'],'probes':probes},'source_sha256':sources}
(root/'paper/figure_data.json').write_text(json.dumps(data,indent=2)+'\n')
print('Validated 60 fault cases, 30 primary contrasts, two saved optimizer probes; source files:',len(sources))
