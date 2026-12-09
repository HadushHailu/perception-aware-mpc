"""Independent cross-check against the previously archived geometry summaries."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from perception_mpc.analysis.analyze_covariance_motion_mechanism import ROOT,DEFAULT,ARCHIVE

def verify(output):
 summary=json.loads((output/'summary.json').read_text());manifest=json.loads((output/'manifest.json').read_text())
 differences=[];times=[];locations=[]
 for block in range(1,31):
  values=[]
  for method in ['F','A']:
   p=ARCHIVE/f'episodes/S2_p{block:02d}_G-{method}/clearance/summary.json'
   assert hashlib.sha256(p.read_bytes()).hexdigest()==manifest['sources'][str(p.relative_to(ROOT))]
   r=json.loads(p.read_text());payload=r['group_minima']['carried_object']
   values.append(payload['distance_m']*1000);times.append(payload['time_s'])
   locations.append('/'.join(r['minimum'][k] for k in ['group','body','environment']))
  differences.append(values[1]-values[0])
 expected=summary['aggregated']['S2']['primary']['payload_clearance_minimum_difference_mm']['values']
 discrepancy=float(np.max(np.abs(np.array(differences)-expected)));assert discrepancy<1e-10
 assert min(times)>=1.5 and max(times)<7
 scripts=['perception_mpc/analysis/analyze_covariance_motion_mechanism.py','perception_mpc/analysis/summarize_covariance_motion_mechanism.py','perception_mpc/analysis/verify_covariance_motion_mechanism.py','tests/test_covariance_motion_mechanism.py']
 checks={'independent_archive_group_minima_match':True,'max_discrepancy_mm':discrepancy,
  'payload_clearance_pairs_increased':int(np.sum(np.array(differences)>1e-9)),
  'payload_clearance_pairs_decreased':int(np.sum(np.array(differences)<-1e-9)),
  'payload_clearance_pairs_tied_tolerance_1e_9_mm':int(np.sum(np.abs(differences)<=1e-9)),
  'carried_payload_minimum_times_s':[min(times),max(times)],
  'global_minimum_finger_table_S2':locations.count('gripper/right_finger/table'),
  'scripts_sha256':{s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest() for s in scripts}}
 (output/'independent_checks.json').write_text(json.dumps(checks,indent=2)+'\n');print(json.dumps(checks,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=DEFAULT);verify(p.parse_args().output)
