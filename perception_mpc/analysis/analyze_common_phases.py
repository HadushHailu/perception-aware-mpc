"""Posthoc phase-specific clearance; prevents retreat/table minima masking transport."""
import csv,gzip,json
from pathlib import Path
import numpy as np

def analyze(root):
 root=Path(root);report=json.loads((root/'report.json').read_text());rows=[]
 for trial in report['runs']:
  folder=root/trial['scenario']/f"grasp_{trial['grasp_seed']}"/trial['mode']
  with np.load(folder/'recording/states.npz') as a:
   phase={round(float(t),8):str(p) for t,k,p in zip(a['states'][:,0],a['kinds'],a['phases']) if k==2}
  minima={}
  with gzip.open(folder/'clearance/clearance.csv.gz','rt') as stream:
   for row in csv.DictReader(stream):
    p=phase.get(round(float(row['time_s']),8),'initial');distance=float(row['distance_m'])
    metrics=['all_forbidden_pairs']
    if row['environment']=='obstacle' and row['group'] in ['arm','gripper']:metrics.append('robot_obstacle')
    if row['group']=='carried_object':metrics.append('carried_object_obstacle')
    for metric in metrics:
     key=p+'/'+metric
     if key not in minima or distance<minima[key]['distance_m']:
      minima[key]=dict(distance_m=distance,time_s=float(row['time_s']),body=row['body'],target=row['target_geom_name'])
  updates=json.loads((folder/'recording/updates.json').read_text())
  update_phases={round(u['simulation_time_s'],8):u['phase'] for u in updates}
  evaluation=json.loads((folder/'belief_evaluation.json').read_text())
  sensor=json.loads((folder/'uncertainty_config.json').read_text())
  start,end=sensor['degradation_interval_s'];delay=sensor.get('camera_delay_s',0.)
  estimation={}
  for name,condition in [('held_all',lambda t:True),('noisy_arrival_window',lambda t:start+delay<=t<end+delay and end>start)]:
   selected=[r for r in evaluation if update_phases.get(round(r['time_s'],8)) in ['lift','transfer','lower'] and condition(r['time_s'])]
   estimation[name]=dict(samples=len(selected),mean_position_nees=float(np.mean([r['position_nees'] for r in selected])) if selected else None,
    rms_position_error_mm=float(np.sqrt(np.mean([r['position_error_m']**2 for r in selected]))*1000) if selected else None)
  rows.append(dict(estimation_diagnostics=estimation,mode=trial['mode'],scenario=trial['scenario'],grasp_seed=trial['grasp_seed'],sensor_seed=trial['sensor_seed'],phase_minima=minima))
 (root/'phase_clearance.json').write_text(json.dumps(rows,indent=2)+'\n')
 return rows
if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('study',type=Path)
 args=parser.parse_args()
 analyze(args.study)
