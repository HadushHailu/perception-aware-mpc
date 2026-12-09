"""Freeze compact common-model evidence after all timed episodes finish."""
from pathlib import Path
import csv,copy,gzip,hashlib,json,platform,shutil,sys
import numpy as np
import mujoco,casadi,scipy
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.benchmarks.messerer import verify_vendor,VENDOR

root=Path.cwd();raw=root/'outputs/runs/information_choice_development_v2'
status=json.loads((raw/'STATUS.json').read_text());assert status['status']=='finished'
dest=root/'results/information_choice_development_v2';dest.mkdir(exist_ok=False)
manifest=json.loads((raw/'manifest.json').read_text())
for name,digest in manifest['source_sha256'].items():
 assert hashlib.sha256((raw/'source_snapshot'/name).read_bytes()).hexdigest()==digest
shutil.copytree(raw/'source_snapshot',dest/'source_snapshot')
for name in ['STATUS.json','manifest.json','report.json','gate_report.json']:
 shutil.copy2(raw/name,dest/name)
vendor=verify_vendor();(dest/'vendor_provenance.json').write_text(json.dumps(vendor,indent=2)+'\n')
for name in ['UPSTREAM.json',*vendor['files_sha256']]:
 target=dest/'source_snapshot/vendor/ofsmpc'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(VENDOR/name,target)
artifacts=[];replays=[];mechanisms=[]
for scorepath in sorted(raw.rglob('episode_score.json')):
 folder=scorepath.parent;relative=folder.relative_to(raw);target=dest/relative;target.mkdir(parents=True)
 for file in sorted(folder.iterdir()):
  if not file.is_file():continue
  if file.suffix not in ['.json','.csv','.npy']:continue
  if file.stat().st_size>300000:
   with gzip.open(target/(file.name+'.gz'),'wb') as stream:stream.write(file.read_bytes())
  else:shutil.copy2(file,target/file.name)
 for sub,names in [('recording',['recording.json','updates.json']),('clearance',['summary.json','minimum_trace.json'])]:
  (target/sub).mkdir()
  for name in names:
   file=folder/sub/name
   if file.stat().st_size>300000:
    with gzip.open(target/sub/(name+'.gz'),'wb') as stream:stream.write(file.read_bytes())
   else:shutil.copy2(file,target/sub/name)
 for name in ['recording/model.mjb','recording/states.npz','clearance/clearance.csv.gz']:
  file=folder/name;artifacts.append(dict(episode=str(relative),path=str(file.relative_to(root)),bytes=file.stat().st_size,sha256=hashlib.sha256(file.read_bytes()).hexdigest()))
 episode=RecordedEpisode(folder/'recording');audit=episode.audit();assert audit['passed']
 replays.append(dict(episode=str(relative),audit=audit));(target/'replay_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
 records=json.loads((folder/'joint_policy.json').read_text());mode=json.loads((folder/'joint_directional_config.json').read_text())['comparison_mode']
 if mode=='deterministic':
  fixed=all(np.max(abs(np.asarray(r['candidate_feedback_parameters'])))<1e-12 for r in records)
 elif mode=='frozen_gaussian':
  expected=np.tile((2*np.eye(3)).reshape(-1,order='F')[:,None],(1,manifest['settings']['horizon_steps']-1))
  fixed=all(np.allclose(np.asarray(r['candidate_feedback_parameters']),expected,rtol=0,atol=1e-12) for r in records)
 else:fixed=None
 mechanisms.append(dict(episode=str(relative),mode=mode,fixed_feedback_verified=fixed))
 assert fixed is not False
# Full-task interfaces and initial physical state must match within each block.
report=json.loads((raw/'report.json').read_text());interfaces=[]
for scenario in manifest['settings']['scenarios']:
 for grasp in manifest['settings']['grasp_seeds']:
  folders=[raw/scenario/f'grasp_{grasp}'/mode for mode in manifest['settings']['modes']]
  checks={}
  for name in ['task_config.json','scene_config.json','nmpc_config.json','uncertainty_config.json','belief_mpc_config.json','grasp_prediction_config.json','motion_covariance_model.json','pause_config.json']:
   if not (folders[0]/name).exists():continue
   values=[json.loads((f/name).read_text()) for f in folders];checks[name]=all(v==values[0] for v in values)
  values=[]
  for f in folders:
   v=json.loads((f/'joint_directional_config.json').read_text());v.pop('comparison_mode');values.append(v)
  checks['joint_settings_except_mode']=all(v==values[0] for v in values)
  states=[]
  for f in folders:
   with np.load(f/'recording/states.npz') as a:states.append(a['states'][0])
  checks['identical_initial_integration_state']=all(np.array_equal(v,states[0]) for v in states)
  assert all(checks.values()),checks
  interfaces.append(dict(scenario=scenario,grasp_seed=grasp,checks=checks))
(dest/'interface_audit.json').write_text(json.dumps(interfaces,indent=2)+'\n')
(dest/'mechanism_audit.json').write_text(json.dumps(mechanisms,indent=2)+'\n')
(dest/'replay_audit.json').write_text(json.dumps(replays,indent=2)+'\n')
(dest/'raw_artifacts.json').write_text(json.dumps(artifacts,indent=2)+'\n')
summary=[]
for mode in manifest['settings']['modes']:
 rows=[r for r in report['runs'] if r['mode']==mode]
 summary.append(dict(mode=mode,trials=len(rows),physical_successes=sum(r['physical_task_success'] for r in rows),
  reliable_successes=sum(r['optimizer_reliability_success'] for r in rows),offline_budget_successes=sum(r['offline_compute_budget_compliant_task_success'] for r in rows),
  mean_xy_error_mm=float(np.mean([r['placement_error_xy_mm'] for r in rows])),
  minimum_clearance_mm=min(r['minimum_clearance_mm'] for r in rows),
  episode_weighted_optimizer_mean_ms=float(np.mean([r['optimizer_mean_ms'] for r in rows])),
  worst_episode_optimizer_p95_ms=max(r['optimizer_p95_ms'] for r in rows),
  optimizer_rejections=sum(r['optimizer_rejections'] for r in rows)))
(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
with (dest/'runs.csv').open('w',newline='') as stream:
 rows=report['runs'];writer=csv.DictWriter(stream,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
(dest/'runtime.json').write_text(json.dumps(dict(python=sys.version,platform=platform.platform(),mujoco=mujoco.__version__,
 casadi=casadi.__version__,numpy=np.__version__,scipy=scipy.__version__,recorded_execution='offline, sequential single BLAS/OpenMP thread; no concurrent timing jobs'),indent=2)+'\n')
shutil.copy2('/tmp/information_choice_full.log',dest/'execution.txt')
shutil.copy2('/tmp/information_choice_tests.log',dest/'mechanism_tests.txt')
shutil.copy2('/tmp/archive_information_choice.py',dest/'archive_and_audit.py')
print(json.dumps(summary,indent=2));print('Replays',len(replays),'interfaces',len(interfaces))
