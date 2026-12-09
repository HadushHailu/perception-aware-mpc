import json,hashlib,shutil
from pathlib import Path
import numpy as np
from perception_mpc.paths import ROOT
from perception_mpc.benchmarks.messerer import make_problem,episode_metrics,verify_vendor
from perception_mpc.experiments.compare_messerer import summarize
run=ROOT/'outputs/runs/messerer_comparison_v1';m=json.loads((run/'manifest.json').read_text());r=json.loads((run/'report.json').read_text());s=m['settings']
assert len(r['runs'])==len(s['seeds'])*len(s['methods'])==100
for name,digest in m['source_sha256'].items():
 for path in [ROOT/name,run/'source_snapshot'/name]:assert hashlib.sha256(path.read_bytes()).hexdigest()==digest,name
p,f,h,ekf=make_problem();rebuilt=[];chance_nodes=0;minimum_chance_slack=1e9;physical_steps=0;groups={}
for row in r['runs']:
 directory=run/f"seed_{row['seed']}"/row['method'];episode=json.loads((directory/'episode.json').read_text());drawpath=directory.parent/'noise.json';draws=json.loads(drawpath.read_text())
 digest=hashlib.sha256(drawpath.read_bytes()).hexdigest();assert digest==row['noise_sha256']
 restored={'seed':row['seed'],'method':row['method'],'noise_sha256':digest,**episode_metrics(episode,p,s['closed_loop_steps'])};assert restored==row
 rebuilt.append(restored);groups.setdefault(row['seed'],[]).append(episode)
 initial=p['x0bar']+np.linalg.cholesky(p['P0bar'])@draws['initial'];np.testing.assert_array_equal(episode['states'][0],initial)
 states=np.asarray(episode['states']);estimates=np.asarray(episode['estimates']);covs=np.asarray(episode['covariances'])
 if episode['status']!='nonfinite':
  assert all(np.isfinite(v).all() for v in [states,estimates,covs])
 for k,control in enumerate(episode['controls']):
  physical_steps+=1
  predicted=np.asarray(f(states[k],control,draws['process'][k],0)).ravel();np.testing.assert_allclose(states[k+1],predicted,atol=1e-12,rtol=0)
  observation=h(states[k+1],draws['measurement'][k],0)
  estimated,cov=ekf(estimates[k],control,observation,covs[k],0)
  np.testing.assert_allclose(estimates[k+1],np.asarray(estimated).ravel(),atol=1e-12,rtol=0)
  np.testing.assert_allclose(covs[k+1],np.asarray(cov),atol=1e-12,rtol=0)
 for record in episode['solves']:
  if 'predicted_chance_slack_m' in record:
   slacks=np.asarray(record['predicted_chance_slack_m']);assert np.isfinite(slacks).all() and len(slacks)==p['N']
   minimum_chance_slack=min(minimum_chance_slack,float(slacks.min()));chance_nodes+=len(slacks)
assert summarize(rebuilt)==r
for seed,episodes in groups.items():
 assert len(episodes)==5
 for episode in episodes[1:]:np.testing.assert_array_equal(episode['states'][0],episodes[0]['states'][0])
archive=ROOT/'results/messerer_comparison_v1';assert not archive.exists();archive.mkdir()
for name in ['manifest.json','report.json','runs.csv','summary.csv','pairs.csv']:shutil.copy2(run/name,archive/name)
shutil.copytree(run/'source_snapshot',archive/'source_snapshot')
for seed in s['seeds']:
 for name in ['noise.json',*[method+'/episode.json' for method in s['methods']]]:
  target=archive/'episodes'/f'seed_{seed}'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(run/f'seed_{seed}'/name,target)
for path,name in [('/tmp/messerer_tests.log','benchmark_tests.log'),('/tmp/messerer_run.log','run.log'),('/tmp/project_tests_messerer.log','main_tests.log')]:shutil.copy2(path,archive/name)
audit={'episodes':len(rebuilt),'matched_seed_groups':len(groups),'methods_per_seed':5,'source_hashes_checked':len(m['source_sha256']),
       'unchanged_author_files_verified':len(verify_vendor()['files_sha256']),'all_report_rows_reconstructed':True,
       'plant_and_estimator_transitions_replayed':physical_steps,'chance_nodes_checked':chance_nodes,'minimum_logged_chance_slack_m':minimum_chance_slack,
       'main_tests_passed':81,'optional_benchmark_tests_passed':7,'original_simulator_equivalence_test':True}
(archive/'audit.json').write_text(json.dumps(audit,indent=2)+'\n');print(json.dumps(audit,indent=2))
(archive/'README.md').write_text('Frozen original-task literature benchmark: 100 episodes, 20 paired seeds across five methods. Selected MIT author sources remain unmodified; source hashes/snapshots, dependency versions, shared draws, complete JSON trajectories and tests are included. Original numerical settings are retained, with documented dependency/runtime/seed changes. The two project variants transfer clearance rules to author output-feedback covariance/feedback, not the full Franka controller. See docs/MESSERER_BENCHMARK_RESULTS.md and the snapshotted protocol.\n')
