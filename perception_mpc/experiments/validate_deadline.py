"""Retired-seed execution admission; short probes are not placement trials."""
import argparse
import json
from pathlib import Path
import numpy as np

from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.simulation.experiment import run
from perception_mpc.simulation.passage_scene import passage_scene,passage_task
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings
from perception_mpc.simulation.replay import RecordedEpisode


def validate(output,include_joint=True):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    load=lambda name:json.loads((CONFIG_DIR/name).read_text())
    passage=load('passage_study_config.json');task=passage_task(load('task_config.json'),passage)
    scene=passage_scene(load('scene_config.json'),.18,passage);pred=load('grasp_prediction_config.json')
    risk=load('belief_mpc_config.json');risk['horizon_risk_budget']=passage['horizon_risk_budget']
    base=load('uncertainty_config.json');base['process_force_std_n']=0.
    cases=[('nominal','belief-grasp-directional','nominal',18.,0.),('combined','belief-grasp-directional','combined',18.,0.),
           ('injected_overrun','belief-grasp-directional','nominal',1.,.2)]
    if include_joint:cases.append(('joint_short','belief-grasp-joint-directional','nominal',1.,0.))
    hashes=source_hashes(['tests/test_deadline.py','tests/test_recording.py','docs/DEADLINE_EXECUTION_SPEC.md',passage['motion_covariance_model']])
    snapshot_sources(hashes,output/'source_snapshot')
    (output/'manifest.json').write_text(json.dumps(dict(scope='Retired-seed execution/scoring engineering admission, not fresh performance evidence',
        cases=cases,source_sha256=hashes,grasp_seed=901,sensor_seed=1001),indent=2)+'\n')
    rows=[]
    for name,controller,scenario,duration,inject in cases:
        folder=output/name;settings=load('deadline_execution_config.json');settings['injected_delay_s']=inject;print('START',name,flush=True)
        result=run({**task,'timeout_seconds':duration},folder,controller=controller,nmpc_settings=load('nmpc_config.json'),
            uncertainty_settings=scenario_settings(base,pred,scenario),sensor_seed=1001,risk_settings=risk,
            grasp_offset_hand_m=np.random.default_rng(901).normal(0,pred['grasp_prior_std_m'],3),grasp_prediction_settings=pred,
            motion_covariance_model=json.loads((ROOT/passage['motion_covariance_model']).read_text()),scene_config=scene,record=True,deadline_settings=settings)
        audit=RecordedEpisode(folder/'recording').audit();(folder/'replay_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
        score=json.loads((folder/'episode_score.json').read_text());rows.append(dict(case=name,result=result,score=score,audit=audit))
        (output/'report.json').write_text(json.dumps(rows,indent=2)+'\n')
        print('DONE',name,'physical=',score['physical_task_success'],'deadline=',score['deadline_compliant_task_success'],flush=True)
    consistent=all(r['audit']['passed'] and not r['result']['execution']['worker_error'] and r['result']['invalid_capture_motion']==0 for r in rows)
    overrun=next(r for r in rows if r['case']=='injected_overrun')
    guard=overrun['result']['execution']['applied_jobs']==0 and overrun['result']['reference_progress_s']==0.
    passed=consistent and guard and all(r['score']['physical_task_success'] for r in rows if r['case'] in ['nominal','combined'])
    (output/'STATUS.json').write_text(json.dumps(dict(status='passed' if passed else 'failed',cases=len(rows),replay_and_interface_checks=consistent,overrun_guard=guard),indent=2)+'\n')
    return passed


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--skip-joint-probe',action='store_true',help='Omit the optional native joint-solver compilation/timing probe')
    args=parser.parse_args()
    if not validate(args.output,not args.skip_joint_probe):raise SystemExit(1)


if __name__=='__main__':main()
