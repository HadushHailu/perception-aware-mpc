"""Retired-seed full-task admission for recording and one-step replay."""
import argparse
import json
from pathlib import Path

import numpy as np

from perception_mpc.paths import ROOT,CONFIG_DIR
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.simulation.experiment import run
from perception_mpc.simulation.passage_scene import passage_scene,passage_task
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.experiments.compare_grasp_prediction import scenario_settings


def validate(output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    load=lambda name:json.loads((CONFIG_DIR/name).read_text())
    passage=load('passage_study_config.json');task=passage_task(load('task_config.json'),passage)
    scene=passage_scene(load('scene_config.json'),.18,passage);predictor=load('grasp_prediction_config.json')
    risk=load('belief_mpc_config.json');risk['horizon_risk_budget']=passage['horizon_risk_budget']
    base=load('uncertainty_config.json');base['process_force_std_n']=0.
    hashes=source_hashes(['tests/test_recording.py','docs/RECORDING_AND_REPLAY.md',passage['motion_covariance_model']])
    snapshot_sources(hashes,output/'source_snapshot')
    (output/'manifest.json').write_text(json.dumps(dict(scope='Retired-seed recording/replay engineering validation, not fresh performance evidence',
        grasp_seed=901,sensor_seed=1001,source_sha256=hashes),indent=2)+'\n')
    rows=[]
    for scenario in ['nominal','combined']:
        folder=output/scenario;print('START',scenario,flush=True)
        result=run(task,folder,controller='belief-grasp-directional',nmpc_settings=load('nmpc_config.json'),
            uncertainty_settings=scenario_settings(base,predictor,scenario),sensor_seed=1001,risk_settings=risk,
            grasp_offset_hand_m=np.random.default_rng(901).normal(0,predictor['grasp_prior_std_m'],3),
            grasp_prediction_settings=predictor,motion_covariance_model=json.loads((ROOT/passage['motion_covariance_model']).read_text()),scene_config=scene,record=True)
        audit=RecordedEpisode(folder/'recording').audit();(folder/'replay_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
        rows.append(dict(scenario=scenario,success=result['success'],collision=result['collision'],optimizer_failures=result['optimizer']['failures'],audit=audit))
        (output/'validation.json').write_text(json.dumps(rows,indent=2)+'\n');print(rows[-1],flush=True)
    passed=all(r['success'] and r['audit']['passed'] for r in rows)
    (output/'STATUS.json').write_text(json.dumps(dict(status='passed' if passed else 'failed',finished_cases=len(rows)),indent=2)+'\n')
    return passed


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    if not validate(args.output):raise SystemExit(1)


if __name__=='__main__':main()
