"""Bounded saved-state intervention followed by at most two fault episodes."""
import copy
import json
import os
from pathlib import Path
import numpy as np
from perception_mpc.experiments import run_covariance_safety_setup as first
from perception_mpc.experiments import run_covariance_payload_setup as prior
from perception_mpc.experiments.run_covariance_safety_setup_v2 import bind_adapter
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.run_covariance_manipulation_study import verify_archive
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.paths import ROOT
from perception_mpc.simulation.recording import sha256


def plane_effect(low, high, normal):
    return float(np.dot(np.asarray(high)-np.asarray(low), np.asarray(normal)))


def execute(output):
    output=Path(output)
    source=ROOT/'outputs/covariance_payload_setup_v3'
    frozen=prior.verify(source)
    effective, config=frozen['effective'], frozen['config']
    directory=source/'episodes/S0_G-F'
    row=first.read(directory/'setup_analysis.json')
    assert first.nominal_passes(row,config)
    beliefs=first.read(directory/'belief.json')
    selected=next(r for r in beliefs if r['held'] and r['candidate_accepted'] and
        np.min(r['constraint_slack_m']['object_obstacle'])<=.001)
    assert abs(selected['time_s']-4.4)<1e-8
    assert np.min(selected['constraint_slack_m']['hand_obstacle'])>.001
    updates=first.read(directory/'recording/updates.json')
    uid=next(i for i,r in enumerate(updates) if abs(r['simulation_time_s']-4.4)<1e-8)
    record=first.read(directory/'joint_policy.json')[updates[uid]['joint_policy_record_index']]
    stage,obstacle=np.unravel_index(np.argmin(selected['constraint_slack_m']['object_obstacle']),
        np.asarray(selected['constraint_slack_m']['object_obstacle']).shape)
    planes=np.asarray(record['separating_planes'])
    normal=planes[8*obstacle:8*obstacle+3,stage]
    assert abs(np.linalg.norm(normal)-1)<1e-8
    if any(os.environ.get(k)!='1' for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']):
        raise ValueError('Use single-thread numerical runtime')
    output.mkdir(parents=True,exist_ok=False)
    hashes=source_hashes(['docs/COVARIANCE_MARGIN_CHECK_V4.md'])
    receipt=dict(prepared_at_utc=first.now(), prior_frozen_sha256=sha256(source/'frozen.json'),
        source_sha256=hashes, selected_time_s=4.4,stage=int(stage),obstacle=int(obstacle),normal=normal.tolist(),
        maximum_probes=2,maximum_robot_episodes=2,case_order=['G-F','G-A'],
        prior_archive_integrity=verify_archive(ROOT/'results/covariance_payload_setup_validation_v3'))
    write_json(output/'frozen.json',receipt)
    (output/'frozen.sha256').write_text(sha256(output/'frozen.json')+'\n')
    snapshot_sources(hashes,output/'source_snapshot')
    report=dict(status='started',robot_episodes_started=0,runs=[],optimizer_probes=0)
    write_json(output/'STATUS.json',report)
    with bind_adapter():
        try:
            probes=first.margin_only_replay(directory,frozen,output)
            report['optimizer_probes']=probes['optimizer_probes']
            low,high=probes['probes']
            effect=plane_effect(low['predicted_object_positions_m'][stage],high['predicted_object_positions_m'][stage],normal)
            # Independently evaluate all frozen gripper support planes at both solutions.
            model,_,scene,reference,_=first.create_episode(effective['task'],scene_config=effective['scene'])
            from perception_mpc.controllers.gripper_geometry import make_gripper_geometry
            envelope,_=make_gripper_geometry(model)
            q0=np.asarray(updates[uid]['joint_position'])
            hand_min=[]
            for probe in [low,high]:
                q=q0+.1*np.cumsum(np.asarray(probe['policy'][:21]).reshape(3,7),axis=0)
                slacks=[]
                for k in range(3):
                    vertices=np.asarray(envelope(q[k]))
                    for j in range(len(scene['obstacles'])):
                        n=planes[8*j+4:8*j+7,k];support=planes[8*j+7,k]
                        slacks.append(float(np.min(n@vertices)-support-effective['control']['obstacle_margin_m']))
                hand_min.append(min(slacks))
            gate=dict(passed=bool(probes['passed'] and effect>=.001 and min(hand_min)>.001),
                selected_stage=int(stage),selected_obstacle=int(obstacle),normal=normal.tolist(),
                signed_outward_position_change_m=effect,minimum_gripper_plane_slacks_m=hand_min,
                source_state_time_s=4.4,original_v3_isolation_gate_passed=False)
            write_json(output/'mechanism_gate.json',gate)
            report['mechanism_gate']=gate
            if not gate['passed']:
                report['status']='mechanism_gate_failed'
            else:
                for name in ['G-F','G-A']:
                    report['robot_episodes_started']+=1
                    write_json(output/'STATUS.json',report)
                    target=output/'episodes'/('S2_'+name)
                    target.mkdir(parents=True,exist_ok=False)
                    print('FAULT CHECK',name,flush=True)
                    pipeline=effective['pipelines'][name]
                    offset=np.random.default_rng(config['grasp_seed']).normal(0.,pipeline['predictor']['grasp_prior_std_m'],3)
                    first.run(copy.deepcopy(effective['task']),target,controller='belief-grasp-joint-directional',
                        nmpc_settings=copy.deepcopy(effective['control']),uncertainty_settings=copy.deepcopy(effective['evaluator_sensor_settings']['S2']),
                        sensor_seed=config['sensor_seed'],risk_settings=copy.deepcopy(effective['risk']),pause_settings=copy.deepcopy(effective['pause']),
                        joint_directional_settings={**copy.deepcopy(effective['joint']),'comparison_mode':'frozen_gaussian'},
                        grasp_offset_hand_m=offset,grasp_prediction_settings=copy.deepcopy(pipeline['predictor']),
                        motion_covariance_model=copy.deepcopy(frozen['motion_model']),scene_config=copy.deepcopy(effective['scene']),record=True)
                    result=first.analyze_episode(target,'S2',name,effective,config['sensor_seed'],.001)
                    result['setup_diagnostics']=first.episode_diagnostics(target,'S2',effective,config)
                    import gzip
                    from perception_mpc.analysis.analyze_covariance_admission import window_metrics
                    with gzip.open(target/'calibration_updates.json.gz','rt') as f: rows=json.load(f)
                    result['schedule_matched_calibration']={label:window_metrics(rows,*span) for label,span in
                        dict(baseline=(.5,1.5),noise=(1.5,7.),outage=(4.4,5.2),recovery=(7.,8.5)).items()}
                    write_json(target/'setup_analysis.json',result)
                    report['runs'].append(result)
                    if result['optimizer_rejections'] or not result['setup_diagnostics']['fault_overlap_passed']:
                        report['status']='fault_numerical_or_exposure_gate_failed'
                        break
                else: report['status']='bounded_checks_complete'
        except Exception as error:
            report.update(status='execution_or_integrity_failure',error=repr(error))
    for name,digest in hashes.items():
        if sha256(ROOT/name)!=digest: raise ValueError('Frozen source changed '+name)
    prior.verify(source)
    report.update(finished_at_utc=first.now(),source_integrity_passed=True,
        previous_archive_integrity=verify_archive(ROOT/'results/covariance_payload_setup_validation_v3'))
    write_json(output/'report.json',report)
    write_json(output/'STATUS.json',{k:v for k,v in report.items() if k!='runs'})
    print(json.dumps({k:v for k,v in report.items() if k!='runs'},indent=2),flush=True)
    return report


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    execute(args.output)
