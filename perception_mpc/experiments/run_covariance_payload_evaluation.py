"""One-shot execution of the previously frozen 120-case payload evaluation."""
import copy,gzip,json,os,shutil,time
from pathlib import Path
import numpy as np
from perception_mpc.paths import ROOT
from perception_mpc.simulation.recording import sha256
from perception_mpc.provenance import source_hashes,snapshot_sources
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.prepare_covariance_payload_evaluation import cases
from perception_mpc.experiments import run_covariance_safety_setup as common
from perception_mpc.experiments.run_covariance_safety_setup_v2 import bind_adapter
from perception_mpc.analysis.manipulation_statistics import summarize_positions
from perception_mpc.simulation.replay import RecordedEpisode


def load_preparation(path):
    path=Path(path)
    if sha256(path/'frozen.json')!=(path/'frozen.sha256').read_text().strip():raise ValueError('Preparation checksum changed')
    f=common.read(path/'frozen.json');pairs,rows=cases(f['config'])
    if f['cases']!=rows or f['pairs']!=pairs:raise ValueError('Case manifest changed')
    for name,digest in f['source_sha256'].items():
        if sha256(ROOT/name)!=digest:raise ValueError('Frozen input changed '+name)
    return f


def exposure(directory,condition,effective):
    episode=RecordedEpisode(Path(directory)/'recording')
    passage=common.read(Path(directory)/'result.json')['passage']
    entry=next((r['time_s'] for r in passage['crossings'] if r['plane']=='entry'),None)
    noisy_before=0;occupancy=[];missing=[]
    for update in episode.updates:
        t=update['simulation_time_s']
        if 4.4-1e-8<=t<5.2-1e-8 and all(o is None for o in update['observations']):missing.append(t)
        if condition!='S2' or not 1.5-1e-8<=t<7.-1e-8 or not any(o is not None for o in update['observations']):continue
        idx=int(np.searchsorted(episode.times,t+1e-9,side='right')-1)
        shape=common.footprint(episode.restore(idx),episode.model,effective['scene'])
        noisy_before+=int(entry is not None and t<entry)
        if shape['overlaps_passage']:occupancy.append(t)
    onset=None
    if condition=='S2' and episode.times[-1]>=4.4-1e-8:
        idx=int(np.searchsorted(episode.times,4.4+1e-9,side='right')-1)
        onset=common.footprint(episode.restore(idx),episode.model,effective['scene'])
    valid=bool(condition=='S0' or (onset and onset['overlaps_passage'] and onset['center_before_exit'] and onset['below_wall_top'] and noisy_before and occupancy and len(missing)==8))
    return dict(passed=valid,noisy_updates_before_entry=noisy_before,noisy_occupancy_times_s=occupancy,
        outage_missing_ticks_s=missing,outage_onset=onset,actual_end_s=float(episode.times[-1]))


def windows(rows,config):
    # No variance-bin endpoint was specified for this study; discard helper bins.
    result={}
    for label,span in config['analysis']['windows'].items():
        r=summarize_positions(rows,np.zeros((3,4)),window=span);r.pop('reliability');result[label]=r
    return result


def analyze_case(directory,case,frozen):
    effective,config=frozen['effective'],frozen['config']
    row=common.analyze_episode(directory,case['condition'],case['pipeline'],effective,case['sensor_seed'])
    with gzip.open(directory/'calibration_updates.json.gz','rt') as f:updates=json.load(f)
    belief=common.read(directory/'belief.json');result=common.read(directory/'result.json')
    margin={}
    for name,(start,end) in config['analysis']['windows'].items():
        selected=[r for r in belief if r['held'] and r['candidate_accepted'] and start-1e-8<=r['time_s']<end-1e-8]
        values=[max(v for stage in r['object_constraint_tightening_m'] for v in stage)*1000 for r in selected]
        margin[name]=dict(accepted_plans=len(selected),mean_max_margin_mm=float(np.mean(values)) if values else None,
            active_object_updates=sum(np.min(r['constraint_slack_m']['object_obstacle'])<=.001 for r in selected))
    row.update(**{k:case[k] for k in ['case_id','condition','pipeline','pair_index','grasp_seed','sensor_seed']},
        engineering_only=False,scope='Fresh paired evaluation; seed blocks are inference units',
        windows=windows(updates,config),exposure=exposure(directory,case['condition'],effective),
        passage=result['passage'],margin_windows=margin)
    # Convert numpy scalar counts for strict JSON serialization.
    for value in margin.values():value['active_object_updates']=int(value['active_object_updates'])
    return row


def verify_execution(path):
    receipt=common.read(path/'execution_freeze.json')
    if sha256(path/'execution_freeze.json')!=(path/'execution_freeze.sha256').read_text().strip():raise ValueError('Execution freeze changed')
    for name,digest in receipt['source_sha256'].items():
        if sha256(ROOT/name)!=digest:raise ValueError('Execution source changed '+name)
    return load_preparation(ROOT/receipt['preparation_directory'])


def execute(preparation,output):
    preparation,output=Path(preparation),Path(output)
    frozen=load_preparation(preparation);config=frozen['config'];effective=frozen['effective']
    if any(os.environ.get(k)!='1' for k in ['OPENBLAS_NUM_THREADS','OMP_NUM_THREADS']):raise ValueError('One numerical thread required')
    output.mkdir(parents=True,exist_ok=False)
    hashes=source_hashes(['tests/test_payload_collection_analysis.py',config['protocol_document']])
    receipt=dict(preparation_directory=str(preparation.resolve().relative_to(ROOT)),preparation_sha256=sha256(preparation/'frozen.json'),
        source_sha256=hashes,started_at_utc=common.now(),qualification=common.read(ROOT/'outputs/covariance_payload_qualification_v1/qualification.json'))
    if not receipt['qualification']['passed']:raise ValueError('Qualification required')
    write_json(output/'execution_freeze.json',receipt);(output/'execution_freeze.sha256').write_text(sha256(output/'execution_freeze.json')+'\n')
    shutil.copy2(preparation/'frozen.json',output/'frozen.json');shutil.copy2(preparation/'frozen.sha256',output/'frozen.sha256')
    snapshot_sources(hashes,output/'source_snapshot')
    ledger=[dict(**case,status='pending') for case in frozen['cases']]
    report=dict(status='running',runs=[],completed_cases=0,robot_episodes_started=0)
    write_json(output/'ledger.json',ledger)
    with bind_adapter():
        for index,case in enumerate(ledger):
            try:
                verify_execution(output)
                required=(120-index)*config['execution']['estimated_storage_bytes_per_case']+config['execution']['minimum_free_reserve_bytes']
                if shutil.disk_usage(output).free<required:raise RuntimeError('Storage reserve insufficient')
                case.update(status='started',started_at_utc=common.now());report['robot_episodes_started']+=1
                write_json(output/'ledger.json',ledger);write_json(output/'STATUS.json',{k:v for k,v in report.items() if k!='runs'})
                print('CASE',index+1,'/120',case['case_id'],flush=True)
                p=effective['pipelines'][case['pipeline']];directory=output/'episodes'/case['case_id'];directory.mkdir(parents=True)
                adapter=config['execution']['controller_adapter']
                write_json(directory/'controller_adapter.json',dict(class_name='ConsistentEnvelopeNMPC',source_sha256=sha256(ROOT/adapter)))
                common.run(copy.deepcopy(effective['task']),directory,controller='belief-grasp-joint-directional',
                    nmpc_settings=copy.deepcopy(effective['control']),uncertainty_settings=copy.deepcopy(effective['evaluator_sensor_settings'][case['condition']]),
                    sensor_seed=case['sensor_seed'],risk_settings=copy.deepcopy(effective['risk']),pause_settings=copy.deepcopy(effective['pause']),
                    joint_directional_settings={**copy.deepcopy(effective['joint']),'comparison_mode':'frozen_gaussian'},
                    grasp_offset_hand_m=np.random.default_rng(case['grasp_seed']).normal(0.,p['predictor']['grasp_prior_std_m'],3),
                    grasp_prediction_settings=copy.deepcopy(p['predictor']),motion_covariance_model=copy.deepcopy(frozen['motion_model']),
                    scene_config=copy.deepcopy(effective['scene']),record=True)
                row=analyze_case(directory,case,frozen);write_json(directory/'case_summary.json',row)
                case.update(status='completed',summary_sha256=sha256(directory/'case_summary.json'),posterior_sha256=sha256(directory/'calibration_updates.json.gz'))
                report['runs'].append(row);report['completed_cases']=len(report['runs'])
                write_json(output/'ledger.json',ledger);write_json(output/'report.json',report)
                print('DONE',case['case_id'],'success',row['strict_physical_success'],'rejects',row['optimizer_rejections'],flush=True)
            except Exception as error:
                case.update(status='infrastructure_or_integrity_failure',error=repr(error));report.update(status='infrastructure_or_integrity_failure',error=repr(error));break
        else:report['status']='collected_analysis_pending'
    report['finished_at_utc']=common.now()
    write_json(output/'ledger.json',ledger);write_json(output/'report.json',report)
    write_json(output/'STATUS.json',{k:v for k,v in report.items() if k!='runs'})
    return report

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--preparation',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();r=execute(args.preparation,args.output);print(r['status'],flush=True)
