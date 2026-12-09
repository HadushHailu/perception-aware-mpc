"""Freeze a 120-case paired manifest without executing a robot or optimizer."""
import argparse
import copy
import gzip
import importlib.metadata
import json
from pathlib import Path
import shutil
import subprocess
import numpy as np
from perception_mpc.experiments import run_covariance_payload_setup as prior
from perception_mpc.experiments.prepare_covariance_setup import write_json
from perception_mpc.experiments.prepare_fixed_base_study import seed_values
from perception_mpc.experiments.run_covariance_manipulation_study import verify_archive
from perception_mpc.analysis.manipulation_statistics import paired_binary
from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_hashes, snapshot_sources
from perception_mpc.simulation.recording import sha256


def cases(config):
    if config['independent_seed_pairs']!=30 or config['maximum_robot_episodes']!=120:
        raise ValueError('A changed budget requires a new protocol')
    if config['pipelines']!=['G-F','G-A'] or config['conditions']!=['S0','S2']:
        raise ValueError('Unexpected methods or conditions')
    pairs=[dict(pair_index=i,grasp_seed=config['grasp_seed_base']+i,sensor_seed=config['sensor_seed_base']+i) for i in range(30)]
    rows=[]
    for pair in pairs:
        for ci,condition in enumerate(config['conditions']):
            methods=config['pipelines'][::1 if (pair['pair_index']+ci)%2==0 else -1]
            for order,pipeline in enumerate(methods):
                rows.append(dict(case_id=f"{condition}_p{pair['pair_index']+1:02d}_{pipeline}",
                    condition=condition,pipeline=pipeline,order_in_block=order,**pair))
    return pairs,rows


def audit_seeds(config, config_path):
    pairs,_=cases(config)
    candidates={p[k] for p in pairs for k in ['grasp_seed','sensor_seed']}|{config['analysis']['bootstrap_seed']}
    command=['rg','--no-ignore','--hidden','-z','-l','-F','-e','780000','-e','880000201',
        '--glob','*.json','--glob','*.json.gz','configs','results','outputs']
    result=subprocess.run(command,cwd=ROOT,capture_output=True,text=True)
    if result.returncode not in [0,1]:raise RuntimeError(result.stderr)
    inspected={};overlaps=[];unreadable=[]
    for name in sorted(result.stdout.splitlines()):
        p=ROOT/name
        if p.resolve()==config_path.resolve():continue
        try:
            if p.suffix=='.gz':
                with gzip.open(p,'rt') as f:data=json.load(f)
            else:data=json.loads(p.read_text())
            inspected[name]=sha256(p)
            common=sorted(candidates & seed_values(data))
            if common:overlaps.append(dict(path=name,seeds=common))
        except (OSError,ValueError,UnicodeError) as error:unreadable.append(dict(path=name,error=repr(error)))
    return dict(passed=not overlaps and not unreadable,candidate_seed_count=len(candidates),
        command=command,matched_history_files_sha256=inspected,overlaps=overlaps,unreadable=unreadable,
        limitation='Recorded explicit JSON/JSON.gz seed fields only; implicit ranges, binary-only and external runs are not proven fresh')


def missing_coverage_error_bounds(adaptive,fixed):
    """Identification bounds for mean adaptive-minus-fixed error, not a CI."""
    a,b=np.asarray(adaptive,dtype=float),np.asarray(fixed,dtype=float)
    if a.ndim!=1 or a.shape!=b.shape or not len(a):raise ValueError('Aligned nonempty pairs required')
    for x in [a,b]:
        if np.isinf(x).any() or np.any((x[np.isfinite(x)]<0)|(x[np.isfinite(x)]>.95)):
            raise ValueError('Coverage absolute error must lie in [0,.95] or be NaN')
    lower=np.where(np.isnan(a),0.,a)-np.where(np.isnan(b),.95,b)
    upper=np.where(np.isnan(a),.95,a)-np.where(np.isnan(b),0.,b)
    return dict(lower=float(lower.mean()),upper=float(upper.mean()),pairs=len(a),
        complete_pairs=int(np.sum(np.isfinite(a)&np.isfinite(b))),kind='identification_bounds_not_confidence_interval')


def prepare(config_path,output):
    config_path,output=Path(config_path),Path(output)
    config=json.loads(config_path.read_text());pairs,rows=cases(config)
    if output.exists():raise FileExistsError(output)
    if not config['preparation_only'] or config['changes_allowed_after_freeze']:
        raise ValueError('Preparation must not execute or change a frozen protocol')
    baseline=prior.verify(ROOT/config['source_nominal_directory'])
    admission=ROOT/config['admission_directory'];receipt=json.loads((admission/'frozen.json').read_text())
    if sha256(admission/'frozen.json')!=(admission/'frozen.sha256').read_text().strip():raise ValueError('Admission checksum changed')
    for name,digest in receipt['source_sha256'].items():
        if sha256(ROOT/name)!=digest:raise ValueError('Admission source changed '+name)
    report=json.loads((admission/'report.json').read_text())
    if report['status']!='bounded_checks_complete' or len(report['runs'])!=2 or not report['mechanism_gate']['passed']:
        raise ValueError('Requires completed bounded admission')
    if any(r['optimizer_rejections'] or not r['setup_diagnostics']['fault_overlap_passed'] for r in report['runs']):
        raise ValueError('Admission numerical/exposure failure')
    seed_audit=audit_seeds(config,config_path)
    if not seed_audit['passed']:raise ValueError('Seed history failed: '+json.dumps(seed_audit))
    free=shutil.disk_usage(ROOT).free
    required=config['maximum_robot_episodes']*config['execution']['estimated_storage_bytes_per_case']+config['execution']['minimum_free_reserve_bytes']
    storage=dict(free_bytes=free,required_bytes=required,passed=free>=required,scope='Preparation estimate; recheck at execution')
    if not storage['passed']:raise ValueError('Insufficient estimated storage')
    effective=copy.deepcopy(baseline['effective'])
    effective['pipelines']={name:effective['pipelines'][name] for name in config['pipelines']}
    effective['evaluator_sensor_settings']={name:effective['evaluator_sensor_settings'][name] for name in config['conditions']}
    output.mkdir(parents=True,exist_ok=False)
    hashes=source_hashes([str(config_path.resolve().relative_to(ROOT)),config['protocol_document'],
        'tests/test_covariance_payload_evaluation.py'])
    frozen=dict(config=config,pairs=pairs,cases=rows,effective=effective,motion_model=baseline['motion_model'],
        source_sha256=hashes,prepared_at_utc=prior.first.now(),seed_audit=seed_audit,storage=storage,
        source_nominal_frozen_sha256=sha256(ROOT/config['source_nominal_directory']/'frozen.json'),
        admission_frozen_sha256=sha256(admission/'frozen.json'),admission_report_sha256=sha256(admission/'report.json'),
        admission_archive_integrity=verify_archive(ROOT/config['admission_archive']),
        dependency_versions={name:importlib.metadata.version(name) for name in ['numpy','scipy','mujoco','casadi']},
        precision_example_no_discordance=paired_binary(np.ones(30,dtype=int),np.ones(30,dtype=int)))
    write_json(output/'frozen.json',frozen)
    (output/'frozen.sha256').write_text(sha256(output/'frozen.json')+'\n')
    snapshot_sources(hashes,output/'source_snapshot')
    write_json(output/'ledger.json',[{**r,'status':'pending'} for r in rows])
    write_json(output/'seed_audit.json',seed_audit)
    write_json(output/'STATUS.json',dict(status='prepared_not_executed',robot_episodes_started=0,optimizer_calls=0,
        frozen_sha256=sha256(output/'frozen.json'),cases=120,independent_pairs=30,
        execution_runner_qualified=False,analysis_runner_qualified=False))
    return frozen


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=ROOT/'configs/covariance_payload_evaluation_v1.json')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();f=prepare(args.config,args.output)
    print(json.dumps(dict(cases=len(f['cases']),pairs=len(f['pairs']),seed_audit_passed=f['seed_audit']['passed'],
        storage=f['storage'],precision_example=f['precision_example_no_discordance'],robot_episodes_started=0),indent=2))
