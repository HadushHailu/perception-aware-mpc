"""Offline corrected exposure and paired diagnostic summaries; no optimization."""
import argparse
import json
from pathlib import Path
import numpy as np
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.analysis.multitask_fault_exposure import exposure
from perception_mpc.experiments.run_covariance_multitask_setup import read, write


def summarize(root):
    rows=read(root/'report.json')
    result={'cases':[], 'paired':{}, 'scope':'One development seed, descriptive only; no efficacy inference'}
    for row in rows:
        directory=root/'episodes'/(row['task']+'_'+row['method'])
        replay=RecordedEpisode(directory/'recording')
        observed=exposure(replay)
        r=row['result']
        belief=read(directory/'belief.json')
        lowering=[b for b in belief if b['held'] and b['time_s']>=6.]
        holds=[u for u in read(directory/'optimizer.json') if u.get('kind')=='observation_hold']
        result['cases'].append(dict(task=row['task'],method=row['method'],exposure=observed,
            task_success=r['success'],placement_error_xy_mm=1000*r['placement_error_xy_m'],
            optimizer_rejections=r['optimizer']['failures'],minimum_forbidden_clearance_mm=1000*row['minimum_clearance']['distance_m'],
            stack_stability=row['stack_stability'],hold_ticks=len(holds),hold_times_s=[h['time_s'] for h in holds],
            max_measurement_variance_scale=max(b['measurement_noise_variance_scale'] for b in lowering),
            maximum_support_margin_mm=1000*max(max(v[-1] for v in b['object_constraint_tightening_m']) for b in lowering),
            replay_check_passed=row['replay_check']['passed']))
    for task in ['precision','stack']:
        trajectories=[];commands=[]
        for method in ['G-F','G-A']:
            ep=RecordedEpisode(root/'episodes'/(task+'_'+method)/'recording')
            obj=ep.model.body('object').id
            kind=ep.metadata['sample_kinds']['command']
            samples={round(float(ep.times[i]),8):ep.arrays['body_positions'][i,obj] for i in np.flatnonzero(ep.arrays['kinds']==kind)}
            trajectories.append(samples)
            commands.append({round(u['simulation_time_s'],8):np.array(u['command'][:7]) for u in ep.updates})
        ticks=sorted(t for t in trajectories[0] if 6<=t<10.5 and t in trajectories[1])
        gaps=[float(np.linalg.norm(trajectories[0][t]-trajectories[1][t]))*1000 for t in ticks]
        c=[float(np.linalg.norm(commands[0][t]-commands[1][t])) for t in ticks]
        result['paired'][task]=dict(ticks=len(ticks),window_s=[6.,10.5],
            mean_payload_separation_mm=float(np.mean(gaps)),max_payload_separation_mm=max(gaps),
            mean_joint_target_separation_rad=float(np.mean(c)),
            trace=[dict(time_s=t,payload_separation_mm=g,joint_target_separation_rad=q) for t,g,q in zip(ticks,gaps,c)],
            interpretation='Full-pipeline paired differences; estimator means and covariance both differ')
    write(root/'corrected_analysis.json',result)
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    summarize(a.root)
