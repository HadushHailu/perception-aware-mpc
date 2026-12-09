"""Replay the same delivered observations through fixed/adaptive shared filters.

No new commands or plant trajectories are generated; truth is evaluator-only.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.stats import chi2
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.simulation.experiment import ScriptedTransport
from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
from perception_mpc.estimation.uncertainty import PoseObservation


def replay(folder,output):
    folder=Path(folder);episode=RecordedEpisode(folder/'recording')
    load=lambda n:json.loads((folder/n).read_text())
    task=load('task_config.json');scene=load('scene_config.json');predictor=load('grasp_prediction_config.json')
    if predictor.get('measurement_noise_adaptation',{}).get('enabled',False):
        raise ValueError('Replay comparison expects an archived fixed-noise baseline')
    adaptation=json.loads((CONFIG_DIR/'adaptive_noise_config.json').read_text())
    reference=ScriptedTransport(np.load(folder/'joint_waypoints.npy'),task.get('reference_times_s'),task.get('reference_phases'))
    filters={mode:GraspMotionNMPC(episode.model,scene,reference,task['control_period'],load('nmpc_config.json'),load('uncertainty_config.json'),
        load('belief_mpc_config.json'),{**predictor,**({'measurement_noise_adaptation':adaptation} if mode=='adaptive' else {})},
        'calibrated',load('motion_covariance_model.json'),constraint_mode='directional') for mode in ['fixed','adaptive']}
    truth={round(float(t),8):p[episode.model.body('object').id] for t,p in zip(episode.times,episode.arrays['body_positions'])}
    old={round(r['time_s'],8):r for r in load('belief_evaluation.json')};maximum_old_error=0.
    rows=[]
    arrays=['position_camera','rotation_camera','camera_position_world','camera_rotation_world']
    for update in episode.updates:
        observations=[]
        for obs in update['observations']:
            observations.append(PoseObservation(**{k:np.asarray(v) if k in arrays else v for k,v in obs.items()}) if obs is not None else None)
        t=update['simulation_time_s']
        for mode,p in filters.items():
            p.reference_elapsed=update['reference_time_s'];p.physical_phase=update['phase']
            p.update_estimate(t,dict(joint_position=np.asarray(update['joint_position']),joint_velocity=np.asarray(update['joint_velocity']),camera_observations=observations))
            if not p.held:continue
            error=p.filter.position-truth[round(t,8)];nees=float(error@np.linalg.solve(p.filter.P,error))
            if mode=='fixed' and round(t,8) in old:maximum_old_error=max(maximum_old_error,abs(nees-old[round(t,8)]['position_nees']))
            rows.append(dict(time_s=t,mode=mode,position_error_mm=float(np.linalg.norm(error))*1000,nees=nees,
                covered95=bool(nees<=chi2.ppf(.95,3)),variance_scale=p.grasp_filter.measurement_noise_scale))
    sensor=load('uncertainty_config.json');start,end=sensor['degradation_interval_s'];delay=sensor.get('camera_delay_s',0.)
    summary=[]
    for name,bounds in [('held_all',(0.,float('inf'))),('noisy_arrival_window',(start+delay,end+delay))]:
        for mode in filters:
            selected=[r for r in rows if r['mode']==mode and bounds[0]<=r['time_s']<bounds[1]]
            summary.append(dict(window=name,mode=mode,samples=len(selected),mean_nees=float(np.mean([r['nees'] for r in selected])) if selected else None,
                coverage95=float(np.mean([r['covered95'] for r in selected])) if selected else None,
                rms_error_mm=float(np.sqrt(np.mean([r['position_error_mm']**2 for r in selected]))) if selected else None))
    result=dict(source=str(folder),scope='Matched observations on an existing plant trajectory; not new closed-loop controller outcomes',
        maximum_fixed_nees_discrepancy=maximum_old_error,summary=summary,rows=rows,
        adaptation_records=filters['adaptive'].grasp_filter.noise_adaptation_records)
    if maximum_old_error>1e-7:raise ValueError('Fixed filter replay does not reproduce archived evaluation')
    Path(output).write_text(json.dumps(result,indent=2)+'\n');return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('episode',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();replay(args.episode,args.output)
