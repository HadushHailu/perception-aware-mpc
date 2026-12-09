"""Posthoc realized sensing/route diagnostics for the synthetic quality lane."""
import argparse
import json
from pathlib import Path
import numpy as np
from perception_mpc.estimation.uncertainty import spatial_variance_factor
from perception_mpc.simulation.replay import RecordedEpisode


def analyze(root):
    root=Path(root)
    report=json.loads((root/'report.json').read_text())
    manifest=json.loads((root/'manifest.json').read_text())
    lane=manifest['settings']['spatial_quality_lane']
    rows=[]
    for trial in report['runs']:
        folder=root/trial['scenario']/f"grasp_{trial['grasp_seed']}"/trial['mode']
        episode=RecordedEpisode(folder/'recording')
        # One sample per control update. Truth is evaluator-only, after execution.
        actual={}
        for index,kind in enumerate(episode.arrays['kinds']):
            if kind!=1:continue
            episode.restore(index)
            actual[round(float(episode.times[index]),8)]=episode.data.xpos[episode.model.body('object').id].copy()
        phases={round(u['simulation_time_s'],8):u['phase'] for u in episode.updates}
        evaluation=json.loads((folder/'belief_evaluation.json').read_text())
        selected=[e for e in evaluation if phases.get(round(e['time_s'],8)) in ['lift','transfer','lower']]
        transfer=[(t,p) for t,p in sorted(actual.items()) if phases.get(t)=='transfer']
        held_positions=[(t,p) for t,p in sorted(actual.items()) if phases.get(t) in ['lift','transfer','lower']]
        records=json.loads((folder/'joint_policy.json').read_text())
        deliveries=sorted({tuple(r['delivered_capture_steps']) for r in records})
        def metrics(points):
            if not points:return None
            factors=[float(spatial_variance_factor(p,{'spatial_quality_lane':lane})) for _,p in points]
            offsets=[abs(float(p[lane['axis']])-lane['center_m']) for _,p in points]
            return dict(samples=len(points),mean_variance_multiplier=float(np.mean(factors)),
                        mean_distance_to_lane_mm=1000*float(np.mean(offsets)),
                        fraction_within_one_width=float(np.mean(np.array(offsets)<=lane['width_m'])))
        rows.append(dict(**trial,held_estimation=dict(samples=len(selected),
            rms_position_error_mm=float(1000*np.sqrt(np.mean([e['position_error_m']**2 for e in selected]))) if selected else None,
            mean_nees=float(np.mean([e['position_nees'] for e in selected])) if selected else None),
            held_sensing=metrics(held_positions),transfer_sensing=metrics(transfer),
            future_delivered_capture_step_patterns=[list(v) for v in deliveries],
            trajectory=[dict(time_s=t,position_m=p.tolist(),phase=phases.get(t),variance_multiplier=float(spatial_variance_factor(p,{'spatial_quality_lane':lane}))) for t,p in held_positions]))
    result=dict(scope=manifest['scope'],lane=lane,runs=rows)
    (root/'information_choice_analysis.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('study',type=Path)
    analyze(parser.parse_args().study)
