"""Postprocess captured QPs; no new planning solve or plant commands."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import nnls

from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def audit(run):
    # Use the inputs copied before the diagnostic replay, not mutable inputs.
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    protocol = json.loads((run / 'sources/configs/patil_mechanism_diagnostic_v1.json').read_text())
    saved = json.loads((run / 'sources' / protocol['saved_failure']).read_text())
    problem = PatilArmProblem(config, True)
    belief = GaussianBelief(saved['prior']['mean'], saved['prior']['covariance'])
    replay = json.loads((run / 'planning_replay.json').read_text())
    stages, lines, offset = [], [], 0
    with np.load(run / 'replay_qps.npz') as data:
        for stage in replay['stages']:
            index = offset + len(stage['sqp_iterations']) - 1
            offset = index + 1
            prefix = f'qp_{index:03d}_'
            u, g = data[prefix + 'controls'], data[prefix + 'g'][:-4]
            a, current = data[prefix + 'a'][:, :-4], -data[prefix + 'lower_a']
            speeds = np.tile(problem.speed, len(u))
            rows = np.vstack((a[current <= 1e-7],
                              np.eye(u.size)[u.ravel() + speeds <= 1e-7],
                              -np.eye(u.size)[speeds - u.ravel() <= 1e-7]))
            multipliers = nnls(rows.T, g, maxiter=1000)[0] if len(rows) else np.zeros(0)
            residual = g - rows.T @ multipliers
            record = stage['sqp_iterations'][-1]
            settings = config['solver']
            small_step_only = (record['step_norm_inf'] < settings['step_tolerance_rad_s']
                               and record['predicted_reduction'] > settings['predicted_improvement_tolerance'])
            stages.append({'alpha': stage['optimized_alpha'], 'status': stage['inner_status'],
                           'physical_active_rows': len(rows),
                           'local_smooth_gradient_kkt_residual_inf': float(np.max(abs(residual))),
                           'step': record['step_norm_inf'], 'radius': record['trust_radius'],
                           'step_to_radius_ratio': record['step_norm_inf'] / record['trust_radius'],
                           'predicted_reduction': record['predicted_reduction'],
                           'acceptance_basis': 'small_trust_limited_step' if small_step_only else 'not_small_step_convergence'})
        for index in [offset - 2, offset - 1]:
            prefix = f'qp_{index:03d}_'
            controls = data[prefix + 'controls']
            direction = data[prefix + 'solution'][:controls.size].reshape(controls.shape)
            alpha = float(data[prefix + 'alpha'])
            probes = []
            for fraction in protocol['line_probe_fractions']:
                value = problem.evaluate(belief, controls + fraction * direction, alpha)
                probes.append({'fraction': fraction, 'loss': value.loss,
                               'signed_distances': value.distances, 'violation': value.violation})
            lines.append({'replay_qp_index': index, 'alpha': alpha, 'probes': probes})
    return {'scope': 'postprocessing_existing_saved_QPs_no_optimizer_or_plant_calls',
            'local_smooth_kkt_not_nonsmooth_optimality_certificate': True,
            'physical_active_tolerance': 1e-7, 'stages': stages, 'late_line_probes': lines}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run)
    write_json(args.run / 'trust_region_audit.json', report)
    print(json.dumps({'stage_acceptance_bases': [r['acceptance_basis'] for r in report['stages']]}))


if __name__ == '__main__':
    main()
