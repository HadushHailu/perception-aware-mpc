"""Frozen value-only audit of saved SQP directions, with no optimizer calls."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.special import expit

from perception_mpc.analysis.audit_patil_nonsmooth import independent_prediction
from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem
from perception_mpc.benchmarks.patil_nonsmooth import distance_cost_gradient
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def covariance_objective(config, prior, distances, nu, alpha):
    """Independent information-form forecast; no controller covariance calls."""
    m, o = config['model'], config['objective']
    process = [m['process_joint_std_rad_per_step']] * 3 + ([m['process_camera_std_rad_per_step']] if nu == 4 else []) + [m['process_object_std_m_per_step']] * 2
    sensor = [m['measurement_joint_std_rad']] * 3 + ([m['measurement_camera_std_rad']] if nu == 4 else []) + [m['measurement_object_std_m']] * 2
    cost = [o['joint_covariance_weight']] * 3 + ([o['camera_covariance_weight']] if nu == 4 else []) + [o['object_covariance_weight']] * 2
    p = np.asarray(prior['covariance']).copy()
    loss = float(np.diag(p) @ cost)
    for d in distances:
        mask = np.r_[np.ones(nu), np.repeat(expit(-alpha * d), 2)]
        p = np.linalg.inv(np.linalg.inv(p + np.diag(np.square(process))) + np.diag(mask ** 2 / np.square(sensor)))
        loss += np.diag(p) @ cost
    return float(loss)


def information_rollout(config, prior, controls, alpha, geometry):
    q, constraints, jac = independent_prediction(config, prior, controls, alpha)
    mean = np.asarray(prior['mean'])
    states = np.tile(mean, (len(q), 1))
    states[:, :controls.shape[1]] = q
    distances = np.array([geometry.signed_distance(state) for state in states])
    loss = covariance_objective(config, prior, distances, controls.shape[1], alpha)
    loss += config['objective']['control_effort_weight'] * np.sum(controls ** 2)
    ray_mismatch = [k for k, (state, d) in enumerate(zip(states, distances))
                    if abs(d) > 1e-9 and geometry.visible_by_ray(state, state[-2:]) != (d < 0)]
    return {'loss': float(loss), 'constraints': constraints, 'jacobian': jac,
            'distances': distances, 'ray_membership_mismatch_indices': ray_mismatch}


def model_reduction(fraction, linear, quadratic, constraints, slopes, penalty):
    change = penalty * (np.maximum(-constraints[-4:], 0).sum()
                        - np.maximum(-(constraints + fraction * slopes)[-4:], 0).sum())
    return float(-fraction * linear - .5 * fraction ** 2 * quadratic + change)


def run(protocol_path, output):
    protocol = json.loads(protocol_path.read_text())
    if (not protocol['frozen_before_execution'] or protocol['maximum_optimizer_calls'] != 0
            or protocol['maximum_new_robot_episodes'] != 0):
        raise ValueError('Value-only audit requires zero optimizer/plant calls')
    for name, digest in protocol['source_and_input_sha256'].items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError('Changed frozen audit input: ' + name)
    output.mkdir(parents=True, exist_ok=False)
    hashes = {}
    for name in [protocol_path.relative_to(ROOT).as_posix(), *protocol['source_and_input_sha256']]:
        content = (ROOT / name).read_bytes()
        target = output / 'sources' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)
        hashes[name] = hashlib.sha256(content).hexdigest()
    write_json(output / 'freeze_receipt.json', {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'before_value_evaluations': True,
        'source_sha256': hashes})
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    start = time.perf_counter()
    reports, value_calls, independent_calls, distance_sensitivity_calls = [], 0, 0, 0
    for case in protocol['cases']:
        saved = json.loads((ROOT / case['saved_record']).read_text())
        prior = saved['prior']
        belief = GaussianBelief(prior['mean'], prior['covariance'])
        problem = PatilArmProblem(config, case['rotating_camera'])
        stage = saved['plan']['stages'][-1]
        alpha = stage['optimized_alpha']
        rows = []
        for index in protocol['saved_iteration_indices']:
            row = stage['sqp_iterations'][index]
            u = np.asarray(row['controls'])
            direction = np.asarray(row['qp_direction']).reshape(u.shape)
            model = row['bundle_model']
            d = direction.ravel()
            linear = float(np.asarray(model['base_gradient']) @ d
                           + sum(np.max(np.asarray(group) @ d) for group in model['groups']))
            base = problem.evaluate(belief, u, alpha)
            value_calls += 1
            independent = information_rollout(config, prior, u, alpha, problem.geometry)
            independent_calls += 1
            constraints, jac = independent['constraints'], independent['jacobian']
            slopes, penalty = jac @ d, row['penalty']
            change = penalty * (np.maximum(-constraints[-4:], 0).sum()
                                - np.maximum(-(constraints + slopes)[-4:], 0).sum())
            quadratic = float(2 * (-linear + change - row['predicted_reduction']))
            merit = base.loss + penalty * np.maximum(-base.constraints[-4:], 0).sum()
            probes, production_by_fraction = [], {}
            maximum_forecast_error = abs(independent['loss'] - base.loss)
            for fraction in protocol['probe_fractions']:
                if (value_calls >= protocol['maximum_production_rollouts']
                        or time.perf_counter() - start > protocol['maximum_wall_s']):
                    raise RuntimeError('Frozen value-audit budget exhausted')
                trial_u = u + fraction * direction
                trial = problem.evaluate(belief, trial_u, alpha)
                value_calls += 1
                oracle = information_rollout(config, prior, trial_u, alpha, problem.geometry)
                independent_calls += 1
                maximum_forecast_error = max(maximum_forecast_error, abs(oracle['loss'] - trial.loss))
                actual = float(merit - trial.loss - penalty * np.maximum(-trial.constraints[-4:], 0).sum())
                predicted = model_reduction(fraction, linear, quadratic, constraints, slopes, penalty)
                production_by_fraction[fraction] = (actual, predicted)
                probes.append({'fraction': fraction, 'actual_merit_reduction': actual,
                    'model_merit_reduction': predicted,
                    'objective_directional_quotient': float((trial.loss - base.loss) / fraction),
                    'loss': trial.loss, 'signed_distances': trial.distances,
                    'distance_change': trial.distances - base.distances,
                    'features': trial.visibility_features,
                    'ray_membership_mismatch_indices': oracle['ray_membership_mismatch_indices']})
            replay_errors = []
            for trial in row['line_search']:
                actual, predicted = production_by_fraction[trial['fraction']]
                replay_errors.append({'fraction': trial['fraction'],
                    'actual_reduction_error': abs(actual - trial['actual_reduction']),
                    'predicted_reduction_error': abs(predicted - trial['predicted_reduction'])})
            beta_checks = []
            if index == protocol['saved_iteration_indices'][-1]:
                beta = distance_cost_gradient(problem, base, alpha)
                for step in protocol['distance_sensitivity_difference_steps_m']:
                    numerical = []
                    for j in range(len(u)):
                        delta = np.zeros(len(u)); delta[j] = step
                        plus = covariance_objective(config, prior, base.distances[1:] + delta, problem.nu, alpha)
                        minus = covariance_objective(config, prior, base.distances[1:] - delta, problem.nu, alpha)
                        distance_sensitivity_calls += 2
                        numerical.append((plus - minus) / (2 * step))
                    beta_checks.append({'difference_step_m': step,
                        'independent_beta': numerical, 'recorded_formula_beta': beta,
                        'maximum_absolute_error': float(np.max(abs(beta - numerical)))})
            rows.append({'iteration': index, 'alpha': alpha, 'base_loss': base.loss,
                'saved_base_loss_error': abs(base.loss - row['loss']),
                'sampled_model_linear_directional_slope': linear,
                'directional_curvature_inferred_from_full_prediction': quadratic,
                'maximum_independent_forecast_loss_error': maximum_forecast_error,
                'base_signed_distances': base.distances, 'base_features': base.visibility_features,
                'line_search_replay_errors': replay_errors, 'probes': probes,
                'distance_cost_sensitivity_checks': beta_checks})
        report = {'case_id': case['id'], 'rows': rows}
        write_json(output / (case['id'] + '.json'), report)
        reports.append({'case_id': case['id'], 'rows': len(rows),
            'maximum_independent_loss_error': max(r['maximum_independent_forecast_loss_error'] for r in rows),
            'maximum_saved_line_search_actual_error': max(e['actual_reduction_error'] for r in rows for e in r['line_search_replay_errors']),
            'maximum_saved_line_search_prediction_error': max(e['predicted_reduction_error'] for r in rows for e in r['line_search_replay_errors'])})
        print(json.dumps(reports[-1]), flush=True)
    summary = {'study_id': protocol['study_id'], 'cases': reports, 'wall_s': time.perf_counter() - start,
               'production_rollouts': value_calls, 'independent_information_rollouts': independent_calls,
               'independent_distance_sensitivity_rollouts': distance_sensitivity_calls,
               'optimizer_calls': 0, 'new_robot_episodes': 0, 'commands_applied': 0,
               'controller_or_numerical_settings_changed': False,
               'scope': 'saved_directions_value_and_forecast_checks_not_an_independent_nonlinear_optimizer_solution'}
    write_json(output / 'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.protocol.resolve(), args.output.resolve())


if __name__ == '__main__':
    main()
