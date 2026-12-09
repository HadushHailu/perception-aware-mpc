"""Offline integrity and outcome audit of frozen planar MPC logs.

This module never invokes an optimizer or steps a plant. Gaussian updates and
future covariances are checked in information form; truncation uses SciPy's
one-dimensional conditional moments. Geometry mode selection remains the
declared reconstruction, not independent author-code validation.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.special import expit
from scipy.stats import truncnorm

from perception_mpc.benchmarks.patil_geometry import PlanarArmGeometry


def geometry_for(config, rotating):
    g = config['geometry']
    return PlanarArmGeometry(g['link_lengths_m'], g['link_widths_m'], g['base_position_m'],
                             g['camera_position_m'], g['camera_heading_rad'],
                             g['camera_half_fov_rad'], g['camera_depth_m'], rotating)


def noise_vectors(config, rotating):
    m = config['model']
    q = [m['process_joint_std_rad_per_step']] * 3
    r = [m['measurement_joint_std_rad']] * 3
    if rotating:
        q += [m['process_camera_std_rad_per_step']]
        r += [m['measurement_camera_std_rad']]
    return np.array(q + [m['process_object_std_m_per_step']] * 2), np.array(r + [m['measurement_object_std_m']] * 2)


def fk(config, angles):
    direction = np.cumsum(angles)
    return np.array(config['geometry']['base_position_m']) + np.sum(
        np.array(config['geometry']['link_lengths_m'])[:, None]
        * np.column_stack((np.cos(direction), np.sin(direction))), axis=0)


def conditional_moments(mean, covariance, normal, bound):
    """Full Gaussian moments using an independent scalar truncnorm calculation."""
    normal = np.asarray(normal)
    variance = float(normal @ covariance @ normal)
    if variance <= 0:
        raise ValueError('Nonpositive projected variance in logged truncation')
    sigma = np.sqrt(variance)
    threshold = (bound - normal @ mean) / sigma
    scalar_mean, scalar_variance = truncnorm.stats(-np.inf, threshold, moments='mv')
    cross = covariance @ normal / sigma
    return mean + cross * scalar_mean, covariance + np.outer(cross, cross) * (scalar_variance - 1)


def audit_case(config, episode):
    rotating = episode['case']['rotating_camera']
    nu, nx = (4, 6) if rotating else (3, 5)
    count, dt = config['model']['initial_intervals'], config['model']['time_step_s']
    geometry = geometry_for(config, rotating)
    qstd, rstd = noise_vectors(config, rotating)
    qcov, rvar = np.diag(qstd ** 2), rstd ** 2
    rng = np.random.default_rng(episode['case']['seed'])
    process = rng.standard_normal((count, nx))
    sensors = rng.standard_normal((count, nx))
    mean, covariance = np.array(episode['initial']['mean']), np.array(episode['initial']['covariance'])
    truth = np.array(episode['initial']['truth'])
    previous_controls = None
    errors = []
    residuals = {}
    minimum_eigenvalue = float(np.linalg.eigvalsh(covariance)[0])
    maximum_plan_violation = 0.
    applied_count = 0
    detections, negative_updates, nondetections = 0, 0, 0
    series = [{'time_s': 0., 'object_covariance_trace_m2': float(np.trace(covariance[-2:, -2:])),
               'object_estimation_error_m': float(np.linalg.norm(mean[-2:] - truth[-2:])),
               'tip_error_m': float(np.linalg.norm(fk(config, truth[:3]) - truth[-2:]))}]

    def check(condition, label):
        if not condition:
            errors.append(label)

    def close(actual, expected, label, tolerance=2e-9):
        actual, expected = np.asarray(actual), np.asarray(expected)
        if actual.shape != expected.shape or not np.isfinite(actual).all():
            errors.append(label)
            return
        error = float(np.max(np.abs(actual - expected))) if actual.size else 0.
        residuals[label.split(':')[0]] = max(residuals.get(label.split(':')[0], 0.), error)
        check(error <= tolerance, label)

    for index, record in enumerate(episode['records']):
        check(record['step'] == index, f'step_index:{index}')
        prior = record.get('prior')
        check(prior is not None, f'prior_logged:{index}')
        if prior is None:
            continue
        close(prior['mean'], mean, f'prior_mean:{index}')
        close(prior['covariance'], covariance, f'prior_covariance:{index}')
        warm = prior['warm_start']
        if previous_controls is None:
            check(warm is None, f'first_warm_start:{index}')
        else:
            close(warm, previous_controls[1:], f'warm_start:{index}')
        plan = record.get('plan')
        if plan is None:
            check(not record['actuation_applied'], f'no_plan_no_actuation:{index}')
            break
        check(plan['remaining_intervals'] == count - index, f'shrinking_horizon:{index}')
        controls = np.asarray(plan['controls'])
        check(controls.shape == (count - index, nu), f'control_shape:{index}')
        if not record['actuation_applied']:
            check(not plan['accepted'], f'accepted_without_actuation:{index}')
            break
        check(plan['accepted'] and plan['status'] == 'accepted', f'accepted_only:{index}')
        close(record['command'], controls[0], f'first_command_only:{index}')
        check(plan['wall_s'] <= config['solver']['max_plan_wall_s'], f'plan_wall_limit:{index}')
        prediction = plan['prediction']
        forecast_mean, forecast_covariance = mean.copy(), covariance.copy()
        close(prediction['states'][0], mean, f'forecast_initial_mean:{index}')
        close(prediction['covariances'][0], covariance, f'forecast_initial_covariance:{index}')
        for k, command in enumerate(controls):
            forecast_mean[:nu] += dt * command
            delta = np.r_[np.ones(nu), np.repeat(expit(-plan['final_alpha'] * geometry.signed_distance(forecast_mean)), 2)]
            forecast_covariance = np.linalg.inv(np.linalg.inv(forecast_covariance + qcov)
                                                 + np.diag(delta ** 2 / rvar))
            close(prediction['states'][k + 1], forecast_mean, f'forecast_mean:{index}:{k}')
            close(prediction['covariances'][k + 1], forecast_covariance,
                  f'forecast_covariance:{index}:{k}')
        speed = [config['model']['joint_speed_limit_rad_s']] * 3
        bounds = [config['model']['joint_limits_rad']] * 3
        if rotating:
            speed += [config['model']['camera_speed_limit_rad_s']]
            bounds += [config['model']['camera_offset_limits_rad']]
        bounds = np.asarray(bounds)
        check(np.all(np.abs(controls) <= np.array(speed) + 1e-5), f'actuator_bounds:{index}')
        states = np.asarray(prediction['states'])[1:, :nu]
        check(np.all(states >= bounds[:, 0] - 1e-5) and np.all(states <= bounds[:, 1] + 1e-5),
              f'predicted_joint_bounds:{index}')
        tip = fk(config, forecast_mean[:3])
        check(np.max(np.abs(tip - forecast_mean[-2:])) <= config['objective']['terminal_mean_box_halfwidth_m'] + 1e-5,
              f'terminal_mean_target:{index}')
        violation = max(0., -min(prediction['constraints']))
        maximum_plan_violation = max(maximum_plan_violation, violation)
        check(violation <= config['solver']['feasibility_tolerance'], f'logged_plan_constraints:{index}')

        command = np.asarray(record['command'])
        truth[:nu] += dt * command
        truth += qstd * process[index]
        close(record['evaluator_truth'], truth, f'plant_replay:{index}')
        expected_observation = truth.copy()
        expected_observation[-2:] -= config['geometry']['camera_position_m']
        expected_observation += rstd * sensors[index]
        detected = geometry.visible_by_ray(truth, truth[-2:])
        check(record['object_detected'] == detected, f'acquisition_visibility:{index}')
        check(record['acquisition_completed'], f'acquisition_status:{index}')
        if not detected:
            check(record['observation'][-2:] == [None, None], f'missing_pose_not_fabricated:{index}')
            check(record['missing_observation_cause'] == 'geometric_nondetection', f'nondetection_cause:{index}')
        indices = np.arange(nx if detected else nu)
        observation = np.array([record['observation'][j] for j in indices])
        close(observation, expected_observation[indices], f'sensor_replay:{index}')
        mean[:nu] += dt * command
        predicted_observation = mean.copy()
        predicted_observation[-2:] -= config['geometry']['camera_position_m']
        covariance = np.linalg.inv(np.linalg.inv(covariance + qcov)
                                    + np.diag(np.r_[np.ones(nu), int(detected), int(detected)] / rvar))
        mean += (covariance[:, indices] / rvar[indices]) @ (observation - predicted_observation[indices])
        event = record['belief_event']
        normals, boundaries = event['truncation_normals'], event['truncation_bounds']
        expected_negative = not detected and geometry.signed_distance(mean) < 0
        check(bool(event['geometric_constraints']) == expected_negative, f'negative_observation_gate:{index}')
        check(event['geometric_constraints'] == len(normals) == len(boundaries), f'negative_observation_count:{index}')
        for normal, bound in zip(normals, boundaries):
            mean, covariance = conditional_moments(mean, covariance, normal, bound)
        close(record['mean'], mean, f'posterior_mean:{index}')
        close(record['covariance'], covariance, f'posterior_covariance:{index}')
        close(record['covariance'], np.asarray(record['covariance']).T, f'covariance_symmetry:{index}')
        minimum_eigenvalue = min(minimum_eigenvalue, float(np.linalg.eigvalsh(record['covariance'])[0]))
        check(minimum_eigenvalue >= -1e-12, f'covariance_PSD:{index}')
        close(record['evaluator_tip'], fk(config, truth[:3]), f'tip_FK:{index}')
        applied_count += 1
        detections += int(detected)
        nondetections += int(not detected)
        negative_updates += int(bool(event['geometric_constraints']))
        series.append({'time_s': applied_count * dt,
                       'object_covariance_trace_m2': float(np.trace(covariance[-2:, -2:])),
                       'object_estimation_error_m': float(np.linalg.norm(mean[-2:] - truth[-2:])),
                       'tip_error_m': float(np.linalg.norm(fk(config, truth[:3]) - truth[-2:])),
                       'detected': bool(detected), 'negative_update': bool(event['geometric_constraints']),
                       'planning_wall_s': plan['wall_s'], 'remaining_intervals': plan['remaining_intervals']})
        previous_controls = controls
    final_error = float(np.linalg.norm(fk(config, truth[:3]) - truth[-2:]))
    complete = applied_count == count and episode['status'] == 'complete'
    reached = complete and final_error <= config['validation']['reach_evaluation_tolerance_m']
    check(episode['complete'] == complete, 'completion_scoring')
    check(episode['reached_object'] == reached, 'reach_scoring')
    close([episode['final_reach_error_m']], [final_error], 'final_error_scoring')
    return {'case_id': episode['case']['id'], 'status': episode['status'], 'trace_checks_passed': not errors,
            'errors': errors, 'applied_steps': applied_count, 'complete': complete,
            'reached_object': reached, 'closed_loop_case_passed': bool(not errors and reached),
            'final_true_tip_error_m': final_error, 'minimum_covariance_eigenvalue': minimum_eigenvalue,
            'maximum_plan_constraint_violation': maximum_plan_violation,
            'detection_frames': detections, 'nondetection_frames': nondetections,
            'informative_negative_updates': negative_updates, 'maximum_residuals': residuals,
            'series': series}


def audit_directory(run):
    receipt = json.loads((run / 'freeze_receipt.json').read_text())
    summary = json.loads((run / 'summary.json').read_text())
    source_errors = [name for name, digest in receipt['source_sha256'].items()
                     if hashlib.sha256((run / 'sources' / name).read_bytes()).hexdigest() != digest]
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    protocol_path = run / 'sources/configs' / (summary['study_id'] + '.json')
    protocol = json.loads(protocol_path.read_text()) if protocol_path.exists() else {}
    for name, digest in protocol.get('numerical_source_sha256', {}).items():
        if receipt['source_sha256'].get(name) != digest:
            source_errors.append('numerical_pin:' + name)
    cases = []
    for case in config['validation']['cases']:
        path = run / case['id'] / 'episode.json'
        if path.exists():
            episode = json.loads(path.read_text())
            result = audit_case(config, episode)
            if protocol.get('solver_kind') == 'sampled_branch_sqp':
                from perception_mpc.analysis.audit_patil_nonsmooth import audit_plan
                plans = [{'step': r['step'], **audit_plan(config, r['prior'], r['plan'])}
                         for r in episode['records'] if r.get('plan', {}).get('accepted')]
                passed = all(p['all_checks_passed'] for p in plans)
                result['accepted_plan_audits'] = plans
                result['accepted_plan_certificates_passed'] = passed
                result['closed_loop_case_passed'] &= passed
            cases.append(result)
        else:
            cases.append({'case_id': case['id'], 'status': 'not_attempted', 'closed_loop_case_passed': False})
    report = {'study_id': summary['study_id'], 'frozen_sources_passed': not source_errors,
              'source_errors': source_errors, 'cases': cases,
              'both_closed_loop_cases_passed': bool(not source_errors and all(c['closed_loop_case_passed'] for c in cases)),
              'informative_nondetection_exercised': any(c.get('informative_negative_updates', 0) > 0 for c in cases),
              'independent_published_comparator_admitted': False,
              'exact_author_reproduction_established': False,
              'additional_episodes': 0, 'rendering_or_replay_steps_are_new_trials': False}
    (run / 'analysis_summary.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    result = audit_directory(args.run.resolve())
    print(json.dumps({k: v for k, v in result.items() if k != 'cases'}, indent=2))
    for case in result['cases']:
        print(json.dumps({k: v for k, v in case.items() if k not in ['series', 'maximum_residuals']}))


if __name__ == '__main__':
    main()
