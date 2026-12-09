"""Independent algebraic audit of saved branch-model certificates/forecast.

No optimizer, actuator or sensor calls. Finite local branch certificates are
checked as such, without claiming exact nonsmooth optimality or global minima.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.special import expit

from perception_mpc.experiments.validate_patil_reconstruction import write_json


def independent_prediction(config, prior, controls, alpha):
    u = np.asarray(controls)
    n, nu = u.shape
    m, o = config['model'], config['objective']
    dt, mean = m['time_step_s'], np.asarray(prior['mean'])
    q = mean[:nu] + dt * np.cumsum(u, axis=0)
    jac = np.zeros((n, nu, u.size))
    for k in range(n):
        for j in range(k + 1):
            jac[k, :, j * nu:(j + 1) * nu] = dt * np.eye(nu)
    bounds = np.array([m['joint_limits_rad']] * 3 + ([m['camera_offset_limits_rad']] if nu == 4 else []))
    g, a = [], []
    for k in range(n):
        g.extend(q[k] - bounds[:, 0]); g.extend(bounds[:, 1] - q[k])
        a.extend(jac[k]); a.extend(-jac[k])
    directions = np.cumsum(q[-1, :3])
    links = np.asarray(config['geometry']['link_lengths_m'])[:, None] * np.c_[np.cos(directions), np.sin(directions)]
    tip = np.asarray(config['geometry']['base_position_m']) + links.sum(axis=0)
    remaining = np.flip(np.cumsum(np.flip(links, axis=0), axis=0), axis=0)
    tip_jacobian = np.stack((-remaining[:, 1], remaining[:, 0])) @ jac[-1, :3]
    error = tip - mean[-2:]
    g.extend(o['terminal_mean_box_halfwidth_m'] - error)
    g.extend(o['terminal_mean_box_halfwidth_m'] + error)
    a.extend(-tip_jacobian); a.extend(tip_jacobian)
    return q, np.asarray(g), np.asarray(a)


def audit_certificate(config, prior, alpha, row):
    u = np.asarray(row['controls'])
    _, constraints, jac = independent_prediction(config, prior, u, alpha)
    certificate, model = row['physical_stationarity'], row['bundle_model']
    gradient = np.asarray(model['base_gradient']).copy()
    simplex = 0.
    for group, weight in zip(model['groups'], certificate['branch_weights']):
        group, weight = np.asarray(group), np.asarray(weight)
        simplex = max(simplex, abs(float(weight.sum()) - 1), float(max(0., -weight.min())))
        gradient += weight @ group
    active = np.asarray(certificate['active_constraint_indices'], dtype=int)
    lower = np.asarray(certificate['lower_actuator_indices'], dtype=int)
    upper = np.asarray(certificate['upper_actuator_indices'], dtype=int)
    identity = np.eye(u.size)
    rows = np.vstack((jac[active], identity[lower], -identity[upper]))
    m = config['model']
    speed = np.tile([m['joint_speed_limit_rad_s']] * 3 + ([m['camera_speed_limit_rad_s']] if u.shape[1] == 4 else []), len(u))
    slack = np.r_[constraints[active], u.ravel()[lower] + speed[lower], speed[upper] - u.ravel()[upper]]
    multipliers = np.asarray(certificate['multipliers'])
    residual = float(np.max(abs(gradient - rows.T @ multipliers)))
    pose, _, _ = independent_prediction(config, prior, u, alpha)
    sample_distance = 0.
    for center, note in zip(pose, model.get('sampling_notes', [])):
        sample_distance = max(sample_distance, float(np.max(abs(np.asarray(note['sample_poses']) - center))))
    checks = {
        'convex_weights': simplex <= 1e-6,
        'normal_multipliers_nonnegative': bool(np.all(multipliers >= -1e-10)),
        'physical_active_rows': bool(np.max(abs(slack), initial=0.) <= 1e-7),
        'stationarity_residual': residual <= 1e-5,
        'residual_record_matches': (certificate['residual_inf'] is not None
                                    and abs(residual - certificate['residual_inf']) <= 1e-12),
        'feasible': bool(np.min(constraints) >= -config['solver']['feasibility_tolerance'] and np.all(abs(u.ravel()) <= speed + config['solver']['feasibility_tolerance'])),
        'final_sampling_radius': row['sampling_radius_rad'] <= 1e-7,
        'samples_within_recorded_neighborhood': sample_distance <= row['sampling_radius_rad'] + 1e-12,
        'small_model_step': bool(row['small_model_step']),
    }
    checks = {key: bool(value) for key, value in checks.items()}
    return {'passed': all(checks.values()), 'checks': checks,
            'residual_inf': residual, 'convex_weight_error': simplex,
            'sample_distance_inf_rad': sample_distance, 'alpha': alpha}


def audit_plan(config, prior, plan):
    certificates = [audit_certificate(config, prior, st['optimized_alpha'], st['sqp_iterations'][-1])
                    for st in plan['stages'] if st.get('inner_status') == 'converged']
    u, value = np.asarray(plan['controls']), plan['prediction']
    q, g, _ = independent_prediction(config, prior, u, plan['final_alpha'])
    nu, m, o = u.shape[1], config['model'], config['objective']
    process = [m['process_joint_std_rad_per_step']] * 3 + ([m['process_camera_std_rad_per_step']] if nu == 4 else []) + [m['process_object_std_m_per_step']] * 2
    sensor = [m['measurement_joint_std_rad']] * 3 + ([m['measurement_camera_std_rad']] if nu == 4 else []) + [m['measurement_object_std_m']] * 2
    cost = np.array([o['joint_covariance_weight']] * 3 + ([o['camera_covariance_weight']] if nu == 4 else []) + [o['object_covariance_weight']] * 2)
    p = np.asarray(prior['covariance']).copy()
    forecast, loss = [p.copy()], float(np.diag(p) @ cost + o['control_effort_weight'] * np.sum(u ** 2))
    for distance in value['signed_distances'][1:]:
        delta = np.r_[np.ones(nu), np.repeat(expit(-plan['final_alpha'] * distance), 2)]
        p = np.linalg.inv(np.linalg.inv(p + np.diag(np.square(process))) + np.diag(delta ** 2 / np.square(sensor)))
        forecast.append(p)
        loss += np.diag(p) @ cost
    covariance_error = float(np.max(abs(np.asarray(forecast) - value['covariances'])))
    weights = expit(-plan['final_alpha'] * np.asarray(value['signed_distances']))
    binary_error = float(np.max(abs(weights - (np.asarray(value['signed_distances']) < 0))))
    constraint_error = float(np.max(abs(g - value['constraints'])))
    state_error = float(np.max(abs(q - np.asarray(value['states'])[1:, :nu])))
    checks = {'accepted_status': plan['status'] == 'accepted' and plan['accepted'],
              'nonempty_verified_stage_certificates': bool(certificates) and all(c['passed'] for c in certificates),
              'every_optimized_stage_converged': all(s.get('inner_status') == 'converged' for s in plan['stages']),
              'independent_forecast_covariance': covariance_error <= 1e-10,
              'independent_objective': abs(loss - value['loss']) <= 1e-10,
              'independent_constraints': constraint_error <= 1e-10,
              'independent_mean_dynamics': state_error <= 1e-12,
              'homotopy_binary_agreement': binary_error <= config['solver']['homotopy_binary_tolerance'],
              'outer_iteration_limits': all(len(s.get('sqp_iterations', [])) <= config['solver']['max_sqp_iterations_per_stage'] for s in plan['stages']),
              'planning_wall_limit': plan['wall_s'] <= config['solver']['max_plan_wall_s']}
    checks = {key: bool(value) for key, value in checks.items()}
    return {'all_checks_passed': all(checks.values()), 'checks': checks, 'stage_certificates': certificates,
            'covariance_max_error': covariance_error, 'objective_error': abs(loss - value['loss']),
            'constraint_max_error': constraint_error, 'mean_dynamics_max_error': state_error,
            'binary_agreement_max_error': binary_error, 'new_optimizer_or_plant_calls': 0,
            'scope': 'finite_sampled_local_model_certificates_not_exact_Clarke_optimality'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    protocol = json.loads((args.run / 'sources' / ('configs/' + args.run.name + '.json')).read_text())
    config = json.loads((args.run / 'sources' / protocol['base_configuration']).read_text())
    prior = json.loads((args.run / 'sources' / protocol['saved_failure']).read_text())['prior']
    report = audit_plan(config, prior, json.loads((args.run / 'full_replay.json').read_text()))
    write_json(args.run / 'independent_audit.json', report)
    print(json.dumps(report))
    if not report['all_checks_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
