"""A paired, scripted sensing mechanism check; no optimization or robot episode.

Evaluator-only scene state generates a completed negative frame or an outage.
The estimator receives only noisy encoder values, missing camera channels and
the acquisition cause. This tests semantics and moment calculations, not sensor
calibration, source-experiment fidelity or comparative task performance.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from perception_mpc.analysis.audit_patil_closed_loop import conditional_moments
from perception_mpc.analysis.diagnose_patil_validation import freeze
from perception_mpc.benchmarks.patil_belief import GaussianBelief, MissingObservationCause
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem
from perception_mpc.experiments.validate_patil_reconstruction import update_from_frame, write_json
from perception_mpc.paths import ROOT


def acquire_frame(problem, hidden_state, *, acquisition_completed, frame_index):
    """Synthetic acquisition. Hidden state stays on this evaluator side."""
    if type(acquisition_completed) is not bool:
        raise ValueError('Acquisition status must be explicit')
    observation = problem.model.expected_observation(hidden_state)
    # Joint encoders are independent of the camera acquisition in this model.
    detected = acquisition_completed and problem.geometry.visible_by_ray(hidden_state, hidden_state[-2:])
    cause = (None if detected else MissingObservationCause.GEOMETRIC_NONDETECTION.value
             if acquisition_completed else MissingObservationCause.CAMERA_DROPOUT.value)
    if not detected:
        observation[-2:] = np.nan
    return {'frame_index': frame_index, 'acquisition_completed': acquisition_completed,
            'object_detected': bool(detected), 'missing_observation_cause': cause,
            'observation': [float(x) if np.isfinite(x) else None for x in observation]}


def consume_frame(problem, belief, command, frame):
    """Dispatch acquisition metadata conservatively, without evaluator truth."""
    completed = frame['acquisition_completed']
    detected = frame['object_detected']
    cause = frame['missing_observation_cause']
    if type(completed) is not bool or type(detected) is not bool:
        raise ValueError('Frame status must be boolean')
    if detected and not completed:
        raise ValueError('A missing acquisition cannot contain a detection')
    if cause == 'geometric_nondetection' and not completed:
        raise ValueError('Geometric non-detection requires a completed acquisition')
    if detected and cause is not None:
        raise ValueError('A detection cannot have a missing-observation cause')
    if not detected:
        cause = MissingObservationCause(cause)
    observation = np.array([np.nan if x is None else x for x in frame['observation']])
    if not detected and np.isfinite(observation[-2:]).any():
        raise ValueError('Absent object channels must be missing, not fabricated values')
    return update_from_frame(problem, belief, command, observation, detected, cause)


def scripted_check(config, settings):
    problem = PatilArmProblem(config, settings['rotating_camera'])
    mean = problem.initial_belief.mean.copy()
    region = problem.geometry.region(mean)
    triangle = max(region.triangles, key=lambda t: abs(np.linalg.det((t[1:] - t[0]).T)))
    mean[-2:] = triangle.mean(axis=0)
    belief = GaussianBelief(mean, problem.initial_belief.covariance)
    normals, bounds, witness = region.complement_halfspaces(mean[-2:], problem.nx)
    direction = witness - mean[-2:]
    hidden = mean.copy()
    hidden[-2:] = witness + settings['hidden_object_exterior_distance_m'] * direction / np.linalg.norm(direction)
    if not problem.geometry.visible_by_ray(mean, mean[-2:]):
        raise ValueError('Fixture mean is not visible')
    if problem.geometry.visible_by_ray(hidden, hidden[-2:]):
        raise ValueError('Fixture truth is still visible')
    command = np.asarray(settings['command_rad_s'])
    results, posteriors = {}, {}
    for condition in settings['acquisition_conditions']:
        frame = acquire_frame(problem, hidden, acquisition_completed=condition == 'completed',
                              frame_index=settings['frame_index'])
        posterior, event = consume_frame(problem, belief, command, frame)
        posteriors[condition] = posterior
        results[condition] = {'frame': frame, 'event': event,
                              'posterior_mean': posterior.mean,
                              'posterior_covariance': posterior.covariance,
                              'object_mean_shift_m': float(np.linalg.norm(posterior.mean[-2:] - mean[-2:])),
                              'object_covariance_trace_m2': float(np.trace(posterior.covariance[-2:, -2:])),
                              'minimum_covariance_eigenvalue': float(np.linalg.eigvalsh(posterior.covariance)[0]),
                              'posterior_mean_signed_distance_m': problem.geometry.signed_distance(posterior.mean)}

    # Independent encoder-only update in information form, followed by SciPy's
    # scalar truncated-normal moments for the adapter-selected halfspaces.
    predicted_mean = mean.copy()
    predicted_mean[:problem.nu] += problem.model.dt * command
    predicted_cov = belief.covariance + problem.model.process_noise_factor @ problem.model.process_noise_factor.T
    h = np.eye(problem.nx)[:problem.nu]
    r = (problem.model.measurement_noise_factor @ problem.model.measurement_noise_factor.T)[:problem.nu, :problem.nu]
    encoder_cov = np.linalg.inv(np.linalg.inv(predicted_cov) + h.T @ np.linalg.solve(r, h))
    observation = np.asarray(results['completed']['frame']['observation'][:problem.nu])
    expected_encoders = predicted_mean[:problem.nu]
    encoder_mean = predicted_mean + encoder_cov @ h.T @ np.linalg.solve(r, observation - expected_encoders)
    oracle_mean, oracle_cov = encoder_mean.copy(), encoder_cov.copy()
    event = results['completed']['event']
    for a, b in zip(event['truncation_normals'], event['truncation_bounds']):
        oracle_mean, oracle_cov = conditional_moments(oracle_mean, oracle_cov, a, b)
    geometric, dropout = posteriors['completed'], posteriors['camera_dropout']
    checks = {
        'estimated_object_expected_visible': problem.geometry.signed_distance(mean) < 0,
        'true_object_geometrically_invisible': not problem.geometry.visible_by_ray(hidden, hidden[-2:]),
        'completed_negative_frame_has_constraints': event['geometric_constraints'] > 0,
        'dropout_has_no_geometric_constraints': results['camera_dropout']['event']['geometric_constraints'] == 0,
        'geometric_mean_matches_independent_moments': bool(np.max(abs(geometric.mean - oracle_mean)) <= settings['posterior_mean_tolerance']),
        'geometric_covariance_matches_independent_moments': bool(np.max(abs(geometric.covariance - oracle_cov)) <= settings['posterior_covariance_tolerance']),
        'dropout_mean_matches_encoder_only': bool(np.max(abs(dropout.mean - encoder_mean)) <= settings['posterior_mean_tolerance']),
        'dropout_covariance_matches_encoder_only': bool(np.max(abs(dropout.covariance - encoder_cov)) <= settings['posterior_covariance_tolerance']),
        'geometric_object_mean_moves': results['completed']['object_mean_shift_m'] > 1e-6,
        'dropout_object_mean_does_not_move': results['camera_dropout']['object_mean_shift_m'] < 1e-12,
        'geometric_object_trace_reduces': np.trace(geometric.covariance[-2:, -2:]) < np.trace(encoder_cov[-2:, -2:]),
        'dropout_object_trace_unchanged': bool(np.max(abs(dropout.covariance[-2:, -2:] - belief.covariance[-2:, -2:])) < 1e-12),
        'both_covariances_symmetric_psd': all(np.max(abs(p.covariance - p.covariance.T)) < 1e-12 and np.linalg.eigvalsh(p.covariance)[0] >= 0 for p in posteriors.values()),
        'frame_payload_contains_no_truth': all('truth' not in str(results[c]['frame']) and 'hidden' not in str(results[c]['frame']) for c in results),
        'same_encoder_data_and_missing_object_channels': results['completed']['frame']['observation'] == results['camera_dropout']['frame']['observation'],
    }
    checks = {k: bool(v) for k, v in checks.items()}
    return {'kind': 'scripted_sensor_mechanism_check_not_robot_episode', 'all_checks_passed': all(checks.values()),
            'new_robot_episodes': 0, 'robot_commands_applied': 0, 'optimizer_calls': 0,
            'simulated_acquisition_conditions': 2, 'checks': checks,
            'prior_mean': mean, 'prior_covariance': belief.covariance,
            'evaluator_only_hidden_state': hidden, 'evaluator_only_witness': witness,
            'cases': results,
            'independent_mean_max_error': float(np.max(abs(geometric.mean - oracle_mean))),
            'independent_covariance_max_error': float(np.max(abs(geometric.covariance - oracle_cov))),
            'sequential_intersection_is_approximate': True,
            'closed_loop_branch_coverage_established': False,
            'calibration_or_performance_claim': False, 'published_comparator_admitted': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, default=ROOT / 'configs/patil_mechanism_diagnostic_v1.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    protocol = freeze(args.protocol.resolve(), args.output,
                      ['perception_mpc/experiments/validate_patil_nondetection.py',
                       'perception_mpc/analysis/audit_patil_closed_loop.py'])
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    report = scripted_check(config, protocol['scripted_sensor_fixture'])
    write_json(args.output / 'sensor_mechanism.json', report)
    print(json.dumps({'all_checks_passed': report['all_checks_passed'],
                      'checks': report['checks'],
                      'conditions': {k: {n: r[n] for n in ['object_mean_shift_m', 'object_covariance_trace_m2']}
                                     for k, r in report['cases'].items()}}), flush=True)
    if not report['all_checks_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
