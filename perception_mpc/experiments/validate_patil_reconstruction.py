"""Bounded two-case native-model reconstruction, never a comparison batch.

Plant truth is local to the simulator. The controller receives only its current
belief and completed-frame observations/metadata. Frozen choices are archived
before solving; output directories cannot be overwritten.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import time

import numpy as np
import scipy
import casadi

from perception_mpc.benchmarks.patil_belief import (
    GaussianBelief, MissingObservationCause, condition_on_nondetection,
    masked_measurement_update,
)
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PatilArmMPC
from perception_mpc.paths import ROOT


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, default=json_value, allow_nan=False) + '\n')


def freeze_inputs(config_path, output, protocol_path=None):
    sources = [config_path.relative_to(ROOT).as_posix(),
               'perception_mpc/benchmarks/patil_belief.py',
               'perception_mpc/benchmarks/patil_geometry.py',
               'perception_mpc/benchmarks/patil_mpc.py',
               'perception_mpc/benchmarks/patil_nonsmooth.py',
               'perception_mpc/benchmarks/patil_globalization.py',
               'perception_mpc/benchmarks/patil_qp_certificate.py',
               'perception_mpc/experiments/validate_patil_reconstruction.py',
               'tests/test_patil_belief.py', 'tests/test_patil_reconstruction.py',
               'tests/test_patil_nonsmooth.py', 'tests/test_patil_solver_safeguards.py',
               'tests/test_patil_globalization.py',
               'tests/test_patil_closed_loop_audit.py', 'tests/test_patil_closed_loop_freeze.py',
               'tests/test_patil_nondetection.py', 'tests/test_patil_nonsmooth_audit.py',
               'tests/test_patil_qp_certificate.py',
               'perception_mpc/analysis/audit_patil_closed_loop.py',
               'perception_mpc/analysis/audit_patil_nonsmooth.py',
               'perception_mpc/analysis/audit_patil_qp.py',
               'perception_mpc/analysis/plot_patil_closed_loop.py',
               'tests/fixtures/patil_fixed_failed_qp.npz',
               'tests/fixtures/patil_closed_loop_prefix.json',
               'tests/fixtures/patil_branch_representative.json',
               'tests/fixtures/patil_rejected_branch_point.json',
               'tests/fixtures/patil_nonsmooth_certificate.json',
               'tests/fixtures/patil_fixed_polished_qp.npz',
               'tests/fixtures/patil_rotating_polished_qp.npz',
               'tests/fixtures/patil_polished_qps.json']
    if protocol_path is not None:
        sources.append(protocol_path.relative_to(ROOT).as_posix())
    hashes = {}
    for name in sources:
        content = (ROOT / name).read_bytes()
        destination = output / 'sources' / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(content)
        hashes[name] = hashlib.sha256(content).hexdigest()
    write_json(output / 'freeze_receipt.json', {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(),
        'before_first_case': True, 'source_sha256': hashes,
        'runtime': {'python': platform.python_version(), 'numpy': np.__version__,
                    'scipy': scipy.__version__, 'casadi': casadi.__version__}})


def verify_source_pins(protocol, root=ROOT):
    """Reject source drift before creating output or invoking the optimizer."""
    for name, expected in protocol.get('numerical_source_sha256', {}).items():
        if hashlib.sha256((root / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Numerical source differs from frozen repair: {name}')


def update_from_frame(problem, belief, command, observation, object_detected, cause):
    """Estimator adapter. No object truth, true joints or evaluator data accepted."""
    predicted = problem.model.predict(belief, command)
    availability = np.r_[np.ones(problem.nu), int(object_detected), int(object_detected)]
    innovation = observation - problem.model.expected_observation(predicted.mean)
    updated = masked_measurement_update(predicted, np.eye(problem.nx),
                                         problem.model.measurement_noise_factor, availability, innovation).belief
    if object_detected:
        return updated, {'geometric_constraints': 0, 'reason': 'detected',
                         'truncation_normals': [], 'truncation_bounds': []}
    expected_visible = bool(problem.geometry.signed_distance(updated.mean) < 0)
    normals, bounds = None, None
    if cause == MissingObservationCause.GEOMETRIC_NONDETECTION and expected_visible:
        normals, bounds, _ = problem.geometry.region(updated.mean).complement_halfspaces(updated.mean[-2:], problem.nx)
    result = condition_on_nondetection(updated, normals, bounds,
                                      cause=cause, expected_visible=expected_visible)
    return result.belief, {'geometric_constraints': result.applied_constraints, 'reason': result.reason,
                          'expected_visible_before_truncation': expected_visible,
                          'truncation_normals': normals if normals is not None else [],
                          'truncation_bounds': bounds if bounds is not None else []}


def simulate_case(config, case, directory, deadline):
    problem = PatilArmProblem(config, case['rotating_camera'])
    controller = PatilArmMPC(problem)
    belief = problem.initial_belief
    # Evaluator-only truth; never supplied to plan/initialization/estimator.
    truth = belief.mean.copy()
    truth[-2:] = config['validation']['hidden_object_truth_m']
    seed = case['seed']
    rng = np.random.default_rng(seed)
    count = config['model']['initial_intervals']
    process_draws = rng.standard_normal((count, problem.nx))
    sensor_draws = rng.standard_normal((count, problem.nx))
    warm_start = None
    records = []
    initial = {'truth': truth.copy(), 'mean': belief.mean, 'covariance': belief.covariance,
               'estimated_object_visible': bool(problem.geometry.signed_distance(belief.mean) < 0),
               'true_object_visible': problem.geometry.visible_by_ray(truth, truth[-2:])}
    status, start = 'complete', time.perf_counter()
    for index in range(min(count, config['validation']['max_episode_steps'])):
        if time.perf_counter() >= deadline:
            status = 'total_wall_limit'
            break
        prior_record = {'mean': belief.mean, 'covariance': belief.covariance,
                        'warm_start': None if warm_start is None else warm_start.copy()}
        try:
            plan = controller.plan(belief, count - index, warm_start,
                                   remaining_wall_s=deadline - time.perf_counter())
        except (ValueError, np.linalg.LinAlgError, RuntimeError) as exc:
            status = 'initialization_or_planning_failure'
            records.append({'step': index, 'status': status, 'exception': str(exc),
                            'prior': prior_record, 'actuation_applied': False})
            break
        evaluation = plan.pop('evaluation')
        if evaluation is not None:
            plan['prediction'] = {'loss': evaluation.loss, 'constraints': evaluation.constraints,
                                  'states': evaluation.states, 'covariances': evaluation.covariances,
                                  'signed_distances': evaluation.distances}
        record = {'step': index, 'plan': plan, 'prior': prior_record, 'actuation_applied': False}
        records.append(record)
        if not plan['accepted']:
            status = 'planner_' + plan['status']
            write_json(directory / f'step_{index:02d}.json', record)
            break
        command = plan['controls'][0]
        truth[:problem.nu] += command * problem.model.dt
        truth += problem.model.process_noise_factor @ process_draws[index]
        detected = problem.geometry.visible_by_ray(truth, truth[-2:])
        observation = problem.model.expected_observation(truth) + problem.model.measurement_noise_factor @ sensor_draws[index]
        if not detected:
            observation[-2:] = np.nan
        observed_json = [float(x) if np.isfinite(x) else None for x in observation]
        record.update(actuation_applied=True, command=command, object_detected=bool(detected),
                      acquisition_completed=True, observation=observed_json,
                      missing_observation_cause=None if detected else 'geometric_nondetection',
                      evaluator_truth=truth.copy())
        try:
            belief, event = update_from_frame(
                problem, belief, command, observation, detected,
                MissingObservationCause.GEOMETRIC_NONDETECTION)
        except (ValueError, np.linalg.LinAlgError) as exc:
            status = 'estimator_failure'
            record.update(actuation_applied=True, exception=str(exc), evaluator_truth=truth.copy())
            write_json(directory / f'step_{index:02d}.json', record)
            break
        tip = problem.geometry.joint_positions(truth[:3])[-1]
        # JSON null preserves absent data; a fabricated zero pose is never used.
        record.update(actuation_applied=True, command=command, mean=belief.mean,
                      covariance=belief.covariance, object_detected=bool(detected),
                      acquisition_completed=True, observation=observed_json, belief_event=event,
                      evaluator_truth=truth.copy(), evaluator_tip=tip,
                      evaluator_reach_error_m=float(np.linalg.norm(tip - truth[-2:])))
        write_json(directory / f'step_{index:02d}.json', record)
        warm_start = plan['controls'][1:].copy()
    applied = [r for r in records if r['actuation_applied']]
    reached_end = len(applied) == count and status == 'complete'
    final_error = float(np.linalg.norm(problem.geometry.joint_positions(truth[:3])[-1] - truth[-2:]))
    report = {'case': case, 'status': status, 'initial': initial,
              'steps_applied': len(applied), 'steps_planned': count,
              'complete': reached_end, 'final_reach_error_m': final_error,
              'reached_object': bool(reached_end and final_error <= config['validation']['reach_evaluation_tolerance_m']),
              'object_detection_frames': sum(bool(r.get('object_detected', False)) for r in records),
              'negative_observation_updates': sum(r.get('belief_event', {}).get('geometric_constraints', 0) > 0 for r in records),
              'final_object_covariance_trace_m2': float(np.trace(belief.covariance[-2:, -2:])),
              'wall_s': time.perf_counter() - start, 'records': records,
              'classification': 'declared_planar_kinematic_reconstruction_not_exact_author_experiment',
              'physical_grasp_simulated': False, 'performance_comparison': False}
    write_json(directory / 'episode.json', report)
    return report


def run(config_path, output, protocol_path=None):
    config = json.loads(config_path.read_text())
    if not config['frozen_before_optimizer_trials']:
        raise ValueError('Reconstruction choices must be frozen before execution')
    validation = config['validation']
    if len(validation['cases']) != 2 or validation['max_closed_loop_episodes'] != 2:
        raise ValueError('This runner admits exactly the two predeclared engineering cases')
    protocol = None
    if protocol_path is not None:
        protocol = json.loads(protocol_path.read_text())
        expected = protocol['base_configuration_sha256']
        if hashlib.sha256(config_path.read_bytes()).hexdigest() != expected:
            raise ValueError('Base settings changed after freezing the closed-loop protocol')
        if not protocol['frozen_before_execution'] or protocol['maximum_episodes'] != 2:
            raise ValueError('Closed-loop protocol must freeze exactly two cases')
        if protocol['case_ids'] != [c['id'] for c in validation['cases']] or protocol['seeds'] != [c['seed'] for c in validation['cases']]:
            raise ValueError('Cases differ from frozen protocol')
        if (protocol['maximum_steps_per_case'] != config['model']['initial_intervals']
                or protocol['maximum_plan_wall_s'] != config['solver']['max_plan_wall_s']
                or protocol['maximum_total_wall_s'] != validation['max_total_wall_s']):
            raise ValueError('Execution limits differ from frozen protocol')
        verify_source_pins(protocol)
    output.mkdir(parents=True, exist_ok=False)
    freeze_inputs(config_path, output, protocol_path)
    start = time.perf_counter()
    deadline = start + validation['max_total_wall_s']
    reports = []
    for case in validation['cases']:
        if time.perf_counter() >= deadline:
            reports.append({'case': case, 'status': 'not_attempted_total_wall_limit', 'complete': False})
            continue
        directory = output / case['id']
        directory.mkdir()
        report = simulate_case(config, case, directory, deadline)
        reports.append({k: v for k, v in report.items() if k not in ['records', 'initial']})
        print(json.dumps(reports[-1], default=json_value), flush=True)
    summary = {'reconstruction_id': config['reconstruction_id'],
               'study_id': protocol['study_id'] if protocol else config['reconstruction_id'],
               'cases': reports, 'wall_s': time.perf_counter() - start,
               'simulation_episodes_started': sum(not r['status'].startswith('not_attempted') for r in reports),
               'complete_cases': sum(bool(r['complete']) for r in reports),
               'reach_cases': sum(bool(r.get('reached_object', False)) for r in reports),
               'exact_author_reproduction_established': False,
               'published_comparator_admitted': False, 'common_task_comparison_admitted': False,
               'note': 'Bounded engineering evidence only; no comparative conclusion or real-time claim.'}
    write_json(output / 'summary.json', summary)
    print(json.dumps(summary, default=json_value), flush=True)
    return summary


def replay_initial_plans(config_path, previous, output):
    """At most two saved-belief planner calls; no simulated actuation or frames."""
    config = json.loads(config_path.read_text())
    original_receipt = json.loads((previous / 'freeze_receipt.json').read_text())
    config_name = config_path.relative_to(ROOT).as_posix()
    if hashlib.sha256(config_path.read_bytes()).hexdigest() != original_receipt['source_sha256'][config_name]:
        raise ValueError('Plan replay requires unchanged frozen reconstruction settings')
    if len(config['validation']['cases']) != 2:
        raise ValueError('Only the two original initial beliefs may be replayed')
    output.mkdir(parents=True, exist_ok=False)
    freeze_inputs(config_path, output)
    reports = []
    for case in config['validation']['cases']:
        saved = json.loads((previous / case['id'] / 'episode.json').read_text())['initial']
        belief = GaussianBelief(saved['mean'], saved['covariance'])
        problem = PatilArmProblem(config, case['rotating_camera'])
        plan = PatilArmMPC(problem).plan(belief, config['model']['initial_intervals'])
        evaluation = plan.pop('evaluation')
        if evaluation is not None:
            plan['prediction'] = {'loss': evaluation.loss, 'constraints': evaluation.constraints,
                                  'states': evaluation.states, 'covariances': evaluation.covariances,
                                  'signed_distances': evaluation.distances}
        report = {'case_id': case['id'], 'kind': 'saved_initial_belief_optimizer_replay',
                  'new_simulation_episodes': 0, 'commands_applied': 0, 'plan': plan}
        write_json(output / (case['id'] + '.json'), report)
        reports.append({k: report[k] for k in ['case_id', 'kind', 'new_simulation_episodes', 'commands_applied']}
                       | {'status': plan['status'], 'accepted': plan['accepted'], 'wall_s': plan['wall_s'],
                          'homotopy_stages': len(plan['stages'])})
        print(json.dumps(reports[-1]), flush=True)
    summary = {'kind': 'optimizer_repair_replay', 'cases': reports,
               'new_simulation_episodes': 0, 'actuation_commands': 0,
               'closed_loop_validation_after_repair': False,
               'published_comparator_admitted': False}
    write_json(output / 'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/patil_2014_reconstruction_v1.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--replay-initial-plans', type=Path,
                        help='Previous bounded run: planner replay only, no new episodes')
    parser.add_argument('--closed-loop-protocol', type=Path,
                        help='Frozen post-repair closed-loop validation protocol')
    args = parser.parse_args()
    if args.replay_initial_plans:
        if args.closed_loop_protocol:
            parser.error('Planner replay and closed-loop validation are separate modes')
        replay_initial_plans(args.config.resolve(), args.replay_initial_plans.resolve(), args.output.resolve())
    else:
        run(args.config.resolve(), args.output.resolve(),
            args.closed_loop_protocol.resolve() if args.closed_loop_protocol else None)


if __name__ == '__main__':
    main()
