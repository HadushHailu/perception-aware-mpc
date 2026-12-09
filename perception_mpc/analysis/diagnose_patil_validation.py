"""One saved planning replay and finite-difference probes, with no plant steps.

Tracing subclasses call the unmodified evaluator/QP routines. They retain data
only; they do not change acceptance, curvature, budgets or stopping criteria.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

import numpy as np

from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_geometry import segment_projections
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PatilArmMPC, TrustRegionSQP
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def fingerprint(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def freeze(protocol_path, output, extra_sources=()):
    """Reject changed inputs and save sources before any diagnostic execution."""
    protocol = json.loads(protocol_path.read_text())
    if not protocol['frozen_before_execution']:
        raise ValueError('Diagnostic protocol must be frozen')
    for name in ['base_configuration', 'saved_failure']:
        if fingerprint(ROOT / protocol[name]) != protocol[name + '_sha256']:
            raise ValueError('Frozen input changed: ' + name)
    original = json.loads((ROOT / 'results/patil_closed_loop_validation_v1/freeze_receipt.json').read_text())
    core = ['perception_mpc/benchmarks/patil_belief.py',
            'perception_mpc/benchmarks/patil_geometry.py',
            'perception_mpc/benchmarks/patil_mpc.py']
    for name in core:
        if fingerprint(ROOT / name) != original['source_sha256'][name]:
            raise ValueError('Diagnosis requires unchanged recorded controller: ' + name)
    output.mkdir(parents=True, exist_ok=False)
    names = [*core, protocol['base_configuration'], protocol['saved_failure'],
             protocol_path.relative_to(ROOT).as_posix(),
             'perception_mpc/analysis/diagnose_patil_validation.py',
             'perception_mpc/experiments/validate_patil_reconstruction.py', *extra_sources]
    hashes = {}
    for name in dict.fromkeys(names):
        destination = output / 'sources' / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes((ROOT / name).read_bytes())
        hashes[name] = fingerprint(destination)
    write_json(output / 'freeze_receipt.json', {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(),
        'before_diagnostics': True, 'source_sha256': hashes,
        'new_robot_episodes': 0, 'robot_commands_applied': 0})
    return protocol


def rollout_differences(problem, belief, controls, alpha, steps):
    actual = problem.evaluate(belief, controls, alpha, derivatives=True)
    results = []
    for epsilon in steps:
        central, forward, backward, jac = [], [], [], []
        for index in range(controls.size):
            delta = np.zeros_like(controls)
            delta.flat[index] = epsilon
            plus = problem.evaluate(belief, controls + delta, alpha)
            minus = problem.evaluate(belief, controls - delta, alpha)
            central.append((plus.loss - minus.loss) / (2 * epsilon))
            forward.append((plus.loss - actual.loss) / epsilon)
            backward.append((actual.loss - minus.loss) / epsilon)
            jac.append((plus.constraints - minus.constraints) / (2 * epsilon))
        central, forward, backward = map(np.asarray, [central, forward, backward])
        results.append({'epsilon_rad_s': epsilon,
                        'central_gradient': central, 'forward_gradient': forward,
                        'backward_gradient': backward,
                        'gradient_max_absolute_error': float(np.max(abs(central - actual.gradient))),
                        'gradient_relative_l2_error': float(np.linalg.norm(central - actual.gradient)
                                                           / max(np.linalg.norm(central), 1e-16)),
                        'one_sided_gradient_max_gap': float(np.max(abs(forward - backward))),
                        'constraint_jacobian_max_absolute_error': float(np.max(abs(np.asarray(jac).T - actual.jacobian)))})
    return {'analytic_gradient': actual.gradient, 'loss': actual.loss,
            'constraint_violation': actual.violation, 'scales': results}


def boundary_probes(problem, states, steps):
    reports = []
    for k, state in enumerate(states):
        region = problem.geometry.region(state)
        projections = segment_projections(state[-2:], region.polygon)
        distances = np.linalg.norm(projections - state[-2:], axis=1)
        # Many collinear event segments describe one physical feature. A raw
        # segment-index change alone is not evidence of a nonsmooth boundary.
        nearest = projections[np.argmin(distances)]
        distinct = distances[np.linalg.norm(projections - nearest, axis=1) > 1e-8]
        report = {'state_index': k, 'signed_distance_m': region.signed_distance(state[-2:]),
                  'nearest_projection_m': nearest,
                  'next_distinct_projection_distance_gap_m': float(np.min(distinct) - np.min(distances)) if len(distinct) else None,
                  'scales': []}
        distance = report['signed_distance_m']
        for epsilon in steps:
            forward, backward = [], []
            for j in range(problem.nu):
                d = np.zeros(problem.nx)
                d[j] = epsilon
                forward.append((problem.geometry.signed_distance(state + d) - distance) / epsilon)
                backward.append((distance - problem.geometry.signed_distance(state - d)) / epsilon)
            report['scales'].append({'epsilon_rad': epsilon, 'forward': forward, 'backward': backward,
                                     'max_one_sided_gap': float(np.max(abs(np.array(forward) - backward)))})
        reports.append(report)
    return reports


class TracedProblem(PatilArmProblem):
    def evaluate(self, belief, controls, alpha, derivatives=False):
        value = super().evaluate(belief, controls, alpha, derivatives)
        if derivatives:
            self.current_controls = np.array(controls, copy=True)
            self.current_alpha = alpha
        return value


class TracedSQP(TrustRegionSQP):
    def __init__(self, problem):
        super().__init__(problem)
        self.captured = []

    def solve_qp(self, h, g, a, lower_a, lower_x, upper_x):
        result, info = super().solve_qp(h, g, a, lower_a, lower_x, upper_x)
        self.captured.append({'alpha': self.problem.current_alpha,
                              'controls': self.problem.current_controls.copy(),
                              'h': h.copy(), 'g': g.copy(), 'a': a.copy(),
                              'lower_a': lower_a.copy(), 'lower_x': lower_x.copy(),
                              'upper_x': upper_x.copy(),
                              'solution': np.asarray(result['x']).ravel().copy(),
                              'multipliers_a': np.asarray(result['lam_a']).ravel().copy(),
                              'qp': info.copy()})
        return result, info


def diagnose(protocol, output):
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    saved = json.loads((ROOT / protocol['saved_failure']).read_text())
    prior = saved['prior']
    belief = GaussianBelief(prior['mean'], prior['covariance'])
    controls = np.asarray(saved['plan']['controls'])
    alpha = saved['plan']['final_alpha']
    problem = PatilArmProblem(config, True)
    difference = rollout_differences(problem, belief, controls, alpha,
                                     protocol['whole_rollout_difference_steps_rad_s'])
    evaluation = problem.evaluate(belief, controls, alpha)
    boundaries = boundary_probes(problem, evaluation.states, protocol['geometry_difference_steps_rad'])
    write_json(output / 'final_candidate_differences.json', difference)
    write_json(output / 'final_candidate_boundaries.json', boundaries)
    print('Final candidate finite differences complete', flush=True)

    if protocol['maximum_saved_problem_optimizer_replays'] != 1:
        raise ValueError('Exactly one saved-problem diagnostic replay is declared')
    traced = TracedProblem(config, True)
    controller = PatilArmMPC(traced)
    controller.inner = TracedSQP(traced)
    replay = controller.plan(belief, len(controls), np.array(prior['warm_start']))
    replay.pop('evaluation')
    write_json(output / 'planning_replay.json', replay)
    data = {}
    for i, capture in enumerate(controller.inner.captured):
        for name, value in capture.items():
            if name != 'qp':
                data[f'qp_{i:03d}_{name}'] = value
    np.savez_compressed(output / 'replay_qps.npz', **data)
    print('Saved planning replay complete:', replay['status'], flush=True)

    # Probe the last trial direction, both sides, without solving again.
    capture = controller.inner.captured[-1]
    before = capture['controls']
    direction = capture['solution'][:controls.size].reshape(controls.shape)
    before_eval = problem.evaluate(belief, before, alpha, derivatives=True)
    line = []
    for fraction in protocol['line_probe_fractions']:
        point = problem.evaluate(belief, before + fraction * direction, alpha)
        line.append({'fraction': fraction, 'loss': point.loss, 'violation': point.violation,
                     'distances': point.distances})
    # Also check a rejected late step, where actual/predicted disagreement was
    # much greater. Probe the exact saved QP input, not a retuned trajectory.
    late = [c for c in controller.inner.captured if c['alpha'] == alpha]
    rejected = late[-2]
    rejected_differences = rollout_differences(
        problem, belief, rejected['controls'], alpha,
        protocol['whole_rollout_difference_steps_rad_s'])
    write_json(output / 'penultimate_qp_differences.json', rejected_differences)
    stages = []
    offset = 0
    for stage in replay['stages']:
        rows = stage['sqp_iterations']
        these = controller.inner.captured[offset:offset + len(rows)]
        offset += len(rows)
        eigs = [np.linalg.eigvalsh(c['h'][:-4, :-4]) for c in these]
        stages.append({'alpha': stage['optimized_alpha'], 'status': stage['inner_status'],
                       'iterations': len(rows), 'accepted_trials': sum(r.get('accepted', False) for r in rows),
                       'rejected_trials': sum(r.get('accepted') is False for r in rows),
                       'minimum_radius': min(r['trust_radius'] for r in rows),
                       'initial_loss': rows[0]['loss'],
                       'minimum_curvature_eigenvalue': min(float(e[0]) for e in eigs),
                       'maximum_curvature_condition_number': max(float(e[-1] / e[0]) for e in eigs),
                       'final_iteration': rows[-1]})
    replay_error = float(np.max(abs(np.asarray(replay['controls']) - controls)))
    report = {'study_id': protocol['study_id'], 'kind': 'offline_saved_failure_diagnosis',
              'new_robot_episodes': 0, 'robot_commands_applied': 0,
              'saved_problem_optimizer_replays': 1, 'controller_settings_changed': False,
              'saved_status': saved['plan']['status'], 'replay_status': replay['status'],
              'replay_control_max_absolute_difference': replay_error,
              'replay_matches_saved_controls_1e_10': replay_error <= 1e-10,
              'stages': stages, 'last_step_directional_derivative': float(before_eval.gradient @ direction.ravel()),
              'last_step_line_probe': line,
              'constraint_violation': evaluation.violation,
              'task_and_actuator_min_slack': float(min(np.min(evaluation.constraints), np.min(problem.speed - abs(controls)))),
              'final_candidate_gradient_error_by_epsilon': [
                  {k: s[k] for k in ['epsilon_rad_s', 'gradient_max_absolute_error', 'gradient_relative_l2_error',
                                     'one_sided_gradient_max_gap', 'constraint_jacobian_max_absolute_error']}
                  for s in difference['scales']],
              'visibility_distance_min_absolute_m': float(np.min(abs(evaluation.distances))),
              'published_comparator_admitted': False}
    write_json(output / 'diagnostic_summary.json', report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, default=ROOT / 'configs/patil_mechanism_diagnostic_v1.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    protocol = freeze(args.protocol.resolve(), args.output)
    result = diagnose(protocol, args.output)
    print(json.dumps({k: result[k] for k in ['replay_status', 'replay_matches_saved_controls_1e_10',
                                           'final_candidate_gradient_error_by_epsilon']}), flush=True)


if __name__ == '__main__':
    main()
