"""Structured sampled-branch SQP for the declared Patil reconstruction.

The covariance objective is smooth in the sequence of signed distances. Each
distance is piecewise smooth in one predicted pose. A local epigraph model
keeps the nearby slopes for each pose separately, instead of averaging them in
a coordinate-wise finite difference. This is inspired by SQP/gradient sampling,
not an implementation of its random-sampling convergence theorem or author code.
"""
import copy
from dataclasses import replace
import time

import numpy as np

from perception_mpc.benchmarks.patil_belief import sensing_weight
from perception_mpc.benchmarks.patil_mpc import TrustRegionSQP
from perception_mpc.benchmarks.patil_globalization import (
    GLOBALIZATION_SETTINGS, BranchPointMemory, trust_after_backtracking,
)


BRANCH_SETTINGS = {
    'sampling_radius_init_rad': 1e-3,
    'sampling_radius_final_rad': 1e-7,
    'sampling_radius_multiplier': 0.1,
    'gradient_difference_steps_rad': [1e-7, 1e-8, 1e-9],
    'sampling_directions': 'coordinate_axes_and_two_full_diagonals',
    'dual_simplex_tolerance': 1e-6,
    'curvature_policy': 'damped_bfgs_only_between_single_branch_models',
    'line_search_max_halvings': 16,
    'sampling_refinement_trust_policy': 'retain_current_trust_radius',
    'branch_representative_policy': 'try_all_observed_points_keep_smooth_samples_record_unusable_points',
}


def smooth_distance_gradient(geometry, state, steps):
    """Use a stencil only if its nearest-feature set is unchanged on both sides."""
    key = geometry.region(state).nearest_features(state[-2:])
    for epsilon in steps:
        gradient = []
        for j in range(geometry.nx - 2):
            delta = np.zeros(geometry.nx)
            delta[j] = epsilon
            plus, minus = geometry.region(state + delta), geometry.region(state - delta)
            if (plus.nearest_features(state[-2:]) != key
                    or minus.nearest_features(state[-2:]) != key):
                break
            gradient.append((plus.signed_distance(state[-2:]) - minus.signed_distance(state[-2:])) / (2 * epsilon))
        if len(gradient) == geometry.nx - 2:
            return np.asarray(gradient), key
    return None, key


def sample_distance_branches(geometry, state, radius, steps, deadline, diagnostics=None, extra_states=None):
    """Deterministic finite local sample; do not claim an exact subdifferential."""
    nu = geometry.nx - 2
    directions = np.vstack((np.eye(nu), -np.eye(nu), np.ones(nu), -np.ones(nu)))
    representatives = {}
    center_gradient, center_key = smooth_distance_gradient(geometry, state, steps)
    representatives[center_key] = [(state.copy(), center_gradient)]
    for direction in directions:
        if time.perf_counter() > deadline:
            raise TimeoutError('Deadline during visibility branch sampling')
        sample = state.copy()
        sample[:nu] += radius * direction
        key = geometry.region(sample).nearest_features(sample[-2:])
        representatives.setdefault(key, []).append((sample, None))
    extra_count = 0
    for sample in ([] if extra_states is None else extra_states):
        sample = np.asarray(sample)
        if (sample.shape != state.shape or not np.array_equal(sample[-2:], state[-2:])
                or np.max(abs(sample[:nu] - state[:nu])) > radius + 1e-12):
            continue
        key = geometry.region(sample).nearest_features(sample[-2:])
        representatives.setdefault(key, []).append((sample.copy(), None))
        extra_count += 1
    gradients, keys, unresolved, poses = [], [], [], []
    for key, candidates in representatives.items():
        gradient = None
        for sample, gradient in candidates:
            if time.perf_counter() > deadline:
                raise TimeoutError('Deadline while resolving an observed visibility branch')
            if gradient is None:
                gradient, _ = smooth_distance_gradient(geometry, sample, steps)
            if gradient is not None:
                break
        if gradient is not None:
            gradients.append(gradient)
            keys.append(key)
            poses.append(sample[:nu].copy())
        else:
            unresolved.append(key)
    if not gradients:
        raise ValueError('No feature-consistent visibility gradient in the local sample')
    # A sampled point can itself be nonsmooth; GS requires nearby smooth
    # gradients, not a gradient at every observed point. A convex combination
    # from a valid subset still belongs to the sampled convex hull. Dropping a
    # nonsmooth point can weaken a step model, so actual merit acceptance stays
    # mandatory and these exclusions are recorded rather than hidden.
    if diagnostics is not None:
        diagnostics.update(sample_poses=poses, unusable_feature_keys=unresolved,
                           observed_feature_keys=list(representatives), represented_feature_keys=keys,
                           retained_trial_sample_count=extra_count)
    return np.asarray(gradients), tuple(keys), center_gradient


def distance_cost_gradient(problem, evaluation, alpha):
    """Reverse Riccati sensitivity to each future signed distance, holding poses.

    With independent measurement noise, C=(Ppred^-1+diag(delta²/r))^-1.
    The recursion below differentiates the covariance objective only. No
    visibility geometry or finite-difference motion gradient enters this part.
    """
    n = len(evaluation.distances) - 1
    beta = np.zeros(n)
    pulled_back = np.zeros((problem.nx, problem.nx))
    for k in range(n - 1, -1, -1):
        posterior = evaluation.covariances[k + 1]
        adjoint = problem.covariance_cost + pulled_back
        weight = float(sensing_weight(evaluation.distances[k + 1], alpha))
        derivative = -alpha * weight * (1 - weight)
        diagonal = np.diag(posterior @ adjoint @ posterior)[-2:]
        beta[k] = -np.sum(diagonal * (2 * weight * derivative / problem.noise_variance[-2:]))
        # I-C*Lambda equals I-K and remains valid for singular priors. No
        # covariance inverse, positive variance floor or jitter is required.
        delta = np.r_[np.ones(problem.nu), weight, weight]
        transition = np.eye(problem.nx) - posterior * (delta ** 2 / problem.noise_variance)[None, :]
        pulled_back = transition.T @ adjoint @ transition
    return beta


class VisibilityBundleSQP(TrustRegionSQP):
    """Constrained epigraph steps over local visibility-branch gradients."""
    def __init__(self, problem):
        super().__init__(problem)
        self.branch_settings = copy.deepcopy(BRANCH_SETTINGS)
        self.globalization_settings = copy.deepcopy(GLOBALIZATION_SETTINGS)

    def refine_radius(self, radius):
        target = self.branch_settings['sampling_radius_final_rad']
        candidate = radius * self.branch_settings['sampling_radius_multiplier']
        return target if candidate <= target * (1 + 1e-12) else candidate

    def branch_model(self, belief, controls, alpha, evaluation, radius, deadline, memory=None):
        p = self.problem
        n, nv = len(controls), controls.size
        # A synthetic problem may provide its exact branch model for numerical
        # tests. The arm uses only public geometry and its forecast covariance.
        if hasattr(p, 'sampled_branch_model'):
            return p.sampled_branch_model(controls, evaluation, radius)
        beta = distance_cost_gradient(p, evaluation, alpha)
        groups, keys, notes, center = [], [], [], 2 * p.effort * controls.ravel()
        for k, state in enumerate(evaluation.states[1:]):
            sampling_note = {}
            local, features, center_gradient = sample_distance_branches(
                p.geometry, state, radius, self.branch_settings['gradient_difference_steps_rad'], deadline,
                sampling_note, memory.samples(k, state, radius) if memory is not None else None)
            lift = np.zeros((p.nu, nv))
            for j in range(k + 1):
                lift[:, j * p.nu:(j + 1) * p.nu] = np.eye(p.nu) * p.model.dt
            groups.append(beta[k] * local @ lift)
            keys.append(features)
            notes.append(sampling_note)
            if center is not None and center_gradient is not None:
                center += beta[k] * center_gradient @ lift
            else:
                center = None
        return {'base_gradient': 2 * p.effort * controls.ravel(), 'groups': groups,
                'features': tuple(keys), 'center_gradient': center,
                'sampling_radius_rad': radius, 'distance_cost_gradient': beta, 'sampling_notes': notes}

    @staticmethod
    def bundle_reduction(evaluation, model, step, matrix, penalty):
        linear_cost = model['base_gradient'] @ step + sum(np.max(group @ step) for group in model['groups'])
        linear_constraints = evaluation.constraints + evaluation.jacobian @ step
        return float(-linear_cost - .5 * step @ matrix @ step
                     + penalty * (np.maximum(-evaluation.constraints[-4:], 0).sum()
                                  - np.maximum(-linear_constraints[-4:], 0).sum()))

    def bundle_qp(self, evaluation, model, matrix, u, speeds, radius, penalty):
        nv, m = len(u), len(model['groups'])
        nc = len(evaluation.constraints)
        cuts = sum(len(group) for group in model['groups'])
        h = np.zeros((nv + m + 4, nv + m + 4))
        h[:nv, :nv] = matrix
        g = np.r_[model['base_gradient'], np.ones(m), np.full(4, penalty)]
        a = np.zeros((nc + cuts, nv + m + 4))
        a[:nc - 4, :nv] = evaluation.jacobian[:-4]
        a[-4:, :nv], a[-4:, -4:] = evaluation.jacobian[-4:], np.eye(4)
        lower = np.r_[-evaluation.constraints[:-4], np.zeros(cuts), -evaluation.constraints[-4:]]
        slices, offset = [], nc - 4
        for j, group in enumerate(model['groups']):
            these = slice(offset, offset + len(group))
            a[these, :nv], a[these, nv + j] = -group, 1.
            slices.append(these)
            offset += len(group)
        result, info = self.solve_qp(h, g, a, lower,
            np.r_[np.maximum(-radius, -speeds - u), np.full(m, -np.inf), np.zeros(4)],
            np.r_[np.minimum(radius, speeds - u), np.full(m + 4, np.inf)])
        if not info['success']:
            return None, None, info, None
        direction = np.asarray(result['x']).ravel()[:nv]
        dual = -np.asarray(result['lam_a']).ravel()
        combined, weights = model['base_gradient'].copy(), []
        simplex_error = 0.
        for group, these in zip(model['groups'], slices):
            weight = dual[these]
            simplex_error = max(simplex_error, abs(float(weight.sum()) - 1), float(max(0., -weight.min())))
            combined += weight @ group
            weights.append(weight)
        stationarity = self.physical_stationarity(replace(evaluation, gradient=combined), u, speeds)
        stationarity.update(sampled_branch_simplex_error=simplex_error,
                            sampling_radius_rad=model['sampling_radius_rad'],
                            kind='finite_neighborhood_sampled_branch_residual',
                            branch_weights=weights)
        if simplex_error > self.branch_settings['dual_simplex_tolerance']:
            stationarity['residual_inf'] = None
        return direction, stationarity, info, dual

    def solve_stage(self, belief, controls, alpha, deadline):
        p, s, b = self.problem, self.settings, self.branch_settings
        u, n = np.asarray(controls).ravel().copy(), len(controls)
        speeds = np.tile(p.speed, n)
        matrix = np.eye(len(u)) * max(2 * p.effort, .05)
        trust, penalty = s['trust_radius_init_rad_s'], s['penalty_init']
        epsilon = b['sampling_radius_init_rad']
        records, penalty_updates, previous = [], 0, None
        evaluation = p.evaluate(belief, u.reshape(n, p.nu), alpha, derivatives=True)
        memory = BranchPointMemory(n, p.nu, self.globalization_settings) if hasattr(p, 'geometry') else None
        for iteration in range(s['max_sqp_iterations_per_stage']):
            try:
                if time.perf_counter() > deadline:
                    raise TimeoutError()
                if memory is not None:
                    memory.prune(evaluation.states[1:], self.globalization_settings['maximum_memory_radius_rad'])
                    memory.observe(evaluation.states[1:], evaluation.visibility_features[1:], evaluation.states[1:])
                    epsilon = max(epsilon, memory.required_radius(evaluation.states[1:]))
                model = self.branch_model(belief, u.reshape(n, p.nu), alpha, evaluation, epsilon, deadline, memory)
            except TimeoutError:
                return u.reshape(n, p.nu), evaluation, 'wall_limit', records
            # Only smooth single-branch secants enter the curvature update.
            if previous is not None:
                old_model, old_evaluation, step, physical_dual = previous
                if (all(len(g) == 1 for g in model['groups'])
                        and all(len(g) == 1 for g in old_model['groups'])
                        and model['features'] == old_model['features']
                        and model['center_gradient'] is not None and old_model['center_gradient'] is not None):
                    change = (model['center_gradient'] - old_model['center_gradient']
                              - (evaluation.jacobian - old_evaluation.jacobian).T @ physical_dual)
                    matrix = self.bfgs(matrix, step, change)
                    records[-1]['curvature_update'] = 'single_branch_damped_bfgs'
                else:
                    records[-1]['curvature_update'] = 'skipped_sampled_or_changed_branch'
                previous = None
            direction, stationarity, qp, dual = self.bundle_qp(evaluation, model, matrix, u, speeds, trust, penalty)
            if direction is None:
                records.append({'iteration': iteration, 'qp': qp})
                return u.reshape(n, p.nu), evaluation, 'qp_failure', records
            predicted = self.bundle_reduction(evaluation, model, direction, matrix, penalty)
            small = (np.max(abs(direction)) < s['step_tolerance_rad_s'] or predicted < s['predicted_improvement_tolerance'])
            stationary = (stationarity['residual_inf'] is not None
                          and stationarity['residual_inf'] <= self.safeguards['stationarity_tolerance_loss_per_rad_s'])
            record = {'iteration': iteration, 'loss': evaluation.loss, 'violation': evaluation.violation,
                      'trust_radius': trust, 'sampling_radius_rad': epsilon, 'penalty': penalty,
                      'step_norm_inf': float(np.max(abs(direction))), 'predicted_reduction': predicted,
                      'physical_stationarity': stationarity, 'small_model_step': bool(small),
                      'stationary': bool(stationary), 'branch_counts': [len(g) for g in model['groups']], 'qp': qp}
            record.update(controls=u.reshape(n, p.nu).copy(), qp_direction=direction.copy(),
                          bundle_model={'base_gradient': model['base_gradient'], 'groups': model['groups'],
                                        'features': model['features'], 'sampling_notes': model.get('sampling_notes', [])})
            records.append(record)
            if small and stationary and evaluation.violation <= s['feasibility_tolerance']:
                if epsilon > b['sampling_radius_final_rad'] * (1 + 1e-12):
                    epsilon = self.refine_radius(epsilon)
                    if memory is not None:
                        memory.prune(evaluation.states[1:], epsilon)
                    record['action'] = 'refine_sampling_neighborhood'
                    continue
                record['convergence_basis'] = 'small_model_step_and_final_radius_sampled_branch_residual'
                return u.reshape(n, p.nu), evaluation, 'converged', records
            if small and evaluation.violation > s['feasibility_tolerance'] and penalty_updates < s['max_penalty_updates_per_stage']:
                penalty *= s['penalty_multiplier']
                penalty_updates += 1
                trust = s['trust_radius_init_rad_s']
                continue
            if predicted <= 0:
                return u.reshape(n, p.nu), evaluation, 'nonstationary_no_bundle_descent', records
            record['line_search'] = []
            accepted = False
            retained_trial_features = 0
            for halving in range(b['line_search_max_halvings'] + 1):
                fraction = .5 ** halving
                if time.perf_counter() > deadline:
                    return u.reshape(n, p.nu), evaluation, 'wall_limit', records
                step = fraction * direction
                model_reduction = self.bundle_reduction(evaluation, model, step, matrix, penalty)
                if model_reduction <= 0:
                    continue
                trial = p.evaluate(belief, (u + step).reshape(n, p.nu), alpha)
                reduction = self.merit(evaluation, penalty) - self.merit(trial, penalty)
                ratio = reduction / model_reduction
                record['line_search'].append({'fraction': fraction, 'predicted_reduction': model_reduction,
                    'actual_reduction': float(reduction), 'ratio': float(ratio),
                    'visibility_feature_changes': self.feature_changes(evaluation, trial)})
                if ratio >= s['acceptance_ratio']:
                    accepted = True
                    break
                if memory is not None:
                    retained_trial_features += memory.observe(trial.states[1:], trial.visibility_features[1:],
                                                              evaluation.states[1:], model['features'])
            record['accepted'] = accepted
            record['retained_trial_feature_sets'] = retained_trial_features
            if accepted:
                # Smooth constraint multipliers occupy the first/last rows;
                # sampled objective cuts occupy the intervening rows.
                nc = len(evaluation.constraints)
                physical_dual = np.r_[dual[:nc - 4], dual[-4:]]
                previous = (model, evaluation, step, physical_dual)
                u += step
                evaluation = p.evaluate(belief, u.reshape(n, p.nu), alpha, derivatives=True)
                record.update(step_fraction=fraction, actual_reduction=float(reduction), ratio=float(ratio),
                              accepted_predicted_reduction=model_reduction,
                              accepted_step_norm_inf=float(np.max(abs(step))))
                next_trust = trust_after_backtracking(trust, fraction, float(np.max(abs(step))),
                                                     s['trust_radius_min_rad_s'], self.globalization_settings)
                if next_trust < trust:
                    trust = next_trust
                    record['trust_feedback'] = 'contract_to_accepted_step_scale'
                elif fraction == 1. and ratio > .75 and np.max(abs(direction)) >= .9 * trust:
                    trust = min(trust * 1.5, s['trust_radius_max_rad_s'])
            else:
                trust *= .25
                if trust < s['trust_radius_min_rad_s']:
                    if retained_trial_features:
                        # Use newly observed branches before declaring a stale
                        # model stalled. The existing iteration limit still
                        # bounds all such rebuilds.
                        trust = s['trust_radius_min_rad_s']
                        record['action'] = 'rebuild_with_retained_trial_features'
                    elif epsilon > b['sampling_radius_final_rad'] * (1 + 1e-12):
                        epsilon = self.refine_radius(epsilon)
                        if memory is not None:
                            memory.prune(evaluation.states[1:], epsilon)
                        trust = s['trust_radius_init_rad_s']
                        record['action'] = 'stalled_model_refine_sampling_neighborhood'
                    else:
                        return u.reshape(n, p.nu), evaluation, 'sampled_branch_model_stalled', records
            record['next_trust_radius_rad_s'] = trust
        return u.reshape(n, p.nu), evaluation, 'inner_iteration_limit', records
