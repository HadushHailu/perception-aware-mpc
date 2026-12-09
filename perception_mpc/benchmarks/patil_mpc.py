"""Independent controls-only SQP/homotopy reconstruction of Patil 2014.

Belief dynamics are eliminated by exact forward integration. The numerical
transcription, BFGS/QP details, initialization and geometry are declared choices;
this is not author-code equivalence or a recovered numerical experiment.
"""
from dataclasses import dataclass
import copy
import math
import time

import casadi as ca
import numpy as np
from scipy.linalg import null_space, qr
from scipy.optimize import Bounds, LinearConstraint, minimize, nnls

from perception_mpc.benchmarks.patil_belief import (
    GaussianBelief, PlanarArmModel, masked_measurement_update, sensing_weight,
)
from perception_mpc.benchmarks.patil_geometry import PlanarArmGeometry
from perception_mpc.benchmarks.patil_qp_certificate import polished_qp_certificate


# Declared numerical reconstruction choices, not recovered author settings.
# Existing physical settings and outer iteration/wall budgets are unchanged.
NUMERICAL_SAFEGUARDS = {
    'line_search_fractions': [1.0, 0.5, 0.25, 0.125],
    'physical_active_tolerance': 1e-7,
    'stationarity_tolerance_loss_per_rad_s': 1e-5,
    'curvature_on_visibility_feature_change': 'skip_secant_keep_previous_matrix',
}


@dataclass
class PlanEvaluation:
    loss: float
    constraints: np.ndarray
    states: np.ndarray
    covariances: np.ndarray
    distances: np.ndarray
    gradient: np.ndarray | None = None
    jacobian: np.ndarray | None = None
    distance_jacobian: np.ndarray | None = None
    visibility_features: tuple | None = None

    @property
    def violation(self):
        return float(max(0., -np.min(self.constraints)))


class PatilArmProblem:
    def __init__(self, config, rotating_camera):
        # Give the controller public model/solver choices only. Validation
        # contains evaluator truth and seeds and must not be retained here.
        self.config = copy.deepcopy({name: config[name] for name in
                                     ['geometry', 'model', 'objective', 'solver', 'initialization']})
        self.rotating_camera = rotating_camera
        g, m, o = config['geometry'], config['model'], config['objective']
        self.geometry = PlanarArmGeometry(
            g['link_lengths_m'], g['link_widths_m'], g['base_position_m'],
            g['camera_position_m'], g['camera_heading_rad'], g['camera_half_fov_rad'],
            g['camera_depth_m'], rotating_camera)
        extra = [m['process_camera_std_rad_per_step']] if rotating_camera else []
        process = [m['process_joint_std_rad_per_step']] * 3 + extra + [m['process_object_std_m_per_step']] * 2
        extra = [m['measurement_camera_std_rad']] if rotating_camera else []
        measurement = [m['measurement_joint_std_rad']] * 3 + extra + [m['measurement_object_std_m']] * 2
        self.model = PlanarArmModel(m['time_step_s'], g['camera_position_m'],
                                    np.diag(process), np.diag(measurement), rotating_camera)
        self.nx, self.nu = self.model.nx, self.model.nu
        self.noise_variance = np.square(measurement)
        extra = [m['initial_camera_offset_rad']] if rotating_camera else []
        mean = np.r_[m['initial_joint_angles_rad'], extra, m['initial_object_mean_m']]
        extra = [m['initial_camera_std_rad']] if rotating_camera else []
        std = [m['initial_joint_std_rad']] * 3 + extra + [m['initial_object_std_m']] * 2
        self.initial_belief = GaussianBelief(mean, np.diag(np.square(std)))
        extra = [o['camera_covariance_weight']] if rotating_camera else []
        self.covariance_cost = np.diag([o['joint_covariance_weight']] * 3 + extra + [o['object_covariance_weight']] * 2)
        self.effort = o['control_effort_weight']
        self.terminal_halfwidth = o['terminal_mean_box_halfwidth_m']
        self.state_bounds = np.array([m['joint_limits_rad']] * 3 + ([m['camera_offset_limits_rad']] if rotating_camera else []))
        self.speed = np.array([m['joint_speed_limit_rad_s']] * 3 + ([m['camera_speed_limit_rad_s']] if rotating_camera else []))

    def initialize(self, belief, intervals):
        """Analytic two-link seed; third joint ends at zero. No hidden truth."""
        target = belief.mean[-2:] - self.geometry.base_position
        first, second = self.geometry.link_lengths[0], sum(self.geometry.link_lengths[1:])
        cosine = (target @ target - first * first - second * second) / (2 * first * second)
        if not -1 <= cosine <= 1:
            raise ValueError("Mean target is unreachable by the declared IK initializer")
        candidates = []
        for elbow in [math.acos(cosine), -math.acos(cosine)]:
            shoulder = math.atan2(target[1], target[0]) - math.atan2(second * math.sin(elbow), first + second * math.cos(elbow))
            endpoint = np.r_[shoulder, elbow, 0., ([0.] if self.rotating_camera else [])]
            if np.all(endpoint >= self.state_bounds[:, 0]) and np.all(endpoint <= self.state_bounds[:, 1]):
                candidates.append(endpoint)
        if not candidates:
            raise ValueError("No admissible IK initialization branch")
        endpoint = min(candidates, key=lambda x: np.linalg.norm(x - belief.mean[:self.nu]))
        command = (endpoint - belief.mean[:self.nu]) / (intervals * self.model.dt)
        if np.any(np.abs(command) > self.speed):
            raise ValueError("Initial mean target cannot be reached within velocity bounds by seed")
        return np.tile(command, (intervals, 1))

    def evaluate(self, belief, controls, alpha, derivatives=False):
        controls = np.asarray(controls, dtype=float)
        if controls.ndim != 2 or controls.shape[1] != self.nu or not len(controls) or not np.isfinite(controls).all():
            raise ValueError("Invalid control trajectory")
        n, nv = len(controls), controls.size
        states, covariances = [belief.mean], [belief.covariance]
        initial_region = self.geometry.region(belief.mean)
        distances = [initial_region.signed_distance(belief.mean[-2:])]
        features = [initial_region.nearest_features(belief.mean[-2:])]
        distance_jacobians = [np.zeros(nv)] if derivatives else None
        loss = float(np.trace(self.covariance_cost @ belief.covariance) + self.effort * np.sum(controls ** 2))
        gradient = 2 * self.effort * controls.ravel() if derivatives else None
        sensitivity = np.zeros((nv, self.nx, self.nx)) if derivatives else None
        state_jacobian = np.zeros((self.nx, nv))
        rows, jacobians = [], []
        current = belief
        step = self.config['solver']['geometry_difference_step_rad']
        for k, control in enumerate(controls):
            predicted = self.model.predict(current, control)
            region = self.geometry.region(predicted.mean)
            features.append(region.nearest_features(predicted.mean[-2:]))
            state_jacobian[:self.nu, k * self.nu:(k + 1) * self.nu] = np.eye(self.nu) * self.model.dt
            if derivatives:
                distance, distance_gradient = self.geometry.distance_and_motion_gradient(predicted.mean, step)
            else:
                distance = region.signed_distance(predicted.mean[-2:])
            weight = float(sensing_weight(distance, alpha))
            availability = np.r_[np.ones(self.nu), weight, weight]
            update = masked_measurement_update(predicted, np.eye(self.nx),
                                                self.model.measurement_noise_factor, availability)
            current = update.belief
            if derivatives:
                # Differentiated Riccati equation for independent measurement
                # noise: dC = (I-K)dP(I-K)' - C dInformation C.
                f = np.eye(self.nx) - update.gain
                sensitivity = np.einsum('ij,kjl,ml->kim', f, sensitivity, f)
                distance_jacobians.append(distance_gradient @ state_jacobian)
                dweight = -alpha * weight * (1 - weight) * distance_jacobians[-1]
                camera_effect = sum(2 * weight / self.noise_variance[j]
                                    * np.outer(current.covariance[:, j], current.covariance[:, j])
                                    for j in range(self.nx - 2, self.nx))
                sensitivity -= dweight[:, None, None] * camera_effect
                gradient += np.einsum('ij,kji->k', self.covariance_cost, sensitivity)
            loss += float(np.trace(self.covariance_cost @ current.covariance))
            states.append(current.mean)
            covariances.append(current.covariance)
            distances.append(distance)
            rows.extend(current.mean[:self.nu] - self.state_bounds[:, 0])
            rows.extend(self.state_bounds[:, 1] - current.mean[:self.nu])
            if derivatives:
                jacobians.extend(state_jacobian[:self.nu].copy())
                jacobians.extend(-state_jacobian[:self.nu].copy())
        tip, jac = self.geometry.tip_and_jacobian(current.mean[:3])
        error = tip - current.mean[-2:]
        rows.extend(self.terminal_halfwidth - error)
        rows.extend(self.terminal_halfwidth + error)
        if derivatives:
            terminal_jac = jac @ state_jacobian[:3]
            jacobians.extend(-terminal_jac)
            jacobians.extend(terminal_jac)
        return PlanEvaluation(loss, np.asarray(rows), np.asarray(states), np.asarray(covariances),
                              np.asarray(distances), gradient, np.asarray(jacobians) if derivatives else None,
                              np.asarray(distance_jacobians) if derivatives else None, tuple(features))


class TrustRegionSQP:
    """Convex QP steps with L1 terminal slacks and an actual/predicted merit test.

    State/actuator bounds stay hard in the QP; terminal slacks are never accepted
    as final task feasibility. Curvature uses damped Lagrangian BFGS. The source
    does not provide these numerical settings, so they remain declared choices.
    """
    def __init__(self, problem):
        self.problem = problem
        self.settings = problem.config['solver']
        self.qp_solvers = {}
        self.safeguards = copy.deepcopy(NUMERICAL_SAFEGUARDS)
        self.qp_capture = None  # Optional diagnostic observer; never changes a QP.

    def _qp(self, nv, nc):
        key = (nv, nc)
        if key not in self.qp_solvers:
            self.qp_solvers[key] = ca.conic(
                f'patil_qp_{nv}_{nc}', 'qrqp',
                {'h': ca.Sparsity.dense(nv + 4, nv + 4), 'a': ca.Sparsity.dense(nc, nv + 4)},
                {'print_header': False, 'print_iter': False, 'print_info': False,
                 'error_on_fail': False, 'max_iter': self.settings['qp_max_iterations']})
        return self.qp_solvers[key]

    @staticmethod
    def polish_active_set(h, g, a, b, candidate, maximum_iterations):
        """Feasible active-set steps; dependent working rows are removed by QR."""
        z = candidate.copy()
        active = np.flatnonzero(a @ z - b < 1e-9).tolist()
        for iteration in range(maximum_iterations):
            c = a[active]
            if len(c):
                _, _, permutation = qr(c.T, pivoting=True, mode='economic')
                rank = np.linalg.matrix_rank(c, tol=1e-10)
                active = [active[i] for i in permutation[:rank]]
                c = a[active]
            basis = null_space(c, rcond=1e-12)
            grad = h @ z + g
            direction = np.zeros(len(z))
            if basis.shape[1]:
                direction = -basis @ np.linalg.solve(basis.T @ h @ basis, basis.T @ grad)
            if np.max(np.abs(direction)) < 1e-10:
                multipliers = np.linalg.lstsq(c.T, grad, rcond=1e-12)[0]
                if not len(multipliers) or np.min(multipliers) >= -1e-8:
                    return z, iteration + 1
                del active[int(np.argmin(multipliers))]
                continue
            slack, slope = a @ z - b, a @ direction
            candidates = np.flatnonzero(slope < -1e-12)
            candidates = np.array([i for i in candidates if i not in active], dtype=int)
            fraction, blocking = 1., None
            if len(candidates):
                ratios = np.maximum(slack[candidates], 0) / (-slope[candidates])
                index = int(np.argmin(ratios))
                if ratios[index] < 1:
                    fraction, blocking = float(ratios[index]), int(candidates[index])
            z += fraction * direction
            if blocking is not None:
                active.append(blocking)
        raise ValueError('QP active-set polishing iteration limit')

    def solve_qp(self, h, g, a, lower_a, lower_x, upper_x):
        """Solve the SAME convex QP; check an independent fallback on QR failure.

        QRQP can fail a search direction in a degenerate active set even with
        a feasible convex problem. SLSQP then solves the unchanged quadratic/
        linear problem. Primal, projected stationarity and complementarity
        checks are required; solver success alone cannot admit the fallback.
        Numerical tolerances are engineering repair choices, not paper settings.
        """
        nv = len(g) - 4
        solver = self._qp(nv, len(a))
        result = solver(h=h, g=g, a=a, lba=lower_a, uba=np.inf,
                        lbx=lower_x, ubx=upper_x)
        stats = solver.stats()
        info = {'backend': 'qrqp', 'qrqp_status': stats.get('return_status'),
                'success': bool(stats['success'])}
        if stats['success']:
            return result, info
        seed = np.clip(np.zeros(len(g)), lower_x, upper_x)
        seed[-4:] = np.maximum(lower_a[-4:] - a[-4:, :nv] @ seed[:nv], 0)
        alternative = minimize(lambda z: 0.5 * z @ h @ z + g @ z, seed,
                               jac=lambda z: h @ z + g, method='SLSQP',
                               bounds=Bounds(lower_x, upper_x),
                               constraints=LinearConstraint(a, lower_a, np.inf),
                               options={'ftol': 1e-12,
                                        'maxiter': self.settings['qp_max_iterations']})
        z = alternative.x
        # SLSQP may stop on small cost change before the dual residual target.
        # Polish on feasible faces; release/add rows as the active set changes.
        all_a = np.vstack((a, np.eye(len(z)), -np.eye(len(z))))
        all_b = np.r_[lower_a, lower_x, -upper_x]
        multipliers_all = np.zeros(len(all_b))
        try:
            finite = np.isfinite(all_b)
            z, polish_iterations = self.polish_active_set(
                h, g, all_a[finite], all_b[finite], z, self.settings['qp_max_iterations'])
            active = finite & (all_a @ z - all_b < 1e-7)
            dual_active, _ = nnls(all_a[active].T, h @ z + g,
                                  maxiter=self.settings['qp_max_iterations'])
            multipliers_all[active] = dual_active
        except (ValueError, np.linalg.LinAlgError, RuntimeError):
            info.update(backend='slsqp_qp', success=False, reason='active_face_certificate_failed')
            return result, info
        multipliers = multipliers_all[:len(a)]
        residual = h @ z + g - all_a.T @ multipliers_all
        primal = max(float(np.max(np.maximum(lower_a - a @ z, 0))),
                     float(np.max(np.maximum(lower_x - z, 0))),
                     float(np.max(np.maximum(z - upper_x, 0))))
        dual = float(np.max(np.abs(residual)))
        finite = np.isfinite(all_b)
        complementarity = float(np.max(np.abs(multipliers_all[finite] * (all_a[finite] @ z - all_b[finite]))))
        # SLSQP only seeds polishing. Its earlier status cannot describe the
        # polished point: admit that point only through its complete certificate.
        certificate = polished_qp_certificate(h, g, a, lower_a, lower_x, upper_x,
                                              z, multipliers_all)
        accepted = certificate['passed']
        info.update(backend='slsqp_qp', success=bool(accepted),
                    slsqp_status=alternative.message, primal_violation=primal,
                    stationarity_residual=dual, complementarity=complementarity,
                    polish_iterations=polish_iterations,
                    slsqp_success=bool(alternative.success),
                    slsqp_status_code=int(alternative.status),
                    acceptance_basis='polished_primal_dual_certificate', certificate=certificate)
        if self.qp_capture is not None:
            arrays = {'h': h, 'g': g, 'a': a, 'lba': lower_a, 'lbx': lower_x, 'ubx': upper_x,
                      'seed': seed, 'slsqp_x': alternative.x, 'polished_x': z,
                      'slsqp_multipliers': getattr(alternative, 'multipliers', np.empty(0)),
                      'multipliers_all': multipliers_all,
                      'qrqp_x': np.asarray(result['x']).ravel(),
                      'qrqp_lam_a': np.asarray(result['lam_a']).ravel(),
                      'qrqp_lam_x': np.asarray(result['lam_x']).ravel()}
            self.qp_capture({name: np.asarray(value).copy() for name, value in arrays.items()},
                            {**info, 'slsqp_success': bool(alternative.success),
                             'slsqp_status_code': int(alternative.status),
                             'slsqp_iterations': int(alternative.nit)})
        return {'x': z, 'lam_a': -multipliers,
                'lam_x': multipliers_all[len(a) + len(z):] - multipliers_all[len(a):len(a) + len(z)]}, info

    @staticmethod
    def merit(evaluation, penalty):
        return evaluation.loss + penalty * np.maximum(-evaluation.constraints[-4:], 0).sum()

    @staticmethod
    def bfgs(matrix, step, change):
        product = matrix @ step
        quadratic = step @ product
        if quadratic <= 1e-16:
            return matrix
        curvature = step @ change
        if curvature < 0.2 * quadratic:
            theta = 0.8 * quadratic / (quadratic - curvature)
            change = theta * change + (1 - theta) * product
            curvature = step @ change
        updated = matrix - np.outer(product, product) / quadratic + np.outer(change, change) / curvature
        return (updated + updated.T) / 2

    def physical_stationarity(self, evaluation, controls, speeds):
        """Local smooth KKT residual; exclude artificial trust-region bounds.

        Nonnegative multipliers fit gradients of active g(x)>=0 constraints.
        This is a numerical first-order check, not a certificate of nonsmooth
        optimality. Failure to compute a residual cannot establish convergence.
        """
        tolerance = self.safeguards['physical_active_tolerance']
        identity = np.eye(len(controls))
        active = np.flatnonzero(evaluation.constraints <= tolerance)
        lower = np.flatnonzero(controls + speeds <= tolerance)
        upper = np.flatnonzero(speeds - controls <= tolerance)
        rows = np.vstack((evaluation.jacobian[active], identity[lower], -identity[upper]))
        dual = None
        try:
            dual = nnls(rows.T, evaluation.gradient,
                        maxiter=self.settings['qp_max_iterations'])[0] if len(rows) else np.zeros(0)
            residual = float(np.max(np.abs(evaluation.gradient - rows.T @ dual)))
        except (RuntimeError, ValueError, np.linalg.LinAlgError):
            residual = None
        return {'residual_inf': residual, 'physical_active_rows': len(rows),
                'excludes_trust_bounds': True, 'active_constraint_indices': active,
                'lower_actuator_indices': lower, 'upper_actuator_indices': upper,
                'multipliers': dual}

    @staticmethod
    def feature_changes(before, after):
        if before.visibility_features is None or after.visibility_features is None:
            return []
        return [i for i, (a, b) in enumerate(zip(before.visibility_features, after.visibility_features))
                if a is not None and b is not None and a != b]

    @staticmethod
    def model_reduction(evaluation, direction, matrix, penalty):
        linear = evaluation.constraints + evaluation.jacobian @ direction
        return float(-evaluation.gradient @ direction - 0.5 * direction @ matrix @ direction
                     + penalty * (np.maximum(-evaluation.constraints[-4:], 0).sum()
                                  - np.maximum(-linear[-4:], 0).sum()))

    def solve_stage(self, belief, controls, alpha, deadline):
        p, s = self.problem, self.settings
        u = np.asarray(controls, dtype=float).ravel().copy()
        nv, n = u.size, len(controls)
        radius, penalty = s['trust_radius_init_rad_s'], s['penalty_init']
        matrix = np.eye(nv) * max(2 * p.effort, 0.05)
        evaluation = p.evaluate(belief, u.reshape(n, p.nu), alpha, derivatives=True)
        records, penalty_updates = [], 0
        speeds = np.tile(p.speed, n)
        for iteration in range(s['max_sqp_iterations_per_stage']):
            if time.perf_counter() > deadline:
                return u.reshape(n, p.nu), evaluation, 'wall_limit', records
            h = np.zeros((nv + 4, nv + 4))
            h[:nv, :nv] = matrix
            a = np.zeros((len(evaluation.constraints), nv + 4))
            a[:, :nv] = evaluation.jacobian
            a[-4:, nv:] = np.eye(4)
            result, qp_info = self.solve_qp(
                h, np.r_[evaluation.gradient, np.full(4, penalty)], a,
                -evaluation.constraints,
                np.r_[np.maximum(-radius, -speeds - u), np.zeros(4)],
                np.r_[np.minimum(radius, speeds - u), np.full(4, np.inf)])
            if not qp_info['success']:
                records.append({'iteration': iteration, 'qp': qp_info})
                return u.reshape(n, p.nu), evaluation, 'qp_failure', records
            solution = np.asarray(result['x']).ravel()
            direction = solution[:nv]
            predicted = self.model_reduction(evaluation, direction, matrix, penalty)
            stationarity = self.physical_stationarity(evaluation, u, speeds)
            record = {'iteration': iteration, 'loss': evaluation.loss, 'violation': evaluation.violation,
                      'trust_radius': radius, 'penalty': penalty, 'predicted_reduction': float(predicted),
                      'step_norm_inf': float(np.max(np.abs(direction))), 'qp': qp_info,
                      'physical_stationarity': stationarity}
            records.append(record)
            small_model_step = (np.max(np.abs(direction)) < s['step_tolerance_rad_s']
                                or predicted < s['predicted_improvement_tolerance'])
            stationary = (stationarity['residual_inf'] is not None
                          and stationarity['residual_inf'] <= self.safeguards['stationarity_tolerance_loss_per_rad_s'])
            record.update(small_model_step=bool(small_model_step), stationary=bool(stationary))
            if small_model_step and stationary and evaluation.violation <= s['feasibility_tolerance']:
                record['convergence_basis'] = 'small_model_step_and_physical_first_order_residual'
                return u.reshape(n, p.nu), evaluation, 'converged', records
            if small_model_step and evaluation.violation > s['feasibility_tolerance'] and penalty_updates < s['max_penalty_updates_per_stage']:
                penalty *= s['penalty_multiplier']
                penalty_updates += 1
                radius = s['trust_radius_init_rad_s']
                continue
            if predicted <= 0:
                return u.reshape(n, p.nu), evaluation, 'nonstationary_no_model_descent', records
            record['line_search'] = []
            accepted = False
            for fraction in self.safeguards['line_search_fractions']:
                if time.perf_counter() > deadline:
                    return u.reshape(n, p.nu), evaluation, 'wall_limit', records
                step = fraction * direction
                model_reduction = self.model_reduction(evaluation, step, matrix, penalty)
                if model_reduction <= 0:
                    continue
                trial = p.evaluate(belief, (u + step).reshape(n, p.nu), alpha)
                reduction = self.merit(evaluation, penalty) - self.merit(trial, penalty)
                ratio = reduction / model_reduction
                changes = self.feature_changes(evaluation, trial)
                probe = {'fraction': fraction, 'predicted_reduction': model_reduction,
                         'actual_reduction': float(reduction), 'ratio': float(ratio),
                         'visibility_feature_changes': changes}
                if evaluation.distance_jacobian is not None:
                    probe['visibility_linearization_max_error_m'] = float(np.max(np.abs(
                        trial.distances - evaluation.distances - evaluation.distance_jacobian @ step)))
                record['line_search'].append(probe)
                if ratio >= s['acceptance_ratio']:
                    accepted = True
                    break
            record['accepted'] = accepted
            if accepted:
                if time.perf_counter() > deadline:
                    return u.reshape(n, p.nu), evaluation, 'wall_limit', records
                record.update(actual_reduction=float(reduction), ratio=float(ratio), step_fraction=fraction,
                              accepted_predicted_reduction=model_reduction,
                              accepted_step_norm_inf=float(np.max(np.abs(step))))
                next_evaluation = p.evaluate(belief, (u + step).reshape(n, p.nu), alpha, derivatives=True)
                multiplier = np.asarray(result['lam_a']).ravel()
                change = (next_evaluation.gradient - evaluation.gradient
                          + (next_evaluation.jacobian - evaluation.jacobian).T @ multiplier)
                if changes:
                    # A secant across different nearest features can encode a
                    # derivative jump as extreme smooth curvature. Preserve the
                    # previous positive-definite model instead of that update.
                    record['curvature_update'] = 'skipped_visibility_feature_change'
                else:
                    matrix = self.bfgs(matrix, step, change)
                    record['curvature_update'] = 'damped_bfgs'
                u += step
                evaluation = next_evaluation
                if fraction == 1.0 and ratio > 0.75 and np.max(np.abs(direction)) >= 0.9 * radius:
                    radius = min(radius * 1.5, s['trust_radius_max_rad_s'])
            else:
                radius *= 0.25
                if radius < s['trust_radius_min_rad_s']:
                    return u.reshape(n, p.nu), evaluation, 'trust_region_stalled', records
        return u.reshape(n, p.nu), evaluation, 'inner_iteration_limit', records


class PatilArmMPC:
    def __init__(self, problem):
        self.problem = problem
        # Import locally: the sampled-branch solver reuses the QP safeguards
        # above, while this module remains the public controller entry point.
        from perception_mpc.benchmarks.patil_nonsmooth import VisibilityBundleSQP
        self.inner = VisibilityBundleSQP(problem)

    def plan(self, belief, intervals, warm_start=None, remaining_wall_s=None):
        s = self.problem.config['solver']
        start = time.perf_counter()
        allowance = s['max_plan_wall_s']
        if remaining_wall_s is not None:
            allowance = min(allowance, remaining_wall_s)
        deadline = start + max(0., allowance)
        controls = self.problem.initialize(belief, intervals) if warm_start is None else np.array(warm_start, copy=True)
        if controls.shape != (intervals, self.problem.nu):
            raise ValueError("Shrinking-horizon warm start has wrong dimensions")
        alpha, stages = s['homotopy_alpha_init_per_m'], []
        status, evaluation = 'homotopy_limit', None
        try:
            for stage in range(s['max_homotopy_stages']):
                controls, evaluation, inner_status, records = self.inner.solve_stage(belief, controls, alpha, deadline)
                record = {'stage': stage, 'optimized_alpha': alpha, 'inner_status': inner_status,
                          'sqp_iterations': records, 'violation': evaluation.violation}
                stages.append(record)
                if inner_status != 'converged':
                    status = inner_status
                    break
                # Algorithm 1 increments alpha, reintegrates, checks binary
                # agreement and uses the resulting controls as the next seed.
                alpha *= s['homotopy_multiplier']
                evaluation = self.problem.evaluate(belief, controls, alpha)
                weights = sensing_weight(evaluation.distances, alpha)
                error = float(np.max(np.abs(weights - (evaluation.distances < 0))))
                record.update(audit_alpha=alpha, binary_error=error, audited_loss=evaluation.loss)
                if error <= s['homotopy_binary_tolerance']:
                    status = 'accepted' if evaluation.violation <= s['feasibility_tolerance'] else 'constraint_failure'
                    break
                if time.perf_counter() > deadline:
                    status = 'wall_limit'
                    break
        except (ValueError, np.linalg.LinAlgError, RuntimeError) as exc:
            status = 'numerical_failure'
            stages.append({'exception': str(exc)})
        wall = time.perf_counter() - start
        if wall > allowance:
            status = 'wall_limit'
        if np.any(np.abs(controls) > self.problem.speed + s['feasibility_tolerance']):
            status = 'actuator_bound_failure'
        return {'status': status, 'accepted': status == 'accepted', 'controls': controls,
                'evaluation': evaluation, 'stages': stages, 'wall_s': wall,
                'remaining_intervals': intervals, 'final_alpha': alpha}
