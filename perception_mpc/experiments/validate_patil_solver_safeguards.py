"""One saved-problem replay after numerical safeguards, with frozen limits.

No plant stepping, sensor acquisition, retries or outcome-dependent tuning.
Numerical behavior may still fail; retain that outcome without success credit.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform

import casadi
import numpy as np
import scipy

from perception_mpc.benchmarks.patil_belief import GaussianBelief, sensing_weight
from perception_mpc.benchmarks.patil_mpc import NUMERICAL_SAFEGUARDS, PatilArmProblem, PatilArmMPC
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(protocol_path, output):
    protocol = json.loads(protocol_path.read_text())
    if not protocol['frozen_before_saved_problem_replay']:
        raise ValueError('Freeze the protocol before replaying')
    for name in ['base_configuration', 'saved_failure']:
        if sha(ROOT / protocol[name]) != protocol[name + '_sha256']:
            raise ValueError('Changed frozen input: ' + name)
    if protocol['numerical_safeguards'] != NUMERICAL_SAFEGUARDS:
        raise ValueError('Implemented safeguards differ from frozen choices')
    if (protocol['maximum_saved_problem_optimizer_replays'] != 1
            or protocol['maximum_new_robot_episodes'] != 0
            or protocol['maximum_robot_commands_applied'] != 0):
        raise ValueError('Only one saved planning problem is authorized by this protocol')
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    for name in ['max_sqp_iterations_per_stage', 'max_plan_wall_s']:
        if config['solver'][name] != protocol[name]:
            raise ValueError('Changed frozen execution limit: ' + name)
    saved = json.loads((ROOT / protocol['saved_failure']).read_text())
    problem = PatilArmProblem(config, True)
    belief = GaussianBelief(saved['prior']['mean'], saved['prior']['covariance'])
    controls = np.asarray(saved['plan']['controls'])
    original = saved['plan']['prediction']
    # Check the old candidate before the new solve: feature metadata must not
    # change the physical visibility, forward covariance, constraints or loss.
    unchanged = problem.evaluate(belief, controls, saved['plan']['final_alpha'])
    model_errors = {
        'objective': abs(unchanged.loss - original['loss']),
        'states': float(np.max(abs(unchanged.states - original['states']))),
        'covariances': float(np.max(abs(unchanged.covariances - original['covariances']))),
        'constraints': float(np.max(abs(unchanged.constraints - original['constraints']))),
        'visibility_distances': float(np.max(abs(unchanged.distances - original['signed_distances']))),
    }
    if max(model_errors.values()) > 1e-12:
        raise ValueError('The physical prediction changed at the saved candidate')
    output.mkdir(parents=True, exist_ok=False)
    sources = [protocol['base_configuration'], protocol['saved_failure'],
               protocol_path.relative_to(ROOT).as_posix(),
               'perception_mpc/benchmarks/patil_belief.py',
               'perception_mpc/benchmarks/patil_geometry.py',
               'perception_mpc/benchmarks/patil_mpc.py',
               'perception_mpc/experiments/validate_patil_reconstruction.py',
               'perception_mpc/experiments/validate_patil_solver_safeguards.py',
               'tests/test_patil_belief.py', 'tests/test_patil_reconstruction.py',
               'tests/test_patil_closed_loop_audit.py', 'tests/test_patil_nondetection.py',
               'tests/test_patil_solver_safeguards.py',
               'tests/fixtures/patil_fixed_failed_qp.npz',
               'tests/fixtures/patil_closed_loop_prefix.json',
               'perception_mpc/experiments/validate_patil_nondetection.py',
               'perception_mpc/analysis/audit_patil_closed_loop.py',
               'configs/patil_mechanism_diagnostic_v1.json']
    hashes = {}
    for name in sources:
        path = output / 'sources' / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes((ROOT / name).read_bytes())
        hashes[name] = sha(path)
    write_json(output / 'freeze_receipt.json', {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'before_optimizer_replay': True,
        'source_sha256': hashes, 'runtime': {'python': platform.python_version(),
            'numpy': np.__version__, 'scipy': scipy.__version__, 'casadi': casadi.__version__}})
    print('Frozen safeguards and unchanged physical model verified; starting the single replay', flush=True)
    plan = PatilArmMPC(problem).plan(belief, saved['plan']['remaining_intervals'],
                                    np.asarray(saved['prior']['warm_start']))
    value = plan.pop('evaluation')
    plan['prediction'] = {'loss': value.loss, 'constraints': value.constraints,
                          'states': value.states, 'covariances': value.covariances,
                          'signed_distances': value.distances,
                          'visibility_features': value.visibility_features}
    write_json(output / 'planning_replay.json', plan)
    converged_checks, stages = [], []
    for stage in plan['stages']:
        if 'sqp_iterations' not in stage:
            continue
        records = stage['sqp_iterations']
        if stage['inner_status'] == 'converged':
            last = records[-1]
            residual = last['physical_stationarity']['residual_inf']
            converged_checks.append(bool(last['small_model_step'] and residual is not None
                and residual <= NUMERICAL_SAFEGUARDS['stationarity_tolerance_loss_per_rad_s']
                and last['violation'] <= config['solver']['feasibility_tolerance']))
        stages.append({'alpha': stage['optimized_alpha'], 'status': stage['inner_status'],
                       'iterations': len(records),
                       'accepted_trials': sum(r.get('accepted', False) for r in records),
                       'accepted_backtracked_steps': sum(r.get('step_fraction', 1.) < 1. for r in records),
                       'curvature_updates_skipped_for_visibility': sum(r.get('curvature_update') == 'skipped_visibility_feature_change' for r in records),
                       'last_iteration': records[-1] if records else None})
    independent_covariance_error = 0.
    covariance = belief.covariance.copy()
    q = problem.model.process_noise_factor @ problem.model.process_noise_factor.T
    for i, distance in enumerate(value.distances[1:]):
        weight = float(sensing_weight(distance, plan['final_alpha']))
        delta = np.r_[np.ones(problem.nu), weight, weight]
        covariance = np.linalg.inv(np.linalg.inv(covariance + q) + np.diag(delta ** 2 / problem.noise_variance))
        independent_covariance_error = max(independent_covariance_error,
                                           float(np.max(abs(covariance - value.covariances[i + 1]))))
    integrity = {
        'physical_model_and_objective_unchanged_at_original_candidate': max(model_errors.values()) <= 1e-12,
        'all_converged_stages_pass_new_rule': all(converged_checks),
        'independent_information_form_covariance_agrees': independent_covariance_error <= 1e-10,
        'controls_within_actuator_bounds': bool(np.all(abs(plan['controls']) <= problem.speed + config['solver']['feasibility_tolerance'])),
        'recorded_constraint_violation_within_tolerance': value.violation <= config['solver']['feasibility_tolerance'],
        'no_stage_exceeded_iteration_limit': all(len(s.get('sqp_iterations', [])) <= protocol['max_sqp_iterations_per_stage'] for s in plan['stages']),
    }
    result = {'study_id': protocol['study_id'], 'status': plan['status'], 'plan_accepted': plan['accepted'],
              'saved_problem_replays': 1, 'new_robot_episodes': 0, 'robot_commands_applied': 0,
              'validation_passed': bool(plan['accepted'] and all(integrity.values())),
              'integrity_checks': integrity, 'old_candidate_model_max_errors': model_errors,
              'independent_covariance_max_error': independent_covariance_error,
              'wall_s': plan['wall_s'], 'objective_at_stop': value.loss,
              'constraint_violation': value.violation, 'final_alpha': plan['final_alpha'],
              'converged_stage_count': len(converged_checks), 'stages': stages,
              'controller_has_new_numerical_safeguards': True, 'base_settings_or_limits_changed': False,
              'post_outcome_retuning_or_retries': False, 'published_comparator_admitted': False}
    write_json(output / 'summary.json', result)
    print(json.dumps({k: result[k] for k in ['status', 'plan_accepted', 'validation_passed', 'integrity_checks',
                                            'wall_s', 'objective_at_stop', 'final_alpha']}), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, default=ROOT / 'configs/patil_solver_safeguards_v1.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.protocol.resolve(), args.output)


if __name__ == '__main__':
    main()
