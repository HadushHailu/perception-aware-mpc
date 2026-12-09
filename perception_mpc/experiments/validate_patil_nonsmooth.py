"""Frozen staged numerical validation: saved stall, then original failed plan."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import time

import casadi
import numpy as np
import scipy

from perception_mpc.benchmarks.patil_belief import GaussianBelief, sensing_weight
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PatilArmMPC, NUMERICAL_SAFEGUARDS
from perception_mpc.benchmarks.patil_nonsmooth import BRANCH_SETTINGS, VisibilityBundleSQP
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_certificate(problem, belief, alpha, row):
    """Check stored convex/normal multipliers directly, without another solver."""
    controls = np.asarray(row['controls'])
    value = problem.evaluate(belief, controls, alpha, derivatives=True)
    certificate, model = row['physical_stationarity'], row['bundle_model']
    gradient = np.asarray(model['base_gradient']).copy()
    simplex_error = 0.
    for group, weight in zip(model['groups'], certificate['branch_weights']):
        weight = np.asarray(weight)
        simplex_error = max(simplex_error, abs(float(weight.sum()) - 1), float(max(0., -weight.min())))
        gradient += weight @ np.asarray(group)
    nv = controls.size
    identity = np.eye(nv)
    active = np.asarray(certificate['active_constraint_indices'], dtype=int)
    lower = np.asarray(certificate['lower_actuator_indices'], dtype=int)
    upper = np.asarray(certificate['upper_actuator_indices'], dtype=int)
    rows = np.vstack((value.jacobian[active], identity[lower], -identity[upper]))
    speeds = np.tile(problem.speed, len(controls))
    slack = np.r_[value.constraints[active], controls.ravel()[lower] + speeds[lower],
                  speeds[upper] - controls.ravel()[upper]]
    dual = np.asarray(certificate['multipliers'])
    residual = float(np.max(abs(gradient - rows.T @ dual)))
    feasible = value.violation <= problem.config['solver']['feasibility_tolerance']
    neighborhood_error = 0.
    for state, note in zip(value.states[1:], model.get('sampling_notes', [])):
        poses = np.asarray(note['sample_poses'])
        neighborhood_error = max(neighborhood_error, float(np.max(abs(poses - state[:problem.nu]))))
    valid = (len(model['groups']) == len(certificate['branch_weights'])
             and simplex_error <= BRANCH_SETTINGS['dual_simplex_tolerance']
             and np.all(dual >= -1e-10)
             and residual <= NUMERICAL_SAFEGUARDS['stationarity_tolerance_loss_per_rad_s']
             and np.max(abs(slack), initial=0.) <= NUMERICAL_SAFEGUARDS['physical_active_tolerance']
             and np.max(abs(slack * dual), initial=0.) <= 1e-5
             and row['sampling_radius_rad'] <= BRANCH_SETTINGS['sampling_radius_final_rad']
             and neighborhood_error <= row['sampling_radius_rad'] + 1e-12
             and row['small_model_step'] and feasible)
    return {'passed': bool(valid), 'independent_residual_inf': residual,
            'recorded_residual_error': abs(residual - certificate['residual_inf']),
            'simplex_error': simplex_error, 'sampling_radius_rad': row['sampling_radius_rad'],
            'maximum_sample_pose_distance_inf_rad': neighborhood_error,
            'constraint_violation': value.violation}


def prediction(value):
    return {'loss': value.loss, 'constraints': value.constraints, 'states': value.states,
            'covariances': value.covariances, 'signed_distances': value.distances,
            'visibility_features': value.visibility_features}


def run(protocol_path, output):
    protocol = json.loads(protocol_path.read_text())
    if not protocol['frozen_before_optimizer_validation'] or protocol['branch_settings'] != BRANCH_SETTINGS:
        raise ValueError('Frozen branch algorithm differs from implementation')
    for name in ['base_configuration', 'saved_failure', 'saved_stall']:
        if sha(ROOT / protocol[name]) != protocol[name + '_sha256']:
            raise ValueError('Changed frozen input: ' + name)
    if (protocol['maximum_saved_stall_stage_solves'] != 1 or protocol['maximum_original_saved_problem_replays'] != 1
            or protocol['maximum_new_robot_episodes'] != 0 or protocol['maximum_robot_commands_applied'] != 0):
        raise ValueError('Invalid bounded numerical validation schedule')
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    for name in ['max_sqp_iterations_per_stage', 'max_plan_wall_s']:
        if config['solver'][name] != protocol[name]:
            raise ValueError('Changed outer budget: ' + name)
    saved = json.loads((ROOT / protocol['saved_failure']).read_text())
    stalled = json.loads((ROOT / protocol['saved_stall']).read_text())
    problem = PatilArmProblem(config, True)
    belief = GaussianBelief(saved['prior']['mean'], saved['prior']['covariance'])
    original = saved['plan']['prediction']
    check = problem.evaluate(belief, np.asarray(saved['plan']['controls']), saved['plan']['final_alpha'])
    errors = {'loss': abs(check.loss - original['loss']),
              'states': float(np.max(abs(check.states - original['states']))),
              'covariances': float(np.max(abs(check.covariances - original['covariances']))),
              'constraints': float(np.max(abs(check.constraints - original['constraints']))),
              'distances': float(np.max(abs(check.distances - original['signed_distances'])))}
    if max(errors.values()) > 1e-12:
        raise ValueError('Changed physical prediction or objective at the old candidate')
    output.mkdir(parents=True, exist_ok=False)
    sources = [protocol_path.relative_to(ROOT).as_posix(), protocol['base_configuration'],
               protocol['saved_failure'], protocol['saved_stall'],
               'perception_mpc/benchmarks/patil_mpc.py', 'perception_mpc/benchmarks/patil_nonsmooth.py',
               'perception_mpc/benchmarks/patil_geometry.py', 'perception_mpc/benchmarks/patil_belief.py',
               'perception_mpc/experiments/validate_patil_nonsmooth.py',
               'perception_mpc/experiments/validate_patil_reconstruction.py',
               'perception_mpc/experiments/validate_patil_nondetection.py',
               'perception_mpc/analysis/audit_patil_closed_loop.py',
               'configs/patil_mechanism_diagnostic_v1.json',
               *['tests/' + name for name in ['test_patil_belief.py', 'test_patil_reconstruction.py',
                  'test_patil_closed_loop_audit.py', 'test_patil_nondetection.py',
                  'test_patil_solver_safeguards.py', 'test_patil_nonsmooth.py']],
               'tests/fixtures/patil_fixed_failed_qp.npz', 'tests/fixtures/patil_closed_loop_prefix.json']
    sources.append('tests/fixtures/patil_branch_representative.json')
    hashes = {}
    for name in sources:
        target = output / 'sources' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((ROOT / name).read_bytes())
        hashes[name] = sha(target)
    write_json(output / 'freeze_receipt.json', {'timestamp_utc': datetime.now(timezone.utc).isoformat(),
        'before_numerical_validation': True, 'source_sha256': hashes,
        'runtime': {'python': platform.python_version(), 'numpy': np.__version__,
                    'scipy': scipy.__version__, 'casadi': casadi.__version__}})
    print('Frozen; checking the saved stalled stage', flush=True)
    global_deadline = time.perf_counter() + protocol['maximum_total_numerical_validation_wall_s']
    start = time.perf_counter()
    u, value, status, records = VisibilityBundleSQP(problem).solve_stage(
        belief, np.asarray(stalled['controls']), stalled['final_alpha'],
        min(global_deadline, start + protocol['max_plan_wall_s']))
    stage_wall = time.perf_counter() - start
    if stage_wall > protocol['max_plan_wall_s']:
        status = 'wall_limit'
    certificate = verify_certificate(problem, belief, stalled['final_alpha'], records[-1]) if status == 'converged' else None
    stage_passed = status == 'converged' and certificate['passed']
    write_json(output / 'saved_stage.json', {'status': status, 'passed': stage_passed,
        'wall_s': stage_wall, 'controls': u, 'prediction': prediction(value), 'records': records,
        'certificate': certificate, 'alpha': stalled['final_alpha'], 'robot_commands_applied': 0})
    print(json.dumps({'saved_stage_status': status, 'passed': stage_passed,
                       'iterations': len(records), 'wall_s': stage_wall}), flush=True)
    full, certificates = None, []
    if stage_passed:
        print('Saved stage passed; replaying the original full planning problem once', flush=True)
        full = PatilArmMPC(problem).plan(belief, saved['plan']['remaining_intervals'],
            np.asarray(saved['prior']['warm_start']), remaining_wall_s=global_deadline - time.perf_counter())
        full_value = full.pop('evaluation')
        full['prediction'] = prediction(full_value)
        for stage in full['stages']:
            if stage.get('inner_status') == 'converged':
                audit = verify_certificate(problem, belief, stage['optimized_alpha'], stage['sqp_iterations'][-1])
                audit['alpha'] = stage['optimized_alpha']
                certificates.append(audit)
        write_json(output / 'full_replay.json', full)
    report = {'study_id': protocol['study_id'], 'saved_stall_stage_status': status,
        'saved_stall_stage_passed': stage_passed, 'saved_stall_stage_iterations': len(records),
        'saved_stall_stage_wall_s': stage_wall, 'saved_stall_stage_certificate': certificate,
        'original_full_replay_status': full['status'] if full else 'not_attempted_stage_failed',
        'original_full_replay_accepted': bool(full and full['accepted']),
        'full_replay_wall_s': full['wall_s'] if full else None,
        'full_replay_certificates': certificates, 'physical_prediction_max_errors': errors,
        'saved_stall_stage_solves': 1, 'original_saved_problem_replays': int(full is not None),
        'validation_passed': bool(stage_passed and full and full['accepted'] and certificates
                                  and all(c['passed'] for c in certificates)),
        'new_robot_episodes': 0, 'robot_commands_applied': 0,
        'outer_budgets_or_physical_settings_changed': False,
        'post_outcome_tuning_or_retries': False, 'comparator_admitted': False,
        'stationarity_scope': protocol['stationarity_scope']}
    write_json(output / 'summary.json', report)
    print(json.dumps({k: report[k] for k in ['validation_passed', 'original_full_replay_status',
        'original_full_replay_accepted', 'full_replay_wall_s']}), flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, default=ROOT / 'configs/patil_nonsmooth_validation_v3.json')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.protocol.resolve(), args.output)


if __name__ == '__main__':
    main()
