"""Two frozen saved-stage solves, without full plans or closed-loop episodes."""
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
from scipy.special import expit

from perception_mpc.analysis.audit_patil_directional import information_rollout
from perception_mpc.analysis.audit_patil_nonsmooth import audit_certificate, independent_prediction
from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_globalization import GLOBALIZATION_SETTINGS
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PlanEvaluation
from perception_mpc.benchmarks.patil_nonsmooth import BRANCH_SETTINGS, VisibilityBundleSQP
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_protocol(protocol, postprocessing_hashes=None):
    if (not protocol['frozen_before_saved_stage_validation']
            or protocol['maximum_saved_stage_solves'] != 2 or len(protocol['cases']) != 2
            or protocol['maximum_full_plan_calls'] != 0 or protocol['maximum_new_robot_episodes'] != 0):
        raise ValueError('Invalid saved-stage validation scope')
    if protocol['globalization_settings'] != GLOBALIZATION_SETTINGS or protocol['branch_settings'] != BRANCH_SETTINGS:
        raise ValueError('Frozen numerical settings changed')
    for name, digest in protocol['source_and_input_sha256'].items():
        expected = (postprocessing_hashes or {}).get(name, digest)
        if sha(ROOT / name) != expected:
            raise ValueError('Frozen source/input changed: ' + name)


def forecast_audit(config, prior, u, alpha, value, geometry):
    oracle = information_rollout(config, prior, u, alpha, geometry)
    m, o, nu = config['model'], config['objective'], u.shape[1]
    process = [m['process_joint_std_rad_per_step']] * 3 + ([m['process_camera_std_rad_per_step']] if nu == 4 else []) + [m['process_object_std_m_per_step']] * 2
    noise = [m['measurement_joint_std_rad']] * 3 + ([m['measurement_camera_std_rad']] if nu == 4 else []) + [m['measurement_object_std_m']] * 2
    covariance = np.asarray(prior['covariance']).copy()
    covariances = [covariance.copy()]
    for distance in oracle['distances']:
        mask = np.r_[np.ones(nu), np.repeat(expit(-alpha * distance), 2)]
        covariance = np.linalg.inv(np.linalg.inv(covariance + np.diag(np.square(process)))
                                   + np.diag(mask ** 2 / np.square(noise)))
        covariances.append(covariance.copy())
    pose, _, _ = independent_prediction(config, prior, u, alpha)
    errors = {'objective': abs(value.loss - oracle['loss']),
              'covariance': float(np.max(abs(value.covariances - covariances))),
              'constraints': float(np.max(abs(value.constraints - oracle['constraints']))),
              'mean_dynamics': float(np.max(abs(value.states[1:, :nu] - pose))),
              'distances': float(np.max(abs(value.distances[1:] - oracle['distances'])))}
    speed = np.array([m['joint_speed_limit_rad_s']] * 3 + ([m['camera_speed_limit_rad_s']] if nu == 4 else []))
    checks = {'forecast_values_match': max(errors.values()) <= 1e-10,
              'physical_feasibility': bool(min(value.constraints) >= -config['solver']['feasibility_tolerance']
                    and np.all(abs(u) <= speed + config['solver']['feasibility_tolerance'])),
              'ray_membership': not oracle['ray_membership_mismatch_indices']}
    return {'passed': all(checks.values()), 'checks': checks, 'errors': errors,
            'scope': 'independent_algebra_with_shared_visibility_geometry'}


def run(protocol_path, output, resume_amendment=None):
    protocol = json.loads(protocol_path.read_text())
    amendment = json.loads(resume_amendment.read_text()) if resume_amendment else None
    if amendment:
        allowed = {'perception_mpc/analysis/audit_patil_nonsmooth.py',
                   'perception_mpc/experiments/validate_patil_globalization.py'}
        if (set(amendment['postprocessing_source_sha256']) != allowed
                or amendment['original_protocol_sha256'] != sha(protocol_path)
                or amendment['completed_saved_stage_solves'] != 1
                or amendment['remaining_scheduled_saved_stage_solves'] != 1):
            raise ValueError('Invalid reporting-only recovery amendment')
        for name, digest in amendment['completed_stage_sha256'].items():
            if sha(output / name) != digest:
                raise ValueError('Completed result changed during recovery')
        receipt = json.loads((output / 'freeze_receipt.json').read_text())
        if any(receipt['source_sha256'].get(name) != digest
               for name, digest in protocol['source_and_input_sha256'].items()):
            raise ValueError('Original freeze receipt differs')
    verify_protocol(protocol, amendment['postprocessing_source_sha256'] if amendment else None)
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    if (config['solver']['max_sqp_iterations_per_stage'] != 40
            or config['solver']['max_plan_wall_s'] != 60):
        raise ValueError('Original iteration/wall limits changed')
    if amendment:
        target = output / 'postprocessing_amendment'
        target.mkdir(exist_ok=False)
        (target / resume_amendment.name).write_bytes(resume_amendment.read_bytes())
        for name in amendment['postprocessing_source_sha256']:
            destination = target / 'sources' / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes((ROOT / name).read_bytes())
    else:
        output.mkdir(parents=True, exist_ok=False)
    hashes = {}
    for name in ([] if amendment else [protocol_path.relative_to(ROOT).as_posix(), *protocol['source_and_input_sha256']]):
        target = output / 'sources' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((ROOT / name).read_bytes())
        hashes[name] = sha(target)
    if not amendment:
        write_json(output / 'freeze_receipt.json', {
            'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'before_first_saved_stage_solve': True,
            'source_sha256': hashes, 'runtime': {'python': platform.python_version(), 'numpy': np.__version__,
                                              'scipy': scipy.__version__, 'casadi': casadi.__version__}})
    start = time.perf_counter()
    reports = []
    for case in protocol['cases']:
        saved = json.loads((ROOT / case['saved_record']).read_text())
        stage = saved['plan']['stages'][case['stage_index']]
        if stage['optimized_alpha'] != case['alpha'] or case['entry_iteration'] != 0:
            raise ValueError('Expected the original alpha-27 stage entry')
        prior = saved['prior']
        belief = GaussianBelief(prior['mean'], prior['covariance'])
        u0 = np.array(stage['sqp_iterations'][0]['controls'])
        problem = PatilArmProblem(config, case['rotating_camera'])
        solver = VisibilityBundleSQP(problem)
        directory = output / case['id']
        if amendment and (directory / 'stage.json').exists():
            completed = json.loads((directory / 'stage.json').read_text())
            controls, status, rows, wall = (np.asarray(completed['controls']), completed['status'],
                                          completed['sqp_iterations'], completed['wall_s'])
            prediction = completed['prediction']
            value = PlanEvaluation(prediction['loss'], np.asarray(prediction['constraints']),
                np.asarray(prediction['states']), np.asarray(prediction['covariances']),
                np.asarray(prediction['signed_distances']))
        else:
            directory.mkdir()
            write_json(directory / 'input.json', {'prior': prior, 'controls': u0, 'alpha': case['alpha'],
                       'iteration_limit': 40, 'wall_limit_s': 60, 'reset_solver_state_at_original_stage_entry': True})
            case_start = time.perf_counter()
            controls, value, status, rows = solver.solve_stage(belief, u0, case['alpha'], case_start + 60.)
            wall = time.perf_counter() - case_start
            write_json(directory / 'stage.json', {'status': status, 'controls': controls,
                'alpha': case['alpha'], 'wall_s': wall, 'sqp_iterations': rows,
                'prediction': {'loss': value.loss, 'constraints': value.constraints, 'states': value.states,
                               'covariances': value.covariances, 'signed_distances': value.distances}})
        forecast = forecast_audit(config, prior, controls, case['alpha'], value, problem.geometry)
        certificate = audit_certificate(config, prior, case['alpha'], rows[-1]) if rows and 'bundle_model' in rows[-1] else None
        # A final row is generally pre-trial. It certifies returned controls only
        # when no subsequent accepted step changed them.
        certificate_matches_returned = bool(rows and 'controls' in rows[-1]
            and np.array_equal(controls, np.asarray(rows[-1]['controls'])))
        locality = []
        for row in rows:
            if 'bundle_model' not in row:
                continue
            pose, _, _ = independent_prediction(config, prior, np.asarray(row['controls']), case['alpha'])
            maximum = max((float(np.max(abs(np.asarray(note['sample_poses']) - center)))
                           for center, note in zip(pose, row['bundle_model']['sampling_notes'])), default=0.)
            locality.append(maximum <= row['sampling_radius_rad'] + 1e-12)
        audit = {'forecast': forecast, 'last_pretrial_certificate': certificate,
                 'certificate_matches_returned_controls': certificate_matches_returned,
                 'all_recorded_samples_within_declared_radius': bool(locality) and all(locality)}
        write_json(directory / 'independent_audit.json', audit)
        baseline = stage['sqp_iterations']
        last = rows[-1] if rows else {}
        report = {'case_id': case['id'], 'status': status, 'iterations': len(rows), 'wall_s': wall,
            'initial_loss': rows[0].get('loss') if rows else None, 'returned_loss': value.loss,
            'original_entry_loss': baseline[0]['loss'], 'original_last_pretrial_loss': baseline[-1]['loss'],
            'last_pretrial_residual_inf': last.get('physical_stationarity', {}).get('residual_inf'),
            'original_last_pretrial_residual_inf': baseline[-1]['physical_stationarity']['residual_inf'],
            'last_pretrial_sampling_radius_rad': last.get('sampling_radius_rad'),
            'last_pretrial_trust_radius_rad_s': last.get('trust_radius'),
            'accepted_steps': sum(bool(row.get('accepted')) for row in rows),
            'short_step_trust_contractions': sum(row.get('trust_feedback') == 'contract_to_accepted_step_scale' for row in rows),
            'retained_trial_feature_sets': sum(row.get('retained_trial_feature_sets', 0) for row in rows),
            'models_using_retained_points': sum(any(note.get('retained_trial_sample_count', 0)
                     for note in row.get('bundle_model', {}).get('sampling_notes', [])) for row in rows),
            'saved_stage_solves': 1, 'forecast_audit_passed': forecast['passed'],
            'sample_locality_passed': audit['all_recorded_samples_within_declared_radius'],
            'stage_validation_passed': bool(status == 'converged' and wall <= 60.
                 and len(rows) <= 40 and forecast['passed'] and certificate and certificate['passed']
                 and certificate_matches_returned and all(locality))}
        reports.append(report)
        write_json(directory / 'summary.json', report)
        print(json.dumps(report), flush=True)
    summary = {'study_id': protocol['study_id'], 'cases': reports,
               'wall_s': sum(case['wall_s'] for case in reports),
               'wall_scope': 'sum_of_two_saved_stage_solver_calls',
               'completion_invocation_wall_s': time.perf_counter() - start,
               'validation_passed': all(case['stage_validation_passed'] for case in reports),
               'saved_stage_solves': len(reports), 'full_plan_calls': 0, 'new_robot_episodes': 0,
               'applied_commands': 0, 'sensor_frames': 0, 'full_controller_completion_validated': False,
               'physical_model_objective_bounds_or_tolerances_relaxed': False,
               'reporting_only_recovery_amendment': resume_amendment.name if resume_amendment else None,
               'completed_case_retried_after_reporting_error': False,
               'scope': 'two_alpha_27_saved_stages_not_a_complete_homotopy_or_closed_loop_test'}
    write_json(output / 'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--resume-amendment', type=Path)
    args = parser.parse_args()
    if not run(args.protocol.resolve(), args.output.resolve(),
               args.resume_amendment.resolve() if args.resume_amendment else None)['validation_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
