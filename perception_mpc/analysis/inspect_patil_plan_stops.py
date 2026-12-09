"""Offline inspection of rejected sampled-branch plans; no optimizer or plant."""
import argparse
import json
from pathlib import Path

import numpy as np

from perception_mpc.analysis.audit_patil_nonsmooth import audit_certificate, audit_plan


def inspect(run):
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    cases = []
    for case in config['validation']['cases']:
        episode = json.loads((run / case['id'] / 'episode.json').read_text())
        rejected, admitted_fallbacks = [], []
        for record in episode['records']:
            plan = record.get('plan')
            if not plan:
                continue
            for stage in plan['stages']:
                for row in stage['sqp_iterations']:
                    qp = row.get('qp', {})
                    if qp.get('backend') == 'slsqp_qp' and qp.get('success'):
                        admitted_fallbacks.append({
                            'step': record['step'], 'alpha': stage['optimized_alpha'],
                            'iteration_zero_based': row['iteration'],
                            'original_SLSQP_success': qp.get('slsqp_success'),
                            'polished_certificate': qp.get('certificate'),
                            'nonlinear_trial_accepted': row.get('accepted', False)})
            if plan['accepted']:
                continue
            stage = plan['stages'][-1]
            row = stage['sqp_iterations'][-1]
            candidate = audit_plan(config, record['prior'], plan)
            reconstruction = ['independent_forecast_covariance', 'independent_objective',
                              'independent_constraints', 'independent_mean_dynamics']
            final_certificate = audit_certificate(config, record['prior'], stage['optimized_alpha'], row)
            fields = ['iteration', 'loss', 'violation', 'trust_radius', 'sampling_radius_rad',
                      'step_norm_inf', 'predicted_reduction', 'small_model_step', 'stationary',
                      'accepted', 'step_fraction', 'accepted_step_norm_inf', 'actual_reduction',
                      'ratio', 'branch_counts']
            trials = [trial for r in stage['sqp_iterations'] for trial in r.get('line_search', [])]
            rejected.append({
                'step': record['step'], 'status': plan['status'], 'plan_wall_s': plan['wall_s'],
                'failed_alpha': stage['optimized_alpha'],
                'stage_iterations': len(stage['sqp_iterations']),
                'candidate_reconstruction_passed': all(candidate['checks'][key] for key in reconstruction),
                'candidate_audit': candidate,
                'last_pretrial_iterate': {key: row[key] for key in fields if key in row},
                'last_pretrial_certificate_audit': final_certificate,
                'last_pretrial_residual_record_matches': final_certificate['checks']['residual_record_matches'],
                'last_pretrial_certificate_passed': final_certificate['passed'],
                'last_pretrial_and_returned_controls_max_difference': float(np.max(abs(
                    np.asarray(row['controls']) - plan['controls']))),
                'final_stage_trial_evaluations': len(trials),
                'final_stage_accepted_steps': sum(bool(r.get('accepted', False)) for r in stage['sqp_iterations']),
                'final_stage_minimum_accepted_fraction': min(
                    (r['step_fraction'] for r in stage['sqp_iterations'] if r.get('accepted')), default=None),
            })
        cases.append({'case_id': case['id'], 'status': episode['status'],
                      'commands_applied': episode['steps_applied'],
                      'accepted_plan_count': sum(bool(r.get('plan', {}).get('accepted')) for r in episode['records']),
                      'admitted_fallbacks': admitted_fallbacks, 'rejected_plans': rejected})
    report = {
        'scope': 'offline_saved_trace_and_candidate_algebra_no_optimizer_plant_or_sensor_calls',
        'cases': cases, 'new_optimizer_calls': 0, 'new_robot_episodes': 0,
        'interpretation': (
            'QP admission, accepted nonlinear SQP steps, complete plan acceptance and '
            'executed robot commands are distinct. A tiny accepted backtracking step '
            'does not certify stationarity. The last recorded model/certificate belongs '
            'to the pretrial controls; the returned candidate can include a final '
            'accepted step and is audited separately. No rejected plan is relabelled accepted.'),
        'closed_loop_or_comparator_admission': False,
    }
    (run / 'stop_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    report = inspect(args.run.resolve())
    for case in report['cases']:
        print(json.dumps({'case_id': case['case_id'], 'status': case['status'],
                          'commands_applied': case['commands_applied'],
                          'accepted_plan_count': case['accepted_plan_count'],
                          'admitted_fallbacks': len(case['admitted_fallbacks']),
                          'rejected_plans': len(case['rejected_plans'])}))


if __name__ == '__main__':
    main()
