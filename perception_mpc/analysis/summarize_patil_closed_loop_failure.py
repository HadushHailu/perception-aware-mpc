"""Inspect frozen rejected plans without solving, actuating or retrying them."""
import argparse
import json
from pathlib import Path

from perception_mpc.analysis.audit_patil_nonsmooth import audit_plan


def summarize(run):
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    cases = []
    for case in config['validation']['cases']:
        episode = json.loads((run / case['id'] / 'episode.json').read_text())
        rejected = []
        for record in episode['records']:
            plan = record.get('plan', {})
            if not plan or plan['accepted']:
                continue
            candidate = audit_plan(config, record['prior'], plan)
            last_stage = plan['stages'][-1]
            qp = last_stage['sqp_iterations'][-1].get('qp', {})
            metrics = [qp.get('primal_violation'), qp.get('stationarity_residual'),
                       qp.get('complementarity')]
            thresholds = [1e-7, 1e-5, 1e-5]
            reconstruction_checks = ['independent_forecast_covariance', 'independent_objective',
                                     'independent_constraints', 'independent_mean_dynamics']
            rejected.append({
                'step': record['step'], 'status': plan['status'], 'planning_wall_s': plan['wall_s'],
                'failed_alpha': last_stage['optimized_alpha'],
                'failed_stage_iterations': len(last_stage['sqp_iterations']),
                'last_qp_log': qp,
                'logged_qp_residuals_within_declared_tolerances': bool(
                    all(value is not None and value <= threshold
                        for value, threshold in zip(metrics, thresholds))),
                'qp_residuals_independently_verified': False,
                'failed_qp_matrices_and_polished_solution_recorded': False,
                'candidate_reconstruction_passed': all(candidate['checks'][key]
                                                       for key in reconstruction_checks),
                'candidate_audit': candidate,
            })
        cases.append({'case_id': case['id'], 'episode_status': episode['status'],
                      'applied_commands': episode['steps_applied'],
                      'accepted_plans': sum(bool(r.get('plan', {}).get('accepted'))
                                            for r in episode['records']),
                      'rejected_plans': rejected})
    report = {
        'scope': 'offline_failed_plan_inspection_no_optimizer_plant_or_sensor_calls',
        'cases': cases, 'new_episodes': 0, 'new_optimizer_calls': 0,
        'interpretation': (
            'Both QP backends reported failure. The frozen fallback additionally requires '
            'the original SLSQP success flag after active-set polishing; low logged '
            'residuals alone therefore cannot admit that result. This identifies an '
            'acceptance-policy issue to diagnose, not a verified usable replacement QP. '
            'Full QP data were not recorded, so its residuals cannot be independently '
            'reconstructed from this archive. No candidate was actuated or relabeled accepted.'),
        'task_success_or_comparator_admission': False,
    }
    (run / 'failure_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    report = summarize(args.run.resolve())
    for case in report['cases']:
        print(json.dumps({k: v for k, v in case.items() if k != 'rejected_plans'}))
        for rejected in case['rejected_plans']:
            print(json.dumps({k: v for k, v in rejected.items() if k != 'candidate_audit'}))


if __name__ == '__main__':
    main()
