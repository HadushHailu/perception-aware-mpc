"""Summarize and plot saved directional probes; no model or optimizer imports."""
import argparse
import json
from pathlib import Path

import numpy as np


def summarize(run):
    protocol = json.loads((run / 'sources/configs/patil_directional_audit_v1.json').read_text())
    summary = json.loads((run / 'summary.json').read_text())
    results = []
    for case in protocol['cases']:
        data = json.loads((run / (case['id'] + '.json')).read_text())
        saved = json.loads((run / 'sources' / case['saved_record']).read_text())
        row = data['rows'][-1]
        record = saved['plan']['stages'][-1]['sqp_iterations'][row['iteration']]
        direction = np.asarray(record['qp_direction']).reshape(np.asarray(record['controls']).shape)
        pose_direction = .25 * np.cumsum(direction, axis=0)
        positive = sorted((p for p in row['probes'] if p['fraction'] > 0), key=lambda p: p['fraction'])
        feature_events = []
        for probe in positive:
            missing = [k for k in range(1, len(probe['features']))
                       if probe['features'][k] not in record['bundle_model']['features'][k - 1]]
            feature_events.append({'fraction': probe['fraction'], 'unrepresented_future_pose_indices': missing})
        first = next(e for e in feature_events if e['unrepresented_future_pose_indices'])
        crossing = next(p for p in positive if p['fraction'] == first['fraction'])
        tiny = next(p for p in positive if p['fraction'] == 2. ** -16)
        all_probes = [p for r in data['rows'] for p in r['probes']]
        beta = row['distance_cost_sensitivity_checks']
        results.append({
            'case_id': case['id'], 'saved_iteration': row['iteration'],
            'covariance_sensitivity_maximum_error': max(b['maximum_absolute_error'] for b in beta),
            'tiny_fraction': tiny['fraction'],
            'tiny_objective_directional_quotient': tiny['objective_directional_quotient'],
            'sampled_model_directional_slope': row['sampled_model_linear_directional_slope'],
            'tiny_directional_relative_error': abs(tiny['objective_directional_quotient']
                - row['sampled_model_linear_directional_slope']) / abs(row['sampled_model_linear_directional_slope']),
            'first_unrepresented_feature_fraction_on_grid': first['fraction'],
            'first_unrepresented_future_pose_indices': first['unrepresented_future_pose_indices'],
            'crossing_actual_merit_reduction': crossing['actual_merit_reduction'],
            'crossing_model_merit_reduction': crossing['model_merit_reduction'],
            'sampling_radius_rad': record['sampling_radius_rad'],
            'crossing_max_pose_displacement_rad': float(np.max(abs(pose_direction))) * first['fraction'],
            'crossing_first_missing_pose_displacement_rad': float(np.max(abs(pose_direction[
                first['unrepresented_future_pose_indices'][0] - 1]))) * first['fraction'],
            'accepted_fraction': record['step_fraction'],
            'trust_radius_last_four_iterations': [r['trust_radius'] for r in saved['plan']['stages'][-1]['sqp_iterations'][-4:]],
            'feature_events': feature_events,
            'ray_membership_mismatches': sum(len(p['ray_membership_mismatch_indices']) for p in all_probes),
            'ray_checked_trial_poses': sum(len(p['signed_distances']) - 1 for p in all_probes),
            'base_covariance_sensitivity_holds_geometry_fixed': True,
        })
    checks = {
        'independent_forecast_values_match': all(c['maximum_independent_loss_error'] <= 1e-10 for c in summary['cases']),
        'stored_line_search_reproduced': all(c['maximum_saved_line_search_actual_error'] <= 1e-10
            and c['maximum_saved_line_search_prediction_error'] <= 1e-10 for c in summary['cases']),
        'covariance_sensitivities_match': all(c['covariance_sensitivity_maximum_error'] <= 1e-7 for c in results),
        'tiny_directional_slopes_match': all(c['tiny_directional_relative_error'] <= 1e-3 for c in results),
        'first_sampled_missing_feature_crossing_is_model_uphill_disagreement': all(
            c['crossing_actual_merit_reduction'] < 0 < c['crossing_model_merit_reduction'] for c in results),
        'ray_membership_matches': all(c['ray_membership_mismatches'] == 0 for c in results),
    }
    report = {'cases': results, 'checks': checks, 'all_replay_and_mechanism_checks_passed': all(checks.values()),
        'scope': 'observed_saved_trace_mechanism_not_an_independent_optimizer_or_author_reproduction',
        'new_optimizer_or_plant_calls': 0,
        'inference': 'The finite sampled model extrapolates across nearby unrepresented visibility features. '
            'Backtracking restores agreement only at tiny fractions; accepted fractions do not shrink '
            'the next trust radius under the current policy. These traces explain slow progress '
            'without establishing a globally sufficient repair or excluding other geometry defects.'}
    (run / 'directional_findings.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def render(run):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    findings = json.loads((run / 'directional_findings.json').read_text())
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout='constrained')
    for col, finding in enumerate(findings['cases']):
        data = json.loads((run / (finding['case_id'] + '.json')).read_text())['rows'][-1]
        probes = sorted((p for p in data['probes'] if p['fraction'] > 0), key=lambda p: p['fraction'])
        x = np.array([p['fraction'] for p in probes])
        ax = axes[0, col]
        ax.plot(x, [p['actual_merit_reduction'] for p in probes], 'o-', color='#b34b33', ms=3, label='Actual merit reduction')
        ax.plot(x, [p['model_merit_reduction'] for p in probes], '--', color='#1764ab', label='Local model reduction')
        ax.axhline(0, color='#555555', lw=.8)
        ax.axvline(finding['accepted_fraction'], color='#187856', ls=':', label='Recorded accepted fraction')
        ax.axvline(finding['first_unrepresented_feature_fraction_on_grid'], color='#d58a18', ls='-.', label='First missing feature set (grid)')
        ax.set(xscale='log', yscale='symlog', ylabel='Merit reduction (positive = improvement)',
               title=finding['case_id'].replace('_', ' ').title() + ': saved iteration 39')
        ax.set_yscale('symlog', linthresh=1e-10)
        ax.legend(fontsize=8)
        ax = axes[1, col]
        events = finding['feature_events']
        counts = np.array([len(e['unrepresented_future_pose_indices']) for e in events])
        ax.plot(x, counts, 'o-', color='#b34b33', ms=3, label='Poses with unrepresented feature sets')
        ax.axvline(finding['accepted_fraction'], color='#187856', ls=':')
        ax.set(xscale='log', ylabel='Number of future poses', ylim=(-.2, max(counts) + 1))
        ax.set_yticks(range(int(max(counts)) + 1))
        ax.legend(fontsize=8)
    for ax in axes.flat:
        ax.set_xlabel('Fraction of saved QP direction')
        ax.grid(alpha=.2)
    fig.suptitle('Saved-direction audit: local descent meets nearby shadow-boundary changes', fontsize=14)
    fig.supxlabel('Value-only probes at visibility slope 27; no optimizer calls, new episodes or controller changes.\n'
                  'The first feature marker is a grid observation, not the exact boundary location.', fontsize=10)
    fig.savefig(run / 'directional_model_audit.png', dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--derive-only', action='store_true')
    args = parser.parse_args()
    if args.derive_only:
        report = summarize(args.run.resolve())
        print(json.dumps({'checks': report['checks'], 'passed': report['all_replay_and_mechanism_checks_passed']}))
    else:
        render(args.run.resolve())


if __name__ == '__main__':
    main()
