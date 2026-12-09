"""Plot recorded saved-stage traces; no model or optimizer imports/calls."""
import argparse
import json
from pathlib import Path

import numpy as np


def derive(run):
    protocol = json.loads((run / 'sources/configs/patil_globalization_validation_v1.json').read_text())
    summary = json.loads((run / 'summary.json').read_text())
    cases = []
    for case in protocol['cases']:
        stage = json.loads((run / case['id'] / 'stage.json').read_text())
        rows = stage['sqp_iterations']; last = rows[-1]
        audit = json.loads((run / case['id'] / 'independent_audit.json').read_text())
        cases.append({'case_id': case['id'], 'last_model_reduction': last['predicted_reduction'],
            'last_direction_norm_inf_rad_s': last['step_norm_inf'],
            'last_cut_weight_simplex_error': last['physical_stationarity']['sampled_branch_simplex_error'],
            'required_cut_weight_simplex_tolerance': protocol['branch_settings']['dual_simplex_tolerance'],
            'last_QP_backend': last['qp']['backend'], 'last_QP_reported_success': last['qp']['success'],
            'last_recomputed_residual_using_invalid_cut_weights': audit['last_pretrial_certificate']['residual_inf'],
            'last_recomputed_residual_is_valid_stationarity_certificate': False,
            'retained_noncenter_feature_models': sum(any(note.get('retained_trial_sample_count', 0) > 1
                for note in row.get('bundle_model', {}).get('sampling_notes', [])) for row in rows),
            'complete_terminal_QP_primal_dual_data_captured': False,
            'forecast_errors': audit['forecast']['errors'],
            'physical_constraints_and_recorded_sample_locality_passed': audit['forecast']['checks']['physical_feasibility']
                and audit['all_recorded_samples_within_declared_radius']})
    report = {'cases': cases, 'saved_stage_solves': summary['saved_stage_solves'],
        'new_optimizer_calls_in_this_postprocessing': 0,
        'conclusion': 'The bounded correction is insufficient. Both terminal QRQP calls report success, '
            'but cut weights fail the simplex gate and the returned direction increases the local merit model. '
            'Full QP data are needed before attributing the failure to a specific backend defect.',
        'closed_loop_or_published_method_performance_claim': False}
    (run / 'derived_findings.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def render(run):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    protocol = json.loads((run / 'sources/configs/patil_globalization_validation_v1.json').read_text())
    fig, axes = plt.subplots(2, 3, figsize=(13, 7), layout='constrained')
    for col, case in enumerate(protocol['cases']):
        rows = json.loads((run / case['id'] / 'stage.json').read_text())['sqp_iterations']
        old = json.loads((run / 'sources' / case['saved_record']).read_text())['plan']['stages'][-1]['sqp_iterations']
        ax = axes[col, 0]
        reference = old[-1]['loss']
        ax.semilogy([r['iteration'] for r in old], [r['loss'] - reference + 1e-9 for r in old],
                    color='#8a8a8a', label='Original saved trace')
        ax.semilogy([r['iteration'] for r in rows], [r['loss'] - reference + 1e-9 for r in rows],
                    color='#1764ab', marker='.', label='Corrected policy')
        ax.set_ylabel(case['id'].replace('_', ' ').title() + '\nLoss above original final pre-trial + 1e-9')
        ax.legend(fontsize=8)
        ax = axes[col, 1]
        for records, color, label in [(old, '#8a8a8a', 'Original'), (rows, '#1764ab', 'Corrected')]:
            residuals = [r['physical_stationarity']['residual_inf'] for r in records]
            ax.semilogy([r['iteration'] for r in records], [v if v is not None else np.nan for v in residuals],
                        color=color, marker='.', label=label)
        ax.axhline(1e-5, ls='--', color='#187856', label='Required residual')
        ax.plot([rows[-1]['iteration']], [.02], transform=ax.get_xaxis_transform(),
                marker='x', color='#b34b33', ms=8, clip_on=False)
        ax.annotate('Final cut weights invalid;\nno residual certificate',
                    xy=(rows[-1]['iteration'], .02), xycoords=ax.get_xaxis_transform(),
                    xytext=(.40, .58), textcoords=ax.transAxes,
                    arrowprops={'arrowstyle': '->', 'color': '#b34b33'}, fontsize=8, color='#b34b33')
        ax.set_ylabel('Recorded sampled residual (gaps = invalid)')
        ax.legend(fontsize=8)
        ax = axes[col, 2]
        ax.semilogy([r['iteration'] for r in old], [r['sampling_radius_rad'] for r in old],
                    color='#8a8a8a', label='Original sampling radius')
        ax.semilogy([r['iteration'] for r in rows], [r['sampling_radius_rad'] for r in rows],
                    color='#1764ab', marker='.', label='Corrected sampling radius')
        ax.axhline(1e-7, ls='--', color='#187856', label='Required final radius')
        ax.set_ylabel('Pose sampling radius (rad)')
        ax.legend(fontsize=8)
    for ax in axes.flat:
        ax.set_xlabel('SQP iteration within saved alpha-27 stage')
        ax.grid(alpha=.2)
    fig.suptitle('Sampling and trust feedback correction: both saved stages remain unvalidated', fontsize=14)
    fig.supxlabel('Two saved-stage solves only; no new robot episodes. Traces terminate on different failure conditions.\n'
                  'Iteration counts and losses do not establish a runtime or controller-performance advantage.', fontsize=10)
    fig.savefig(run / 'saved_stage_validation.png', dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--derive-only', action='store_true')
    args = parser.parse_args()
    if args.derive_only:
        derive(args.run.resolve())
    else:
        render(args.run.resolve())


if __name__ == '__main__':
    main()
