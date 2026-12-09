"""Render the recorded safeguard replay without importing or running a solver."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def plot(run, output):
    plan = json.loads((run / 'planning_replay.json').read_text())
    summary = json.loads((run / 'summary.json').read_text())
    base = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    protocol = json.loads((run / 'sources/configs/patil_solver_safeguards_v1.json').read_text())
    rows = plan['stages'][-1]['sqp_iterations']
    x = np.arange(1, len(rows) + 1)
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 7.5), constrained_layout=True)
    ax = axes[0, 0]
    ax.plot(x, [r['loss'] for r in rows], color='#225ea8')
    ax.set(title='Recorded objective within visibility slope 1', ylabel='Objective', xlabel='SQP iteration')
    ax.text(.98, .95, 'Terminal constraint penalty is separate\nfrom the displayed objective',
            ha='right', va='top', fontsize=9, transform=ax.transAxes)
    ax = axes[0, 1]
    ax.semilogy(x, [r['physical_stationarity']['residual_inf'] for r in rows], label='Physical first-order residual')
    ax.axhline(protocol['numerical_safeguards']['stationarity_tolerance_loss_per_rad_s'], color='#c0392b', ls='--', label='Required tolerance')
    ax.set(title='Convergence remains uncertified', ylabel='Residual infinity norm', xlabel='SQP iteration')
    ax.legend(fontsize=9)
    ax = axes[1, 0]
    ax.semilogy(x, [r['trust_radius'] for r in rows], label='Trust radius')
    ax.semilogy(x, [r['step_norm_inf'] for r in rows], '--', label='Full QP step infinity norm')
    ax.axhline(base['solver']['step_tolerance_rad_s'], color='#777', ls=':', label='Step tolerance')
    ax.axhline(base['solver']['trust_radius_min_rad_s'], color='#c0392b', ls=':', label='Minimum trust radius')
    ax.set(title='Small steps alone cannot declare convergence', ylabel='rad/s', xlabel='SQP iteration')
    ax.legend(fontsize=9)
    ax = axes[1, 1]
    accepted = [i for i, r in enumerate(rows) if r.get('accepted')]
    rejected = [i for i, r in enumerate(rows) if r.get('accepted') is False]
    skipped = [i for i in accepted if rows[i].get('curvature_update') == 'skipped_visibility_feature_change']
    ax.plot(x[accepted], [rows[i]['step_fraction'] for i in accepted], 'o', color='#225ea8', label='Accepted fraction')
    ax.plot(x[rejected], np.zeros(len(rejected)), 'x', color='#c0392b', label='All four fractions rejected')
    ax.plot(x[skipped], [rows[i]['step_fraction'] for i in skipped], 'o', ms=10, fillstyle='none',
            color='#df7a1f', label='Cross-feature curvature update skipped')
    ax.set(title='Backtracking handles some boundary crossings', ylabel='Fraction of full QP step', xlabel='SQP iteration', yticks=[0., .125, .25, .5, 1.], ylim=(-.08, 1.55))
    ax.legend(fontsize=8, loc='upper right', framealpha=1.)
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle(f"Safeguard validation: {summary['status']} — plan rejected, no robot commands", fontsize=13)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plot(args.run, args.output)


if __name__ == '__main__':
    main()
