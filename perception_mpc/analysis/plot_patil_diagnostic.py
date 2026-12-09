"""Draw saved diagnostics and the paired sensor fixture; never run a planner."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Polygon
import numpy as np

from perception_mpc.benchmarks.patil_geometry import PlanarArmGeometry


def contour(ax, mean, covariance, color, label, linestyle='-'):
    values, vectors = np.linalg.eigh(np.asarray(covariance)[-2:, -2:])
    angle = np.degrees(np.arctan2(vectors[1, -1], vectors[0, -1]))
    dimensions = 2 * np.sqrt(5.991464547 * values[::-1])
    ax.add_patch(Ellipse(np.asarray(mean)[-2:], *dimensions, angle=angle,
                         fill=False, color=color, label=label, linestyle=linestyle, lw=1.8))
    ax.plot(*np.asarray(mean)[-2:], 'o', color=color, ms=4)


def plot(run, sensor, output):
    replay = json.loads((run / 'planning_replay.json').read_text())
    report = json.loads((sensor / 'sensor_mechanism.json').read_text())
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    g = config['geometry']
    geometry = PlanarArmGeometry(g['link_lengths_m'], g['link_widths_m'], g['base_position_m'],
                                 g['camera_position_m'], g['camera_heading_rad'],
                                 g['camera_half_fov_rad'], g['camera_depth_m'], False)
    fig, axes = plt.subplots(2, 2, figsize=(12, 9), constrained_layout=True)
    rows = replay['stages'][-1]['sqp_iterations']
    x = np.arange(1, len(rows) + 1)
    loss = np.array([r['loss'] for r in rows])
    axes[0, 0].plot(x, 1e6 * (loss - loss.min()), color='#26547c', lw=1.7)
    rejected = np.array([r.get('accepted') is False for r in rows])
    axes[0, 0].plot(x[rejected], 1e6 * (loss[rejected] - loss.min()), 'x', color='#c0392b', label='Rejected trial')
    axes[0, 0].set(title='Saved rotating-camera failure: slope 27', xlabel='SQP iteration',
                    ylabel='Objective above smallest recorded value (×10⁻⁶)')
    axes[0, 0].legend(fontsize=9)
    axes[0, 1].semilogy(x, [r['trust_radius'] for r in rows], label='Trust radius')
    axes[0, 1].semilogy(x, [r['step_norm_inf'] for r in rows], '--', label='Step infinity norm')
    axes[0, 1].axhline(config['solver']['step_tolerance_rad_s'], color='#777', ls=':', label='Step tolerance')
    axes[0, 1].set(title='40-iteration cap reached; no second action applied', xlabel='SQP iteration', ylabel='rad/s')
    axes[0, 1].legend(fontsize=9)
    mean, cov = report['prior_mean'], report['prior_covariance']
    hidden = report['evaluator_only_hidden_state']
    for ax, (condition, result) in zip(axes[1], report['cases'].items()):
        region = geometry.region(mean)
        ax.add_patch(Polygon(region.polygon, facecolor='#dcefe5', edgecolor='#96bea8', label='Visible region'))
        for polygon in geometry.occluders(mean[:3]):
            ax.add_patch(Polygon(polygon, facecolor='#8793a2', edgecolor='#596775'))
        ax.plot(*geometry.camera_position, 's', color='#333', ms=6, label='Camera')
        contour(ax, mean, cov, '#777', 'Prior model 95% contour', '--')
        contour(ax, result['posterior_mean'], result['posterior_covariance'], '#225ea8', 'Posterior model 95% contour')
        ax.plot(*hidden[-2:], '*', color='#df7a1f', ms=12, label='Hidden object (evaluation only)')
        ax.set_aspect('equal')
        ax.set(xlim=(-1.2, .4), ylim=(-.35, 1.35), xlabel='x (m)', ylabel='y (m)',
               title=('Completed frame: informative non-detection' if condition == 'completed' else 'Camera dropout: encoder-only update'))
        ax.text(.02, .98, f"Object trace: {result['object_covariance_trace_m2']:.5f} m²\nGeometric constraints: {result['event']['geometric_constraints']}",
                transform=ax.transAxes, va='top', fontsize=9)
        ax.legend(loc='lower left', fontsize=8)
    for ax in axes.flat:
        ax.grid(alpha=.18)
    fig.suptitle('Engineering diagnosis and deterministic sensing check — no new robot episodes', fontsize=13)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--sensor', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plot(args.run, args.sensor, args.output)


if __name__ == '__main__':
    main()
