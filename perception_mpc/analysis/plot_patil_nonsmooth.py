"""Visualize the accepted saved-plan replay; never execute a controller."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Polygon
import numpy as np

from perception_mpc.benchmarks.patil_geometry import PlanarArmGeometry


def plot(run, output):
    plan = json.loads((run / 'full_replay.json').read_text())
    summary = json.loads((run / 'summary.json').read_text())
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    stages = plan['stages']
    alphas = [s['optimized_alpha'] for s in stages]
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 8), constrained_layout=True)
    ax = axes[0, 0]
    ax.semilogx(alphas, [s['sqp_iterations'][-1]['physical_stationarity']['residual_inf'] for s in stages], 'o-', color='#225ea8')
    ax.axhline(1e-5, color='#c0392b', ls='--', label='Residual tolerance')
    ax.set(xlabel='Optimized visibility slope (1/m)', ylabel='Sampled-branch residual',
           title='All five optimized stages pass the local check', ylim=(0, 1.15e-5))
    ax.ticklabel_format(axis='y', style='sci', scilimits=(0, 0))
    ax.legend(fontsize=9)
    ax = axes[0, 1]
    ax.bar(np.arange(len(stages)), [len(s['sqp_iterations']) for s in stages], color='#5d91b4')
    ax.axhline(config['solver']['max_sqp_iterations_per_stage'], color='#c0392b', ls='--', label='Unchanged stage limit')
    ax.set(xticks=np.arange(len(stages)), xticklabels=[str(int(x)) for x in alphas],
           xlabel='Optimized visibility slope (1/m)', ylabel='SQP iterations', title='No stage exceeds the 40-iteration cap', ylim=(0, 45))
    ax.legend(fontsize=9)
    ax = axes[1, 0]
    offset = 0
    for stage in stages:
        rows = stage['sqp_iterations']
        x = offset + np.arange(1, len(rows) + 1)
        ax.semilogy(x, [r['sampling_radius_rad'] for r in rows], color='#225ea8')
        if offset:
            ax.axvline(offset + .5, color='#aaa', lw=.8)
        ax.text(offset + (len(rows) + 1) / 2, 1.45e-3, str(int(stage['optimized_alpha'])), ha='center', fontsize=9)
        offset += len(rows)
    ax.axhline(1e-7, color='#c0392b', ls=':', label='Required final neighborhood')
    ax.set(xlabel='Cumulative SQP iteration (labels show slope)', ylabel='Pose sampling radius (rad, max norm)',
           title='Each stage refines its sampling neighborhood', ylim=(5e-8, 3e-3))
    ax.legend(fontsize=8, loc='center right')
    ax = axes[1, 1]
    g = config['geometry']
    geometry = PlanarArmGeometry(g['link_lengths_m'], g['link_widths_m'], g['base_position_m'],
        g['camera_position_m'], g['camera_heading_rad'], g['camera_half_fov_rad'], g['camera_depth_m'], True)
    states = np.asarray(plan['prediction']['states'])
    for state, color, label in [(states[0], '#aaa', 'Initial estimated arm'), (states[-1], '#225ea8', 'Final predicted arm')]:
        positions = geometry.joint_positions(state[:3])
        ax.plot(*positions.T, 'o-', lw=3, color=color, ms=4, label=label)
    tips = np.array([geometry.joint_positions(state[:3])[-1] for state in states])
    ax.plot(*tips.T, ':', color='#225ea8', label='Predicted tip path')
    ax.plot(*states[-1, -2:], '*', color='#df7a1f', ms=12, label='Estimated object mean')
    object_cov = np.asarray(plan['prediction']['covariances'])[-1, -2:, -2:]
    values, vectors = np.linalg.eigh(object_cov)
    angle = np.degrees(np.arctan2(vectors[1, -1], vectors[0, -1]))
    width, height = 2 * np.sqrt(5.991464547 * values[::-1])
    ax.add_patch(Ellipse(states[-1, -2:], width, height, angle=angle, fill=False, color='#df7a1f'))
    ax.plot(*geometry.camera_position, 's', color='#398162', label='Camera')
    ax.set(xlabel='x (m)', ylabel='y (m)', title='Predicted trajectory; no robot actuation', xlim=(-.2, .9), ylim=(-.35, 1.15))
    ax.set_aspect('equal')
    ax.legend(fontsize=8, loc='lower right')
    for ax in axes.flat:
        ax.grid(alpha=.18)
    fig.suptitle(f"Saved planning failure resolved: accepted in {summary['full_replay_wall_s']:.2f} s (60 s limit)", fontsize=13)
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
