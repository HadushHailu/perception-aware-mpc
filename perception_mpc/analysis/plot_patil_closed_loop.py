"""Render recorded planar closed-loop states, including stopped cases."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Ellipse, Polygon
import numpy as np

from perception_mpc.benchmarks.patil_geometry import PlanarArmGeometry


COLORS = {'fixed_camera': '#1764ab', 'rotating_camera': '#d97706'}


def geometry_for(config, rotating):
    g = config['geometry']
    return PlanarArmGeometry(g['link_lengths_m'], g['link_widths_m'], g['base_position_m'],
                             g['camera_position_m'], g['camera_heading_rad'],
                             g['camera_half_fov_rad'], g['camera_depth_m'], rotating)


def snapshots(episode):
    initial = episode['initial']
    states = [{'truth': np.asarray(initial['truth']), 'mean': np.asarray(initial['mean']),
               'covariance': np.asarray(initial['covariance']), 'detected': None}]
    for record in episode['records']:
        if record['actuation_applied'] and 'mean' in record:
            states.append({'truth': np.asarray(record['evaluator_truth']), 'mean': np.asarray(record['mean']),
                           'covariance': np.asarray(record['covariance']), 'detected': record['object_detected']})
    return states


def draw_scene(ax, config, episode, states, requested_index):
    index = min(requested_index, len(states) - 1)
    snapshot = states[index]
    geometry = geometry_for(config, episode['case']['rotating_camera'])
    truth, mean = snapshot['truth'], snapshot['mean']
    _, frustum = geometry.frustum(truth)
    region = geometry.region(truth)
    ax.clear()
    ax.add_patch(Polygon(frustum, color='#edf0f3'))
    ax.add_patch(Polygon(region.polygon, color='#cce6dd'))
    for polygon in geometry.occluders(truth[:3]):
        ax.add_patch(Polygon(polygon, color='#45576e', zorder=4))
    joints = geometry.joint_positions(truth[:3])
    ax.plot(joints[:, 0], joints[:, 1], 'o', color='#45576e', ms=4, zorder=5)
    estimated = geometry.joint_positions(mean[:3])
    ax.plot(estimated[:, 0], estimated[:, 1], '--', color='#8a9ab0', lw=1, zorder=5)
    covariance = snapshot['covariance'][-2:, -2:]
    values, vectors = np.linalg.eigh(covariance)
    angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
    ax.add_patch(Ellipse(mean[-2:], 2 * np.sqrt(5.991 * values[1]), 2 * np.sqrt(5.991 * values[0]),
                         angle=angle, facecolor='none', edgecolor='#1764ab', lw=1.5))
    ax.plot(*mean[-2:], 'o', color='#1764ab', ms=5, label='Object estimate')
    ax.plot(*truth[-2:], '*', color='#d97706', ms=11, label='True object (evaluation)')
    ax.plot(*geometry.camera_position, 's', color='#15685d', ms=6)
    error = np.linalg.norm(joints[-1] - truth[-2:]) * 1000
    name = 'Rotating camera' if episode['case']['rotating_camera'] else 'Fixed camera'
    stopped = not episode['complete'] and index == len(states) - 1
    reason = {'planner_inner_iteration_limit': 'SQP iteration limit'}.get(
        episode['status'], episode['status'].removeprefix('planner_').replace('_', ' '))
    status = f'STOPPED: {reason}' if stopped else (
        'Complete' if episode['complete'] and index == len(states) - 1 else 'Recorded state')
    ax.set_title(f'{name} | step {index}/12\n'
                 f't = {index * config["model"]["time_step_s"]:.2f} s | tip error = {error:.1f} mm\n'
                 f'{status}', fontsize=11)
    ax.set(xlim=(-0.65, 1.05), ylim=(-0.4, 1.25), aspect='equal', xlabel='x (m)', ylabel='y (m)')
    ax.grid(alpha=0.15)


def render(run, make_video=True):
    config = json.loads((run / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    analysis = json.loads((run / 'analysis_summary.json').read_text())
    episodes = [json.loads((run / case['id'] / 'episode.json').read_text()) for case in config['validation']['cases']]
    state_lists = [snapshots(e) for e in episodes]
    fig, axes = plt.subplots(2, 3, figsize=(12, 8), layout='constrained')
    for row, (episode, states) in enumerate(zip(episodes, state_lists)):
        final = len(states) - 1
        for col, index in enumerate([0, max(1, final // 2), final]):
            draw_scene(axes[row, col], config, episode, states, index)
    fig.suptitle('Recorded closed-loop reaching: frozen post-repair cases', fontsize=14)
    fig.supxlabel('Green: evaluator visibility | solid arm: true state | dashed arm: estimate\n'
                  'Blue: object mean and Gaussian 95% contour | orange star: evaluator-only object', fontsize=10)
    fig.savefig(run / 'recorded_trajectories.png', dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout='constrained')
    for case in analysis['cases']:
        label = case['case_id'].replace('_', ' ')
        series = case['series']
        t = [p['time_s'] for p in series]
        color = COLORS[case['case_id']]
        for ax, key, multiplier in [(axes[0, 0], 'tip_error_m', 1000),
                                     (axes[0, 1], 'object_estimation_error_m', 1000),
                                     (axes[1, 0], 'object_covariance_trace_m2', 1)]:
            ax.plot(t, [p[key] * multiplier for p in series], '-o', label=label, color=color, ms=3)
        episode = next(e for e in episodes if e['case']['id'] == case['case_id'])
        records = [r for r in episode['records'] if 'plan' in r]
        axes[1, 1].plot([r['step'] * config['model']['time_step_s'] for r in records],
                         [r['plan']['wall_s'] for r in records], '-o', label=label, color=color, ms=4)
        failed = [r for r in records if not r['plan']['accepted']]
        if failed:
            axes[1, 1].plot(failed[0]['step'] * config['model']['time_step_s'], failed[0]['plan']['wall_s'],
                            'x', color=color, ms=10, mew=2)
    axes[0, 0].axhline(config['validation']['reach_evaluation_tolerance_m'] * 1000,
                       ls='--', color='#6b7280', label='40 mm reach tolerance')
    axes[0, 0].set(ylabel='True tip error (mm)', title='Task progress')
    axes[0, 1].set(ylabel='Object mean error (mm)', title='Estimation error against private truth')
    axes[1, 0].set(ylabel='Object covariance trace (m²)', yscale='log', title='Recorded posterior uncertainty')
    axes[1, 1].set(ylabel='Planning wall time (s)', title='Optimizer calls (× = rejected plan)')
    for ax in axes.flat:
        ax.set_xlabel('Simulation time (s)')
        ax.grid(alpha=0.2)
        ax.legend(fontsize=8)
    fig.suptitle('Two recorded engineering cases; traces end at completion or solver stop', fontsize=13)
    fig.supxlabel('Physics is paused during optimization. No real-time, comparative or statistical claim.', fontsize=10)
    fig.savefig(run / 'uncertainty_and_errors.png', dpi=160)
    plt.close(fig)

    if make_video:
        fig, axes = plt.subplots(1, 2, figsize=(12.8, 7.2), layout='constrained')
        fig.suptitle('Recorded planar closed-loop validation', fontsize=15)
        fig.supxlabel('0.5× simulation speed; physics paused for planning | stopped case remains at its last recorded state\n'
                      'Green: evaluator visibility | blue: object belief | orange: true object (evaluation only)', fontsize=10)
        writer = FFMpegWriter(fps=8, codec='libx264', extra_args=['-pix_fmt', 'yuv420p', '-crf', '22'])
        with writer.saving(fig, str(run / 'closed_loop_recording.mp4'), dpi=100):
            for index in range(max(len(s) for s in state_lists)):
                for ax, episode, states in zip(axes, episodes, state_lists):
                    draw_scene(ax, config, episode, states, index)
                repeats = 8 if index in [0, max(len(s) for s in state_lists) - 1] else 4
                for _ in range(repeats):
                    writer.grab_frame()
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--no-video', action='store_true')
    args = parser.parse_args()
    render(args.run.resolve(), not args.no_video)


if __name__ == '__main__':
    main()
