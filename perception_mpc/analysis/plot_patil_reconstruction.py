"""Plot declared planar geometry and predicted beliefs; no experiment execution."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Polygon
import numpy as np

from perception_mpc.benchmarks.patil_geometry import PlanarArmGeometry


def render(replay, output):
    config = json.loads((replay / 'sources/configs/patil_2014_reconstruction_v1.json').read_text())
    g = config['geometry']
    fig, axes = plt.subplots(2, 3, figsize=(12, 8), layout='constrained')
    for row, name in enumerate(['fixed_camera', 'rotating_camera']):
        data = json.loads((replay / (name + '.json')).read_text())['plan']
        prediction = data['prediction']
        geometry = PlanarArmGeometry(g['link_lengths_m'], g['link_widths_m'], g['base_position_m'],
                                     g['camera_position_m'], g['camera_heading_rad'],
                                     g['camera_half_fov_rad'], g['camera_depth_m'], bool(row))
        for col, index in enumerate([0, 6, 12]):
            ax = axes[row, col]
            state = np.asarray(prediction['states'][index])
            covariance = np.asarray(prediction['covariances'][index])[-2:, -2:]
            _, frustum = geometry.frustum(state)
            region = geometry.region(state)
            ax.add_patch(Polygon(frustum, color='#edf0f3'))
            ax.add_patch(Polygon(region.polygon, color='#cce6dd'))
            for polygon in geometry.occluders(state[:3]):
                ax.add_patch(Polygon(polygon, color='#45576e', zorder=4))
            joints = geometry.joint_positions(state[:3])
            ax.plot(joints[:, 0], joints[:, 1], 'o', color='#45576e', ms=4, zorder=5)
            values, vectors = np.linalg.eigh(covariance)
            angle = np.degrees(np.arctan2(vectors[1, 1], vectors[0, 1]))
            ax.add_patch(Ellipse(state[-2:], 2 * np.sqrt(5.991 * values[1]),
                                 2 * np.sqrt(5.991 * values[0]), angle=angle,
                                 facecolor='none', edgecolor='#1764ab', lw=1.5))
            ax.plot(*state[-2:], 'o', color='#1764ab', ms=5)
            ax.plot(*config['validation']['hidden_object_truth_m'], '*', color='#d97706', ms=11)
            ax.plot(*geometry.camera_position, 's', color='#15685d', ms=6)
            ax.set(xlim=(-0.65, 1.05), ylim=(-0.4, 1.25), aspect='equal',
                   title=f"{'Rotating' if row else 'Fixed'} camera · predicted step {index}",
                   xlabel='x (m)', ylabel='y (m)')
            ax.grid(alpha=0.15)
    fig.suptitle('Planar reference reconstruction: predicted beliefs after solver repair', fontsize=14)
    fig.supxlabel('Green: visible region  |  Blue: mean and Gaussian 95% contour  |  Orange: evaluator-only target\n'
                  'No commands applied in these saved-belief optimizer replays.', fontsize=10)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    fig.savefig(output.with_suffix('.pdf'))
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    render(args.replay, args.output)


if __name__ == '__main__':
    main()
