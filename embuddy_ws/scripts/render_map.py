"""Render an actual saved PCD and optional sensor trajectory for visual inspection."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from embuddy_mapping.registration import load_pcd

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('map_path')
parser.add_argument('--output', default='map_preview.png')
args = parser.parse_args()
path = Path(args.map_path).expanduser()
points = load_pcd(path)
points = points[np.isfinite(points).all(axis=1)]
if len(points) > 100000:
    points = points[::int(np.ceil(len(points) / 100000))]
lo, hi = np.quantile(points, [0.005, 0.995], axis=0)
shown = points[((points >= lo) & (points <= hi)).all(axis=1)]
trajectory_path = path.parent / 'trajectory.csv'
trajectory = np.empty((0, 3))
if trajectory_path.exists():
    with trajectory_path.open() as stream:
        rows = list(csv.DictReader(stream))
    if rows:
        trajectory = np.array([[float(row[key]) for key in ['x', 'y', 'z']] for row in rows])
figure, axes = plt.subplots(1, 2, figsize=(12, 5.5), constrained_layout=True)
for ax, dimensions, name in zip(axes, [(0, 1), (0, 2)], ['Top view', 'Side view']):
    a, b = dimensions
    plot = ax.scatter(shown[:, a], shown[:, b], c=shown[:, 2], s=1, cmap='viridis', rasterized=True)
    if len(trajectory):
        ax.plot(trajectory[:, a], trajectory[:, b], color='#da7629', linewidth=1.4, label='Odin IMU path')
        ax.scatter(*trajectory[0, [a, b]], marker='x', s=45, color='#cf4a29')
        ax.legend(loc='best', fontsize=8)
    ax.set(title=name, xlabel='XYZ'[a] + ' (m)', ylabel='XYZ'[b] + ' (m)')
    ax.set_aspect('equal', adjustable='box')
    ax.grid(alpha=0.2)
figure.colorbar(plot, ax=axes, label='Z (m)', shrink=0.75)
figure.suptitle('Odin2 captured point cloud | ' + path.parent.name, fontsize=13)
figure.savefig(args.output, dpi=160)
print(str(Path(args.output).resolve()))
