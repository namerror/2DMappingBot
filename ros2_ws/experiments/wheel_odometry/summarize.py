#!/usr/bin/env python3
"""Combine trial results and plot representative 256-count runs."""
import argparse
import csv
import gzip
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


SURFACES = {
    'stock': 'Stock floor',
    'mu_0.10': 'Floor μ = 0.10',
    'mu_0.01': 'Floor μ = 0.01',
}


def combine(results, output):
    metrics = []
    with gzip.open(output / 'aligned_poses.csv.gz', 'wt', newline='') as stream:
        writer = csv.writer(stream)
        for metric_file in sorted(results.glob('*/*/*/*/metrics.json')):
            directory = metric_file.parent
            surface, counts, scenario, trial = directory.relative_to(results).parts
            key = dict(surface=surface, counts=int(counts), scenario=scenario, trial=int(trial))
            with gzip.open(directory / 'poses.csv.gz', 'rt', newline='') as samples:
                reader = csv.reader(samples)
                header = next(reader)
                if not metrics:
                    writer.writerow([*key, *header])
                writer.writerows([*key.values(), *row] for row in reader)
            metrics.append({**key, **json.loads(metric_file.read_text())})
    if not metrics:
        raise ValueError(f'No completed trials under {results}')
    (output / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')


def read_trace(results, surface, scenario):
    return np.loadtxt(results / surface / '256' / scenario / '1' / 'poses.csv.gz',
                      delimiter=',', skiprows=1).T


def plot(results, output):
    fig, axes = plt.subplots(3, 3, figsize=(12, 9), layout='constrained')
    fig.suptitle('Mapping Bot wheel odometry in Gazebo', fontsize=18, fontweight='bold')
    truth_style = dict(color='#176391', linewidth=2.2, label='Gazebo ground truth')
    odom_style = dict(color='#a84719', linewidth=1.8, linestyle='--', label='/odom · 256 counts/rev')
    square_traces = {surface: read_trace(results, surface, 'square') for surface in SURFACES}
    square_x = np.concatenate([trace[[1, 4]].ravel() for trace in square_traces.values()])
    square_y = np.concatenate([trace[[2, 5]].ravel() for trace in square_traces.values()])
    x_limits = (square_x.min() - 0.025, square_x.max() + 0.025)
    y_limits = (square_y.min() - 0.025, square_y.max() + 0.025)
    for row, (surface, label) in enumerate(SURFACES.items()):
        straight, pivot, square = axes[row]
        t, ox, _, _, gx, _, _ = read_trace(results, surface, 'straight')
        straight.plot(t, gx, **truth_style)
        straight.plot(t, ox, **odom_style)
        straight.set(ylabel=f'{label}\nForward x (m)', xlim=(-0.25, 9), ylim=(-0.02, 1.04))
        t, _, _, oyaw, _, _, gyaw = read_trace(results, surface, 'pivot')
        pivot.plot(t, np.rad2deg(gyaw), **truth_style)
        pivot.plot(t, np.rad2deg(oyaw), **odom_style)
        pivot.set(ylabel='Accumulated yaw (°)', xlim=(-0.25, 10), ylim=(-10, 430))
        _, ox, oy, _, gx, gy, _ = square_traces[surface]
        square.plot(gx, gy, **truth_style)
        square.plot(ox, oy, **odom_style)
        square.scatter([gx[-1], ox[-1]], [gy[-1], oy[-1]], s=22,
                       c=[truth_style['color'], odom_style['color']], zorder=3)
        square.set(xlabel='x (m)', ylabel='y (m)', aspect='equal',
                   xlim=x_limits, ylim=y_limits)
        for axis in axes[row]:
            axis.spines[['top', 'right']].set_visible(False)
            axis.grid(alpha=0.2)
    for axis, title in zip(axes[0], ('Straight drive', 'Full pivot', 'Square loop')):
        axis.set_title(title, fontsize=13, fontweight='bold')
    for axis in axes[-1, :2]:
        axis.set_xlabel('Simulation time (s)')
    axes[0, 0].legend(loc='upper left', fontsize=9, frameon=False)
    fig.savefig(output / 'comparison.png', dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    combine(args.results, args.output)
    plot(args.results, args.output)


if __name__ == '__main__':
    main()
