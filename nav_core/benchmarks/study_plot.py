"""Plot two paired Burger trajectories on the ground-truth map after evaluation."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon
import numpy as np

from experiments.filter_batch import worlds
from nav_core.robots import load_profile


def draw_map(ax, world):
    for box in world.boxes:
        c, s = np.cos(box.yaw), np.sin(box.yaw)
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * box.half
        ax.add_patch(Polygon(corners @ np.array([[c, s], [-s, c]]) + box.center,
                             facecolor='#485768', edgecolor='none'))
    ax.set(xlim=(-1.06, 1.06), ylim=(-1.06, 1.06), aspect='equal', xticks=[], yticks=[])
    ax.set_facecolor('#f4f6f8')


def plot(folder, out):
    profile = load_profile('burger')
    world = worlds(profile)['hj']['w']
    cases = json.loads((folder/'scenarios.json').read_text())['cases']
    with (folder/'episodes.csv').open() as f:
        results = {(r['id'], r['method']): r for r in csv.DictReader(f)}
    ink, muted = '#142b41', '#52677b'
    colors = {'M4': '#b65521', 'M5': '#006c88'}
    labels = {'M4': 'M4   Primitives only', 'M5': 'M5   With repair'}
    fig = plt.figure(figsize=(11, 7.7), facecolor='white')
    fig.text(.06, .94, 'Burger    /    When corner repair changes the outcome',
             fontsize=19, weight='bold', color=ink)
    fig.text(.06, .893, 'Same start, goal and seeds within each pair. The robot sees only its accumulated LiDAR map.',
             fontsize=11, color=muted)
    for j, index in enumerate((9, 2)):
        case = cases[index]
        key = case['id']
        if case['world'] != 'hj' or key != f'burger_test_{index:03d}':
            raise ValueError('expected the frozen Burger test manifest')
        x = .06 + .46*j
        ax = fig.add_axes([x, .22, .42, .60])
        ax.spines[:].set_visible(False)
        draw_map(ax, world)
        ax.set_title(f"Case {index:03d}    /    " + ' → '.join(results[key, m]['status'].capitalize()
                                                             for m in colors),
                     loc='left', pad=11, color=ink, fontsize=13, fontweight='bold')
        start, goal = case['start'][:2], case['goal']
        ax.add_patch(Circle(goal, .1, color='#158359', alpha=.14))
        ax.scatter(*goal, marker='*', color='#16835c', s=150, edgecolor='white', zorder=6)
        ax.scatter(*start, marker='o', color=ink, s=63, edgecolor='white', zorder=6)
        for i, m in enumerate(('M4', 'M5')):
            row = results[key, m]
            trace = json.loads((folder/'trajectories'/f'{key}_{m}.json').read_text())
            xy = np.array(trace['trajectory'])[:, :2]
            ax.plot(*xy.T, color=colors[m], ls='--' if m=='M4' else '-', lw=2.5 if m=='M4' else 2,
                    zorder=4 if m=='M4' else 3)
            if row['status']=='collision':
                ax.add_patch(Circle(xy[-1], profile.footprint_radius, facecolor=colors[m]+'20',
                                    edgecolor=colors[m], lw=1.8, zorder=5))
                ax.scatter(*xy[-1], marker='x', color=colors[m], s=60, linewidth=2.4, zorder=7)
            ax.text(.005, -.062-.052*i, f"{m}   {row['status'].capitalize()} at {float(row['time_s']):.3f} s",
                    transform=ax.transAxes, color=colors[m], fontsize=10.5, fontweight='bold')
        ax.plot([.41, .91], [-.92, -.92], lw=2, color=ink)
        ax.text(.66, -.88, '0.5 m', ha='center', color=ink, fontsize=9)
    handles = [Line2D([], [], color=colors[m], ls='--' if m=='M4' else '-', lw=2.5, label=labels[m])
               for m in colors]
    for symbol, color, title in [('o', ink, 'Start'), ('*', '#16835c', 'Goal'), ('x', ink, 'Collision center')]:
        handles.append(Line2D([], [], color=color, marker=symbol, ls='none', ms=9, label=title))
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .059), frameon=False, ncol=5, fontsize=10)
    fig.text(.5, .034, 'Outlined circles show the robot footprint at first sampled contact. These two cases illustrate opposite transitions.',
             ha='center', color=muted, fontsize=9.6)
    fig.savefig(out, dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    plot(args.folder, args.out)
