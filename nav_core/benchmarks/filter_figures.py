"""Reconstruct an illustrative XY slice and a FIFO timeline from the held-out M5 runs."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm
from matplotlib.patches import Rectangle
import numpy as np

from benchmarks.window_probe import capture

INK, TEAL, ORANGE = '#17334c', '#047d78', '#c25926'
plt.rcParams.update({'text.color': INK, 'axes.labelcolor': INK, 'xtick.color': INK,
                     'ytick.color': INK, 'axes.edgecolor': '#bdcbd2', 'font.size': 10})


def first_window(root):
    """Replay the first LiDAR scan and solve the first submitted Burger 009 window."""
    from fast_brt.corner_numba import grid_min_value
    gate, jobs = capture(root, 'burger', 9, 1)
    p, v0 = gate.profile, gate.v0
    faces, spec, _, win = jobs[0]
    sub = type(faces)(*(getattr(faces, f)[list(spec.faces)] for f in
                        ('center', 'beta', 'length', 'half_len', 'half_wid', 'collapse', 'shift')))
    scale = p.units.length*1000/max(1., np.sqrt(v0.alpha))
    u = grid_min_value(v0, win.grid, sub).reshape(win.grid.shape)*scale
    v = win.value*scale
    x, y, angles = win.grid.axes()
    xy = np.stack(np.meshgrid(x, y, indexing='ij'), axis=-1)
    inside = win.grid.contains(xy.reshape(-1, 2), win.edge).reshape(xy.shape[:2])
    changes = ((u > 0) & (v <= 0) & inside[..., None]).sum(axis=(0, 1))
    k = int(np.argmax(changes))
    return (x*p.units.length, y*p.units.length, u[:, :, k], v[:, :, k],
            float(np.degrees(angles[k])), int(changes[k]), (win.grid.half-win.edge)*p.units.length)


def slice_plot(root, out):
    x, y, u, v, angle, changes, radius = first_window(root)
    fig, axes = plt.subplots(1, 3, figsize=(10.5, 4.55))
    fig.subplots_adjust(left=.07, right=.98, top=.82, bottom=.30, wspace=.18)
    fig.text(.07, .95, f'Burger 009  /  first scan, first window  /  fixed heading = {angle:.0f}° (down-right)',
             fontsize=11, weight='bold')
    div = LinearSegmentedColormap.from_list('margin', ['#bd4925', '#ffe0bd', '#f9f8f3', '#b9dedb', '#026d71'])
    decrease = np.ma.masked_where((np.abs(x-x.mean())[:, None] > radius+1e-10) |
                                   (np.abs(y-y.mean())[None, :] > radius+1e-10), u-v)
    for i, (ax, values, title) in enumerate(zip(axes, (u, v, decrease),
                                               ('A    Primitive min   U', 'B    After local update   V', 'C    Decrease   U − V'))):
        ax.set_title(title, loc='left', fontsize=11, weight='bold', pad=9)
        norm = TwoSlopeNorm(0, -30, 30) if i < 2 else plt.Normalize(0, 30)
        art = ax.pcolormesh(x, y, values.T, shading='nearest', cmap=div if i < 2 else 'YlOrBr', norm=norm)
        ax.contour(x, y, u.T, levels=[0], colors=INK, linestyles='--' if i else '-', linewidths=1.3)
        if i:
            ax.contour(x, y, v.T, levels=[0], colors=INK if i==1 else TEAL, linewidths=1.55)
        ax.add_patch(Rectangle((x.mean()-radius, y.mean()-radius), 2*radius, 2*radius,
                               fill=False, ls=':', lw=1.4, ec=INK))
        ax.set_aspect('equal')
        ax.set_xlabel('x (m)', fontsize=9)
        ax.tick_params(labelsize=8)
        if not i:
            ax.set_ylabel('y (m)')
        else:
            ax.tick_params(labelleft=False)
        if i in (1, 2):
            cax = fig.add_axes([.095 if i==1 else .723, .15, .535 if i==1 else .24, .022])
            bar = fig.colorbar(art, cax=cax, orientation='horizontal', extend='both' if i==1 else 'max')
            bar.ax.tick_params(labelsize=8)
            bar.outline.set_visible(False)
            bar.set_label('Scaled HJ margin (mm), not clearance' if i==1 else 'Margin decrease (mm)', fontsize=8)
    fig.text(.07, .025, 'Dotted box: usable query domain.  B/C dashed: U = 0; solid: V = 0.  No ground-truth BRT is plotted.',
             fontsize=8.4)
    fig.savefig(out, dpi=190, facecolor='white')
    plt.close(fig)
    print('Burger 009, first window, heading (deg), changed usable nodes:',
          round(angle, 2), changes)


def queue_plot(root, out):
    data = json.loads((root/'burger/trajectories/burger_test_000_M5.json').read_text())['repairs'][:4]
    fig, ax = plt.subplots(figsize=(10, 2.8))
    fig.subplots_adjust(left=.12, right=.95, top=.78, bottom=.21)
    for i, r in enumerate(data):
        sub, begin, end = (r[k] for k in ('submit_s', 'begin_s', 'ready_s'))
        ax.barh(i, begin-sub, left=sub, height=.51, color='#dae3ed', label='Queued' if i==1 else None)
        ax.barh(i, end-begin, left=begin, height=.51, color=TEAL, label='Modeled service' if not i else None)
        ax.plot(sub, i, 'o', color=ORANGE, ms=5, label='Submitted' if not i else None)
        ax.text((begin+end)/2, i, f'{1000*(end-begin):.0f} ms', ha='center', va='center',
                color='white', weight='bold', fontsize=9)
        ax.text(end+.019, i, f'{end:.3f} s', va='center', color=INK, fontsize=9)
    ax.set_yticks(range(4), [f'Window {i+1}' for i in range(4)])
    ax.set(xlim=(0, 1.86), ylim=(3.6, -.6), xlabel='FIFO clock (s)')
    ax.set_axisbelow(True)
    ax.grid(axis='x', color='#e3e9ee')
    ax.tick_params(length=0, pad=5, labelsize=9)
    ax.spines[:].set_visible(False)
    ax.legend(loc='lower left', ncol=3, frameon=False, bbox_to_anchor=(0, 1.04))
    fig.savefig(out, dpi=180, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    slice_plot(args.root, args.out/'repair_slice.png')
    queue_plot(args.root, args.out/'repair_fifo.png')
