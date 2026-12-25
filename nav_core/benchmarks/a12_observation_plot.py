"""Replot saved A1.2 slices without PDE solves or changes to the frozen runner."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon
import numpy as np

from benchmarks.a1_gallery import vertices
from benchmarks import a1_plot_style as style
from benchmarks.a12_observation import OUT, SELECTED
from benchmarks.a_theory_validation import sha, write_json
from nav_core.robots import load_profile


def plot(out, name):
    result = json.loads((out / (name + '_trace.json')).read_text())
    scans = [r for r in result['events'] if r['action'] == 'scan']
    rows = [scans[0], scans[len(scans)//2], scans[-1]]
    states = np.array(result['grid']['states'])
    points = np.concatenate([vertices(b['center'], *b['half'], b['yaw'])
                             for b in result['case']['boxes']] + [states[:, :2]])
    lo, hi = points.min(0) - .2, points.max(0) + .2
    with np.load(out / (name + '_slices.npz')) as z:
        xx, yy = np.meshgrid(z['x'], z['y'], indexing='ij')
        fig, axs = plt.subplots(2, 3, figsize=(14, 9.5))
        for col, row in enumerate(rows):
            i = row['event']
            for rr, field in enumerate([z[f'ell_{i}'], z[f'W_{i}']]):
                ax = axs[rr, col]
                ax.pcolormesh(xx, yy, field < 0, shading='nearest', vmin=0, vmax=1,
                              cmap=ListedColormap(['white', '#f5d9bb' if rr == 0 else '#efddf1']))
                if field.min() < 0 < field.max():
                    ax.contour(xx, yy, field, [0], colors=[style.DETECTED if rr == 0 else style.METHOD], linewidths=1.4)
                ref = z[f'J_{i}']
                if rr and ref.min() < 0 < ref.max():
                    ax.contour(xx, yy, ref, [0], colors=[style.REFERENCE], linestyles='--', linewidths=.9)
                for box in result['case']['boxes']:
                    ax.add_patch(Polygon(vertices(box['center'], *box['half'], box['yaw']), color=style.PHYSICAL, zorder=3))
                positions = np.array([r['state_physical'][:2] for r in result['events'][:i+1]])
                ax.plot(*positions.T, 'o-', color=style.ROBOT, ms=4, zorder=5)
                x, y, theta = row['state_physical'][:3]
                length = .07 * max(hi-lo)
                ax.annotate('', xy=(x+length*np.cos(theta), y+length*np.sin(theta)), xytext=(x,y),
                            arrowprops=dict(arrowstyle='->', color=style.ROBOT, lw=1.5), zorder=6)
                title = 'Observed obstacle region: ell < 0' if rr == 0 else 'Updated BRT: W < 0; matched reference'
                ax.set_title(f'{title}\nt={row["time_s"]:.1f}s | map v{row["map_version"]} / ell v{row["ell_version"]}', fontsize=11)
                ax.set(aspect='equal', xlabel='world x (m)', ylabel='world y (m)',
                       xlim=(max(xx.min(),lo[0]),min(xx.max(),hi[0])),
                       ylim=(max(yy.min(),lo[1]),min(yy.max(),hi[1])))
                ax.tick_params(labelsize=9)
        label = name.replace('qbot_forward', 'forward-only QBot').replace('burger', 'Burger').replace('_', ' ')
        fig.suptitle(label + ' | A1.2 successive observations', fontsize=16, y=.97)
        axes = result['grid']['fixed_contract']
        theta = min(axes['theta'], key=lambda t: abs(np.angle(np.exp(1j*(t-states[0,2])))))
        slice_label = f'BRT slice: theta={theta:.3f} rad (nearest grid node to robot heading).'
        if states.shape[1] == 4:
            units = load_profile(result['case']['robot']).units
            speed = min(axes['speeds'], key=lambda v: abs(v-units.speed_to_model(states[0,3])))
            slice_label += f' Slice speed={units.speed_to_phys(speed):.3f} m/s; actual robot speed={states[0,3]:.3f} m/s.'
        fig.text(.5, .025, 'Orange: observed cells + footprint. Purple: updated BRT. Teal dashed: SAME-ell numerical reference.\n'
                 'Gray: physical obstacles. Red dots/arrow: prescribed robot path/heading. World-coordinate detail view.\n'
                 + slice_label + '\nFull-state and interpolated robot-query checks are in the JSON; this is not a physical BRT comparison.',
                 ha='center', fontsize=9)
        fig.subplots_adjust(left=.06, right=.98, bottom=.16, top=.90, hspace=.35, wspace=.25)
        path = out / (name + '_sequence.png')
        fig.savefig(path, dpi=165)
        plt.close(fig)
    return dict(case=name, trace_sha256=sha(out/(name+'_trace.json')),
                slices_sha256=sha(out/(name+'_slices.npz')), png_sha256=sha(path))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=OUT)
    args = ap.parse_args()
    records = [plot(args.out, n) for n in SELECTED
               if (args.out/(n+'_trace.json')).exists()
               and json.loads((args.out/(n+'_trace.json')).read_text())['complete']]
    write_json(args.out/'figures.json', dict(plot_source_sha256=sha(__file__), cases=records))
