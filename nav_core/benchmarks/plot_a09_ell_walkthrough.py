"""Explain the existing frozen Burger A09 comparison; no PDE recomputation."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator
import numpy as np

from benchmarks import a1_plot_style as s
from benchmarks.a_observed_collision import observed_grid
from benchmarks.a_scenarios import scene, load_profile
from benchmarks.run import worker_inputs
from nav_core.mapping.collision import occupied_cell_level


def main():
    root = Path('benchmarks/results/experiment_a')
    out = root / 'a11_observed_cells'
    old = json.loads((root/'a1_detection_free/burger_A09.json').read_text())
    new = json.loads((out/'burger_A09.json').read_text())
    assert old['initializer']['raw_sha256'] == new['initializer']['raw_sha256']
    assert old['snapshot']['map_state_sha256'] == new['snapshot']['map_state_sha256']
    a = np.load(root/'a1_detection_free/burger_A09.npz')
    b = np.load(out/'burger_A09.npz')
    scale = new['grid']['physical_length_per_model']
    index = (44, 44)
    point = np.array([a['x'][index[0]], a['y'][index[1]]])*scale
    xs = np.linspace(point[0]-.085, point[0]+.115, 601)
    ys = np.linspace(point[1]-.075, point[1]+.125, 601)
    xx, yy = np.meshgrid(xs, ys, indexing='ij')
    xy = np.stack((xx, yy), axis=-1)
    frames = old['rectangles']
    _, _, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    sa = np.sqrt(v0.alpha)
    # Endpoint extensions can change rectangle aspect ratios; use the asset alpha.
    ell_old = np.full(xx.shape, np.inf)
    for q in frames:
        delta = xy/scale - np.array(q['center'])
        c, sn = np.cos(q['beta']), np.sin(q['beta'])
        u = delta[..., 0]*c + delta[..., 1]*sn
        v = -delta[..., 0]*sn + delta[..., 1]*c
        ell_old = np.minimum(ell_old, np.maximum(abs(u)-q['half_length'], sa*(abs(v)-q['half_width'])))
    grid = observed_grid(new, np.load(out/'burger_A09_scan.npz'))
    radius = new['snapshot']['footprint_radius_m']
    ell_new = occupied_cell_level(grid, xy, radius)/scale
    physical = scene(new['case'])['w'].distance(xy.reshape(-1, 2)).reshape(xx.shape)-radius
    physical_p = float(scene(new['case'])['w'].distance(point)[0]-radius)
    heading = float(b['theta'][b['start_indices'][1]])
    fig, axes = plt.subplots(2, 2, figsize=(11, 11))
    fig.subplots_adjust(left=.09, right=.98, top=.85, bottom=.28, hspace=.35, wspace=.25)
    for col, (z, ell, name) in enumerate([(a, ell_old, 'Before: rectangles define ell'), (b, ell_new, 'After: occupied cells + footprint')]):
        top, bottom = axes[:, col]
        top.contourf(xx, yy, ell, levels=[float(ell.min())-1, 0], colors=['#f5d9bb'])
        top.contour(xx, yy, ell, [0], colors=[s.DETECTED], linewidths=1.7, linestyles=':')
        for f in new['snapshot']['detected_faces']:
            top.plot(*np.array([f['a'], f['b']]).T, color=s.DETECTED, linewidth=2.3)
        gx, gy = z['x']*scale, z['y']*scale
        bottom.contourf(gx, gy, z['W_start'].T, levels=[float(z['W_start'].min())-1, 0], colors=['#dbc4e5'])
        bottom.contour(gx, gy, z['W_start'].T, [0], colors=[s.METHOD], linewidths=1.8)
        bottom.contour(xx, yy, ell, [0], colors=[s.DETECTED], linestyles=':', linewidths=1.2)
        top.set_title(name, loc='left', fontsize=12, weight='bold', color=s.INK)
        bottom.set_title('Complete update with this ell', loc='left', fontsize=12, weight='bold', color=s.INK)
        for ax in [top, bottom]:
            ax.contour(xx, yy, physical, [0], colors=[s.CSPACE], linewidths=1.5)
            ax.plot(*point, 'o', color=s.ROBOT, markeredgecolor='white', markersize=8, zorder=8)
            ax.annotate('P', point, xytext=(8, -14), textcoords='offset points', color=s.ROBOT, weight='bold', fontsize=12)
            ax.set(xlim=(xs[0], xs[-1]), ylim=(ys[0], ys[-1]), aspect='equal', xlabel='world x (m)', ylabel='world y (m)')
            ax.tick_params(labelsize=9)
            ax.xaxis.set_major_locator(MaxNLocator(5))
            ax.yaxis.set_major_locator(MaxNLocator(5))
        top.text(.03, .96, f'ell(P) = {float(z["ell_start"][index]):+.6f}', transform=top.transAxes, va='top', bbox=dict(facecolor='white', alpha=.9, edgecolor='none'))
        bottom.text(.03, .96, f'W(P) = {float(z["W_start"][index]):+.6f}', transform=bottom.transAxes, va='top', bbox=dict(facecolor='white', alpha=.9, edgecolor='none'))
    fig.suptitle('Burger A09 | Where ell changes the answer', x=.09, ha='left', y=.97, fontsize=20, weight='bold', color=s.INK)
    fig.text(.09, .92, 'Same scan, detected C-space boundaries and raw cached V0 union. Same grid/operator.\nOnly the obstacle function ell and its prescribed boundary change.', fontsize=11)
    fig.text(.09, .145, f'P = ({point[0]:.5f}, {point[1]:.5f}) m; physical clearance = {physical_p*1000:+.2f} mm.\n'
             f'P is already inside the physical C-space obstacle. BRT slice: heading {np.degrees(heading):.1f} deg.\n'
             'ell and W labels use model units; their magnitudes are not directly comparable distances.\n'
             'Blue is physical C-space boundary, NOT a physical BRT reference. All panels use the same extent.', fontsize=10)
    fig.legend(handles=[Line2D([], [], color=s.CSPACE, label='Physical C-space boundary'),
                        Patch(facecolor='#f5d9bb', label='Obstacle region used by PDE: ell <= 0'),
                        Line2D([], [], color=s.DETECTED, label='Solid orange: detected C-space boundary'),
                        Line2D([], [], color=s.DETECTED, ls=':', label='Dotted orange: ell = 0'),
                        Patch(facecolor='#dbc4e5', label='Updated BRT slice: W < 0')],
               loc='lower center', ncol=2, frameon=False, fontsize=10, bbox_to_anchor=(.53,.025))
    fig.savefig(out/'burger_A09_ell_walkthrough.png', dpi=180)
    plt.close(fig)
    report = dict(point_m=point.tolist(), grid_index=list(index), heading_rad=heading,
                  physical_clearance_m=physical_p, same_raw_initializer=True, same_scan=True,
                  before={k:float(a[k][index]) for k in ['ell_start','U_start','W_start']},
                  after={k:float(b[k][index]) for k in ['ell_start','U_start','W_start']},
                  scope='Existing frozen complete solves. Illustration, not a new safety certificate.')
    (out/'burger_A09_ell_walkthrough.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
