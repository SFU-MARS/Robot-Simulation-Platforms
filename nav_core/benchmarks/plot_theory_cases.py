"""World-coordinate examples for the existing theory-first A1 report.

Read saved full-state arrays, verify the rerun against archived scalar metrics,
then extract a nearest-grid heading/speed slice. Never relabel a represented-
rectangle reference as physical-obstacle ground truth or an exported V0 query.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon
import numpy as np

from benchmarks import a1_plot_style as style
from benchmarks.a_scenarios import load_profile
from benchmarks.a_theory_validation import comparison, digest_array, write_json
from nav_core.sim.world import Box, World


def vertices(center, hl, hw, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.asarray(center) + np.array([[-hl, -hw], [hl, -hw], [hl, hw], [-hl, hw]]) @ np.array([[c, s], [-s, c]])


def render(folder, archive, case_id):
    record = json.loads((folder / (case_id + '.json')).read_text())
    old = json.loads((archive / (case_id + '.json')).read_text())
    assert record['case'] == old['case'] and record['grid'] == old['grid']
    assert record['initializer']['ell_sha256'] == old['initializer']['ell_sha256']
    assert record['initializer']['U_sha256'] == old['initializer']['U_sha256']
    with np.load(folder / (case_id + '.npz')) as data:
        assert digest_array(data['ell']) == old['initializer']['ell_sha256']
        assert digest_array(data['U']) == old['initializer']['U_sha256']
        # Numerical rerun verification; wall times legitimately differ.
        mask = np.ones(data['joint'].shape, bool)
        for key, field in [('union_vs_joint', 'union'), ('active_vs_joint', 'active')]:
            metrics = comparison(data[field], data['joint'], mask)
            for name in ['max_abs', 'miss', 'extra']:
                np.testing.assert_allclose(metrics[name], old['levels'][-1][key][name], rtol=0, atol=1e-12)
        case, grid = record['case'], record['grid']
        profile = load_profile(case['robot'])
        scale = grid['physical_length_per_model']
        nx, ny, nv, nt = grid['shape']
        theta = grid['lo'][-1] + np.arange(nt) * grid['dx'][-1]
        start = np.asarray(case['start'])
        kt = int(np.argmin(abs(np.angle(np.exp(1j * (theta - start[2]))))))
        v_scale = profile.units.length / profile.units.time
        speed = start[3] if nv > 1 else profile.model.v
        velocities = np.asarray(grid['speeds']) * v_scale
        kv = int(np.argmin(abs(velocities - speed)))
        slices = {key: data[key][:, :, kv, kt].copy() for key in ['ell', 'U', 'joint', 'union', 'active']}
    x = (grid['lo'][0] + np.arange(nx) * grid['dx'][0]) * scale
    y = (grid['lo'][1] + np.arange(ny) * grid['dx'][1]) * scale
    xx, yy = np.meshgrid(x, y, indexing='ij')
    box_vertices = [vertices(b['center'], *b['half'], b['yaw']) for b in case['boxes']]
    rect_vertices = [vertices(np.asarray(r['center']) * scale, r['half_length'] * scale,
                              r['half_width'] * scale, r['beta']) for r in record['rectangles']]
    faces = np.asarray(case['faces'])
    negative = np.logical_or.reduce([slices[key] < 0 for key in ['U', 'joint', 'union', 'active']])
    points = np.vstack(box_vertices + rect_vertices + [faces[:, :2].reshape(-1, 2), start[None, :2]])
    if negative.any():
        points = np.vstack([points, np.column_stack([xx[negative], yy[negative]])])
    radius = profile.footprint_radius
    lo, hi = points.min(0) - 1.2 * radius, points.max(0) + 1.2 * radius
    mid = (lo + hi) / 2
    span = max(hi - lo)
    bounds = (mid - span / 2, mid + span / 2)
    # Dense physical C-space outline is only a geometry annotation, not the PDE terminal.
    gx = np.linspace(bounds[0][0], bounds[1][0], 401)
    gy = np.linspace(bounds[0][1], bounds[1][1], 401)
    gxx, gyy = np.meshgrid(gx, gy)
    world = World([Box(**b) for b in case['boxes']])
    distance = (world.distance(np.column_stack([gxx.ravel(), gyy.ravel()])) - radius).reshape(gxx.shape)
    robot = 'Burger' if case['robot'] == 'burger' else 'Forward-only QBot'
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 11.4))
    fig.subplots_adjust(left=.07, right=.97, top=.87, bottom=.18, hspace=.26, wspace=.13)
    fig.suptitle(f"{robot} {case_id.rsplit('_', 1)[-1]} | {case['world']} | Theory-first A1", fontsize=17, y=.98)
    fig.text(.5, .945, f"Initial state: x={start[0]:.3f} m, y={start[1]:.3f} m, heading={np.rad2deg(start[2]):.1f} deg, speed={speed:.3f} m/s", ha='center', fontsize=10)
    fig.text(.5, .918, f"B-D: nearest native-grid slice, heading={np.rad2deg(theta[kt]):.1f} deg, speed={velocities[kv]:.3f} m/s | tol={record['levels'][-1]['tolerance']:.0e}", ha='center', fontsize=10)
    titles = ['A  Geometry used by the theory test', 'B  Initial U = min(single-face fields)',
              'C  Full-grid update from U', 'D  Active-set update from U']
    stats = {}
    for i, (ax, title) in enumerate(zip(axes.flat, titles)):
        ax.set_title(title, loc='left', fontsize=11, weight='bold')
        ax.set(xlim=(bounds[0][0], bounds[1][0]), ylim=(bounds[0][1], bounds[1][1]),
               xlabel='World x (m)', ylabel='World y (m)', aspect='equal')
        ax.grid(alpha=.15)
        if i:
            key = ['U', 'union', 'active'][i - 1]
            vals, ref = slices[key], slices['joint']
            sets = (ref < 0).astype(int) + 2 * (vals < 0).astype(int)
            ax.pcolormesh(x, y, sets.T, cmap=ListedColormap(style.FILLS), vmin=0, vmax=3,
                          shading='nearest', rasterized=True, zorder=0)
            for arr, color, ls, lw in [(vals, style.METHOD, '-', 2.3), (ref, style.REFERENCE, '--', 1.5)]:
                if arr.min() < 0 < arr.max():
                    ax.contour(x, y, arr.T, levels=[0], colors=[color], linestyles=ls, linewidths=lw, zorder=5)
            miss = int(np.sum((vals >= 0) & (ref < 0)))
            extra = int(np.sum((vals < 0) & (ref >= 0)))
            diff = float(np.max(abs(vals - ref)))
            stats[key] = dict(slice_miss=miss, slice_extra=extra, slice_max_abs=diff)
            ax.text(.02, .98, f'Slice miss / extra: {miss} / {extra}\nMax value difference: {diff:.2e}',
                    transform=ax.transAxes, va='top', fontsize=9,
                    bbox=dict(facecolor='white', edgecolor='none', alpha=.9), zorder=10)
        for pts in box_vertices:
            ax.add_patch(Polygon(pts, facecolor=style.PHYSICAL, edgecolor=style.PHYSICAL,
                                 alpha=.85 if not i else .25, lw=.8, zorder=2))
        if not i:
            for pts in rect_vertices:
                ax.add_patch(Polygon(pts, facecolor=style.METHOD, edgecolor=style.METHOD, alpha=.22, lw=1.5, zorder=3))
            ax.contour(gx, gy, distance, levels=[0], colors=[style.CSPACE], linewidths=1.4, zorder=4)
            ax.add_patch(Circle(start[:2], radius, fill=False, edgecolor=style.ROBOT, lw=1.5, zorder=6))
            head = start[:2] + radius * 1.7 * np.array([np.cos(start[2]), np.sin(start[2])])
            ax.annotate('', xy=head, xytext=start[:2], arrowprops=dict(arrowstyle='-|>', color=style.ROBOT), zorder=7)
        for a, b, _ in faces:
            ax.plot(*np.array([a, b]).T, color=style.DETECTED, lw=2.1, zorder=6)
        ax.plot(*start[:2], 'o', color=style.ROBOT, ms=4, zorder=7)
    handles = [Patch(facecolor=style.PHYSICAL, label='Physical obstacles (context)'),
               Line2D([], [], color=style.CSPACE, label='Physical C-space boundary (A only)'),
               Line2D([], [], color=style.DETECTED, lw=2, label='Ideal C-space faces (no detection)'),
               Patch(facecolor=style.METHOD, alpha=.22, label='Placed rectangles (A: PDE geometry)'),
               Line2D([], [], color=style.METHOD, lw=2.3, label='Method zero contour (B-D)'),
               Line2D([], [], color=style.REFERENCE, ls='--', label='Joint rectangle reference: zero contour'),
               Patch(facecolor=style.FILLS[1], label='Reference negative only (miss)'),
               Patch(facecolor=style.FILLS[2], label='Method negative only (extra)'),
               Patch(facecolor=style.FILLS[3], label='Both negative'),
               Line2D([], [], color=style.ROBOT, marker='o', ls='', label='Initial robot; A: footprint + heading')]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .035), ncol=3, fontsize=8.5, frameon=False)
    fig.text(.5, .017, 'Reference = numerical joint-terminal solve of the SAME rectangles, NOT physical-obstacle ground truth. No exported V0 interpolation.',
             ha='center', fontsize=9, color=style.INK)
    output = folder / (case_id + '.png')
    fig.savefig(output, dpi=170)
    plt.close(fig)
    return dict(id=case_id, image=output.name, case=case, native_theta_index=kt, native_speed_index=kv,
                slice_heading_rad=float(theta[kt]), slice_speed_m_s=float(velocities[kv]),
                world_bounds=[q.tolist() for q in bounds], slice_statistics=stats,
                archive_metrics_verified=True, reference='Joint rectangle terminal, same operator/grid/boundary, tol=1e-6')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--folder', type=Path, default=Path('benchmarks/results/experiment_a/theory_visualization'))
    ap.add_argument('--archive', type=Path, default=Path('benchmarks/results/experiment_a/theory_validation'))
    ap.add_argument('--cases', nargs='+', default=['burger_A09', 'burger_A15', 'qbot_forward_A04', 'qbot_forward_A15'])
    args = ap.parse_args()
    records = [render(args.folder, args.archive, name) for name in args.cases]
    write_json(args.folder / 'figures.json', dict(date='2026-12-23', figures=records))
    for r in records:
        print(r['id'], r['slice_statistics'])


if __name__ == '__main__':
    main()
