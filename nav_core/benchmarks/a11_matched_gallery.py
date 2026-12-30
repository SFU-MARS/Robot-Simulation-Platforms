"""Render matched A1.1 BRT overlays and two additional frozen Burger scans.

Run from nav_core. The original Mac records and Linux A11 arrays are read-only.
Only the extra approach snapshots require a new solve.
"""
import argparse
import json
from copy import deepcopy
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon, Rectangle
import numpy as np

from benchmarks import a1_plot_style as style, a12_observation as obs
from benchmarks.a12_frozen import domain
from benchmarks.a12_warm_update import clamp
from benchmarks.a_theory_validation import digest_array, sha, write_json
from benchmarks.plot_theory_cases import vertices
from nav_core.sim.world import World

HISTORY = obs.BASE.parent / 'a11_observed_cells_full'
APPROACH = ('burger_A12', 'burger_A16')


def scan(case, p, state):
    """One fresh A1.1 scan, with no accumulation from earlier poses."""
    spec = obs.scene(case)
    grid = obs.OccupancyGrid(*spec['grid'], p.map.resolution)
    pose = p.sensor_pose(state)
    angles = np.arange(p.sensor.n_rays) * p.sensor.fov / p.sensor.n_rays
    distances = spec['w'].raycast(pose[:2], angles + pose[2], p.sensor.range)
    grid.integrate_scan(pose, angles, distances, p.sensor.range, p.sensor.range_min)
    return grid, pose, angles, distances


def target(g, grid, p):
    xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), axis=-1) * p.units.length
    return obs.occupied_cell_level(grid, xy, p.footprint_radius) / p.units.length


def approach(r, p, g):
    """Use the first scan hitting a scene box. Room walls do not trigger it."""
    case = r['case']
    world = obs.scene(case)['w']
    # scene() appends room walls after the interior boxes. This evaluator labels
    # returns for snapshot selection only. Detection receives the real scan.
    interior = World(world.boxes[:len(case['boxes'])])
    state0 = np.asarray(case['start'])
    u = np.zeros(p.model.n_control)
    for tick in range(101):
        t = tick / 10
        state = p.model.step(state0, u, t)
        grid, pose, angles, distances = scan(case, p, state)
        direct = interior.raycast(pose[:2], angles + pose[2], p.sensor.range)
        hits = int(np.count_nonzero(np.isfinite(direct) & (direct == distances)))
        if hits:
            break
    else:
        raise RuntimeError('No interior hit on this approach')
    plane = target(g, grid, p)
    assert (plane[1:-1, 1:-1] <= 0).any()
    _, _, v0 = obs.worker_inputs(p.name, p.sensor.range)
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    kind, kw = obs.options(cfg, p.name, 'M4')
    gate = obs.make_filter(p, kind, v0, **kw)
    try:
        faces = gate.scene(state, grid).faces
        assert len(faces) == gate._n_obstacle_faces > 0
        edges = [np.array([edge.a, edge.b]) for edge in gate.obstacles.faces]
        rects = [vertices(c * p.units.length, l * p.units.length, w * p.units.length, a)
                 for c, l, w, a in faces.rectangles()]
        m = r['grid']
        par = v0.dynamics_params
        op = obs.MonotoneReference(tuple(m['shape']), *g.dx[:2], g.axes()[-1],
                                    np.array(m['speeds']), par['wMax'], par.get('aMax', 0.), m['cfl'])
        assert op.dt == m['dt']
        ell = np.broadcast_to(plane[:, :, None, None], op.shape).copy()
        raw = obs.grid_min_value(v0, g, faces).reshape(op.shape)
    finally:
        gate.close()
    results, info = obs.solve(raw, ell, op, r['id'], tick)
    assert info['passed'], info
    W, J, _ = results
    details = dict(time_s=t, previous_no_hit_s=(tick - 1) / 10, hits=hits, pose=pose.tolist(),
                   state=state.tolist(), edges_m=[e.tolist() for e in edges],
                   rectangles_m=[rect.tolist() for rect in rects], raw_hash=digest_array(raw),
                   solver_checks=info['checks'], max_sweeps=info['max_sweeps'],
                   min_sweeps=info['min']['sweeps'], bracket=info['reference_bracket'],
                   residual=info['min']['residual_F'])
    return grid, state, edges, rects, ell, clamp(raw, ell), W, J, details


def initial(r, p, g, run):
    """Recover the exact native fields linked to a verified CPU audit."""
    key = 'A11_' + r['id']
    root = run / 'frozen'
    meta = json.loads((root / (key + '.json')).read_text())
    audit = json.loads((run / 'check_frozen' / (key + '.json')).read_text())
    assert meta['case'] == r['id'] and meta['source_sha'] == sha(HISTORY / (r['id'] + '.json'))
    assert audit['info'] == meta and audit['cert']['certified']
    for arm in ['M0', 'M2', 'lower']:
        a = audit['stats'][arm]
        assert a['full'] <= obs.SETTINGS['residual'] and a['max_abs'] <= obs.SETTINGS['bracket']
    state = np.array(r['case']['start'])
    grid, pose, _, _ = scan(r['case'], p, state)
    snap = r['snapshot']
    assert digest_array(grid.state()) == snap['map_state_sha256']
    assert meta['history']['map'] and meta['history']['ell']
    edges = [np.array([f['a'], f['b']]) for f in snap['detected_faces']]
    unit = p.units.length
    rects = [vertices(np.array(b['center']) * unit, b['half_length'] * unit,
                      b['half_width'] * unit, b['beta']) for b in r['rectangles']]
    with np.load(root / (key + '.npz')) as z:
        fields = {k: z[k] for k in ('M0', 'M1', 'M2', 'ell')}
    for k, a in fields.items():
        assert digest_array(a) == meta['hashes'][k] and np.isfinite(a).all()
    ell = fields['ell']
    assert meta['hashes']['ell'] == r['initializer']['ell_sha256']
    np.testing.assert_array_equal(ell, np.broadcast_to(target(g, grid, p)[:, :, None, None], ell.shape))
    U = clamp(fields['M1'], ell)
    assert digest_array(U) == meta['seed']
    details = dict(time_s=0., state=state.tolist(), pose=pose.tolist(), source_sha=meta['source_sha'],
                   seed_matches_history=meta['seed'] == r['initializer']['U_sha256'],
                   bracket=audit['stats']['lower']['max_abs'], residual=audit['stats']['M2']['full'])
    return grid, state, edges, rects, ell, U, fields['M2'], fields['M0'], details


def compare(field, J):
    ref = J[1:-1, 1:-1]
    value = field[1:-1, 1:-1]
    return dict(miss=int(((value >= 0) & (ref < 0)).sum()),
                extra=int(((value < 0) & (ref >= 0)).sum()),
                max_abs=float(np.max(np.abs(value - ref))))


def plot(path, r, profile, g, grid, state, edges, rects, planes, info):
    case = r['case']
    unit = profile.units.length
    radius = profile.footprint_radius
    x, y = (axis * unit for axis in g.axes()[:2])
    xlim, ylim = (x[1], x[-2]), (y[1], y[-2])
    room = case['room_half']
    world = obs.scene(case)['w']
    ell, U, W, J = planes
    fig, axs = plt.subplots(2, 2, figsize=(13.5, 12.7))
    fig.subplots_adjust(left=.06, right=.97, top=.854, bottom=.182, hspace=.31, wspace=.11)
    label = 'Burger' if profile.name == 'burger' else 'Forward-only QBot'
    extra = info['time_s'] > 0
    subtitle = ('First return from an interior obstacle' if extra else 'Frozen initial scan')
    fig.suptitle(f"{label} {r['id'][-3:]}   |   {subtitle} at {info['time_s']:.1f} s",
                 x=.063, ha='left', y=.979, weight='bold', color=style.INK, fontsize=17)
    fig.text(.063, .94, f"LiDAR range {profile.sensor.range:.2f} m    /    {info['cells']} occupied cells"
             f"    /    {len(edges)} detected faces in the map    /    {info['target_xy']:,} interior target nodes (x, y)",
             color=style.INK, fontsize=11)
    fig.text(.063, .914, f"Slice at {info['heading_deg']:.1f}° and {info['speed_m_s']:.3f} m/s"
             f"    /    Full-state miss, extra      C   {info['U']['miss']:,}, {info['U']['extra']:,}"
             f"       D   {info['W']['miss']:,}, {info['W']['extra']:,}"
             f"    /    max |W − Jₕ| = {info['W']['max_abs']:.2e}", fontsize=10.5)
    if not info['target_xy']:
        status = 'Empty observed target in this window. The initial scan sees room walls only. There is no BRT zero contour here.'
    elif extra:
        status = f"LiDAR returns from interior obstacles: {info['hits']}. This separate single-scan test uses the original fixed domain."
    else:
        status = 'A shows the full room. The dashed box marks the shared detail view in B–D. Each slice uses the nearest grid heading and speed.'
    fig.text(.063, .888, status, color=style.METHOD if not info['target_xy'] else style.INK, fontsize=10.5)

    def setup(ax, title, overview=False):
        ax.set_title(title, loc='left', weight='bold', color=style.INK, fontsize=12, pad=8)
        extent = max(room, *np.abs(xlim), *np.abs(ylim)) + .08
        limits = (-extent, extent)
        ax.set(xlim=limits if overview else xlim, ylim=limits if overview else ylim,
               aspect='equal', xlabel='world x (m)', ylabel='world y (m)')
        ax.tick_params(labelsize=9)
        for spine in ax.spines.values():
            spine.set_color(style.SPINE)

    def physical(ax):
        for b in world.boxes:
            ax.add_patch(Polygon(vertices(b.center, *b.half, b.yaw), fc=style.PHYSICAL, lw=0))

    def contour(ax, field, color, ls='-', lw=1.6):
        if field.min() < 0 < field.max():
            ax.contour(x, y, field.T, [0], colors=[color], linestyles=ls, linewidths=lw)

    ax = axs[0, 0]
    setup(ax, 'A   LiDAR scan and detected rectangle placement', True)
    ax.add_patch(Circle(info['pose'][:2], profile.sensor.range, fc='#eaf5f8', ec=style.CSPACE, ls=':'))
    physical(ax)
    for rect in rects:
        ax.add_patch(Polygon(rect, fc=style.DETECTED, ec=style.DETECTED, alpha=.32))
    for edge in edges:
        ax.plot(*edge.T, color=style.DETECTED, lw=2)
    ax.add_patch(Rectangle((xlim[0], ylim[0]), np.ptp(xlim), np.ptp(ylim), fill=False,
                           ec=style.INK, ls='--', lw=1.3, zorder=5))
    ax.add_patch(Circle(state[:2], radius, fill=False, ec=style.ROBOT, lw=1.6))
    ax.annotate('', xy=state[:2]+1.65*radius*np.array([np.cos(state[2]), np.sin(state[2])]),
                xytext=state[:2], arrowprops=dict(arrowstyle='-|>', color=style.ROBOT, lw=1.7))
    ax = axs[0, 1]
    setup(ax, 'B   Occupied cells and footprint-expanded target')
    physical(ax)
    ax.contourf(x, y, ell.T, [-np.inf, 0], colors=['#f5d9bb'], alpha=.67)
    contour(ax, ell, style.DETECTED, ':')
    for i, j in np.argwhere(grid.state() == obs.OCCUPIED):
        ax.add_patch(Rectangle(grid.origin + np.array([j, i])*grid.res, grid.res, grid.res,
                               fc='#ac510f', ec='none', zorder=3))
    xy = np.stack(np.meshgrid(x, y, indexing='ij'), axis=-1)
    clearance = world.distance(xy.reshape(-1, 2)).reshape(ell.shape) - radius
    contour(ax, clearance, style.CSPACE)
    for ax, field, title in zip(axs[1], (U, W), ('C   Capped primitive union vs. joint BRT',
                                                  'D   Complete max/min update vs. joint BRT')):
        setup(ax, title)
        classes = (J < 0).astype(int) + 2*(field < 0)
        ax.pcolormesh(x, y, classes.T, cmap=ListedColormap(style.FILLS),
                      norm=BoundaryNorm([-.5, .5, 1.5, 2.5, 3.5], 4), shading='nearest')
        # Only outline the target so that small disagreement regions stay visible.
        contour(ax, ell, style.DETECTED, ':', 1.2)
        contour(ax, field, style.METHOD, lw=2.2)
        contour(ax, J, style.REFERENCE, '--', 1.6)
        if not np.any(J < 0) and not np.any(field < 0):
            ax.text(.5, .5, 'No negative values in this slice', transform=ax.transAxes,
                    color=style.FRONTIER, ha='center', fontsize=11)

    source = 'Separate CPU solve' if extra else 'Linux replay of frozen inputs (M2 vs. M0)'
    fig.text(.063, .126, f'{source}   /   The dashed reference solves the same observed target, grid, dynamics and boundary conditions.',
             color=style.INK, fontsize=10)
    fig.text(.063, .105, 'A shows placement. B shows the PDE target. C and D use the negative sets on this slice. Counts above cover all interior states.',
             color=style.INK, fontsize=10)
    handles = [
        Patch(color=style.PHYSICAL, label='Physical obstacles (A, B)'),
        Line2D([], [], color=style.DETECTED, label='Detected faces (A)'),
        Patch(fc=style.DETECTED, alpha=.32, label='Placed rectangles (A)'),
        Line2D([], [], color=style.CSPACE, label='Physical C-space boundary (B)'),
        Patch(fc='#ac510f', label='Occupied cells (B)'),
        Line2D([], [], color=style.DETECTED, ls=':', label='Observed target boundary (B–D)'),
        Line2D([], [], color=style.METHOD, lw=2, label='Method boundary'),
        Line2D([], [], color=style.REFERENCE, ls='--', label='Matched joint BRT'),
        Patch(fc='#f5d9bb', label='Observed target (B)'),
        *[Patch(fc=style.FILLS[i], label=a) for i, a in enumerate(('Reference only', 'Method only', 'Overlap'), 1)]]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .01), ncol=4,
               frameon=False, fontsize=9, columnspacing=3)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def render(name, run, out, extra=False):
    r = json.loads((HISTORY / (name + '.json')).read_text())
    profile = obs.load_profile(r['robot'])
    g = domain(r)
    data = approach(r, profile, g) if extra else initial(r, profile, g, run)
    grid, state, edges, rects, ell, U, W, J, info = data
    assert all(list(a.shape) == r['grid']['shape'] for a in (ell, U, W, J))
    theta = g.axes()[-1]
    speeds = np.asarray(r['grid']['speeds']) * profile.units.length / profile.units.time
    iv = int(np.argmin(abs(speeds - state[3]))) if len(state) == 4 else 0
    it = int(np.argmin(abs(np.angle(np.exp(1j*(theta - state[2]))))))
    planes = [a[:, :, iv, it] for a in (ell, U, W, J)]
    info.update(cells=int((grid.state() == obs.OCCUPIED).sum()), faces=len(edges),
                map_sha256=digest_array(grid.state()), target_xy=int((planes[0][1:-1, 1:-1] <= 0).sum()),
                heading_deg=float(np.rad2deg(theta[it])), speed_m_s=float(speeds[iv]),
                hashes={k:digest_array(a) for k, a in zip(('ell','U','W','J'), (ell,U,W,J))},
                U=compare(U, J), W=compare(W, J), slice_U=compare(planes[1], planes[3]),
                slice_W=compare(planes[2], planes[3]))
    assert info['W']['miss'] == info['W']['extra'] == 0 and info['W']['max_abs'] <= obs.SETTINGS['max_abs']
    if not extra:
        info['same_counts_as_history'] = all(
            info[key][m] == r['comparisons'][arm]['interior'][m]
            for key, arm in [('U','raw'), ('W','updated')] for m in ('miss', 'extra'))
    filename = name + ('_approach' if extra else '')
    plot(out / (filename + '.png'), r, profile, g, grid, state, edges, rects, planes, info)
    print(filename, info['time_s'], info['target_xy'], info['U'], info.get('same_counts_as_history'), flush=True)
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True, help='Linux M0–M4 root containing frozen/ and check_frozen/')
    parser.add_argument('--out', type=Path, required=True, help='A new output directory')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    records = json.loads((HISTORY / 'summary.json').read_text())['cases']
    assert len({r['id'] for r in records}) == 32
    report = dict(initial={}, approach={})
    for r in records:
        name = r['id']
        report['initial'][name] = render(name, args.run, args.out)
    for name in APPROACH:
        report['approach'][name] = render(name, args.run, args.out, extra=True)
    write_json(args.out / 'audit.json', report)


if __name__ == '__main__':
    main()
