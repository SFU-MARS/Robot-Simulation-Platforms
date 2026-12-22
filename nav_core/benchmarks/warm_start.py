"""Offline QBot M5 window lineage audit. Never changes the live solver or controller."""
import argparse
from copy import copy
from dataclasses import dataclass
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from benchmarks.run import options
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OCCUPIED, OccupancyGrid
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter


@dataclass
class Solve:
    period: int
    faces: object
    spec: object
    warm: object
    parent: object
    occupied: np.ndarray
    cold: object = None

    def frames(self):
        rects = self.faces.rectangles()
        return [rects[i] for i in self.spec.faces]


def replay(index, trace, period):
    profile = load_profile('qbot')
    case = json.loads((ROOT / 'scenarios/qbot_dev.json').read_text())['cases'][index]
    cfg = yaml.safe_load((ROOT / 'v1.yaml').read_text())
    v0 = load_v0(ROBOTS_DIR.parent / profile.base_value)
    kind, kw = options(cfg, 'qbot', 'M5')
    gate = make_filter(profile, kind, v0, **kw)
    world = worlds(profile)[case['world']]
    s = profile.sensor
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    grid = (OccupancyGrid.from_profile(profile) if world['grid'] is None
            else OccupancyGrid(*world['grid'], profile.map.resolution))
    kernel = gate._corner
    history = {}

    def record(v0, faces, spec, previous=None, warm_start="value"):
        win = kernel.solve_window(v0, faces, spec, previous=previous, warm_start=warm_start)
        parent = None if previous is None else history[id(previous)]
        history[id(win)] = Solve(k, faces, spec, win, parent, grid.state() == OCCUPIED)
        return win

    # Per-instance proxy keeps the module untouched. The frozen delay model uses point counts.
    gate._corner = SimpleNamespace(**vars(kernel))
    gate._corner.solve_window = record
    rows = json.loads(trace.read_text())['decisions']
    if not 0 <= period < len(rows):
        raise ValueError('period outside the logged decisions')
    np.testing.assert_allclose(rows[0]['state'], case['start'])
    for k, row in enumerate(rows[:period + 1]):
        x, u = np.array(row['state']), np.array(row['nominal'])
        pose = profile.sensor_pose(x)
        ranges = world['w'].raycast(pose[:2], angles + pose[2], s.range)
        grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
        scene = gate.scene(x, grid)
        np.testing.assert_allclose(gate.apply_scene(x, u, scene), row['commands'], atol=1e-9, rtol=0,
                                   err_msg=f'M5 replay differs at period {k}')
    if len(scene.corners) != 1:
        raise ValueError('choose a probe with exactly one active window')
    chain = []
    node = history[id(scene.corners[0])]
    while node is not None:
        chain.append(node)
        node = node.parent
    return gate, kernel, scene, chain[::-1], x, u


def stencil(grid, q):
    """Nodes and positive weights used by WindowGrid4D.interpolate, theta last."""
    f = (q - grid.lo) / grid.dx
    f[:-1] = np.clip(f[:-1], 0., grid.n[:-1] - 1)
    f[-1] %= grid.n[-1]
    base = np.floor(f).astype(int)
    base[:-1] = np.minimum(base[:-1], grid.n[:-1] - 2)
    delta = f - base
    offsets = np.array(list(np.ndindex(*(2,) * len(f))))
    weights = np.prod(np.where(offsets, delta, 1 - delta), axis=1)
    keep = weights > 0
    idx = (base + offsets[keep]) % grid.n
    return tuple(idx.T), grid.lo + idx * grid.dx, weights[keep]


def ordering(kernel, node, alpha):
    """Compare continuous rectangle formulas at matched XY locations, before gridding V."""
    parent, grid = node.parent, node.spec.grid
    xy = np.stack(np.meshgrid(*grid.axes()[:2], indexing='ij'), axis=-1).reshape(-1, 2)
    overlap = parent.spec.grid.contains(xy)
    old, new = [kernel.rectangles_plane(grid, n.frames(), alpha).ravel()[overlap]
                for n in (parent, node)]
    return dict(occupied_lost=int((parent.occupied & ~node.occupied).sum()),
                occupied_gained=int((node.occupied & ~parent.occupied).sum()),
                xy=len(old), target_lost=int(((old <= 0) & (new > 0)).sum()),
                target_gained=int(((old > 0) & (new <= 0)).sum()),
                ell_increased=int((new > old + 1e-6).sum()))


def mm(win, q, scale):
    value = win.grid_values(q)[0]
    return float(value * scale) if np.isfinite(value) else None


def probe(kernel, node, q, scale, alpha):
    """Evaluate the *same* final state on each ancestor, even outside its usable core."""
    warm, cold = node.warm, node.cold
    row = dict(period=node.period, faces=len(node.spec.faces), core=bool(warm.covers(q)[0]),
               warm_mm=mm(warm, q, scale), cold_mm=mm(cold, q, scale),
               converged=[bool(w.stats.converged) for w in (warm, cold)])
    if node.parent is None:
        return row
    row.update(ordering(kernel, node, alpha))
    if row['warm_mm'] is None:
        return row
    idx, pts, weights = stencil(warm.grid, q)
    old = node.parent.warm
    cap = old.grid_values(pts)
    c, w = cold.value[idx].astype(float), warm.value[idx].astype(float)
    np.testing.assert_allclose(weights @ w * scale, row['warm_mm'], atol=1e-7)
    # With decreasing updates, warm cannot recover the positive part of cold - cap.
    row['forced_deficit_mm'] = float(weights @ np.maximum(c - cap, 0) * scale)
    row['extra_signed_mm'] = float(weights @ (np.minimum(c, cap) - w) * scale)
    row['old_edge_weight'] = float(weights[np.isfinite(cap) & ~old.covers(pts)].sum())
    before = mm(old, q, scale)
    if before is not None and np.isfinite(cap).all():
        row['remesh_mm'] = float(weights @ cap * scale - before)
    return row


def band_errors(warm, cold, scale, width=5.):
    """All usable nodes near the cold zero level, including every v and theta."""
    grid = warm.grid
    xy = np.stack(np.meshgrid(*grid.axes()[:2], indexing='ij'), axis=-1)
    usable = grid.contains(xy.reshape(-1, 2), warm.edge).reshape(xy.shape[:2])
    mask = (np.abs(cold.value) <= width / scale) & usable[:, :, None, None]
    c, w = cold.value[mask].astype(float), warm.value[mask].astype(float)
    return dict(width_mm=width, nodes=len(c), warm_nonpositive_cold_positive=int(((w <= 0) & (c > 0)).sum()),
                warm_positive_cold_nonpositive=int(((w > 0) & (c <= 0)).sum()),
                abs_p95_mm=float(np.percentile(np.abs(c - w) * scale, 95)) if len(c) else None)


def crossed(kernel, v0, chain):
    """Offline controls using future information. Keep final geometry OR final grid fixed."""
    last = chain[-1]
    outputs = {}
    for name in ('fixed_grid', 'fixed_geometry', 'fixed_both'):
        previous = None
        converged = []
        for node in chain:
            source = node if name == 'fixed_grid' else last
            spec = copy(source.spec)
            spec.grid = node.spec.grid if name == 'fixed_geometry' else last.spec.grid
            previous = kernel.solve_window(v0, source.faces, spec, previous=previous)
            converged.append(bool(previous.stats.converged))
        outputs[name] = previous, converged
    return outputs


def audit(index, trace, period, run_crossed=False, check_active=False):
    gate, kernel, scene, chain, x, u = replay(index, trace, period)
    q = scene._v0_states(gate.to_model(x))[0]
    v0 = gate.v0
    scale = gate.units.length * 1000 / max(1., np.sqrt(v0.alpha))
    rows = []
    active = None
    for node in chain:
        node.cold = kernel.solve_window(v0, node.faces, node.spec, warm_start='cold')
        row = probe(kernel, node, q, scale, v0.alpha)
        if check_active:
            active = kernel.solve_window(v0, node.faces, node.spec, previous=active, warm_start='active_set')
            np.testing.assert_array_equal(active.value, node.cold.value, err_msg=f'period {node.period}')
            for key in ('initial_region', 'sweeps', 'point_updates', 'converged'):
                if getattr(active.stats, key) != getattr(node.cold.stats, key):
                    raise AssertionError(f'period {node.period}: {key} differs from cold')
            row['active_check'] = dict(nodes=active.value.size, prioritized=active.stats.prioritized,
                                       updates=int(active.stats.point_updates), identical=True,
                                       cold_s=node.cold.stats.seconds, active_s=active.stats.seconds)
        if not node.cold.stats.converged:
            longer = kernel.solve_window(v0, node.faces, node.spec, max_sweeps=12000)
            row['long_cold'] = dict(mm=mm(longer, q, scale), sweeps=int(longer.stats.sweeps),
                                    converged=bool(longer.stats.converged))
        rows.append(row)
    last = chain[-1]
    variants = dict(warm=last.warm, cold=last.cold)
    if check_active:
        variants["active_set"] = active
    if last.parent is not None:
        variants['one_generation'] = kernel.solve_window(v0, last.faces, last.spec, previous=last.parent.cold)
    variants['restart'] = kernel.solve_window(v0, last.faces, last.spec, previous=last.cold)
    controls = crossed(kernel, v0, chain) if run_crossed else {}
    variants.update({key: win for key, (win, _) in controls.items()})
    result = {}
    for name, win in variants.items():
        alt = copy(scene)
        alt.corners = [win]
        h = alt.hj_margin(gate.to_model(x)[None])[0] * gate.units.length * 1000
        result[name] = dict(window_mm=mm(win, q, scale), scene_mm=float(h),
                            commands=gate.apply_scene(x, u, alt).tolist(), converged=bool(win.stats.converged))
    return dict(case=index, period=period, trace=str(trace), verified_commands=period + 1,
                crossed_convergence={key: flags for key, (_, flags) in controls.items()},
                lineage=rows, variants=result, band=band_errors(last.warm, last.cold, scale))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True, help='QBot dev M5 benchmark output directory')
    parser.add_argument('--index', type=int, required=True, choices=range(30))
    parser.add_argument('--period', type=int, default=500)
    parser.add_argument('--check-active', action='store_true',
                        help='check all active-set grids and solve counts against cold on the v1 value history')
    parser.add_argument('--crossed', action='store_true', help='re-solve histories with one factor fixed')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    trace = args.run / 'trajectories' / f'qbot_dev_{args.index:03d}_M5.json'
    if args.out.exists():
        parser.error('choose a new output path')
    report = audit(args.index, trace, args.period, args.crossed, args.check_active)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x') as dst:
        json.dump(report, dst, indent=2, allow_nan=False)
        dst.write('\n')


if __name__ == '__main__':
    main()
