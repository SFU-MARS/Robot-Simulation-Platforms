"""Matched-grid sensitivity on first scans of the independent QBot dev poses."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
import numpy as np

from benchmarks.run import common_study, options
from benchmarks.scenarios import ROOT, forward_config, digest
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.robots import load_profile, ROBOTS_DIR
from nav_core.safety import load_v0, make_filter


def scans(profile, v0, *, legacy=True):
    cfg = forward_config(common_study(feedback='shifted'))
    kind, kw = options(cfg, profile.name, 'M5')
    maps = worlds(profile)
    s = profile.sensor
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    for case in json.loads((ROOT/'scenarios/qbot_dev.json').read_text())['cases']:
        spec = maps[case['world']]
        grid = (OccupancyGrid.from_profile(profile) if spec['grid'] is None else
                OccupancyGrid(*spec['grid'], profile.map.resolution))
        x = np.array(case['start'][:3]+[profile.phys['v_min']])
        pose = profile.sensor_pose(x)
        grid.integrate_scan(pose, angles, spec['w'].raycast(pose[:2], angles+pose[2], s.range),
                            s.range, s.range_min)
        gate = make_filter(profile, kind, v0, **kw)
        if legacy:
            gate.corner_reach = None  # keep the original grouping fixed in the radius sweep
        captured = []
        gate._submit = lambda slot, faces, spec, mine, now: captured.append((faces, spec))
        gate.scene(x, grid)
        if captured:
            faces, window = max(captured, key=lambda z: len(z[1].pairs))
            yield case, faces, window, gate._corner


def crop(window, radius):
    h = int(round(radius/window.grid.dx[0]))
    m = window.grid.n_xy//2
    if h > m:
        raise ValueError('crop outside domain')
    return window.value[m-h:m+h+1, m-h:m+h+1]


def compare(a, b, radius):
    small, large = crop(a, radius), crop(b, radius)
    delta = np.abs(small-large)
    return dict(nodes=small.size, sign=int(np.count_nonzero((small<0)!=(large<0))),
                optimistic=int(np.count_nonzero((small>=0)&(large<0))),
                max_abs=float(delta.max()), mean_abs=float(delta.mean()))


def run():
    profile = load_profile('qbot_forward')
    asset = ROBOTS_DIR.parent/profile.base_value
    v0 = load_v0(asset)
    checks = []
    for case, faces, spec, corner in scans(profile, v0):
        g = spec.grid
        def solve(half, reach):
            grid = type(g).around(g.center, half, g.dx[0], g.n_theta, g.n_v, g.v_min, g.v_max, g.theta_min)
            return corner.solve_window(v0, faces, replace(spec, grid=grid), reach=reach, warm_start='active_set')
        # Match membership, grid phase, velocity and heading. Only the seed radius and padding vary.
        # Test at least the nominal reach+extra even when the cost group is wider.
        ref = solve(max(g.half+.6, v0.reach+1.2), v0.reach)
        row = dict(id=case['id'], world=case['world'], pairs=len(spec.pairs),
                   reference_half=ref.grid.half, reference_converged=bool(ref.stats.converged), trials=[])
        for reach in (.6, .8, v0.reach):
            win = solve(max(g.half, reach+.8), reach)
            row['trials'].append(dict(reach=reach, half=win.grid.half, converged=bool(win.stats.converged),
                                      updates=win.stats.point_updates,
                                      core=compare(win, ref, .8), usable=compare(win, ref, win.grid.half-win.edge)))
        checks.append(row)
    return dict(v0_sha256=digest(asset), cases=checks)


def expanded(index):
    """Actual forward grouping. Isolate seed radius and then the XY boundary."""
    profile = load_profile('qbot_forward')
    v0 = load_v0(ROBOTS_DIR.parent/profile.base_value)
    case, faces, spec, corner = next(item for item in scans(profile, v0, legacy=False)
                                    if item[0]['id'].endswith(f'_{index:03}'))
    from nav_core.safety.scene import forward_reach
    g = spec.grid
    reach = forward_reach(v0, g.dx[0])
    bigger = type(g).around(g.center, g.half+.8, g.dx[0], g.n_theta, g.n_v,
                            g.v_min, g.v_max, g.theta_min)
    def solve(grid, radius, cap=8000):
        return corner.solve_window(v0, faces, replace(spec, grid=grid), reach=radius,
                                   max_sweeps=cap, warm_start='active_set')
    candidate = solve(g, reach)
    wider = solve(g, v0.reach)
    ref = solve(bigger, v0.reach, cap=32000)
    trials = [candidate, wider, ref]
    radius = g.half-candidate.edge
    return dict(id=case['id'], world=case['world'], pairs=len(spec.pairs), reach=reach,
                half=g.half, reference_half=bigger.half,
                converged=[bool(w.stats.converged) for w in trials],
                sweeps=[w.stats.sweeps for w in trials],
                seed_only=compare(candidate, wider, radius), padding_only=compare(wider, ref, radius),
                total=compare(candidate, ref, radius), core=compare(candidate, ref, .8))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--expanded', action='store_true')
    ap.add_argument('--workers', type=int, default=1)
    args = ap.parse_args()
    if args.expanded:
        with ProcessPoolExecutor(args.workers) as pool:
            report = dict(cases=list(pool.map(expanded, [0, 1, 10, 11, 20, 21])))
    else:
        report = run()
    print(json.dumps(report, indent=2, allow_nan=False))
