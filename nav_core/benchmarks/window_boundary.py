"""Offline spatial switch audit for frozen, noiseless, delayed FIFO M5 runs."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import copy
from functools import lru_cache
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.safety.cbf_filter import cbf_controls
from nav_core.safety.witness import arc_step


class RecordedWindow:
    """Same support and publication tick. Recompute PDE and its ancestors on demand."""
    def __init__(self, gate, faces, spec, previous, job):
        self.gate, self.faces, self.spec = gate, faces, spec
        self.grid = spec.grid
        self.edge = gate._corner.window_defaults(gate.v0)['edge']
        self.previous, self.job, self.solution = previous, job, None

    def covers(self, states):
        return self.grid.contains(states[:, :2], self.edge)

    def solve(self):
        if self.solution is None:
            parent = self.previous.solve() if self.previous is not None else None
            self.solution = self.gate._solve_window(self.faces, self.spec, parent)
            if self.solution.stats.point_updates != self.job['point_updates']:
                raise ValueError('PDE replay differs from recorded job')
            self.previous = None
        return self.solution


def replay_fifo(gate, jobs):
    # Keep real slot matching, eviction and promotion. Use the trace as the
    # publication clock, never assuming every completed job remains in the scene.
    def submit(slot, faces, spec, mine, now):
        job = jobs[gate.corner_solves]
        if (job['tick'] != gate._period or job['submit_s'] != now
                or job['shape'] != list(spec.grid.shape)
                or job['previous'] != (slot['window'] is not None)
                or not np.allclose(job['center_m'], np.asarray(spec.grid.center)*gate.units.length,
                                   atol=1e-10, rtol=0)):
            raise ValueError('recorded FIFO input mismatch')
        window = RecordedWindow(gate, faces, spec, slot['window'], job)
        gate.corner_solves += 1
        slot['job'] = dict(window=window, segs=mine, ready_at=job['ready_s'])
    gate._submit = submit


def advance(g, z, u):
    states = np.repeat(z[None], len(u), axis=0)
    if g.four:
        return g.plant_model.step_batch(states, u, g.sub_dt)
    arc_step(states, u[:, 0], g.sub_dt)
    return states


def candidates(g, nominal):
    hi = g.plant_model.u_high if g.four else np.ones(1)
    axes = [np.unique(np.r_[np.linspace(-h, h, n), u])
            for h, n, u in zip(hi, (g.n_a, g.n_w) if g.four else (g.n_w,), nominal)]
    return np.array(np.meshgrid(*axes, indexing='ij')).reshape(len(hi), -1).T


def inspect_step(g, scene, z, nominal, logged):
    # Include non-selected candidates. Some may cross even if the logged one stays.
    controls = candidates(g, nominal)
    states = np.vstack((z, advance(g, z, controls)))
    masks = [w.covers(states) for w in scene.corners]
    enters = [i for i, m in enumerate(masks) if not m[0] and m[1:].any()]
    exits = [i for i, m in enumerate(masks) if m[0] and not m[1:].all()]
    if not enters and not exits:
        return None
    active = {i: w.solve() for i, w in enumerate(scene.corners) if masks[i].any()}
    scale = g.units.length*1000

    def evaluate(skip=(), extend=False, relax=False):
        model = copy(scene)
        model.corners = [w for i, w in active.items() if i not in skip]
        if extend:
            # One-sided continuation only for the current state, outside the
            # published domain. A diagnostic, never an online certificate.
            source = model.hj_margin
            def continued(x):
                h = source(x)
                if len(x) == 1 and np.array_equal(x[0], z):
                    for i in enters:
                        h = np.minimum(h, active[i].grid_values(model._v0_states(x))/np.sqrt(g.v0.alpha))
                return h
            model.hj_margin = continued
        margin = []
        out, modified, fail = cbf_controls(model, z, nominal, 1, g.sub_dt, g.gamma, g.margin_model,
                                          g.plant_model, g.n_w, g.n_a, relax_rate=relax,
                                          on_margin=lambda h, s: margin.extend([h*scale, s*scale]))
        return dict(u=g.controls_to_phys(out).reshape(-1).tolist(), modified=modified,
                    fail=bool(fail), h_mm=margin[0], slack_mm=margin[1])

    actual = evaluate()
    np.testing.assert_allclose(actual['u'], logged, rtol=0, atol=1e-9)
    absent = evaluate(skip=enters) if enters else actual
    continued = evaluate(extend=True) if enters else actual
    no_exit = evaluate(skip=exits) if exits else actual
    relaxed = evaluate(relax=True) if enters and actual['fail'] else actual
    idx = 1 + int(np.argmin(np.linalg.norm(controls-nominal, axis=1)))
    model = copy(scene)
    model.corners = list(active.values())
    full = model.hj_margin(states)*scale
    model.corners = [w for i, w in active.items() if i not in enters]
    without = model.hj_margin(states)*scale
    return dict(entry=bool(enters), exit=bool(exits), actual=actual, without_entry=absent,
                continued=continued, without_exit=no_exit, relaxed=relaxed,
                nominal_next_mm=float(full[idx]), nominal_drop_mm=float(without[idx]-full[idx]),
                best_next_mm=float(full[1:].max()), worst_next_mm=float(full[1:].min()))


@lru_cache(maxsize=1)
def setup(folder):
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    profile = load_profile(cfg['robot'])
    kind, kw = options(cfg, profile.name, 'M5')
    if (kind != 'hj_cbf' or kw['corner_mode'] != 'delayed' or kw['corner_queue'] != 'fifo'
            or kw['corner_warm'] != 'active_set' or cfg['noise_std'] or kw['guard_on_warning']
            or kw.get('window_entry') or kw.get('window_extension') or kw.get('primitive_extension')
            or kw.get('penalize_slack')
            or kw['margin'] or kw['relax_rate'] or cfg['effective_sensing_range'] != profile.sensor.range):
        raise ValueError('requires frozen study settings')
    return profile, load_v0(ROBOTS_DIR.parent/profile.base_value), worlds(profile), kind, kw


def audit(folder, case, observe=None):
    p, v0, maps, kind, kw = setup(folder)
    g = make_filter(p, kind, v0, **kw)
    data = json.loads((folder/'trajectories'/f"{case['id']}_M5.json").read_text())
    replay_fifo(g, data['repairs'])
    spec, s = maps[case['world']], p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    events = []
    # Maximum XY motion in one period in model units (both robots have |v| <= 1).
    reach = g.sub_dt*g.n_sub + 1e-10
    for tick, r in enumerate(data['decisions']):
        x = np.array(r['state'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], s.range)
        grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
        scene = g.scene(x, grid)
        z = g.to_model(x)
        if not any(abs(np.max(np.abs(w.grid.center-z[:2])) - (w.grid.half-w.edge)) <= reach
                   for w in scene.corners):
            continue
        nominal = g.control_to_model(r['nominal'])
        for k, u in enumerate(r['commands']):
            event = inspect_step(g, scene, z, nominal, u)
            if event:
                if observe is not None:
                    observe(g, scene, z, nominal, tick, k, event)
                events.append(dict(tick=tick, k=k, t=r['t']+k*g.sub_dt*p.units.time,
                                   nominal=r['nominal'], **event))
            z = advance(g, z, g.control_to_model(u)[None])[0]
    if g.corner_solves != len(data['repairs']):
        raise ValueError('incomplete schedule')
    g._submit = None
    return dict(id=case['id'], periods=len(data['decisions']), jobs=g.corner_solves,
                substeps=len(data['decisions'])*g.n_sub, events=events)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--workers', type=int, default=5)
    ap.add_argument('--robot', choices=['burger','qbot'], required=True)
    ap.add_argument('--ids', type=int, nargs='+')
    args = ap.parse_args()
    folder = args.root / args.robot
    cases = json.loads((folder/'scenarios.json').read_text())['cases']
    dest = args.root/'boundary'
    dest.mkdir(exist_ok=True)
    with ProcessPoolExecutor(args.workers) as pool:
        tasks = [pool.submit(audit, folder, cases[i]) for i in
                 (args.ids if args.ids is not None else range(len(cases)))]
        for task in as_completed(tasks):
            row = task.result()
            (dest/f"{row['id']}.json").write_text(json.dumps(row, allow_nan=False, indent=2))
            print(row['id'], len(row['events']), flush=True)
