"""Offline QBot check of a scene crossing. Never exposes the future window to the controller."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter


def inspect(run, index, period):
    cfg = yaml.safe_load((run / 'resolved_config.yaml').read_text())
    if cfg['robot'] != 'qbot' or cfg['split'] != 'dev' or cfg['noise_std'] or cfg.get('guidance'):
        raise ValueError('requires noiseless QBot dev MPPI with external CBF')
    case = json.loads((ROOT / 'scenarios/qbot_dev.json').read_text())['cases'][index]
    rows = json.loads((run / 'trajectories' / (case['id'] + '_M5.json')).read_text())['decisions']
    if not 0 < period < len(rows) or not rows[period]['cbf']['crossed']:
        raise ValueError('select a recorded nonnegative-to-negative scene crossing')
    p = load_profile('qbot')
    spec, s = worlds(p)[case['world']], p.sensor
    kind, kw = options(cfg, 'qbot', 'M5')
    gate = make_filter(p, kind, load_v0(ROBOTS_DIR.parent / p.base_value), **kw)
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    radius = cfg['effective_sensing_range']
    for j, row in enumerate(rows[:period + 1]):
        x, u = np.array(row['state']), np.array(row['nominal'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], pose[2] + angles, radius)
        grid.integrate_scan(pose, angles, ranges, radius, s.range_min)
        commands = gate(x, u, grid)
        np.testing.assert_allclose(commands, row['commands'], atol=1e-9, rtol=0)
        if j == period - 1:
            old = gate.model
    new = gate.model
    scale = gate.units.length * 1000
    def h(scene, states):
        return (scene.hj_margin(states) - gate.margin_model) * scale

    # Enumerate all pairs of controls from the production lattice plus the previous nominal axes.
    if gate.n_sub != 2:
        raise ValueError('requires two substeps per period')
    start = gate.to_model(np.array(rows[period - 1]['state']))
    nominal = gate.control_to_model(np.array(rows[period - 1]['nominal']))
    axes = [np.unique(np.r_[np.linspace(-hi, hi, n), u])
            for hi, n, u in zip(gate.plant_model.u_high, (gate.n_a, gate.n_w), nominal)]
    cand = np.array(np.meshgrid(*axes, indexing='ij')).reshape(2, -1).T
    first = gate.plant_model.step_batch(np.repeat(start[None], len(cand), axis=0), cand, gate.sub_dt)
    last = gate.plant_model.step_batch(np.repeat(first, len(cand), axis=0),
                                       np.tile(cand, (len(cand), 1)), gate.sub_dt)
    h0 = h(old, start[None])[0]
    h1 = np.repeat(h(old, first), len(cand))
    h2 = h(old, last)
    ok = (h1 >= (1 - gate.gamma) * h0) & (h2 >= (1 - gate.gamma) * h1)
    hn = h(new, last)
    history = rows[max(0, period - 10):period + 1]
    probe = np.array([gate.to_model(np.array(r['state'])) for r in history])
    trace = [dict(t_s=r['t'], actual_mm=r['cbf']['h_mm'], retrospective_mm=float(m))
             for r, m in zip(history, h(new, probe))]
    return dict(case=case['id'], period=period, candidates=len(last), old_rate_ok=int(ok.sum()),
                new_nonnegative=int((hn >= 0).sum()), both=int((ok & (hn >= 0)).sum()),
                best_new_mm=float(hn.max()), best_new_given_old_mm=float(hn[ok].max()) if ok.any() else None,
                trace=trace)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', type=Path, required=True)
    ap.add_argument('--index', type=int, required=True)
    ap.add_argument('--period', type=int, required=True)
    args = ap.parse_args()
    print(json.dumps(inspect(args.run, args.index, args.period), indent=2, allow_nan=False))
