"""Replay a paced QBot schedule and compare both fields on the source controller's states."""
import argparse
from copy import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from benchmarks.run import options
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.sim import run_episode


def replay(trace):
    summary, rows = trace['summary'], trace['decisions']
    if summary.get('queue', 'priority') != 'priority':
        raise ValueError('publication replay requires a priority queue trace')
    p = load_profile('qbot')
    cfg = yaml.safe_load((ROOT / 'v1.yaml').read_text())
    case = next(c for c in json.loads((ROOT / 'scenarios/qbot_dev.json').read_text())['cases']
                if c['id'] == summary['case'])
    robot = cfg['robots']['qbot']
    spec = worlds(p)[case['world']]
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], p.map.resolution)
    planner = make_nominal(p, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    kind, kw = options(cfg, 'qbot', 'M5')
    kw.update(corner_mode='thread', corner_delay='measured', corner_queue='priority',
              corner_warm='active_set', corner_local_cfl=summary['local_cfl'], monitor=True)
    gate = make_filter(p, kind, load_v0(ROBOTS_DIR.parent / p.base_value), **kw)
    shadow = make_filter(p, kind, gate.v0, corners=False, monitor=True, **cfg['cbf'])
    arrivals = [i for i, r in enumerate(rows) if i and r['promoted_points'] != rows[i-1]['promoted_points']]
    if not len(arrivals) <= rows[-1]['started'] <= len(arrivals)+1:
        raise ValueError('requires a single worker without dropped jobs')
    arrivals.append(len(rows))
    paired = {}
    source_solve = gate._solve_window

    def solve(faces, window_spec, previous):
        ref = source_solve(faces, window_spec, previous)
        paired[id(ref)] = gate._corner.solve_window(gate.v0, faces, window_spec, warm_start='cold',
                                                    local_cfl=not summary['local_cfl'])
        return ref

    def submit(fn):
        # Compute offline. Both results remain hidden until the recorded publication.
        tick = arrivals[gate.corner_solves-1]
        result = fn()
        return SimpleNamespace(done=lambda: gate.steps >= tick, result=lambda: result)

    gate.close()
    gate._corner_pool = SimpleNamespace(submit=submit)
    gate._solve_window = solve
    changes, differences = [], []

    def observe(t, x, u, us, *timings):
        k = gate.steps-1
        row = rows[k]
        if (row['started'] != gate.corner_solves or row['promoted_points'] != gate.corner_point_updates
                or row['risk']['h_mm'] != gate.risk['h_mm']
                or row['risk']['best_slack_mm'] != gate.risk['best_slack_mm']):
            raise ValueError(f'source replay mismatch at {k}, check schedule and settings')
        if 'state' in row:
            for field, data in [('state', x), ('nominal', u), ('commands', us)]:
                np.testing.assert_allclose(row[field], data, atol=1e-10, rtol=0)
        other = copy(gate.model)
        other.corners = [paired[id(w)] for w in gate.model.corners]
        alt = shadow.apply_scene(x, u, other).reshape(us.shape)
        if not np.allclose(alt, us, atol=1e-10, rtol=0):
            changes.append(k)
        a, b = gate.risk['h_mm'], shadow.risk['h_mm']
        if a is not None and b is not None:
            differences.append(abs(a-b))

    ep = run_episode(p, spec['w'], case['start'], case['goal'], planner, safety=gate, grid=grid,
                     goal_radius=robot['goal_radius'], seed=case['lidar_seed'], noise_std=cfg['noise_std'],
                     t_max=len(rows)*p.ctrl_dt, on_decision=observe)
    if ep.error or gate.steps != len(rows) or gate.infeasible != summary['infeasible']:
        raise ValueError('source replay incomplete')
    return dict(case=case['id'], source_local=summary['local_cfl'], ticks=gate.steps, source_fail=gate.infeasible,
                shadow_fail=shadow.infeasible, changed_ticks=changes, max_delta_mm=max(differences, default=None))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('trace', type=Path)
    args = ap.parse_args()
    print(json.dumps(replay(json.loads(args.trace.read_text())), allow_nan=False))
