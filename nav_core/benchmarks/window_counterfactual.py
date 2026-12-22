"""Replay one M5 episode with a single changed command, never a deployment policy."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.window_boundary import setup
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.safety import make_filter
from nav_core.sim import run_episode


def experiment(folder, case, event, change, *, inputs=None, observe=None):
    p, v0, maps, kind, kw = setup(folder) if inputs is None else inputs
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    rows = json.loads((folder/'trajectories'/f"{case['id']}_M5.json").read_text())['decisions']
    spec = maps[case['world']]
    robot = cfg['robots'][p.name]
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], p.map.resolution)
    planner = make_nominal(p, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    gate = make_filter(p, kind, v0, **kw)
    tick, k = event['tick'], event['k']
    seen = 0

    def safety(x, u, grid):
        nonlocal seen
        commands = gate(x, u, grid)
        if not change or seen <= tick:
            r = rows[seen]
            for actual, key in [(x, 'state'), (np.atleast_1d(u), 'nominal'),
                                (commands.reshape(gate.n_sub, -1), 'commands')]:
                np.testing.assert_allclose(actual, r[key], atol=1e-9, rtol=0)
        if observe is not None and seen == tick:
            observe(gate, x, u, commands, k)
        if change and seen == tick:
            # Change one planned substep only. Preserve the rest of this ZOH
            # sequence verbatim, then resume full feedback on the next scan.
            commands = commands.reshape(gate.n_sub, -1).copy()
            commands[k] = event['without_entry']['u']
        seen += 1
        return commands

    ep = run_episode(p, spec['w'], case['start'], np.array(case['goal']), planner, safety=safety,
                     grid=grid, goal_radius=robot['goal_radius'], seed=case['lidar_seed'],
                     noise_std=cfg['noise_std'], t_max=cfg['t_max'])
    if ep.error or seen <= tick or (not change and seen != len(rows)):
        raise ValueError(f"episode replay failed: {ep.error}")
    gap = spec['w'].distance(ep.traj[:, :2]).min()-p.footprint_radius
    return dict(status=ep.status, time_s=ep.t, min_clearance_mm=float(gap*1000))


def run(root, name):
    folder = root/name.split('_')[0]
    case = next(c for c in json.loads((folder/'scenarios.json').read_text())['cases'] if c['id'] == name)
    events = json.loads((root/'boundary'/f'{name}.json').read_text())['events']
    event = next(e for e in events if e['entry'] and e['actual']['fail'] and not e['without_entry']['fail']
                 and not np.allclose(e['actual']['u'], e['without_entry']['u'], atol=1e-9, rtol=0))
    return dict(id=name, t=event['t'], original=experiment(folder, case, event, False),
                changed=experiment(folder, case, event, True))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('names', nargs='+')
    args = parser.parse_args()
    for name in args.names:
        print(json.dumps(run(args.root, name), allow_nan=False), flush=True)
