"""At first M4/M5 divergence, compare no repair, delayed repair and a fresh solve."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.forward_report import ROBOT, divergence
from benchmarks.run import options, worker_inputs
from benchmarks.window_boundary import replay_fifo
from nav_core.mapping import OccupancyGrid
from nav_core.robots import load_profile
from nav_core.safety import make_filter


def snapshot(task):
    root, mode, case = task
    folder = root/('M5_'+mode)
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    p, maps, v0 = worker_inputs(ROBOT, load_profile(ROBOT).sensor.range)
    spec = maps[case['world']]
    logs = [json.loads((root/(m+'_'+mode)/'trajectories'/(case['id']+'_'+m+'.json')).read_text())
            for m in ['M4','M5']]
    first = divergence(*logs, p.ctrl_dt)['first_difference']
    if first is None:
        raise ValueError('expected a control change')
    kind, kw = options(cfg, ROBOT, 'M5')
    gate = make_filter(p, kind, v0, **kw)
    replay_fifo(gate, logs[1]['repairs'])
    s = p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None else
            OccupancyGrid(*spec['grid'], p.map.resolution))
    for d in logs[1]['decisions'][:first['tick']]:
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        grid.integrate_scan(pose, angles, spec['w'].raycast(pose[:2], angles+pose[2], s.range),
                            s.range, s.range_min)
        scene = gate.scene(x, grid)
    result = dict(id=case['id'], mode=mode, t=first['t'], nominal=first['nominal'],
                  ages_s=[round(first['tick']*p.ctrl_dt-w.job['submit_s'], 6) for w in scene.corners])
    # Use the very same fitted faces and frontier for all variants. Fresh solves
    # have no cached ancestors or publication delay. Never use future scans.
    instant = make_filter(p, kind, v0, **dict(kw, corner_mode='sync', corner_delay='measured'))
    instant._n_obstacle_faces = gate._n_obstacle_faces
    variants = dict(m4=[], m5=[w.solve() for w in scene.corners],
                    fresh=instant.corner_windows(scene.faces, instant.units.pos_to_model(x[:2])))
    for key, windows in variants.items():
        model = copy(scene)
        model.corners = windows
        u = gate.apply_scene(x, np.array(first['nominal']), model)
        result[key] = dict(commands=u.tolist(), h_mm=gate.risk['h_mm'], slack_mm=gate.risk['best_slack_mm'],
                           sweeps=[w.stats.sweeps for w in windows],
                           converged=all(w.stats.converged for w in windows))
        if key != 'fresh':
            np.testing.assert_allclose(u, first[key+'_commands'], atol=1e-10, rtol=0)
            np.testing.assert_allclose(gate.risk['h_mm'], first[key+'_h_mm'], atol=1e-8, rtol=0)
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--mode', choices=['shifted','last','mean'], default='shifted')
    ap.add_argument('--ids', type=int, nargs='+', required=True)
    ap.add_argument('--workers', type=int, default=2)
    args = ap.parse_args()
    cases = json.loads((args.root/('M5_'+args.mode)/'scenarios.json').read_text())['cases']
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(snapshot, [(args.root,args.mode,cases[i]) for i in args.ids]))
    print(json.dumps(rows, indent=2, allow_nan=False))
