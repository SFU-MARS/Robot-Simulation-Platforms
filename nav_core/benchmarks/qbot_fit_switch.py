"""Compare both fit tolerances at the first differing M5 substep on a shared sensor history."""
import argparse
from copy import copy
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.repair_regression import first_difference
from benchmarks.run import options, worker_inputs
from benchmarks.scenarios import ROOT
from benchmarks.window_counterfactual import experiment
from nav_core.mapping import OccupancyGrid
from nav_core.robots import load_profile
from nav_core.safety import make_filter


def compare(original, tight, name):
    logs = [json.loads((root/'trajectories'/f'{name}_M5.json').read_text())['decisions']
            for root in (original, tight)]
    event = first_difference(*logs)
    i, k = event['tick'], event['k']
    case = next(c for c in json.loads((ROOT/'scenarios/qbot_test.json').read_text())['cases'] if c['id'] == name)
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    p, worlds, v0 = worker_inputs('qbot', load_profile('qbot').sensor.range)
    spec = worlds[case['world']]
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    sensor = p.sensor
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    kind, kw = options(cfg, 'qbot', 'M5')
    gates = [make_filter(p, kind, v0, **opts) for opts in (kw, dict(kw, face_tol_cells=1.))]
    for j, d in enumerate(logs[0][:i+1]):
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        for g, log in zip(gates, logs):
            commands = g(x, np.array(d['nominal']), grid)
            np.testing.assert_allclose(commands, log[j]['commands'], atol=1e-9, rtol=0)
    controls = [d['nominal']] + [log[i]['commands'][k] for log in logs]
    result = dict(id=name, tick=i, substep=k, nominal_original_tight=controls)
    for key, g in zip(('original', 'tight'), gates):
        z = g.to_model(x)
        for u in d['commands'][:k]:
            z = g.plant_model.step_batch(z[None], g.control_to_model(u)[None], g.sub_dt)[0]
        candidates = np.stack([g.control_to_model(u) for u in controls])
        successors = g.plant_model.step_batch(np.tile(z, (len(controls), 1)), candidates, g.sub_dt)
        pts = np.vstack((z, successors))
        raw = copy(g.model)
        raw.corners = []
        h = g.model.hj_margin(pts) * 1000*g.units.length
        result[key] = dict(windows=len(g.model.corners), h_mm=h.tolist(),
                           raw_mm=(raw.hj_margin(pts)*1000*g.units.length).tolist(),
                           slack_mm=(h[1:]-(1-g.gamma)*h[0]).tolist())
    for key, folder, other, opts in [('original', original, controls[2], kw),
                                     ('tight', tight, controls[1], dict(kw, face_tol_cells=1.))]:
        setup = (p, v0, worlds, kind, opts)
        swapped = dict(event, without_entry=dict(u=other))
        result[key]['swap_first_substep'] = experiment(folder, case, swapped, True, inputs=setup)
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('original', type=Path)
    ap.add_argument('tight', type=Path)
    ap.add_argument('case')
    args = ap.parse_args()
    print(json.dumps(compare(args.original, args.tight, args.case), allow_nan=False))
