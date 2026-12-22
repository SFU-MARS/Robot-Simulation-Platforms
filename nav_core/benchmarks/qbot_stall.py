"""Replay QBot timeouts at fixed states. Shadow commands never change subsequent scans."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options, write_rows
from benchmarks.scenarios import ROOT, digest
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter


def replay(folder, cfg, profile, v0, spec, case, arm):
    path = folder/'trajectories'/f"{case['id']}_{arm}.json"
    data = json.loads(path.read_text())
    sensor = profile.sensor
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    grid = (OccupancyGrid.from_profile(profile) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], profile.map.resolution))
    kind, kw = options(cfg, 'qbot', 'M4')
    plain = make_filter(profile, kind, v0, **kw)
    free = make_filter(profile, kind, v0, **dict(kw, unknown='free'))
    extended = make_filter(profile, kind, v0, **dict(kw, primitive_extension=True))
    decisions = data['decisions']
    if len(decisions) != round(cfg['t_max']/profile.ctrl_dt):
        raise ValueError('expected a complete timeout')
    result = []
    for i, d in enumerate(decisions):
        x = np.array(d['state'])
        pose = profile.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        if i < len(decisions)-round(10/profile.ctrl_dt):
            continue
        u, commands = np.array(d['nominal']), np.array(d['commands'])
        shadow, unbounded = plain(x, u, grid), free(x, u, grid)
        continued = extended.apply_scene(x, u, plain.model)
        scale = 1000*profile.units.length
        z = plain.to_model(x)
        margins = v0.margins(plain.model._v0_states(z), plain.model.faces)[:, 0]*scale
        _, inside = v0.local(plain.model._v0_states(z), plain.model.faces)
        active = 'frontier' if margins.argmin() >= plain._n_obstacle_faces else 'obstacle'
        h = d['risk']['h_mm']
        delta = float(margins.min()-h)
        changed = not np.allclose(shadow, commands, rtol=0, atol=1e-9)
        if delta < -1e-6 or (arm=='M4' and (abs(delta)>1e-6 or changed)):
            raise ValueError(f"shadow replay disagrees at {case['id']} {arm} {i}")
        z_next = plain.plant_model.step_batch(z[None], plain.control_to_model(u)[None], plain.sub_dt)
        slack = plain.model.hj_margin(z_next)[0]*scale - (1-plain.gamma)*margins.min()
        result.append(dict(id=case['id'], world=case['world'], arm=arm, tick=i, v=x[3],
                           nominal_a=u[0], executed_a=commands[:, 0].mean(), h_mm=h,
                           modified=d['modified'], infeasible=d['infeasible'],
                           active_primitive=active, primitive_minus_logged_mm=delta,
                           limiting_outside=not inside[margins.argmin(), 0],
                           extension_changes_shadow=not np.allclose(shadow, continued, rtol=0, atol=1e-9),
                           primitive_nominal_slack_mm=slack, repair_changes_command=changed,
                           free_changes_shadow=not np.allclose(shadow, unbounded, rtol=0, atol=1e-9)))
    return result


def audit(root, focus=False):
    folder = root/'qbot'
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    profile = load_profile('qbot')
    v0 = load_v0(ROBOTS_DIR.parent/profile.base_value)
    meta = json.loads((folder/'metadata.json').read_text())
    if (meta['config_sha256'] != digest(ROOT/'study.yaml') or cfg['noise_std'] != 0
            or meta['v0_sha256'] != digest(ROBOTS_DIR.parent/profile.base_value)
            or meta['manifest_sha256'] != digest(ROOT/'scenarios/qbot_test.json')):
        raise ValueError('expected the frozen noise-free study')
    cases = json.loads((ROOT/'scenarios/qbot_test.json').read_text())['cases']
    specs = worlds(profile)
    with (folder/'episodes.csv').open() as f:
        status = {(r['id'], r['method']): r['status'] for r in csv.DictReader(f)}
    jobs = []
    for case in cases:
        for arm in ('M4', 'M5'):
            if focus and (arm != 'M5' or status[case['id'], 'M0'] != 'reached'):
                continue
            if status[case['id'], arm] == 'timeout':
                sample = replay(folder, cfg, profile, v0, specs[case['world']], case, arm)
                for d in sample:
                    d['M0'] = status[case['id'], 'M0']
                jobs.extend(sample)
    if focus:
        keys = ('modified', 'infeasible', 'limiting_outside', 'extension_changes_shadow',
                'repair_changes_command', 'free_changes_shadow')
        totals = {k:sum(int(r[k]) for r in jobs) for k in keys}
        print(json.dumps(dict(n=len(jobs), **totals, speed=float(np.median(np.abs([r['v'] for r in jobs])))),
                         allow_nan=False))
        return
    write_rows(root/'qbot_timeout_tail.csv', jobs)
    print(Counter((r['arm'], r['M0'], r['active_primitive'], r['repair_changes_command'],
                   r['free_changes_shadow']) for r in jobs))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--focus', action='store_true', help='summarize M5 timeout tails where M0 arrived')
    args = parser.parse_args()
    audit(args.root, args.focus)
