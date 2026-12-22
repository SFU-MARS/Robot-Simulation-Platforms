"""Audit the first rolling warning in each M5 collision, without applying a new policy."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from benchmarks.loss_probe import probe
from benchmarks.run import options, worker_inputs
from benchmarks.scenarios import geometry_hash
from benchmarks.study_report import check_trace
from benchmarks.swept_audit import inputs
from benchmarks.window_boundary import replay_fifo
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import load_profile
from nav_core.sim import run_episode
from nav_core.safety import make_filter
from nav_core.safety.swept import arc_bounds, command_path, constant_turns


def bank(gate, z, n):
    rates = np.linspace(-1., 1., n)
    scene = gate.model
    clear = constant_turns(scene.faces, z, rates, steps=40)[0]
    long = constant_turns(scene.faces, z, rates, steps=44)[0]
    paths = np.stack([command_path(z, np.full(4, w), np.full(4, .05)) for w in rates])
    h = scene.hj_margin(paths.reshape(-1, 3)).reshape(n, 5) - gate.margin_model
    strict = (h[:, 1:] >= (1.-gate.gamma)*h[:, :-1]).all(axis=1)
    return dict(clear_2s=int(clear.sum()), clear_2p2s=int(long.sum()),
                strict_200ms=int(strict.sum()), both=int((long & strict).sum()))


def switched(gate, z, world, profile):
    """Hold one strict command for k periods then turn once, on the current scene."""
    rates = np.linspace(-1., 1., 9)
    scene = gate.model
    choices = []
    for w in rates:
        path = command_path(z, np.full(44, w), np.full(44, .05))
        h = scene.hj_margin(path[:5]) - gate.margin_model
        if np.any(h[1:] < (1.-gate.gamma)*h[:-1]):
            continue
        possible = arc_bounds(scene.faces, path[:, :2], np.full(44, w), .05)[0]
        for k in range(4, 44, 4):
            if possible[:k].any():
                break
            clear = constant_turns(scene.faces, path[k], rates, steps=44-k)[0]
            for other in rates[clear & (rates != w)]:
                tail = command_path(path[k], np.full(44-k, other), np.full(44-k, .05))
                xy = np.vstack((path[:k], tail))[:, :2]*profile.units.length
                # Offline label only. Max speed 0.1 m/s, sample spacing 50 ms.
                gap = float(world.distance(xy).min()-profile.footprint_radius)*1000
                choices.append((gap, k, w, other))
    result = dict(clear=len(choices), world_lower_positive=sum(c[0] > 2.5 for c in choices),
                  first_rates=sorted({c[2] for c in choices}))
    if choices:
        gap, k, w, other = max(choices)
        result['best_world_lower_mm'] = round(gap-2.5, 4)
        result['offline_example'] = [w, round(k*.05, 2), other]
    return result


def replace_period(p, spec, cfg, case, log, v0, tick_s, rates):
    """Post-hoc timing. Apply only the first period, choosing by nominal proximity."""
    kind, kw = options(cfg, 'burger', 'M5')
    gate = make_filter(p, kind, v0, **kw)
    robot = cfg['robots']['burger']
    planner = make_nominal(p, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], p.map.resolution)
    target = round(tick_s/.2)
    result = dict(t_s=round(tick_s, 5))

    def safety(x, u, grid):
        i = gate.steps
        plan = gate(x, u, grid)
        if i <= target:
            for actual, key in [(x, 'state'), (np.atleast_1d(u), 'nominal'), (plan.reshape(4, 1), 'commands')]:
                np.testing.assert_allclose(actual, log[i][key], atol=1e-9, rtol=0)
        if i == target:
            w = min(rates, key=lambda a: abs(a-float(np.ravel(u)[0])))
            result.update(rate=w, original=plan.ravel().tolist())
            return np.full(4, w)
        return plan

    ep = run_episode(p, spec['w'], case['start'], np.array(case['goal']), planner, safety=safety,
                     grid=grid, goal_radius=robot['goal_radius'], seed=case['lidar_seed'],
                     noise_std=cfg['noise_std'], t_max=cfg['t_max'])
    if ep.error or 'rate' not in result:
        raise ValueError((case['id'], ep.error, tick_s))
    return dict(result, status=ep.status, clearance_mm=round(
        1000*float(spec['w'].distance(ep.traj[:, :2]).min()-p.footprint_radius), 4))


def audit(job):
    (folder, row, case, cfg, world_hash), action = job
    p, maps, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    spec = maps[case['world']]
    if geometry_hash(spec['w']) != world_hash:
        raise ValueError('world changed')
    data = json.loads((folder/'trajectories'/(case['id']+'_M5.json')).read_text())
    check_trace(row, case, data, p, spec['w'], cfg)
    kind, kw = options(cfg, 'burger', 'M5')
    gate = make_filter(p, kind, v0, **kw)
    replay_fifo(gate, data['repairs'])
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    sensor = p.sensor
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    earlier = []
    for r in data['decisions']:
        x = np.array(r['state'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        scene = gate.scene(x, grid)
        lead = round(action['first_warning']-r['t'], 5)
        if lead > .6:
            continue
        scene.corners = [w.solve() for w in scene.corners]
        command = gate.apply_scene(x, r['nominal'], scene)
        np.testing.assert_allclose(command, np.ravel(r['commands']), rtol=0, atol=1e-9)
        z = gate.to_model(x)
        if lead == 0:
            break
        earlier.append(dict(lead_s=lead, constant=bank(gate, z, 9)['both'],
                            switched=switched(gate, z, spec['w'], p)))
    else:
        raise ValueError('warning time missing')
    endpoint = command_path(z, command.ravel(), np.full(4, .05))[-1]
    rates = np.linspace(-1., 1., 9)
    if (r['infeasible'] or r['risk']['h_mm'] <= 0 or
            constant_turns(scene.faces, endpoint, rates)[0].any()):
        raise ValueError('invalid rolling alarm')
    nine = bank(gate, z, 9)
    if not nine['clear_2s'] or bool(nine['both']) != (action['first_change'] == action['first_warning']):
        raise ValueError('action replay mismatch')
    dense = bank(gate, z, 201)
    now = switched(gate, z, spec['w'], p)
    swaps = []
    if not nine['both']:
        for lead, options_at_tick in [(0., now), (.2, earlier[-1]['switched'])]:
            if options_at_tick['first_rates']:
                swaps.append(replace_period(p, spec, cfg, case, data['decisions'], v0,
                                            action['first_warning']-lead, options_at_tick['first_rates']))
    tail = probe(folder, case['id'])
    loss = next(s for s in tail if s['turn_gap_mm'] < 0)
    return dict(id=case['id'], world=case['world'], extension=bool(cfg['cbf'].get('primitive_extension')),
                contact_s=round(float(row['time_s']), 5), rolling=action,
                earlier=earlier, rates9=nine, rates201=dense, one_switch=now, replacements=swaps,
                first_bank_loss_in_tail={k: round(loss[k], 5) for k in
                                         ('t', 'h_mm', 'slack_mm', 'turn_gap_mm', 'clearance_mm')},
                first_negative_h_in_tail_s=next((s['t'] for s in tail if s['h_mm'] < 0), None))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('original', type=Path)
    ap.add_argument('extended', type=Path)
    ap.add_argument('paired', type=Path)
    ap.add_argument('--workers', type=int, default=3)
    a = ap.parse_args()
    jobs = []
    for folder, extended, log in [(a.original, False, 'action_original5'), (a.extended, True, 'action5')]:
        actions = [json.loads(line) for line in (a.paired/(log+'.jsonl')).read_text().splitlines()]
        by_id = {r['id']: r for r in actions if r['original'] == 'collision'}
        collisions = [j for j in inputs(folder, 'M5', extended) if j[1]['status'] == 'collision']
        if set(by_id) != {j[1]['id'] for j in collisions}:
            raise ValueError('missing paired intervention')
        jobs.extend((j, by_id[j[1]['id']]) for j in collisions)
    with ProcessPoolExecutor(a.workers) as pool:
        print(json.dumps(list(pool.map(audit, jobs)), indent=2, allow_nan=False))
