"""Cross-check trajectories, feedback, modeled publication times and paired outcomes."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.filter_report import timing, window_rows
from benchmarks.paired import compare
from benchmarks.run import common_study, options, worker_inputs
from benchmarks.scenarios import forward_config
from benchmarks.window_boundary import replay_fifo
from nav_core.mapping import OccupancyGrid
from nav_core.safety import make_filter
from benchmarks.qbot_feedback import prefix
from benchmarks.qbot_feedback_report import changes
from benchmarks.replication_report import feedback_check, summary
from benchmarks.scenario_coverage import tag, check_disjoint
from benchmarks.scenarios import ROOT, digest, replication_manifest, validate_set
from benchmarks.study_report import check_pairs, check_trace, load_study
from experiments.filter_batch import worlds
from nav_core.robots import ROBOTS_DIR, load_profile


ROBOT = 'qbot_forward'


def control(folder, cfg, cases, manifest):
    p = load_profile('qbot')
    ws = worlds(p)
    cfg = dict(cfg, robots=dict(cfg['robots'], qbot=dict(cfg['robots'][ROBOT])))
    settings = dict(robot='qbot', method='M0', config=cfg, manifest_sha256=digest(manifest),
                    profile_sha256=digest(ROBOTS_DIR/'qbot.yaml'))
    if yaml.safe_load((folder/'settings.yaml').read_text()) != settings:
        raise ValueError('mismatched reversible control settings')
    with (folder/'episodes.csv').open() as f:
        rows = list(csv.DictReader(f))
    check_pairs(rows, cases, ['M0'])
    by_id = {c['id']: c for c in cases}
    for r in rows:
        trace = json.loads((folder/'trajectories'/(r['id']+'_M0.json')).read_text())
        extra = check_trace(r, by_id[r['id']], trace, p, ws[r['world']]['w'], cfg)
        r.update(family='gaps' if r['world'].startswith('gap') else r['world'], **extra)
    return rows


def divergence(m4, m5, dt):
    """Compare applied commands on a common state. FIFO readiness is necessary, not sufficient for use."""
    left, right = m4['decisions'], m5['decisions']
    earliest = min((w['ready_s'] for w in m5['repairs']), default=None)
    record = dict(earliest_ready_s=earliest, could_publish=earliest is not None and earliest <= len(right)*dt,
                  first_difference=None)
    for tick, (a, b) in enumerate(zip(left, right), 1):
        if a['state'] != b['state'] or a['nominal'] != b['nominal']:
            raise ValueError('diverged before an applied control changed')
        if a['commands'] == b['commands']:
            continue
        if earliest is None or earliest > tick*dt:
            raise ValueError('control changed before first possible publication')
        record['first_difference'] = dict(tick=tick, t=round(b['t'], 8), state=a['state'], nominal=a['nominal'],
            m4_commands=a['commands'], m5_commands=b['commands'], m4_h_mm=a['risk']['h_mm'],
            m5_h_mm=b['risk']['h_mm'], m4_slack_mm=a['risk']['best_slack_mm'],
            m5_slack_mm=b['risk']['best_slack_mm'])
        return record
    if m4['trajectory'] != m5['trajectory']:
        raise ValueError('different trajectories with identical commands')
    return record


def availability(diag, trace, p, spec, v0):
    """Replay scans and FIFO slot eviction to distinguish a ready job from a window in the scene."""
    first = diag['first_difference']
    record = dict(first_in_scene_tick=None, windows_seen=0, ticks_with_window=0, ages_at_difference_s=[])
    if not diag['could_publish']:
        return record
    kind, kw = options(forward_config(common_study(feedback='shifted')), ROBOT, 'M5')
    gate = make_filter(p, kind, v0, **kw)
    replay_fifo(gate, trace['repairs'])
    s = p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None else
            OccupancyGrid(*spec['grid'], p.map.resolution))
    observed = set()
    for tick, d in enumerate(trace['decisions'], 1):
        x = np.asarray(d['state'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], s.range)
        grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
        scene = gate.scene(x, grid)
        if scene.corners:
            observed.update(id(w.job) for w in scene.corners)
            record['ticks_with_window'] += 1
            if record['first_in_scene_tick'] is None:
                record['first_in_scene_tick'] = tick
            if first and first['tick'] == tick:
                record['ages_at_difference_s'] = [round(tick*p.ctrl_dt-w.job['submit_s'], 6)
                                                   for w in scene.corners]
    if gate.corner_solves != len(trace['repairs']) or (first and not record['ages_at_difference_s']):
        raise ValueError('FIFO replay or first changed action mismatch')
    record['windows_seen'] = len(observed)
    return record


def replay(task):
    folder, row, diag, sensor_range = task
    p, ws, v0 = worker_inputs(ROBOT, sensor_range)
    trace = json.loads((folder/'trajectories'/(row['id']+'_M5.json')).read_text())
    return availability(diag, trace, p, ws[row['world']], v0)


def audit(root, workers=4, modes=('shifted','last','mean')):
    p = load_profile(ROBOT)
    ws = worlds(p)
    manifest, cfg = replication_manifest(ROBOT, 'test', yaml.safe_load((ROOT/'study.yaml').read_text()))
    data = json.loads(manifest.read_text())
    validate_set(data, p, cfg, 'test')
    cases = data['cases']
    check_disjoint([], cases)
    other = json.loads((manifest.parent/'qbot_test.json').read_text())['cases']
    matched = [c['id'] for c,d in zip(cases, other) if c['world']==d['world'] and
               c['start'][:3]==d['start'][:3] and c['goal']==d['goal'] and c['mppi_seed']==d['mppi_seed']
               and c['lidar_seed']==d['lidar_seed']]
    groups = {'reversible':control(root/'reversible', cfg, cases, manifest)}
    timings = {}
    diagnostics = {}
    def load(method, mode=None):
        name = method+'_'+mode if mode else 'm0'
        folder = root/name
        jobs = []
        def verify(row, trace, profile):
            velocities = np.array(trace['trajectory'])[:, 3]
            if velocities.min() < p.phys['v_min']-1e-10 or velocities.max() > p.phys['v_max']+1e-10:
                raise ValueError('speed outside profile')
            if mode in ('last','mean'):
                feedback_check(row, trace, profile)
                prior = root/(method+'_shifted')/'trajectories'/(row['id']+'_'+method+'.json')
                prefix(json.loads(prior.read_text())['decisions'], trace['decisions'])
            elif 'feedback_count' in trace:
                raise ValueError('unexpected feedback')
            jobs.extend(window_rows(row, trace, profile))
            if method == 'M5':
                prior = root/('M4_'+mode)/'trajectories'/(row['id']+'_M4.json')
                diag = divergence(json.loads(prior.read_text()), trace, profile.ctrl_dt)
                diagnostics.setdefault(mode, {})[row['id']] = diag
        groups[name] = load_study(folder, ROBOT, [method], verify, replication=True,
                                  common=bool(mode), feedback=mode)
        if jobs:
            timings[name] = timing(jobs, p.ctrl_dt)
    load('M0')
    pairs = [('reversible','m0')]
    for mode in modes:
        for method in ('M4','M5'):
            load(method, mode)
            name = method+'_'+mode
            pairs.append(('m0',name))
            if mode != 'shifted':
                pairs.append((method+'_shifted',name))
        pairs.append(('M4_'+mode,'M5_'+mode))
    with ProcessPoolExecutor(workers) as pool:
        for mode, details in diagnostics.items():
            name = 'M5_'+mode
            tasks = [(root/name,r,details[r['id']],p.sensor.range) for r in groups[name]]
            for task, extra in zip(tasks, pool.map(replay, tasks)):
                task[2].update(extra)
    flat = [dict(r, method=name) for name,g in groups.items() for r in g]
    indexed = {key:{r['id']:r for r in g} for key,g in groups.items()}
    paired = [dict(row, changes=changes(indexed[row['before']],indexed[row['after']]))
              for row in compare(flat,pairs)]
    return dict(seed=43, robot=ROBOT, manifest_sha256=digest(manifest), v0_sha256=digest(ROBOTS_DIR.parent/p.base_value),
                rejected=data['rejected'], matched_old_qbot=len(matched),
                same_pose_goal_outcomes={k:dict(Counter(r['status'] for r in g if r['id'] in matched))
                                         for k,g in groups.items()},
                geometry=Counter(tag(c,ws[c['world']]['w'],p.footprint_radius,p.map.resolution) for c in cases),
                results={k:summary(g) for k,g in groups.items()}, paired=paired, timing=timings, diagnostics=diagnostics)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--workers', type=int, default=4)
    args = ap.parse_args()
    print(json.dumps(audit(args.root, args.workers), indent=2, allow_nan=False))
