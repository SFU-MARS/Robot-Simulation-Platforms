"""Verify both held-out study runs and summarize paired outcomes at three resolutions."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.paired import compare
from benchmarks.run import common_study, conflict_windows, options, write_rows
from benchmarks.scenarios import ROOT, digest, geometry_hash
from experiments.filter_batch import worlds
from nav_core.robots import ROBOTS_DIR, load_profile

ARMS = ('M4', 'M5')
STATUSES = ('reached', 'collision', 'timeout', 'init_failed', 'filter_error', 'unsupported')


def check_pairs(rows, cases, arms=ARMS):
    expected = {(c['id'], m): c['world'] for c in cases for m in arms}
    actual = {(r['id'], r['method']): r['world'] for r in rows}
    if len(rows) != len(actual) or actual != expected:
        raise ValueError('missing, duplicated or mismatched scenario/method/world')


def check_trace(row, case, log, profile, world, cfg, *, nominal='mppi'):
    """Recompute clearance and the first terminating event from every recorded plant sample."""
    key = (row['id'], row['method'])
    t = np.asarray(log['trajectory'], float)
    decisions = log['decisions']
    if len(decisions) != int(row['steps']) or not np.isfinite(t).all() or not np.array_equal(t[0], case['start']):
        raise ValueError(f'bad decision count, trajectory or initial state {key}')
    status = row['status']
    if status not in STATUSES or row['nominal'] != nominal:
        raise ValueError(f'unknown controller or outcome {key}')
    clearance = world.distance(t[:, :2]) - profile.footprint_radius
    if not np.isclose(clearance.min(), float(row['min_clearance_m']), atol=1e-10, rtol=0):
        raise ValueError(f'clearance mismatch {key}')
    path = np.linalg.norm(np.diff(t[:, :2], axis=0), axis=1).sum()
    if not np.isclose(path, float(row['path_m']), atol=1e-9, rtol=0):
        raise ValueError(f'path mismatch {key}')
    goal = np.linalg.norm(t[:, :2]-case['goal'], axis=1) <= cfg['robots'][profile.name]['goal_radius']
    terminal = np.flatnonzero((clearance <= 0) | goal)
    if terminal.size:
        expected = 'collision' if clearance[-1] <= 0 else 'reached'
        if terminal[0] != len(t)-1 or status != expected:
            raise ValueError(f'first terminal event mismatch {key}')
    elif status in ('collision', 'reached') or (status == 'timeout' and
                                                not np.isclose(float(row['time_s']), cfg['t_max'])):
        raise ValueError(f'unconfirmed terminal status {key}')
    method = cfg['methods'][row['method']]
    cbf = method['filter'] == 'hj_cbf'
    n = 1 if method['filter'] == 'none' else (4 if profile.name == 'burger' else 2)
    stride = n * max(1, 10 // n)  # run_episode default plant integration
    dt = profile.ctrl_dt / stride
    if not np.isclose((len(t)-1)*dt, float(row['time_s']), atol=1e-7, rtol=0):
        raise ValueError(f'elapsed time mismatch {key}')
    if decisions:
        commands = np.asarray([d['commands'] for d in decisions])
        if (commands.shape[:2] != (len(decisions), n) or not np.isfinite(commands).all()
                or not np.array_equal([d['state'] for d in decisions], t[:-1:stride])):
            raise ValueError(f'bad controls or decision states {key}')
        held = np.repeat(commands.reshape(-1, profile.model.n_control), stride//n, axis=0)[:len(t)-1]
        predicted = profile.model.step_batch(t[:-1], held, dt)
        if not np.allclose(predicted, t[1:], rtol=0, atol=1e-8):
            raise ValueError(f'plant transitions disagree with logged commands {key}')
    fields = [('modified_periods', 'modified')]
    if cbf:
        fields.append(('cbf_infeasible', 'infeasible'))
    # A failed witness search can submit repairs before returning an error.
    # Only successful controller calls trigger on_decision.
    if status in ('init_failed', 'filter_error', 'unsupported'):
        if not row['error'] or (status == 'init_failed' and decisions):
            raise ValueError(f'inconsistent failure {key}')
    else:
        fields.extend([('corner_stale', 'corner_stale'), ('corner_solves', 'corner_solves')])
    for column, field in fields:
        if sum(d[field] for d in decisions) != int(row[column]):
            raise ValueError(f'{column} inconsistent with log {key}')
    if ((cbf and (int(row['cbf_substeps']) != n*len(decisions) or any(d['guard_active'] for d in decisions)))
            or (not method['corners'] and int(row['corner_solves']))):
        raise ValueError(f'wrong study settings {key}')
    distances = np.linalg.norm(t[:-1:stride, :2] - case['goal'], axis=1).tolist()
    distances.append(float(np.linalg.norm(t[-1, :2] - case['goal'])))
    flags = conflict_windows(distances, [d['modified'] for d in decisions], profile.ctrl_dt, cfg['conflict'])
    if (flags != log['flagged_window_indices']
            or str(bool(flags and status == 'timeout')) != str(row['conflict_review'])):
        raise ValueError(f'conflict flags disagree with trajectory {key}')
    tail = decisions[-round(10/profile.ctrl_dt):]
    return dict(warnings=sum(d['risk']['warning'] for d in decisions) if cbf else None,
                stale_here=sum(d['stale_here'] > 0 for d in decisions) if cbf else None,
                tail10_progress_m=distances[-1-len(tail)] - min(distances[-1-len(tail):]),
                tail10_modified=sum(d['modified'] for d in tail)/len(tail) if tail else None,
                last_h_mm=decisions[-1]['risk']['h_mm'] if cbf and decisions else None,
                last_slack_mm=decisions[-1]['risk']['best_slack_mm'] if cbf and decisions else None,
                first_failure_s=next((d['t'] for d in decisions if d['infeasible']), None),
                final_goal_m=distances[-1])


def load_study(folder, robot, arms=ARMS, on_trace=None, *, config=None, replication=False, common=False, feedback=None):
    config = ROOT/'study.yaml' if config is None else config
    if feedback and not common:
        raise ValueError('feedback ablation requires the common study')
    cfg = common_study(feedback=feedback or 'mean') if common else yaml.safe_load(config.read_text())
    meta = json.loads((folder/'metadata.json').read_text())
    resolved = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    profile = load_profile(robot)
    manifest = ROOT/'scenarios'/f'{robot}_test.json'
    if replication:
        from benchmarks.scenarios import replication_manifest
        manifest, cfg = replication_manifest(robot, 'test', cfg)
    data = json.loads(manifest.read_text())
    expected = dict(cfg, robot=robot, nominal='mppi', split='test', effective_sensing_range=profile.sensor.range,
                    selected={m: list(options(cfg, robot, m)) for m in arms})
    if (resolved != expected or meta['config_sha256'] != digest(config)
            or meta['manifest_sha256'] != digest(manifest)
            or meta['v0_sha256'] != digest(ROBOTS_DIR.parent/profile.base_value)
            or digest(folder/'profile.yaml') != data['profile_sha256']
            or digest(ROBOTS_DIR/f'{robot}.yaml') != data['profile_sha256']
            or json.loads((folder/'scenarios.json').read_text()) != data):
        raise ValueError(f'{robot} study configuration or inputs changed')
    cases = {c['id']: c for c in data['cases']}
    families = cfg['robots'][robot]['families']
    def family(world):
        return 'gaps' if world.startswith('gap') else world
    if Counter(family(c['world']) for c in cases.values()) != {k: 40 for k in families}:
        raise ValueError('expected three families of 40')
    ws = worlds(profile)
    for name in {c['world'] for c in cases.values()}:
        if geometry_hash(ws[name]['w']) != data['worlds'][name]:
            raise ValueError(f'changed geometry {name}')
    with (folder/'episodes.csv').open() as f:
        rows = list(csv.DictReader(f))
    check_pairs(rows, data['cases'], arms)
    for r in rows:
        case = cases[r['id']]
        path = folder/'trajectories'/f"{r['id']}_{r['method']}.json"
        trace = json.loads(path.read_text())
        extra = check_trace(r, case, trace, profile, ws[r['world']]['w'], cfg)
        r.update(robot=robot, family=family(r['world']), **extra)
        if on_trace is not None:
            on_trace(r, trace, profile)
    return rows


def aggregate(rows):
    def total(k):
        return sum(int(r[k] or 0) for r in rows)
    counts = Counter(r['status'] for r in rows)
    arrived = [r for r in rows if r['status'] == 'reached']
    def median(subset, k):
        return float(np.median([float(r[k]) for r in subset])) if subset else None
    steps = total('steps')
    substeps = total('cbf_substeps')
    return dict(episodes=len(rows), **{k: counts[k] for k in STATUSES},
                decisions=steps, cbf_substeps=substeps, cbf_infeasible=total('cbf_infeasible'),
                cbf_rate=total('cbf_infeasible')/substeps if substeps else None,
                episodes_with_failure=sum(int(r['cbf_infeasible'] or 0) > 0 for r in rows),
                min_clearance_m=min(float(r['min_clearance_m']) for r in rows),
                median_clearance_m=median(rows, 'min_clearance_m'),
                median_arrival_s=median(arrived, 'time_s'), median_arrival_path_m=median(arrived, 'path_m'),
                modified_periods=total('modified_periods'), interventions=total('interventions'),
                mean_deviation=sum(float(r['mean_control_deviation'] or 0)*int(r['steps']) for r in rows)/steps
                if steps else None, conflict_flags=sum(r['conflict_review']=='True' for r in rows),
                warnings=total('warnings'), stale_here=total('stale_here'), repairs=total('corner_solves'),
                unconverged=total('corner_unconverged'), point_updates=total('corner_point_updates'),
                median_episode_p95_ms=median([r for r in rows if r['decision_p95_ms']], 'decision_p95_ms'))


def report(root):
    summary, contrasts, cases = [], [], []
    metadata = [json.loads((root/r/'metadata.json').read_text()) for r in ('burger', 'qbot')]
    for field in ('source_sha256', 'repair_source_sha256'):
        if not metadata[0].get(field) or metadata[0][field] != metadata[1].get(field):
            raise ValueError(f'inconsistent code snapshots: {field}')
    for robot in ('burger', 'qbot'):
        rows = load_study(root/robot, robot)
        lookup = {(r['id'], r['method']): r for r in rows}
        for name in sorted({r['id'] for r in rows}):
            a, b = (lookup[name, m] for m in ARMS)
            item = dict(robot=robot, family=a['family'], world=a['world'], id=name,
                        changed=a['status'] != b['status'])
            for r in (a, b):
                for k in ('status', 'time_s', 'path_m', 'min_clearance_m', 'cbf_infeasible',
                          'first_failure_s', 'last_h_mm', 'last_slack_mm', 'final_goal_m',
                          'stale_here', 'warnings', 'conflict_review', 'tail10_progress_m', 'tail10_modified'):
                    item[f"{r['method']}_{k}"] = r[k]
            cases.append(item)
        groups = [('overall', 'all')] + [('family', name) for name in sorted({r['family'] for r in rows})]
        groups += [('world', name) for name in sorted({r['world'] for r in rows}) if name.startswith('gap')]
        for level, name in groups:
            group = [r for r in rows if level == 'overall' or r[level] == name]
            tag = dict(robot=robot, level=level, group=name)
            for m in ARMS:
                summary.append(dict(**tag, method=m, **aggregate([r for r in group if r['method']==m])))
            contrasts.append(dict(**tag, **next(compare(group))))
    for file, records in [('summary_by_map', summary), ('paired_by_map', contrasts), ('case_pairs', cases)]:
        write_rows(root/f'{file}.csv', records)
    return summary


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path, help='directory containing burger/ and qbot/ study outputs')
    for row in report(ap.parse_args().root):
        if row['level'] == 'overall':
            print(row)
