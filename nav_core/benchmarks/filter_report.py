"""Verify the nine MPPI study arms and extract per-window solve and queue timings."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from benchmarks.paired import DEFAULT_PAIRS, compare
from benchmarks.run import PRIMARY, write_rows
from benchmarks.study_report import ARMS, aggregate, load_study
from nav_core.safety.scene import SOLVE_TIME_MODEL

METHODS = (*PRIMARY, 'B_hj')
REPAIRED = ('M3', 'M5', 'M7')
CONTRASTS = DEFAULT_PAIRS + (('M1', 'B_hj'),) + tuple(('M0', m) for m in METHODS[1:])


def window_rows(row, trace, profile):
    """Times on the simulated FIFO clock are distinct from measured durations."""
    windows = trace.get('repairs', [])
    key = (row['id'], row['method'])
    if len(windows) != int(row['corner_solves']) or (row['method'] in REPAIRED) != ('repairs' in trace):
        raise ValueError(f'missing or unexpected repair log {key}')
    a, b, c = SOLVE_TIME_MODEL[profile.dynamics]
    free, last_tick = 0., 0
    result = []
    for i, w in enumerate(windows, 1):
        tick, submit, begin, ready = (w[k] for k in ('tick', 'submit_s', 'begin_s', 'ready_s'))
        nodes = int(np.prod(w['shape']))
        service = a*w['point_updates'] + b*nodes + c
        if (tick < max(1, last_tick) or tick > len(trace['decisions']) + 1
                or not np.isfinite([w['wall_s'], w['sweep_s']]).all()
                or not 0 <= w['sweep_s'] <= w['wall_s']
                or not np.allclose([submit, begin, ready], [tick*profile.ctrl_dt, max(free, submit),
                                                            begin+service], rtol=0, atol=1e-9)):
            raise ValueError(f'invalid FIFO timing {key} job {i}')
        result.append(dict(robot=profile.name, world=row['world'], id=row['id'], method=row['method'],
                           job=i, **{k: v for k, v in w.items() if k not in ('shape', 'center_m')},
                           grid='x'.join(map(str, w['shape'])), nodes=nodes, x_m=w['center_m'][0],
                           y_m=w['center_m'][1], wait_s=begin-submit, service_s=service,
                           latency_s=ready-submit))
        free, last_tick = ready, tick
    for column, k in [('corner_s', 'wall_s'), ('model_delay_s', 'service_s'),
                      ('corner_point_updates', 'point_updates'), ('corner_prioritized', 'prioritized')]:
        if not np.isclose(sum(r[k] for r in result), float(row[column]), rtol=1e-10, atol=1e-9):
            raise ValueError(f'{column} disagrees with window log {key}')
    if sum(not w['converged'] for w in windows) != int(row['corner_unconverged']):
        raise ValueError(f'convergence count mismatch {key}')
    return result


def timing(rows, period):
    out = dict(solves=len(rows), unconverged=sum(not r['converged'] for r in rows),
               multi_pair=sum(r['pairs'] > 1 for r in rows),
               with_previous=sum(r['previous'] for r in rows),
               waited=sum(r['wait_s'] > 0 for r in rows),
               ready_within_period=sum(r['latency_s'] <= period + 1e-10 for r in rows))
    for key in ('wall_s', 'sweep_s', 'wait_s', 'service_s', 'latency_s', 'sweeps', 'point_updates', 'nodes'):
        values = [r[key] for r in rows]
        out[key+'_mean'] = np.mean(values)
        for p in (50, 95, 100):
            out[f'{key}_p{p}'] = np.percentile(values, p)
    return out


def summarize(rows):
    summary = aggregate(rows)
    if rows[0]['method'] not in ARMS:
        for k in ('cbf_infeasible', 'cbf_substeps', 'episodes_with_failure', 'warnings', 'stale_here'):
            summary[k] = None
    summary['backup_rejections'] = (sum(int(r['backup_rejections']) for r in rows)
                                    if rows[0]['backup_rejections'] else None)
    return summary


def report(root, reference=None):
    summaries, pairs, episodes, repairs, timings = [], [], [], [], []
    snapshots = []
    for robot in ('burger', 'qbot'):
        folder = root/robot
        meta = json.loads((folder/'metadata.json').read_text())
        snapshots.append((meta['source_sha256'], meta['repair_source_sha256']))
        jobs = []
        periods = set()

        def observe(row, trace, profile):
            periods.add(profile.ctrl_dt)
            jobs.extend(window_rows(row, trace, profile))
            if reference and row['method'] in ARMS:
                name = f"{row['id']}_{row['method']}.json"
                old = json.loads((reference/robot/'trajectories'/name).read_text())
                if (old['trajectory'] != trace['trajectory'] or
                        [d['commands'] for d in old['decisions']] != [d['commands'] for d in trace['decisions']]):
                    raise ValueError(f'changed M4/M5 states or controls in {name}')

        rows = load_study(folder, robot, METHODS, observe)
        if len(periods) != 1 or Counter(r['method'] for r in rows) != {m: 120 for m in METHODS}:
            raise ValueError(f'incomplete study for {robot}')
        period = periods.pop()
        episodes.extend(rows)
        repairs.extend(jobs)
        groups = [('overall', 'all')]
        groups.extend(('family', name) for name in sorted({r['family'] for r in rows}))
        groups.extend(('world', name) for name in sorted({r['world'] for r in rows if r['family']=='gaps'}))
        for level, name in groups:
            subset = [r for r in rows if level == 'overall' or r[level] == name]
            tag = dict(robot=robot, level=level, group=name)
            for m in METHODS:
                summaries.append(dict(**tag, method=m, **summarize([r for r in subset if r['method']==m])))
            pairs.extend(dict(**tag, **r) for r in compare(subset, CONTRASTS))
        for m in REPAIRED:
            selected = [r for r in jobs if r['method']==m]
            timings.append(dict(robot=robot, method=m, **timing(selected, period)))
    if snapshots[0] != snapshots[1]:
        raise ValueError('different source snapshots')
    for stem, data in [('outcomes', summaries), ('comparisons', pairs), ('episodes', episodes),
                       ('window_times', repairs), ('timing', timings)]:
        write_rows(root/f'{stem}.csv', data)
    print(f'Checked {len(episodes)} episodes, {len(repairs)} repairs')
    if reference:
        print('M4 and M5 match the earlier trajectories and controls exactly.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--reference', type=Path, help='previous M4/M5 study with trajectories')
    args = parser.parse_args()
    report(args.root, args.reference)
