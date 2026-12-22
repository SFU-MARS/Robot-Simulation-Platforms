"""Aggregate audited M4/M5 development shards, rejecting missing or duplicate cases."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import yaml


def summarize(runs, expected=30):
    counts = {key: Counter() for key in ('M4', 'M5')}
    by_case, starts = {}, []
    signature = None
    for run in runs:
        cfg = yaml.safe_load((run / 'resolved_config.yaml').read_text())
        if cfg['split'] != 'dev' or not cfg.get('audit_cbf'):
            raise ValueError(f'expected --audit-cbf development run: {run}')
        if signature is not None and signature != cfg:
            raise ValueError('mixed run settings')
        signature = cfg
        with (run / 'episodes.csv').open() as src:
            for row in csv.DictReader(src):
                case, method = row['id'], row['method']
                if method in by_case.setdefault(case, {}):
                    raise ValueError(f'duplicate {case} {method}')
                by_case[case][method] = row['status']
                data = json.loads((run / 'trajectories' / f'{case}_{method}.json').read_text())
                decisions = data['decisions']
                if len(decisions) != int(row['steps']):
                    raise ValueError(f'incomplete decisions for {case} {method}')
                c = counts[method]
                c[row['status']] += 1
                c['episodes'] += 1
                for key in ('cbf_substeps', 'corner_solves', 'corner_unconverged', 'corner_stale'):
                    c[key] += int(row[key])
                events = 0
                for j, decision in enumerate(decisions):
                    a = decision['cbf']
                    if a['crossed']:
                        source = 'window' if a['primitive_mm'] is None or a['primitive_mm'] >= 0 else 'primitive'
                        c['crossed_' + source] += 1
                        starts.append(dict(case=case, method=method, period=j, t=decision['t'],
                                           event='crossed_' + source, old_mm=a['old_mm'], h_mm=a['h_mm'],
                                           primitive_mm=a['primitive_mm'], windows_changed=a['windows_changed']))
                    if len(a['events']) != decision['infeasible']:
                        raise ValueError(f'failure count differs at {case} {method} period {j}')
                    for e in a['events']:
                        if events == 0:
                            c['affected'] += 1
                            starts.append(dict(case=case, method=method, period=j, t=decision['t'],
                                               event='first_' + e['kind'], **e))
                        events += 1
                        c[e['kind']] += 1
                        c['dense_feasible'] += int(e['dense_feasible'])
                        if e['kind'] == 'negative_next' and e['dense_nonnegative']:
                            c['floor_recovered'] += 1
                if events != int(row['cbf_infeasible']):
                    raise ValueError(f'episode count differs for {case} {method}')
                c['cbf_infeasible'] += events
    if not signature or set(by_case) != {f"{signature['robot']}_dev_{i:03d}" for i in range(expected)}:
        raise ValueError('expected the full development manifest')
    if any(set(pair) != set(counts) for pair in by_case.values()):
        raise ValueError('unpaired M4/M5 cases')
    return dict(robot=signature['robot'], relaxed=signature['cbf'].get('relax_rate', False),
                methods=counts, outcomes=by_case, first_failures_and_crossings=starts)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    result = summarize(args.runs)
    with args.out.open('x') as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(json.dumps(result['methods'], indent=2))
