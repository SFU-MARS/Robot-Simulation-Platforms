"""Compare matched MPPI runs with and without HJ rollout costs, allowing disjoint dev shards."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml
from scipy.stats import binomtest


def collect(folders, method, guided):
    runs, timings = {}, []
    signature = None
    for folder in folders:
        cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
        meta = json.loads((folder/'metadata.json').read_text())
        cases = {c['id']: c for c in json.loads((folder/'scenarios.json').read_text())['cases']}
        if cfg['split'] != 'dev' or cfg['nominal'] != 'mppi' or ('guidance' in cfg) != guided:
            raise ValueError(f'wrong split or planner in {folder}')
        cfg['selected'] = cfg['selected'][method]
        settings = {k: meta[k] for k in ('config_sha256', 'manifest_sha256', 'v0_sha256', 'fast_brt')}
        # Ignore analysis-only files that may be added after a run.
        settings['code'] = {k: v for k, v in meta['source_sha256'].items()
                            if k.startswith('nav_core/') or k in ('benchmarks/run.py', 'benchmarks/guided.py',
                                                                  'experiments/filter_batch.py', 'benchmarks/scenarios.py')}
        settings['config'] = cfg
        if signature is not None and signature != settings:
            raise ValueError('different configurations across shards')
        signature = settings
        with (folder/'episodes.csv').open() as f:
            rows = [r for r in csv.DictReader(f) if r['method'] == method]
        if not rows or {r['id'] for r in rows} != cases.keys():
            raise ValueError(f'incomplete {method} run in {folder}')
        for row in rows:
            key = row['id']
            if key in runs:
                raise ValueError(f'duplicate case {key}')
            runs[key] = (cases[key], row)
            if guided:
                trace = json.loads((folder/'trajectories'/f'{key}_{method}.json').read_text())
                timings.extend(d['hj_cost_s'] * 1000 for d in trace['decisions'])
    return signature, runs, timings


def totals(runs):
    rows = [r for _, r in runs.values()]
    counts = Counter(r['status'] for r in rows)
    return dict(status=dict(counts), conflict_review=sum(r['conflict_review']=='True' for r in rows),
                min_clearance_m=min(float(r['min_clearance_m']) for r in rows),
                **{k: sum(int(r[k]) for r in rows) for k in
                   ('modified_periods', 'steps', 'cbf_infeasible', 'cbf_substeps')})


def compare(baseline, guided, method):
    a_cfg, a, _ = collect(baseline, method, False)
    c_cfg, c, costs = collect(guided, method, True)
    guidance = c_cfg['config'].pop('guidance')
    if a_cfg != c_cfg or a.keys() != c.keys() or any(a[k][0] != c[k][0] for k in a):
        raise ValueError('unmatched settings, scenes or seeds')
    result = dict(method=method, pairs=len(a), guidance=guidance, A=totals(a), C=totals(c))
    for status in ('reached', 'collision', 'timeout'):
        before = {k for k in a if a[k][1]['status'] == status}
        after = {k for k in c if c[k][1]['status'] == status}
        n = len(before ^ after)
        result[status] = dict(A_only=sorted(before-after), C_only=sorted(after-before),
                              p=binomtest(len(after-before), n).pvalue if n else 1.0)
    result['hj_cost_ms_p50_p95'] = np.percentile(costs, [50, 95]).tolist() if costs else None
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, nargs='+', required=True)
    parser.add_argument('--guided', type=Path, nargs='+', required=True)
    parser.add_argument('--method', required=True, choices=['M4','M5'])
    args = parser.parse_args()
    print(json.dumps(compare(args.baseline, args.guided, args.method), indent=2, allow_nan=False))
