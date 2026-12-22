"""Check matched QBot traces, then join only validated trigger-positive reruns."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import yaml

from benchmarks.qbot_replan import jobs
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import check_trace
from experiments.filter_batch import worlds
from nav_core.robots import load_profile


def read_lines(path):
    return [json.loads(s) for s in path.read_text().splitlines()]


def summarize(labels):
    counts = Counter(labels.values())
    if set(counts) - {'reached', 'collision', 'timeout'}:
        raise ValueError(counts)
    return {s:counts[s] for s in ['reached', 'collision', 'timeout']}


def changes(before, after):
    if before.keys() != after.keys():
        raise ValueError('unmatched cases')
    return {i:[v, after[i]] for i, v in sorted(before.items()) if after[i] != v}


def check(folder, method, split, original, logs):
    # jobs also validates the scenario file, V0, resolved config and method set.
    expected = {r['id']:event for _, r, _, _, event in jobs(folder, method, split, original)}
    cases = {c['id']:c for c in json.loads((folder/'scenarios.json').read_text())['cases']}
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    p = load_profile('qbot')
    maps = worlds(p)
    with (folder/'episodes.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['method'] == method]
    before = {r['id']:r['status'] for r in rows}
    after = before.copy()
    for r in rows:
        trace = json.loads((folder/'trajectories'/f"{r['id']}_{method}.json").read_text())
        check_trace(r, cases[r['id']], trace, p, maps[r['world']]['w'], cfg)
    for r in logs:
        i = r['id']
        if (r['method'] != method or r['prior'] != before[i] or expected.pop(i) != r['changes'][0]
                or (r['status'] == 'collision') != (r['clearance_mm'] <= 0)):
            raise ValueError(r)
        after[i] = r['status']
    if expected:
        raise ValueError(f'missing replays {expected}')
    out = dict(fixed=summarize(before), adaptive=summarize(after), changed=changes(before, after),
               point_updates=sum(int(r['corner_point_updates']) for r in rows),
               triggers=len(logs), reruns=logs)
    return out, before, after


def report(q, baseline, tight_dev):
    out = dict(study_sha256=digest(ROOT/'study.yaml'), arms={}, paired={})
    labels = {}
    for split, original, folder, methods in [
            ('dev', False, q/'baseline_dev', ['M0']), ('dev', False, tight_dev, ['M4', 'M5']),
            ('test', True, baseline, ['M0', 'M4', 'M5']), ('test', False, q/'onecell', ['M4', 'M5'])]:
        for m in methods:
            prefix = 'orig' if original and m != 'M0' else split
            key = f'{prefix}_{m}'
            result, before, after = check(folder, m, split, original, read_lines(q/f'{key}.jsonl'))
            out['arms'][key] = result
            labels[key] = [before, after]
    for a, b in [('orig_M4','orig_M5'), ('test_M4','test_M5'), ('orig_M4','test_M4'),
                 ('orig_M5','test_M5'), ('test_M0','orig_M5'), ('test_M0','test_M5')]:
        out['paired'][f'{a}_to_{b}'] = {k:changes(labels[a][j], labels[b][j])
                                       for j,k in enumerate(['fixed','adaptive'])}
    out['shadow'] = json.loads((q/'seam.json').read_text())
    out['switch'] = json.loads((q/'switch_full.json').read_text())
    out['burger_selected'] = read_lines(q/'burger_swap.jsonl')
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('q', type=Path)
    ap.add_argument('baseline', type=Path)
    ap.add_argument('tight_dev', type=Path)
    args = ap.parse_args()
    print(json.dumps(report(args.q, args.baseline, args.tight_dev), indent=2, allow_nan=False))
