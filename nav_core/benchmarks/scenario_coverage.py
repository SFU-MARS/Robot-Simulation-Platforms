"""Build and audit a second, separate set of feasible pairs without evaluating policies."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.scenarios import ROOT, digest, generate, validate_set
from experiments.filter_batch import worlds
from nav_core.robots import load_profile


def tag(case, world, radius, resolution):
    """Geometric proxies only. Signed distance is 1-Lipschitz along the chord."""
    start = np.array(case['start'])
    delta = np.array(case['goal']) - start[:2]
    length = np.linalg.norm(delta)
    n = max(1, int(np.ceil(length / .005)))
    xy = np.linspace(start[:2], case['goal'], n+1)
    gap = float(world.distance(xy).min() - radius)
    angle = np.arctan2(delta[1], delta[0]) - start[2]
    error = np.degrees(np.abs(np.arctan2(np.sin(angle), np.cos(angle))))
    if gap - length/(2*n) >= resolution and error <= 45:
        return 'clear_aligned'
    if gap <= 0:
        return 'blocked_away' if error >= 90 else 'blocked_other'
    return 'other'


def check_disjoint(old, new):
    def keys(cases):
        return {(c['world'], tuple(c['start'][:2]), tuple(c['goal'])) for c in cases}

    if len(keys(new)) != len(new) or keys(old) & keys(new):
        raise ValueError('repeated position pair')
    for field in ('scenario_seed', 'mppi_seed', 'lidar_seed'):
        values = {c[field] for c in new}
        if len(values) != len(new) or values.intersection(c[field] for c in old):
            raise ValueError('repeated ' + field)


def audit(robot, directory, build):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    p = load_profile(robot)
    ws = worlds(p)
    base = ROOT/'scenarios'
    old = []
    for split in ('dev', 'test'):
        data = json.loads((base/f'{robot}_{split}.json').read_text())
        validate_set(data, p, cfg, split)
        old.extend(data['cases'])
    cfg43 = dict(cfg, seed=43)
    dest = directory/f'{robot}_test.json'
    if build:
        new = generate(p, cfg43, 'test')
        new['seed'] = cfg43['seed']
        validate_set(new, p, cfg43, 'test')
        check_disjoint(old, new['cases'])
        directory.mkdir(exist_ok=True, parents=True)
        with dest.open('x') as f:
            json.dump(new, f, indent=2, allow_nan=False)
            f.write('\n')
    new = json.loads(dest.read_text())
    if new['seed'] != 43:
        raise ValueError('wrong replication seed')
    validate_set(new, p, cfg43, 'test')
    check_disjoint(old, new['cases'])
    for seed, path, dataset in [(cfg['seed'], base/f'{robot}_test.json', data), (43, dest, new)]:
        cases = dataset['cases']
        tags = {c['id']: tag(c, ws[c['world']]['w'], p.footprint_radius, p.map.resolution)
                for c in cases}
        times = [len(c['reference'])*cfg['robots'][robot]['reference_dt'] for c in cases]
        yield dict(robot=robot, seed=seed, sha256=digest(path), rejected=dataset['rejected'],
                   worlds=dict(Counter(c['world'] for c in cases)), counts=dict(Counter(tags.values())),
                   reference_s_min_median_max=[min(times), float(np.median(times)), max(times)], tags=tags)


def original_outcomes(summary, folder):
    """Attach the original study only after matching the entire scenario manifest."""
    manifest = ROOT/'scenarios'/f"{summary['robot']}_test.json"
    if summary['seed'] != 42 or json.loads((folder/'scenarios.json').read_text()) != json.loads(manifest.read_text()):
        raise ValueError('not the original test set')
    with (folder/'episodes.csv').open() as f:
        rows = list(csv.DictReader(f))
    groups = {}
    for method in ('M0', 'M5'):
        selected = [r for r in rows if r['method'] == method]
        if Counter(r['id'] for r in selected) != Counter(summary['tags'].keys()):
            raise ValueError('incomplete study arm')
        outcomes = {tag_name: Counter() for tag_name in summary['counts']}
        for r in selected:
            if r['status'] not in ('reached', 'collision', 'timeout') or r['error']:
                raise ValueError('failed simulation')
            outcomes[summary['tags'][r['id']]][r['status']] += 1
        groups[method] = outcomes
    return groups


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--generate', action='store_true')
    ap.add_argument('--directory', type=Path, default=ROOT/'scenarios'/'seed43')
    ap.add_argument('--original', type=Path, help='root of original all-filter logs, optional')
    args = ap.parse_args()
    results = [r for robot in ('burger', 'qbot') for r in audit(robot, args.directory, args.generate)]
    if args.original:
        for row in results:
            if row['seed'] == 42:
                row['original'] = original_outcomes(row, args.original/row['robot'])
    print(json.dumps(results, indent=2))
