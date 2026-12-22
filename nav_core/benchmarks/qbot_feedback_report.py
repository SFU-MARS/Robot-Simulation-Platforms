"""Validate QBot fit and MPPI execution-feedback comparisons against the original traces."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.filter_report import window_rows
from benchmarks.fit_probe import FITS
from benchmarks.qbot_feedback import design, inputs, prefix
from benchmarks.scenarios import ROOT, digest, geometry_hash
from benchmarks.study_report import check_trace
from experiments.filter_batch import worlds
from nav_core.robots import ROBOTS_DIR, load_profile


def totals(rows):
    count = Counter(r['status'] for r in rows.values())
    if set(count) - {'reached','timeout','collision'}:
        raise ValueError(count)
    def total(key):
        return sum(int(r[key] or 0) for r in rows.values())
    n = total('cbf_substeps')
    ticks = total('steps')
    points = total('corner_point_updates')
    return dict(reached=count['reached'], collision=count['collision'], timeout=count['timeout'],
                collision_ids=sorted(i for i,r in rows.items() if r['status']=='collision'),
                timeout_ids=sorted(i for i,r in rows.items() if r['status']=='timeout'),
                steps=ticks, modified=total('modified_periods'),
                strict_failures=total('cbf_infeasible'), substeps=n,
                failures_per_1000=round(1000*total('cbf_infeasible')/n, 3) if n else None,
                solves=total('corner_solves'), unconverged=total('corner_unconverged'),
                points=points, points_per_tick=round(points/ticks),
                min_clearance_mm=round(1000*min(float(r['min_clearance_m']) for r in rows.values()), 3))


def changes(a, b):
    if a.keys() != b.keys():
        raise ValueError('inconsistent sets')
    return {i:[r['status'], b[i]['status']] for i,r in a.items() if r['status'] != b[i]['status']}


def verify(folder, split, method, fit, p, maps, replication=False):
    cfg, data, rows = inputs(folder, split, method, FITS[fit], replication)
    for case in data['cases']:
        name = case['id']
        trace = json.loads((folder/'trajectories'/f'{name}_{method}.json').read_text())
        world = maps[case['world']]['w']
        if geometry_hash(world) != data['worlds'][case['world']]:
            raise ValueError(f'map mismatch {name}')
        check_trace(rows[name], case, trace, p, world, cfg)
        window_rows(rows[name], trace, p)
    return rows


def feedback(folder, baseline, originals, split, method, full, p, maps, support=False, replication=False):
    cfg, data, _ = inputs(baseline, split, method, FITS['support' if support else 'tight'], replication)
    spec = (design(split, full_support=method) if full and support
            else design(split, method if full else None, support))
    cases = {c['id']:c for c in data['cases']}
    ids = list(cases) if full or split=='dev' else [data['cases'][i]['id'] for i in spec['diagnostic_ids']]
    settings = yaml.safe_load((folder/'settings.yaml').read_text())
    if (settings['controller'] != spec or settings['study'] != cfg or settings['ids'] != ids
            or settings['split'] != split or settings['manifest_sha256'] != digest(baseline/'scenarios.json')
            or settings['v0_sha256'] != digest(ROBOTS_DIR.parent/p.base_value)):
        raise ValueError(f'bad settings {folder}')
    groups = {a:{} for a in spec['arms']}
    with (folder/'episodes.csv').open() as f:
        for row in csv.DictReader(f):
            a,i = row['arm'],row['id']
            source = originals[i]
            if (i in groups[a] or i not in ids or row['world'] != cases[i]['world'] or row['method'] != method
                    or row['prior'] != source['status']):
                raise ValueError(f'invalid record {a} {i}')
            name = f'{i}_{method}.json'
            orig = json.loads((baseline/'trajectories'/name).read_text())
            reuse = a=='A' or not any(d['modified'] for d in orig['decisions'][:-1])
            if row['reused'] != str(reuse):
                raise ValueError(f'incorrect replay disposition {a} {i}')
            if reuse:
                if any(row[k]!=v for k,v in source.items()) or int(row['feedback_count']):
                    raise ValueError('reused row changed')
            else:
                t = json.loads((folder/a/name).read_text())
                prefix(orig['decisions'], t['decisions'])
                check_trace(row, cases[i], t, p, maps[row['world']]['w'], cfg)
                window_rows(row, t, p)
                # A terminal event exactly on a boundary does not trigger feedback.
                n = sum(d['modified'] for d in t['decisions'] if d['t']+p.ctrl_dt < float(row['time_s'])-1e-8
                        or row['status']=='timeout')
                if n != int(row['feedback_count']):
                    raise ValueError(f'wrong feedback count {a} {i}')
            groups[a][i] = row
    if any(set(g) != set(ids) for g in groups.values()):
        raise ValueError(f'incomplete {folder}')
    return groups


def report(out, base, tight, dev):
    p = load_profile('qbot')
    maps = worlds(p)
    labels = {'M0':verify(base, 'test', 'M0', 'base', p, maps)}
    trials = {}
    for method in ['M4','M5']:
        for fit, folder in [('base',base), ('tight',tight), ('support',out/'support')]:
            labels[fit+'_'+method] = verify(folder, 'test', method, fit, p, maps)
        full = feedback(out/('last'+method[-1]), tight, labels['tight_'+method], 'test', method, True, p, maps)
        labels['last_'+method] = full['D']
    for batch,folder,split,rows in [('dev',dev,'dev',verify(dev, 'dev', 'M5', 'tight', p, maps)),
                                    ('focus',tight,'test',labels['tight_M5'])]:
        groups = feedback(out/batch, folder, rows, split, 'M5', False, p, maps)
        trials[batch] = {a:dict(**totals(g), changes=changes(groups['A'],g),
                               reruns=sum(r['reused']=='False' for r in g.values()),
                               cases={i:dict(status=r['status'], time_s=round(float(r['time_s']),3),
                                             feedback=int(r['feedback_count'])) for i,r in g.items()})
                         for a,g in groups.items()}
        if batch=='focus':
            for i, r in groups['D'].items():
                other = labels['last_M5'][i]
                for field in ('status','time_s','path_m','modified_periods','cbf_infeasible','min_clearance_m'):
                    if r[field]!=other[field]:
                        raise ValueError(f'D repeat mismatch {i} {field}')
    combined = feedback(out/'combined', out/'support', labels['support_M5'], 'test','M5',False,p,maps,
                        support=True)['D']
    trials['combined'] = dict(**totals(combined), cases={i:dict(status=r['status'],prior=r['prior'],
                                time_s=round(float(r['time_s']),3),feedback=int(r['feedback_count']))
                                for i,r in combined.items()})
    pairs = [('M0',f'{fit}_M5') for fit in ['base','tight','support','last']]
    pairs += [(f'{fit}_M4',f'{fit}_M5') for fit in ['base','tight','support','last']]
    pairs += [(f'{a}_{m}',f'{b}_{m}') for m in ['M4','M5']
              for a,b in [('base','support'),('tight','support'),('tight','last')]]
    return dict(study_sha256=digest(ROOT/'study.yaml'), feedback_sha256=digest(ROOT/'qbot_feedback.yaml'),
                test_manifest_sha256=digest(base/'scenarios.json'),
                reused={m:sum(r['reused']=='True' for r in labels['last_'+m].values()) for m in ('M4','M5')},
                test={k:totals(v) for k,v in labels.items()},
                comparisons={a+'_to_'+b:changes(labels[a],labels[b]) for a,b in pairs},
                feedback=trials)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for name in ['out','base','tight','dev']:
        ap.add_argument(name, type=Path)
    args = ap.parse_args()
    print(json.dumps(report(args.out, args.base, args.tight, args.dev), indent=2, allow_nan=False))
