"""Re-score fixed CPU window records, without solving or touching the original traces.

Run from nav_core: python -m benchmarks.a14_query_tradeoff --out <new directory>
"""
import argparse
import csv
import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np

GROUPS = ('sudden', 'path')
METHODS = ('ell', 'prev', 'cap')
MARGINS = ('2,1', '8,2')
STEPS = (1, 16, 32, 64, 96, 128, 192, 256)
BUDGETS = (5, 10, 20, 40, 80)


def save(path, rows):
    with path.open('x') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def read_group(root, group, hashes):
    """The bracket archive has no state columns. Validate the case, row and actions."""
    a, b = root/'a14-window'/group, root/'a14-bracket'/group
    files = sorted(a.glob('*.json'))
    assert len(files) == 16 and {p.name for p in files} == {p.name for p in b.glob('*.json')}
    pairs = []
    for path in files:
        for p in (path, b/path.name):
            hashes[str(p.relative_to(root))] = hashlib.sha256(p.read_bytes()).hexdigest()
        src = json.loads(path.read_text())
        ref = json.loads((b/path.name).read_text())
        assert src['case'] == ref['case'] == path.stem and len(src['rows']) == len(ref['rows'])
        assert tuple(src['margins']) == MARGINS and tuple(src['budgets']) == STEPS
        for i, (r, v) in enumerate(zip(src['rows'], ref['rows'])):
            f = v['fine']
            assert r['ref'] == v['ref'] == f['picks']['grid4'] and abs(r['h']-v['J']) < 1e-6
            assert all(rec[0] == f['picks'][key] for key, rec in r['arms'].items())
            pairs.append((path.stem, i, r, f))
    assert len(pairs) == {'sudden': 576, 'path': 283}[group]
    return pairs


def score(pairs, key):
    records = [r['arms'][key] for _, _, r, _ in pairs]
    # Original C++ timers are milliseconds rounded per component to 0.001.
    times = np.asarray([v[4:7] for v in records])
    assert np.isfinite(times).all() and times.min() >= 0
    total = np.round(times.sum(axis=1), 3)
    a = np.array([v[0] for v in records])
    ref = np.array([r['ref'] for _, _, r, _ in pairs])
    fine = np.array([f['ref'] for _, _, _, f in pairs])
    valid = np.array([f['J'] > 0 and f['best'] > 0 for _, _, _, f in pairs])
    assert (ref >= 0).all()
    failed = np.array([v[1] for v in records])
    fine_failed = np.array([f['fails'][key] for _, _, _, f in pairs])
    flags = dict(grid4_fail=(ref > 0) & failed, grid4_extra=(ref == 0) & (a > 0),
                 fine_fail=(fine > 0) & valid & fine_failed, fine_extra=(fine == 0) & valid & (a > 0))
    result = dict(n=len(a), median_ms=round(float(np.median(total)), 4),
                  p99_ms=round(float(np.percentile(total, 99)), 5), max_ms=total.max(),
                  over40=int((total > 40).sum()), init_ms=np.median(times[:, 0]),
                  place_copy_ms=np.median(times[:, 1]), sweep_ms=np.median(times[:, 2]),
                  grid4_critical=int((ref > 0).sum()), grid4_nominal=int((ref == 0).sum()),
                  fine_critical=int(((fine > 0) & valid).sum()),
                  fine_nominal=int(((fine == 0) & valid).sum()),
                  fine_archive_critical=int((fine != 0).sum()),
                  fine_archive_fail=int(((fine != 0) & fine_failed).sum()),
                  blocked=int((a < 0).sum()), **{k:int(v.sum()) for k,v in flags.items()})
    return dict(stats=result, flags=flags, actions=a, times=total)


def compare(group, margin, label, left, right, chosen):
    """L-only failures favor R and R-only failures favor L. Never pool correlated states across references."""
    u, v = chosen[(group, margin) + left], chosen[(group, margin) + right]
    row = dict(group=group, margin=margin, comparison=label, L=left[0], K_L=left[1],
               R=right[0], K_R=right[1], n=len(u['actions']),
               same_action=int((u['actions'] == v['actions']).sum()),
               median_R_minus_L_ms=round(float(np.median(v['times']-u['times'])), 4))
    for key, x in u['flags'].items():
        y = v['flags'][key]
        row[key+'_L_only'] = int((x & ~y).sum())
        row[key+'_R_only'] = int((y & ~x).sum())
    return row


def report(root, out):
    hashes, samples, stats, fixed, selection, paired = {}, {}, {}, [], [], []
    for group in GROUPS:
        pairs = read_group(root, group, hashes)
        samples[group] = dict(n=len(pairs), reclassified_to_nominal=sum(
            r['ref'] > 0 and f['ref'] == 0 for _, _, r, f in pairs),
            fine_ineligible=[[name,i] for name,i,_,f in pairs
                             if f['ref'] < 0 or f['J'] <= 0 or f['best'] <= 0])
        for m, k, arm in product(MARGINS, STEPS, METHODS):
            item = score(pairs, f'{arm}|{m}|{k}')
            stats[group,m,arm,k] = item
            fixed.append(dict(group=group, margin=m, arm=arm, K=k, **item['stats']))
        for m, k, left in product(MARGINS, STEPS, ('ell','prev')):
            paired.append(compare(group, m, 'same_K', (left,k), ('cap',k), stats))

    # Descriptive only. Use the same K on both cohorts, selected on time alone.
    for m, budget in product(MARGINS, BUDGETS):
        feasible = {}
        for arm in METHODS:
            choices = [k for k in STEPS if all(stats[g,m,arm,k]['stats']['p99_ms'] <= budget for g in GROUPS)]
            if choices:
                k = max(choices)
                feasible[arm] = (arm, k)
                for group in GROUPS:
                    item = stats[group,m,arm,k]
                    selection.append(dict(group=group, margin=m, budget_ms=budget, arm=arm, K=k,
                                          over_budget=int((item['times'] > budget).sum()), **item['stats']))
        for left in ('ell','prev'):
            if left in feasible and 'cap' in feasible:
                for group in GROUPS:
                    paired.append(compare(group,m,f'p99_{budget}ms',feasible[left],feasible['cap'],stats))

    protocol = dict(samples=samples, references={'grid4':'4 cm, 40 s', 'fine':'2 cm, 12 s (archive defaults)'},
        design='Exact geometry. Single decisions. 4 cm CPU windows. Scoring worlds are precomputed. No closed loop.',
        arms={'ell':'terminal', 'prev':'min(terminal, old 40 s full field)',
              'cap':'prev plus Slide3 on four true sides of one box. No capsule-only arm.'},
        margins='Extra XY cells and heading slices. K is the number of sweeps.',
        timing='Recorded CPU initialize, place and copy, sweep. Stage medians do not add. No allocation, window planning, old-field generation, sensing, geometry, query preparation, gather, decisions or publication.',
        sampling='Sudden states are sampled toward a new box. Path states are selected from MPPI trajectories and scored using pursuit with the nearest box treated as new. State counts are correlated within maps.',
        scoring='Counts. Critical means reference changes nominal to another valid candidate. Fail uses archive margin/fallback rule, including abstentions. Extra counts unnecessary nonnominal actions. Blocked counts all abstentions. Fine eligibility requires positive current and best successor values. fine_archive retains legacy ref != 0 denominator including abstentions.',
        paired='L_only and R_only count discordant samples for each indicator. Positive R_minus_L means R took longer.',
        budgets='Largest measured K per method and margin with empirical solver P99 at or below budget on BOTH groups. No accuracy tuning. Retrospective, excludes end-to-end costs, no deadline guarantee.',
        sha256=hashes)
    out.mkdir(parents=True, exist_ok=False)
    save(out/'fixed.csv',fixed)
    save(out/'budgets.csv',selection)
    save(out/'paired.csv',paired)
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2,sort_keys=True)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('outputs'))
    parser.add_argument('--out', type=Path, required=True)
    opts = parser.parse_args()
    report(opts.root, opts.out)
