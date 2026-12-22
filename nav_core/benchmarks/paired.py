"""Within-case comparisons. Run with python -m benchmarks.paired outputs/RUN."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.stats import binomtest


DEFAULT_PAIRS = (('M2', 'M3'), ('M4', 'M5'), ('M6', 'M7'), ('B_hj', 'M6'))


def compare(rows, pairs=DEFAULT_PAIRS):
    groups = {}
    for row in rows:
        cases = groups.setdefault(row['method'], {})
        if row['id'] in cases:
            raise ValueError('duplicate scenario within method')
        cases[row['id']] = row
    for before, after in pairs:
        if before not in groups or after not in groups:
            continue
        a, b = groups[before], groups[after]
        if a.keys() != b.keys():
            raise ValueError('unmatched scenarios')
        result = dict(before=before, after=after, pairs=len(a))
        for status in ('reached', 'collision'):
            left = {k for k, r in a.items() if r['status'] == status}
            right = {k for k, r in b.items() if r['status'] == status}
            n = len(left ^ right)
            result[status+'_before_only'] = len(left - right)
            result[status+'_after_only'] = len(right - left)
            result[status+'_p'] = binomtest(len(right-left), n).pvalue if n else 1.0
        both = [k for k in a if a[k]['status'] == b[k]['status'] == 'reached']
        result['joint_arrivals'] = len(both)
        for key in ('time_s', 'path_m'):
            result['median_delta_'+key] = (float(np.median([float(b[k][key])-float(a[k][key])
                                                           for k in both])) if both else None)
        yield result


if __name__ == '__main__':
    from benchmarks.run import write_rows

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    args = ap.parse_args()
    with (args.run/'episodes.csv').open() as f:
        rows = list(compare(csv.DictReader(f)))
    if not rows:
        ap.error('no comparison with both methods present')
    write_rows(args.run/'paired.csv', rows)
