"""Separate Burger fitting from MPPI feedback on all matched seed 43 cases."""
import argparse
import json
from pathlib import Path

import yaml

from benchmarks.paired import compare
from benchmarks.qbot_feedback_report import changes
from benchmarks.replication_report import feedback_check, summary
from benchmarks.run import common_study
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import load_study


def no_feedback(row, trace, profile):
    if 'feedback_count' in trace:
        raise ValueError('expected unmodified shifted MPPI')


def report(base, shifted, last):
    config = base/'configs/cone.yaml'
    expected = common_study(feedback='shifted')
    # extract_obstacles uses exactly 1.5 cells when the override is absent.
    del expected['safety']['short_face_support'], expected['safety']['face_tol_cells']
    if yaml.safe_load(config.read_text()) != expected:
        raise ValueError('not the matched extension baseline')
    groups = {
        'standard_shifted': load_study(base/'burger_extended', 'burger', config=config,
                                       replication=True, on_trace=no_feedback),
        'support_shifted': load_study(shifted, 'burger', common=True, feedback='shifted',
                                     replication=True, on_trace=no_feedback),
        'support_last': load_study(last, 'burger', common=True, feedback='last',
                                   replication=True, on_trace=feedback_check),
        'support_mean': load_study(base/'burger_common', 'burger', common=True,
                                  replication=True, on_trace=feedback_check),
    }
    arms = {}
    paired = {}
    for label, rows in groups.items():
        for method in ('M4', 'M5'):
            arms[label+'_'+method] = {r['id']:r for r in rows if r['method']==method}
    for method in ('M4', 'M5'):
        for effect, before, after in [('fit', 'standard_shifted', 'support_shifted'),
                                      ('last', 'support_shifted', 'support_last'),
                                      ('mean', 'support_shifted', 'support_mean')]:
            a, b = arms[before+'_'+method], arms[after+'_'+method]
            rows = [dict(r, method=k) for k,g in [(before,a),(after,b)] for r in g.values()]
            paired[effect+'_'+method] = dict(next(compare(rows, [(before,after)])), changes=changes(a,b))
    paired['repair'] = dict(next(compare(groups['support_shifted'])),
                            changes=changes(arms['support_shifted_M4'], arms['support_shifted_M5']))
    return dict(seed=43, robot='burger', manifest_sha256=digest(ROOT/'scenarios/seed43/burger_test.json'),
                results={k:summary(list(v.values())) for k,v in arms.items()}, paired=paired)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('replication', type=Path)
    ap.add_argument('shifted', type=Path)
    ap.add_argument('last', type=Path)
    args = ap.parse_args()
    print(json.dumps(report(args.replication, args.shifted, args.last), indent=2, allow_nan=False))
