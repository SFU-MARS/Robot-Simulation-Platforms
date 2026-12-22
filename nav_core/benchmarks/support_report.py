"""Check frozen support/feedback traces and summarize paired changes within one seed."""
import argparse
import json
from pathlib import Path

from benchmarks.qbot_feedback_report import changes, feedback, totals, verify
from benchmarks.scenarios import ROOT, digest
from experiments.filter_batch import worlds
from nav_core.robots import load_profile


def report(baseline, support, out, replication=False):
    p = load_profile('qbot')
    maps = worlds(p)
    arms = {'M0': verify(baseline, 'test', 'M0', 'base', p, maps, replication)}
    pairs = []
    for method in ('M4', 'M5'):
        source = verify(support, 'test', method, 'support', p, maps, replication)
        arms[method] = source
        groups = feedback(out/('support'+method[-1]), support, source, 'test', method,
                          True, p, maps, support=True, replication=replication)
        for key, group in groups.items():
            name = method+'_'+key
            arms[name] = group
            pairs.extend([(method, name), ('M0', name)])
        pairs.append((method+'_D', method+'_D_mean'))
    pairs.extend([('M4'+suffix, 'M5'+suffix) for suffix in ('', '_D', '_D_mean')])
    return dict(seed=43 if replication else 42, study_sha256=digest(ROOT/'study.yaml'),
                feedback_sha256=digest(ROOT/'qbot_feedback.yaml'),
                manifest_sha256=digest(baseline/'scenarios.json'),
                results={k: totals(v) for k, v in arms.items()},
                reruns={k: sum(r.get('reused') == 'False' for r in v.values())
                        for k, v in arms.items() if '_D' in k},
                cases={name: {i: dict(status=r['status'], time_s=round(float(r['time_s']), 3),
                                      modified=int(r['modified_periods']), strict_failures=int(r['cbf_infeasible'] or 0),
                                      clearance_mm=round(float(r['min_clearance_m'])*1000, 3))
                              for i, r in rows.items() if replication or r['status'] != 'reached' or i.endswith(('_058', '_080'))}
                       for name, rows in arms.items()},
                comparisons={a+'_to_'+b: changes(arms[a], arms[b]) for a, b in pairs})


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('baseline', type=Path)
    ap.add_argument('support', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--replication', action='store_true', help='require seed 43 in every arm')
    args = ap.parse_args()
    print(json.dumps(report(args.baseline, args.support, args.out, args.replication), indent=2, allow_nan=False))
