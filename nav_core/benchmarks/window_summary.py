"""Count fixed-scene candidate crossings, requiring complete M5 coverage."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def changed(e, other):
    return not np.allclose(e['actual']['u'], e[other]['u'], atol=1e-9, rtol=0)


def summary(root, robot):
    with (root/robot/'episodes.csv').open() as f:
        rows = {r['id']: r for r in csv.DictReader(f) if r['method'] == 'M5'}
    cases = json.loads((root/robot/'scenarios.json').read_text())['cases']
    if len(rows) != len(cases) or set(rows) != {c['id'] for c in cases}:
        raise ValueError('incomplete M5 cohort')
    events = []
    for name, r in rows.items():
        data = json.loads((root/'boundary'/f'{name}.json').read_text())
        if (name != data['id'] or data['jobs'] != int(r['corner_solves'])
                or data['periods'] != int(r['steps']) or data['substeps'] != int(r['cbf_substeps'])):
            raise ValueError(f'incomplete case {name}')
        events.extend(dict(id=name, **e) for e in data['events'])
    entry = [e for e in events if e['entry']]
    diff = [e for e in entry if changed(e, 'without_entry')]
    lost = [e for e in entry if e['actual']['fail'] and not e['without_entry']['fail']]
    lost_diff = [e for e in lost if changed(e, 'without_entry')]

    def count(group):
        return [len(group), len({e['id'] for e in group})]

    return dict(episodes=len(rows), substeps=sum(int(r['cbf_substeps']) for r in rows.values()),
                failures=sum(int(r['cbf_infeasible']) for r in rows.values()),
                entry=count(entry), exit=count([e for e in events if e['exit']]),
                changed_entry=count(diff),
                changed_exit=count([e for e in events if e['exit'] and changed(e, 'without_exit')]),
                lost=count(lost), lost_changed=count(lost_diff),
                lost_all_positive=count([e for e in lost_diff if e['worst_next_mm'] > 0]),
                lost_negative_best=count([e for e in lost_diff if e['best_next_mm'] < 0]),
                restored_by_continuation=count([e for e in lost_diff if not e['continued']['fail']]),
                changed_by_relaxation=count([e for e in lost_diff if changed(e, 'relaxed')]),
                changed_by_outcome={s: sorted({e['id'] for e in diff if rows[e['id']]['status'] == s})
                                    for s in ('collision', 'timeout', 'reached')})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps({r:summary(args.root, r) for r in ('burger', 'qbot')}, indent=2))
