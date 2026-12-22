"""Aggregate matched sweeps and all warning-positive reruns. Exclude incomplete cohorts."""
import argparse
from collections import Counter
import json
from pathlib import Path

from benchmarks.turn_intervention import warning


def load_rows(path):
    rows = list(map(json.loads, path.read_text().splitlines()))
    result = {r['id']: r for r in rows}
    if len(result) != len(rows):
        raise ValueError(f'duplicate case in {path}')
    return result


def summarize(records, actions, fixed):
    first = {k: next((f['t'] for f in d['flags'] if warning(f, fixed)), None) for k, d in records.items()}
    triggered = {k for k, t in first.items() if t is not None}
    if set(actions) != triggered:
        raise ValueError('warning/rerun cohort mismatch')
    before = {k: d['status'] for k, d in records.items()}
    after = before.copy()
    for k, r in actions.items():
        if r['first_warning'] != first[k] or r['original'] != before[k]:
            raise ValueError(f'wrong initial warning or status for {k}')
        after[k] = r['status']
    return dict(warned=dict(Counter(before[k] for k in sorted(triggered))),
                first_warning_lead_s={k:round(records[k]['end']-first[k], 5) for k in sorted(triggered)
                                      if before[k] == 'collision'},
                changed_cases=sum(r['changes'] > 0 for r in actions.values()),
                combined=dict(Counter(after.values())), reruns=list(actions.values()))


def report(root):
    results = {}
    cohorts = {}
    for label in ('original4', 'original5', 'extended4', 'extended5'):
        records = load_rows(root/f'{label}_audit.jsonl')
        if set(records) != {f'burger_test_{i:03d}' for i in range(120)}:
            raise ValueError('incomplete cohort')
        if any(d['method'] != 'M'+label[-1] or d['extension'] != label.startswith('extended')
               for d in records.values()):
            raise ValueError('incorrect arm')
        cohorts[label] = records
        hits = [h for r in records.values() for h in r['hits']]
        collisions = {}
        for k, r in records.items():
            if r['status'] != 'collision':
                continue
            first = next((x for x in r['flags'] if warning(x, True)), None)
            nearest = next((x for x in reversed(r['flags']) if warning(x, True)), None)
            collisions[k] = dict(contact=r['contact'], end=r['end'],
                                 first_fixed=first, last_lead_s=round(r['end']-nearest['t'], 5) if nearest else None,
                                 first_certain=next((h for h in r['hits'] if h['certain']), None))
        action = 'action_original' if label.startswith('original') else 'action'
        results[label] = dict(status=dict(Counter(r['status'] for r in records.values())), collisions=collisions,
                              executed=sum(r['executed'] for r in records.values()),
                              certain_episodes=dict(Counter(r['status'] for r in records.values()
                                                            if any(h['certain'] for h in r['hits']))),
                              uncertain_steps=sum(not h['certain'] for h in hits),
                              hidden_steps=sum(h['certain'] and h['ends_clear'] for h in hits),
                              hidden_cases=[k for k, r in records.items()
                                            if any(h['certain'] and h['ends_clear'] for h in r['hits'])],
                              rolling=summarize(records, load_rows(root/f'{action}{label[-1]}.jsonl'), False),
                              fixed=summarize(records, load_rows(root/f'{label}_fixed.jsonl'), True))
    for key, a, b in [('original', 'original4', 'original5'), ('extended', 'extended4', 'extended5'),
                      ('primitive_only', 'original4', 'extended4')]:
        moves = {}
        for k, left in cohorts[a].items():
            right = cohorts[b][k]
            if left['status'] != right['status']:
                moves.setdefault(left['status']+' -> '+right['status'], []).append(k)
        results[key] = moves
    for label, file in [('original', 'changed_original'), ('extended', 'changed')]:
        rows = load_rows(root/f'{file}.jsonl')
        if set(rows) != {k for change, names in results[label].items()
                         if change.startswith('reached ->') for k in names}:
            raise ValueError('missing regression counterfactual')
        results[label+'_commands'] = rows
    results['timeout'] = json.loads((root/'timeout.json').read_text())
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps(report(args.root), indent=2, allow_nan=False))
