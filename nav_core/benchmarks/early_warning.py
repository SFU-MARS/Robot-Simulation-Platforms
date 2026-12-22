"""Score causal margin warnings on strict M4/M5 dev audits. Future labels enter only scoring."""
import argparse
import json
from pathlib import Path
from statistics import median

import yaml

from nav_core.safety.feasibility import FeasibilityMonitor


def score(rows, horizon=1., stale_only=False, forced_only=False):
    monitor = FeasibilityMonitor(horizon_s=horizon)
    warnings = []
    for r in rows:
        signal = monitor.update(r['t'], r['cbf']['h_mm'], r['infeasible'], r['corner_stale'])
        if forced_only and not r['risk']['forced_drop']:
            continue
        if signal['stale_warning' if stale_only else 'warning']:
            warnings.append(r['t'])

    # Count onsets of runs, not individual substeps. Exclude the onset tick.
    onsets = [r['t'] for i, r in enumerate(rows) if r['infeasible'] and (i == 0 or not rows[i-1]['infeasible'])]
    crossings = [r['t'] for r in rows if r['cbf']['crossed'] and r['cbf']['windows_changed']
                 and (r['cbf']['primitive_mm'] is None or r['cbf']['primitive_mm'] >= 0)]

    def ahead(w, t):
        return 0 < t-w <= horizon + 1e-9

    def leads(events):
        return [max((t-w for w in warnings if ahead(w, t)), default=None) for t in events]

    hits = sum(any(ahead(w, t) for t in onsets) for w in warnings)
    negatives = sum(w+horizon <= rows[-1]['t'] + 1e-9 and not any(ahead(w, t) for t in onsets)
                    for w in warnings)
    return dict(ticks=len(rows), warnings=len(warnings), hits=hits, false_ticks=negatives,
                censored=len(warnings)-hits-negatives, onsets=onsets, lead_s=leads(onsets),
                crossings=crossings, crossing_lead_s=leads(crossings))


def summarize(cases):
    total = {k: sum(r[k] for r in cases) for k in ('ticks', 'warnings', 'hits', 'false_ticks', 'censored')}
    for key in ('lead_s', 'crossing_lead_s'):
        values = [v for r in cases for v in r[key]]
        leads = [v for v in values if v is not None]
        total[key] = dict(events=len(values), warned=len(leads), median=median(leads) if leads else None)
    return total


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('runs', type=Path, nargs='+', help='one or more --audit-cbf output directories')
    ap.add_argument('--method', choices=['M4', 'M5'], default='M5')
    ap.add_argument('--horizon', type=float, default=1.)
    ap.add_argument('--stale-only', action='store_true')
    ap.add_argument('--forced-only', action='store_true', help='require observed forced_drop on this decision')
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    results = {}
    for run in args.runs:
        cfg = yaml.safe_load((run/'resolved_config.yaml').read_text())
        if cfg['split'] != 'dev' or not cfg.get('audit_cbf') or cfg['cbf'].get('relax_rate'):
            ap.error(f'expected a strict --audit-cbf dev run at {run}')
        for path in sorted((run/'trajectories').glob(f'*_dev_*_{args.method}.json')):
            if path.stem in results:
                ap.error(f'duplicate case {path.stem}')
            decisions = json.loads(path.read_text())['decisions']
            if args.forced_only and any('forced_drop' not in r.get('risk', {}) for r in decisions):
                ap.error(f'rerun {path.stem} with --audit-cbf to record forced_drop')
            results[path.stem] = score(decisions, args.horizon, args.stale_only, args.forced_only)
    if not results:
        ap.error('no matching dev audits')
    summary = summarize(list(results.values()))
    print(json.dumps(summary, indent=2))
    if args.out:
        with args.out.open('x') as f:
            json.dump(dict(summary=summary, cases=results), f, indent=2, allow_nan=False)
