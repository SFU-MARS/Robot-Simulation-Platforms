"""Verify seed 43 runs, time budgets and Burger losses. Keep matched arms separate."""
import argparse
from collections import Counter
import csv
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.loss_probe import probe
from benchmarks.paired import compare
from benchmarks.qbot_feedback_report import changes, totals
from benchmarks.run import common_study
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import load_study


def summary(rows):
    group = {r['id']: r for r in rows}
    if len(group) != 120 or any(r['error'] for r in rows):
        raise ValueError('expected all 120 valid episodes')
    times = [float(r['time_s']) for r in rows if r['status']=='reached']
    return dict(**totals(group), arrival_s_median_p95_max=np.round(
        np.percentile(times, [50, 95, 100]), 3).tolist() if times else None,
        arrivals_after_90s=sum(t > 90 + 1e-8 for t in times),
        timeout_tail={r['id']: dict(progress_m=round(r['tail10_progress_m'], 5),
                                   modified=r['tail10_modified'], goal_m=round(r['final_goal_m'], 4))
                      for r in rows if r['status']=='timeout'},
        by_family={f: dict(Counter(r['status'] for r in rows if r['family']==f))
                   for f in sorted({r['family'] for r in rows})})


def feedback_check(row, trace, profile):
    # Feedback never affects decisions in an already terminated episode.
    completed = trace['decisions'] if row['status'] == 'timeout' else trace['decisions'][:-1]
    if trace['feedback_count'] != sum(d['modified'] for d in completed):
        raise ValueError('feedback count mismatch')


def loss(job):
    folder, row = job
    end = round(float(row['time_s']), 5)
    tail = [s for s in probe(folder, row['id']) if s['t'] < end]
    # Never count a full planned step past contact as an executed negative successor.
    neg = next((r for r in tail if r['h_mm'] < 0), None)
    fail = next((r for r in tail if r['slack_mm'] < 0), None)
    crossing = next((r for r in tail if r['t']+.05 <= end+1e-9 and r['h_mm'] >= 0
                     and r['selected_mm'] < 0), None)
    revision = next((r for r in tail if r['h_mm'] < 0 <= r['h_mm']-r['map_delta_mm']), None)
    bank = next((r for r in tail if r['turn_gap_mm'] < 0), None)
    # Best physical clearance within the finite one-switch search at the first
    # strictly nonnegative h with no nonnegative dense-grid successor.
    cliff = next((r for r in tail if r['t']+.05 <= end+1e-9 and r['h_mm'] >= 0 and
                  r['dense_mm'] is not None and r['dense_mm'] < 0), None)

    def event(r):
        if r is None:
            return None
        keys = ('t', 'h_mm', 'raw_mm', 'map_delta_mm', 'best_mm', 'dense_mm', 'selected_mm',
                'slack_mm', 'turn_gap_mm', 'clearance_mm')
        return {k: round(r[k], 5) if r[k] is not None else None for k in keys}
    return dict(id=row['id'], world=row['world'], impact_s=end, start_s=tail[0]['t'],
                no_dense_nonnegative=event(cliff),
                model_turn_mm=cliff['modeled_turn_gap_mm'] if cliff else None,
                failures_planned=int(row['cbf_infeasible']), failure=event(fail),
                first_negative_start=event(neg), within_step=event(crossing),
                new_scene=event(revision), no_clear_tested_turn=event(bank),
                final_step_start=event(tail[-1]))


def compare_mean(root, method):
    """Directly compare each checked QBot feedback trajectory with the two extensions enabled."""
    source = root/('support'+method[-1])
    with (source/'episodes.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['arm']=='D_mean']
    data = json.loads((root/'qbot_common/scenarios.json').read_text())
    if (json.loads((root/'support/scenarios.json').read_text()) != data or len(rows)!=120 or
            {r['id'] for r in rows} != {c['id'] for c in data['cases']}):
        raise ValueError('mismatched mean cohorts')
    changed = []
    for r in rows:
        name = r['id']+'_'+method+'.json'
        origin = root/'support/trajectories' if r['reused']=='True' else source/'D_mean'
        left = json.loads((origin/name).read_text())
        right = json.loads((root/'qbot_common/trajectories'/name).read_text())
        if (left['trajectory'] != right['trajectory'] or
                any([d[k] for d in left['decisions']] != [d[k] for d in right['decisions']]
                    for k in ('nominal','commands'))):
            changed.append(r['id'])
    return dict(checked=len(rows), changed_trajectory_or_commands=changed)


def report(root, robot, variant, workers):
    common = variant=='common'
    original = variant=='original'
    folder = root/(robot+'_'+variant)
    if robot=='qbot' and original:
        folder = root/'m0'
    config = None
    if variant=='extended':
        if robot!='burger':
            raise ValueError('extended-only is a Burger comparison')
        config = root/'configs/cone.yaml'
        cfg = common_study()
        del cfg['executed_feedback']
        del cfg['safety']['short_face_support'], cfg['safety']['face_tol_cells']
        if cfg != yaml.safe_load(config.read_text()):
            raise ValueError('expected both extensions at zero reserve')
    arms = (['M0','M4','M5'] if robot=='burger' else ['M0']) if original else ['M4','M5']
    rows = load_study(folder, robot, arms, feedback_check if common else None,
                      config=config, replication=True, common=common)
    groups = {arm: [r for r in rows if r['method']==arm] for arm in arms}
    result = dict(seed=43, robot=robot, variant=variant,
                  manifest_sha256=digest(ROOT/'scenarios'/'seed43'/f'{robot}_test.json'),
                  results={arm:summary(group) for arm,group in groups.items()},
                  paired=list(compare(rows)))
    if robot=='qbot' and common:
        result['versus_support_mean'] = {m:compare_mean(root, m) for m in arms}
    if 'M5' in arms:
        left, right = [{r['id']: r for r in groups[m]} for m in ('M4','M5')]
        result['changes'] = changes(left, right)
        if robot=='burger':
            jobs = [(folder, r) for r in groups['M5'] if r['status']=='collision']
            with ProcessPoolExecutor(workers) as pool:
                result['collision_audit'] = list(pool.map(loss, jobs))
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('robot', choices=['qbot','burger'])
    ap.add_argument('variant', choices=['original','extended','common'])
    ap.add_argument('--workers', type=int, default=2)
    args = ap.parse_args()
    print(json.dumps(report(args.root, args.robot, args.variant, args.workers), indent=2, allow_nan=False))
