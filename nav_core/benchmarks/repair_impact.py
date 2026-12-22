"""Paired analysis of delayed repair and one-decision, same-scan refreshes."""
import argparse
from collections import Counter
import json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from benchmarks.forward_report import ROBOT, divergence
from benchmarks.forward_snapshot import snapshot
from benchmarks.paired import compare
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import load_study


def paired_prefix(left, right, dt):
    """Only compare h on common states, including the first differing decision."""
    first = divergence(left, right, dt)['first_difference']
    n = first['tick'] if first else len(left['decisions'])
    a,b = [np.array([d['risk']['h_mm'] for d in t['decisions'][:n]], dtype=float)
           for t in (left,right)]
    if not np.isfinite([a,b]).all() or (b > a+1e-6).any():
        raise ValueError('missing margin or repair raised h on a shared state')
    return dict(ticks=n, h_reduced=bool((a-b > 1e-6).any()),
                sign_changed=bool(((a>=0)&(b<0)).any()), first=first)


def fresh_label(first, row):
    """Compare both applied substeps at identical state, proposal and mapping input."""
    def same(a, b):
        return np.shape(a) == np.shape(b) and np.allclose(a, b, atol=1e-9, rtol=0)
    if (row['mode'] != 'shifted' or row['t'] != first['t'] or
            not same(row['nominal'],first['nominal'])):
        raise ValueError('different proposal or decision')
    for m in ('m4','m5'):
        if not same(row[m]['commands'],first[m+'_commands']) or not same(row[m]['h_mm'],first[m+'_h_mm']):
            raise ValueError('mismatched reference action or margin')
    if not row['fresh']['converged'] or not row['m5']['converged']:
        return 'unconverged'
    u = row['fresh']['commands']
    if same(u,first['m4_commands']):
        return 'matches_M4'
    if same(u,first['m5_commands']):
        return 'matches_M5'
    return 'different_from_both'


def analyze(root, workers=4, snapshots=None):
    manifest = ROOT/'scenarios/seed43/qbot_forward_test.json'
    report = json.loads((root/'report.json').read_text())
    if report['manifest_sha256'] != digest(manifest):
        raise ValueError('wrong report')
    data = {}
    for mode in ('shifted','last','mean'):
        rows, details = [], {}
        def verify(row, trace, profile):
            if row['method'] == 'M5':
                key = row['id']
                left = root/('M4_'+mode)/'trajectories'/(key+'_M4.json')
                d = paired_prefix(json.loads(left.read_text()),trace,profile.ctrl_dt)
                rec = report['diagnostics'][mode][key]
                if d['first'] != rec['first_difference']:
                    raise ValueError('unmatched trace')
                details[key] = dict(d, window_seen=bool(rec['windows_seen']))
        for method in ['M4','M5']:
            rows.extend(load_study(root/(method+'_'+mode), ROBOT, [method], verify, replication=True,
                                   common=True, feedback=mode))
        left,right = [{r['id']:r for r in rows if r['method']==m} for m in ('M4','M5')]
        for key,d in details.items():
            d.update(m4=left[key]['status'],m5=right[key]['status'])
        common = [k for k,d in details.items() if d['m4']==d['m5']=='reached']
        deltas = {}
        for name,field,scale in [('arrival_s','time_s',1.),('min_clearance_mm','min_clearance_m',1000.)]:
            x = np.array([scale*(float(right[k][field])-float(left[k][field])) for k in common])
            deltas[name] = dict(n=len(common),mean=float(x.mean()),median=float(np.median(x)),
                                higher=int((x>1e-6).sum()),lower=int((x< -1e-6).sum()))
        group = list(details.values())
        changed = [v for v in group if v['first']]
        data[mode] = dict(paired=next(compare(rows)),joint_arrival_deltas=deltas,
            window_seen=sum(v['window_seen'] for v in group),h_reduced=sum(v['h_reduced'] for v in group),
            sign_changed=sum(v['sign_changed'] for v in group),actions_changed=len(changed),
            negative_at_divergence=sum(v['first']['m5_h_mm']<0 for v in changed),
            outcomes_changed=sum(v['m4']!=v['m5'] for v in group),cases=details)
    changed = {k:v for k,v in data['shifted']['cases'].items() if v['first']}
    if snapshots is None:
        cases = json.loads(manifest.read_text())['cases']
        tasks = [(root, 'shifted', c) for c in cases if c['id'] in changed]
        with ProcessPoolExecutor(workers) as pool:
            snapshots = list(pool.map(snapshot, tasks))
    if len(snapshots)!=len(changed) or {s['id'] for s in snapshots}!=changed.keys():
        raise ValueError('expected exactly all changed shifted cases')
    for s in snapshots:
        row = changed[s['id']]
        row['fresh_label'] = fresh_label(row['first'],s)
        row['fresh'] = s['fresh']
        row['window_ages_s'] = s['ages_s']
    data['shifted']['fresh_at_divergence'] = Counter(v['fresh_label'] for v in changed.values())
    return dict(robot=ROBOT, seed=43, manifest_sha256=digest(manifest),
                v0_sha256=report['v0_sha256'], modes=data)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--workers',type=int,default=4)
    args = parser.parse_args()
    print(json.dumps(analyze(args.root, args.workers), indent=2, allow_nan=False))
