"""Combine three validated, shifted closed-loop arms and offline diagnostics."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from benchmarks.forward_leak import inputs, witness, worker_inputs, ROBOT
from benchmarks.study_report import check_trace


def first_action(m4, m5):
    for a,b in zip(m4['decisions'],m5['decisions']):
        if a['state']!=b['state'] or a['nominal']!=b['nominal']:
            raise ValueError('mismatched state or MPPI before first change')
        if a['commands']!=b['commands']:
            return round(a['t'],6)
    if m4['trajectory']!=m5['trajectory']:
        raise ValueError('different traces with identical commands')
    return None


def loss(log,p,world):
    decisions=log['decisions']
    def first(pred):
        return next((round(d['t'],6) for d in decisions if pred(d)),None)
    row=dict(first_negative_s=first(lambda d:d['risk']['h_mm']<0),
             first_infeasible_s=first(lambda d:d['infeasible']>0))
    for i,d in enumerate(decisions):
        label=witness(d['state'],world.boxes,p.footprint_radius,p.phys)
        if label in ('joint','single'):
            row.update(block=label,block_s=round(d['t'],6),h_at_block_mm=d['risk']['h_mm'])
            if i:
                prior=decisions[i-1]['risk']
                row.update(previous_h_mm=prior['h_mm'],previous_slack_mm=prior['best_slack_mm'])
            break
    return row


def report(root,pilot_only):
    cfg,cases,pilot=inputs(root)
    p,ws,_=worker_inputs(ROBOT,cfg['effective_sensing_range'])
    sync=root/'M5_sync'
    if json.loads((sync/'inputs.json').read_text())!=dict(config=cfg,cases=cases):
        raise ValueError('wrong sync config or cases')
    evidence=json.loads((root/'evidence.json').read_text())
    if {d['id'] for d in evidence}!={cases[i]['id'] for i in pilot if i!=3}:
        raise ValueError('missing collision evidence')
    rows={}
    for arm in ['M4_shifted','M5_shifted']:
        with (root/arm/'episodes.csv').open() as f:
            rows[arm]={r['id']:r for r in csv.DictReader(f)}
    ids=pilot if pilot_only else range(len(cases))
    records=[]
    for i in ids:
        case=cases[i]
        name=case['id']
        world=ws[case['world']]['w']
        record=dict(id=name,world=case['world'])
        for arm in ['M4_shifted','M5_shifted','M5_sync']:
            trace=json.loads((root/arm/'trajectories'/(name+'_'+arm[:2]+'.json')).read_text())
            r=json.loads((sync/(name+'.json')).read_text()) if arm=='M5_sync' else rows[arm][name]
            if r['id']!=name or r['method']!=arm[:2] or r['world']!=case['world']:
                raise ValueError('wrong record')
            check_trace(r,case,trace,p,world,cfg)
            diag=record[arm]=dict(status=r['status'],time_s=round(float(r['time_s']),5),
                                   min_clearance_mm=round(float(r['min_clearance_m'])*1000,4),
                                   solves=int(r['corner_solves']),unconverged=int(r['corner_unconverged']))
            if arm=='M4_shifted':
                base=trace
            else:
                t=diag['first_change_s']=first_action(base,trace)
                if t is not None:
                    a,b=[tr['decisions'][round(t/p.ctrl_dt)] for tr in (base,trace)]
                    diag['at_change']=dict(h4_mm=a['risk']['h_mm'],h5_mm=b['risk']['h_mm'],
                                          m4_commands=a['commands'],m5_commands=b['commands'])
            if arm=='M5_sync':
                if r['model_delay_s'] or r['corner_stale']:
                    raise ValueError('unexpected delay or pending window')
                diag['point_updates']=r['corner_point_updates']
            if r['status']=='collision':
                diag.update(loss(trace,p,world))
        records.append(record)
    totals={arm:dict(Counter(r[arm]['status'] for r in records)) for arm in records[0] if arm.startswith('M')}
    counts=Counter((r['M4_shifted']['status'],r['M5_sync']['status']) for r in records)
    paired=[dict(m4=a,sync=b,n=n) for (a,b),n in sorted(counts.items())]
    return dict(pilot_only=pilot_only,totals=totals,paired=paired,records=records)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    ap.add_argument('--pilot-only',action='store_true')
    args=ap.parse_args()
    print(json.dumps(report(args.root,args.pilot_only),indent=2,allow_nan=False))
