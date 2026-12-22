"""Separate the effect of speed domain/table and seed radius on identical windows."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

from benchmarks.forward_windows import load_profile, load_v0, ROBOTS_DIR, scans


def matched(index):
    p = load_profile('qbot_forward')
    fwd = load_v0(ROBOTS_DIR.parent/p.base_value)
    old = load_v0(ROBOTS_DIR.parent/load_profile('qbot').base_value)
    case,faces,spec,corner = next(r for r in scans(p,fwd,legacy=False) if r[0]['id'].endswith(f'_{index:03}'))
    g = spec.grid
    rows = []
    for v0,radius in ((old,.6),(old,1.6),(fwd,.6),(fwd,1.6)):
        grid = type(g).around(g.center,g.half,g.dx[0],g.n_theta,g.n_v,float(v0.lo[2]),g.v_max,g.theta_min)
        w = corner.solve_window(v0,faces,replace(spec,grid=grid),reach=radius,warm_start='active_set',max_sweeps=8000)
        rows.append(dict(forward=v0 is fwd,seed=radius,point_updates=w.stats.point_updates,
                         sweeps=w.stats.sweeps,converged=w.stats.converged))
    return dict(case=case['id'],shape=list(map(int,g.shape)),rows=rows)


def batch(folder):
    with (folder/'episodes.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['id'].startswith('qbot') and r['method']=='M5']
    w = [q for r in rows for q in json.loads((folder/'trajectories'/(r['id']+'_M5.json')).read_text())['repairs']]
    assert len(w)==sum(int(r['corner_solves']) for r in rows)
    metrics = dict(point_updates=[r['point_updates'] for r in w],sweeps=[r['sweeps'] for r in w],
                   nodes=[np.prod(r['shape']) for r in w],wall_s=[r['wall_s'] for r in w],
                   service_s=[r['ready_s']-r['begin_s'] for r in w],latency_s=[r['ready_s']-r['submit_s'] for r in w])
    return dict(episodes=len(rows),any_solve=sum(int(r['corner_solves'])>0 for r in rows),jobs=len(w),
                service_per_tick_s=sum(metrics['service_s'])/sum(int(r['steps']) for r in rows),
                median={k:float(np.median(v)) for k,v in metrics.items()})


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    ap.add_argument('--workers',type=int,default=2)
    args = ap.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(matched,[0,1,10,11,20,21]))
    print(json.dumps(dict(matched=results,original_mean=batch(args.root.parent/'replication_43/qbot_common'),
                          forward_mean=batch(args.root/'M5_mean'),forward_shifted=batch(args.root/'M5_shifted')),
                     indent=2,allow_nan=False))
