"""Experiment A2 timing counterfactual. Block the simulator on each forward M5 repair."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import deepcopy
import json
from pathlib import Path
import time

import numba
import numpy as np

from benchmarks.a_run import inputs, Observer
from benchmarks.a_scenarios import load, scene, load_profile
from benchmarks.run import episode, worker_inputs
from benchmarks.study_report import check_trace
from fast_brt import corner


class SyncObserver(Observer):
    """Record actual work and immediate availability without changing the solve."""
    def attach(self, gate):
        if gate.corner_mode != 'sync' or not corner.numba_available() or numba.config.DISABLE_JIT:
            raise RuntimeError('requires synchronous Numba solves')
        gate.repair_trace = []
        solve = gate._solve_window

        def observed(faces, spec, previous):
            start = time.perf_counter()
            window = solve(faces, spec, previous)
            elapsed = time.perf_counter() - start
            stats = window.stats
            now = gate._period * self.p.ctrl_dt
            job = dict(submit_s=now, begin_s=now, ready_s=now, wall_s=elapsed,
                       sweep_s=float(stats.seconds), point_updates=int(stats.point_updates),
                       sweeps=int(stats.sweeps), converged=bool(stats.converged),
                       shape=list(map(int, spec.grid.shape)), pairs=len(spec.pairs),
                       points_m=[(np.asarray(pt)*gate.units.length).tolist() for pt, _, _ in spec.pairs],
                       queried=False, first_use_s=None)
            gate.repair_trace.append(job)
            window.query_audit = job
            return window
        gate._solve_window = observed


def run_one(task):
    case, ctrl, out, cfg, design = task
    name = case['robot']
    p, _, v0 = worker_inputs(name, load_profile(name).sensor.range)
    spec = scene(case)
    path = out/ctrl/(case['id']+'_M5.json')
    stats = path.with_suffix('.stats.json')
    if stats.exists():
        row = json.loads(stats.read_text())
    else:
        observer = SyncObserver(p, case, cfg, design, v0)
        row = episode(p, spec, case, cfg, ctrl, 'M5', v0, out/ctrl, observer=observer)
    trace = json.loads(path.read_text())
    check_trace(row, case, trace, p, spec['w'], cfg, nominal=ctrl)
    jobs = trace['repairs']
    if (row['id'] != case['id'] or row['method'] != 'M5' or row['error']
            or row['corner_stale'] or row['model_delay_s'] or len(jobs) != row['corner_solves']
            or any(j['ready_s'] != j['submit_s'] for j in jobs)
            or sum(not j['converged'] for j in jobs) != row['corner_unconverged']):
        raise ValueError(row)
    if not stats.exists():
        tmp = stats.with_suffix('.tmp')
        tmp.write_text(json.dumps(row, allow_nan=False))
        tmp.replace(stats)
    return row


def config(data):
    cfg = deepcopy(data['study'])
    cfg['repair'].update(corner_mode='sync', corner_delay='measured')
    return cfg


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--workers', type=int, default=8)
    args = ap.parse_args()
    data = load()
    cfg = config(data)
    out = args.root/'sync'
    inputs(out, data)
    if (out/'inputs.json').read_bytes() != (args.root/'inputs.json').read_bytes():
        raise ValueError('mismatched A2 baseline')
    meta = out/'resolved.json'
    info = dict(study=cfg, numba=numba.__version__, threads=numba.get_num_threads())
    if meta.exists() and json.loads(meta.read_text()) != info:
        raise ValueError('incompatible output directory')
    meta.write_text(json.dumps(info, indent=2))
    cases = [c for c in data['cases'] if c['robot']=='qbot_forward' and c['world']=='L']
    tasks = [(c, ctrl, out, cfg, data['design']) for ctrl in ['local_mppi', 'mppi', 'pursuit'] for c in cases]
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = [pool.submit(run_one, t) for t in tasks]
        for i, job in enumerate(as_completed(jobs), 1):
            row = job.result()
            print(i, row['id'], row['nominal'], row['status'], row['corner_solves'],
                  row['corner_unconverged'], round(row['corner_s'], 2), flush=True)
