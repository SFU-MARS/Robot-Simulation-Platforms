"""Separate the first post-intervention update from later ones on two inspected QBot cases."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.fit_probe import FITS
from benchmarks.qbot_feedback import Feedback, inputs, prefix
from benchmarks.run import episode, worker_inputs
from benchmarks.scenarios import ROOT
from benchmarks.study_report import check_trace
from nav_core.robots import load_profile


class Isolate:
    def __init__(self, policy):
        if policy not in ('shifted', 'first', 'later', 'last', 'mean'):
            raise ValueError('unknown feedback policy')
        self.policy = policy
        self.count = 0
        self.update = Feedback('mean' if policy == 'mean' else 'last')

    def __call__(self, planner, nominal, commands):
        if not (np.linalg.norm((commands-nominal)/planner.high, axis=1) > 1e-9).any():
            return
        self.count += 1
        if self.policy == 'shifted' or (self.policy == 'first' and self.count > 1) or (
                self.policy == 'later' and self.count == 1):
            return
        self.update(planner, nominal, commands)


def run(job):
    folder, out, split, index, fit, policy = job
    p, maps, v0 = worker_inputs('qbot', load_profile('qbot').sensor.range)
    base_cfg, data, baseline = inputs(folder, split, 'M5', FITS['tight'])
    case = data['cases'][index]
    file = case['id']+'_M5.json'
    original = json.loads((folder/'trajectories'/file).read_text())
    world = maps[case['world']]
    check_trace(baseline[case['id']], case, original, p, world['w'], base_cfg)
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['safety'].update(FITS[fit])
    gate = Isolate(policy)
    dest = out/fit/policy
    dest.mkdir(exist_ok=True, parents=True)
    r = episode(p, world, case, cfg, 'mppi', 'M5', v0, dest, feedback=gate)
    trace = json.loads((dest/file).read_text())
    check_trace(r, case, trace, p, world['w'], cfg)
    log = trace['decisions']
    if fit == 'tight':
        prefix(original['decisions'], log)
    if r['error']:
        raise ValueError(r['error'])
    first = next((i for i, d in enumerate(log) if d['modified']), None)
    result = dict(id=case['id'], fit=fit, policy=policy, updates=gate.update.count,
                  status=r['status'], t=round(r['time_s'],3), path_m=round(r['path_m'],4),
                  clearance_mm=1000*r['min_clearance_m'], failures=r['cbf_infeasible'],
                  terminal_state=trace['trajectory'][-1])
    if first is not None:
        d = log[first]
        result.update(first_t=round(d['t'],3), proposal=d['nominal'], applied=d['commands'],
                      next_proposal=log[first+1]['nominal'] if first+1 < len(log) else None)
    return result


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('dev', type=Path)
    ap.add_argument('test', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--workers', type=int, default=4)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    jobs = [(folder, a.out, split, i, fit, policy)
          for folder, split, i in [(a.dev, 'dev', 24),(a.test, 'test', 80)]
          for fit in ['tight', 'support']
          for policy in (['first', 'later'] if fit == 'tight' else ['shifted', 'last', 'mean'])]
    with ProcessPoolExecutor(a.workers) as pool:
        for result in pool.map(run, jobs):
            print(json.dumps(result, allow_nan=False), flush=True)
