"""Dev-only speed-floor ablation. Recheck both plants at matched positive initial speed."""
import argparse
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from benchmarks.run import episode
from benchmarks.scenarios import ROOT, Reference, digest, validate_set
from benchmarks.study_report import check_trace
from experiments.filter_batch import worlds
from nav_core.robots import load_profile

FLOOR = .10  # m/s, explicit exploratory choice


def forward_profile(p):
    if p.dynamics != 'dubins4d' or not 0 < FLOOR < p.phys['v_max']:
        raise ValueError('expected a 4D plant with speed range above the floor')
    # The shipped 4D value assumes reverse and braking to rest.
    model = replace(p, phys=dict(p.phys, v_min=FLOOR), base_value=None)
    model.check_limits()
    return model


def trial(p, spec, case, cfg):
    with TemporaryDirectory() as tmp:
        row = episode(p, spec, case, cfg, 'mppi', 'M0', None, Path(tmp))
        trace = json.loads((Path(tmp)/(case['id']+'_M0.json')).read_text())
    check_trace(row, case, trace, p, spec['w'], cfg)
    speed = np.array(trace['trajectory'])[:, 3]
    if row['error'] or speed.min() < p.phys['v_min']-1e-10:
        raise ValueError('invalid dynamics trial')
    return dict(status=row['status'], time_s=round(row['time_s'], 3), min_speed=float(speed.min()))


def run(simulate):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    path = ROOT/'scenarios/qbot_dev.json'
    dev = json.loads(path.read_text())
    base = load_profile('qbot')
    validate_set(dev, base, cfg, 'dev')
    cfg['robots']['qbot']['initial_speed'] = FLOOR
    profiles = {'reversible':base, 'forward':forward_profile(base)}
    ws = worlds(base)
    refs = {}
    results = []
    for source in dev['cases']:
        name = source['world']
        case = dict(source, start=source['start'][:3]+[FLOOR])
        # Old references start from rest. Never reuse them on the changed initial state.
        del case['reference'], case['reference_chord_m']
        record = dict(id=case['id'], world=name, reference_s={})
        for key, p in profiles.items():
            if (key, name) not in refs:
                refs[key, name] = Reference(p, ws[name]['w'], cfg)
            ref = refs[key, name]
            start, goal = np.array(case['start']), np.array(case['goal'])
            grid = ref.heuristic(start, goal)
            plan = ref.search(start, goal, grid) if grid is not None else None
            if plan is not None:
                ref.validate(dict(case, reference=plan))
                record['reference_s'][key] = len(plan)*ref.dt
        if simulate and len(record['reference_s']) == 2:
            record['M0'] = {k:trial(p, ws[name], case, cfg) for k,p in profiles.items()}
        results.append(record)
    return dict(split='dev', source_sha256=digest(path), initial_speed=FLOOR,
                v_min={k:p.phys['v_min'] for k,p in profiles.items()},
                validated={k:sum(k in r['reference_s'] for r in results) for k in profiles},
                paired=sum(len(r['reference_s']) == 2 for r in results),
                outcomes={k:dict(Counter(r['M0'][k]['status'] for r in results if 'M0' in r))
                          for k in profiles}, cases=results)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--simulate', action='store_true', help='also run paired MPPI on jointly validated cases')
    print(json.dumps(run(ap.parse_args().simulate), indent=2, allow_nan=False))
