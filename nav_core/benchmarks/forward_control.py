"""Replay the reversible M0 on exactly the forward study starts, goals and seeds."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial
import json
from pathlib import Path

import yaml

from benchmarks.run import episode, write_rows, summarize
from benchmarks.scenarios import ROOT, digest, replication_manifest, validate_set
from benchmarks.study_report import check_trace
from experiments.filter_batch import worlds
from nav_core.robots import ROBOTS_DIR, load_profile


def trial(case, cfg, folder):
    p = load_profile('qbot')
    spec = worlds(p)[case['world']]
    row = episode(p, spec, case, cfg, 'mppi', 'M0', None, folder)
    trace = json.loads((folder/(case['id']+'_M0.json')).read_text())
    check_trace(row, case, trace, p, spec['w'], cfg)
    if row['error']:
        raise ValueError(row['error'])
    return row


def run(out, workers):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    manifest, cfg = replication_manifest('qbot_forward', 'test', cfg)
    cases = json.loads(manifest.read_text())
    f, r = load_profile('qbot_forward'), load_profile('qbot')
    validate_set(cases, f, cfg, 'test')
    if (dict(r.phys, v_min=f.phys['v_min']) != f.phys or
            (r.map, r.sensor, r.ctrl_dt, r.footprint_radius, r.world) !=
            (f.map, f.sensor, f.ctrl_dt, f.footprint_radius, f.world)):
        raise ValueError('unmatched profiles')
    cfg['robots']['qbot']['initial_speed'] = f.phys['v_min']
    folder = out/'trajectories'
    folder.mkdir(parents=True, exist_ok=False)
    (out/'settings.yaml').write_text(yaml.safe_dump(dict(robot='qbot', method='M0', config=cfg,
        manifest_sha256=digest(manifest), profile_sha256=digest(ROBOTS_DIR/'qbot.yaml'))))
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(partial(trial, cfg=cfg, folder=folder), cases['cases']))
    write_rows(out/'episodes.csv', rows)
    write_rows(out/'summary.csv', summarize(rows, ['M0']))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out', type=Path)
    ap.add_argument('--workers', type=int, default=3)
    args = ap.parse_args()
    run(args.out, args.workers)
