"""Resumable zero-publication-delay counterfactual on the frozen shifted runs."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import json
from pathlib import Path

import yaml

from benchmarks.forward_report import ROBOT
from benchmarks.run import common_study, episode, worker_inputs, write_rows
from benchmarks.scenarios import ROOT, forward_config
from benchmarks.study_report import check_trace


def inputs(root):
    folder = root/'M5_shifted'
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    cfg.pop('selected')
    expected = dict(forward_config(common_study(feedback='shifted')), seed=43,
                    robot=ROBOT, effective_sensing_range=2., split='test', nominal='mppi')
    left = yaml.safe_load((root/'M4_shifted'/'resolved_config.yaml').read_text())
    left.pop('selected')
    if cfg!=expected or left!=cfg:
        raise ValueError('expected frozen seed-43 shifted forward runs')
    manifest = json.loads((ROOT/'scenarios/seed43/qbot_forward_test.json').read_text())
    for arm in ['M4_shifted','M5_shifted']:
        if json.loads((root/arm/'scenarios.json').read_text())!=manifest:
            raise ValueError('scenario mismatch')
    cfg['repair'].update(corner_mode='sync', corner_delay='measured')
    cases = manifest['cases']
    with (root/'M4_shifted'/'episodes.csv').open() as f:
        rows = list(csv.DictReader(f))
    if [r['id'] for r in rows] != [c['id'] for c in cases]:
        raise ValueError('M4 and M5 scenario IDs differ')
    pilot = [i for i,r in enumerate(rows) if r['status']=='collision' or i==3]
    return cfg, cases, pilot


def run_case(out, cfg, case):
    p, maps, v0 = worker_inputs(ROBOT, cfg['effective_sensing_range'])
    spec = maps[case['world']]
    path = out/(case['id']+'.json')
    if path.exists():
        row = json.loads(path.read_text())
    else:
        row = episode(p, spec, case, cfg, 'mppi', 'M5', v0, out/'trajectories')
    trace = json.loads((out/'trajectories'/(case['id']+'_M5.json')).read_text())
    check_trace(row, case, trace, p, spec['w'], cfg)
    if row['model_delay_s'] or row['corner_stale']:
        raise ValueError('unexpected delay or unserved job')
    # Preserve the frozen solver cap. Flag every capped solve in the report,
    # including cases where the episode still arrived.
    if row['corner_unconverged']:
        print(case['id'],'unconverged windows',row['corner_unconverged'],flush=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(row,allow_nan=False))
    tmp.replace(path)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    ap.add_argument('--workers',type=int,default=6)
    ap.add_argument('--all',action='store_true')
    args = ap.parse_args()
    cfg, cases, pilot = inputs(args.root)
    out = args.root/'M5_sync'
    (out/'trajectories').mkdir(parents=True,exist_ok=True)
    settings = out/'inputs.json'
    data = json.dumps(dict(config=cfg,cases=cases),sort_keys=True)
    if settings.exists() and settings.read_text()!=data:
        raise ValueError('incompatible cached inputs')
    settings.write_text(data)
    ids = pilot + ([i for i in range(len(cases)) if i not in pilot] if args.all else [])
    rows = {}
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = {pool.submit(run_case,out,cfg,cases[i]):i for i in ids}
        for job in as_completed(jobs):
            row = rows[jobs[job]] = job.result()
            print(len(rows),row['id'],row['status'],row['corner_solves'],round(row['corner_s'],2),flush=True)
            write_rows(out/('episodes.csv' if args.all else 'pilot.csv'),[rows[i] for i in sorted(rows)])


if __name__ == '__main__':
    main()
