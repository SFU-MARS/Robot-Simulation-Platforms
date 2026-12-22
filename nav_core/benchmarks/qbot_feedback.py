"""Replay matched M5 cases with MPPI feedback from completed, modified periods only."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.executed_feedback import Feedback
from benchmarks.run import episode, options, worker_inputs, write_rows
from benchmarks.scenarios import ROOT, digest, geometry_hash, replication_manifest
from benchmarks.study_report import check_pairs, check_trace
from nav_core.robots import ROBOTS_DIR, load_profile


def inputs(folder, split, method, fit, replication=False):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['safety'].update(fit)
    p = load_profile('qbot')
    manifest = ROOT/'scenarios'/f'qbot_{split}.json'
    if replication:
        manifest, cfg = replication_manifest('qbot', split, cfg)
    data = json.loads(manifest.read_text())
    meta = json.loads((folder/'metadata.json').read_text())
    resolved = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    selected = resolved.pop('selected')
    if (resolved != dict(cfg, robot='qbot', nominal='mppi', split=split, effective_sensing_range=p.sensor.range)
            or selected[method] != list(options(cfg, 'qbot', method))
            or meta['config_sha256'] != digest(ROOT/'study.yaml')
            or meta['manifest_sha256'] != digest(manifest)
            or meta['v0_sha256'] != digest(ROBOTS_DIR.parent/p.base_value)
            or digest(folder/'profile.yaml') != data['profile_sha256']
            or digest(ROBOTS_DIR/'qbot.yaml') != data['profile_sha256']
            or json.loads((folder/'scenarios.json').read_text()) != data):
        raise ValueError(f'inputs differ from the QBot study in {folder}')
    with (folder/'episodes.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['method'] == method]
    check_pairs(rows, data['cases'], [method])
    return cfg, data, {r['id']: r for r in rows}


def prefix(base, replay):
    # Match all decisions up to and including the first intervention.
    n = next((i+1 for i, r in enumerate(base) if r['modified']), len(base))
    if len(replay) < n:
        raise ValueError('diverged before first feedback')
    for key in ('state', 'nominal', 'commands'):
        np.testing.assert_allclose([r[key] for r in replay[:n]], [r[key] for r in base[:n]], rtol=0, atol=1e-9)


def trial(folder, target, cfg, spec, case, prior, arm):
    p, maps, v0 = worker_inputs('qbot', load_profile('qbot').sensor.range)
    world = maps[case['world']]
    method = spec['method']
    name = case['id'] + '_' + method + '.json'
    trace = json.loads((folder/'trajectories'/name).read_text())
    base = trace['decisions']
    check_trace(prior, case, trace, p, world['w'], cfg)
    feedback = Feedback(spec['arms'][arm], spec['decay'])
    reuse = feedback.mode == 'shifted' or not any(r['modified'] for r in base[:-1])
    if reuse:
        row = prior.copy()
    else:
        row = episode(p, world, case, cfg, 'mppi', method, v0, target/arm, feedback=feedback)
        trace = json.loads((target/arm/name).read_text())
        check_trace(row, case, trace, p, world['w'], cfg)
        prefix(base, trace['decisions'])
        completed = trace['decisions'] if row['status'] == 'timeout' else trace['decisions'][:-1]
        if row['error'] or feedback.count != sum(r['modified'] for r in completed):
            raise ValueError(f'feedback count or run failure {arm} {case["id"]}')
    return dict(arm=arm, prior=prior['status'], reused=reuse, feedback_count=feedback.count, **row)


def design(split, full_last=None, support_probe=False, full_support=None):
    spec = yaml.safe_load((ROOT/'qbot_feedback.yaml').read_text())
    if full_support:
        if split != 'test' or full_last or support_probe or full_support not in ('M4', 'M5'):
            raise ValueError('full support requires test M4 or M5 without other modes')
        del spec['face_tol_cells']
        spec.update(method=full_support, short_face_support=True,
                    arms={a: spec['arms'][a] for a in ('D', 'D_mean')})
    if support_probe:
        if split != 'test' or full_last:
            raise ValueError('support probe uses the seven test diagnostics only')
        del spec['face_tol_cells']
        spec.update(short_face_support=True, arms={'D': spec['arms']['D']})
    if full_last:
        if split != 'test' or full_last not in ('M4', 'M5'):
            raise ValueError('full last-command comparison requires test M4 or M5')
        spec.update(method=full_last, arms={'D': spec['arms']['D']})
    return spec


def run(folder, out, split, workers, full_last=None, support_probe=False, full_support=None, replication=False):
    if replication and not (full_last or full_support):
        raise ValueError('replication only supports complete test comparisons')
    spec = design(split, full_last, support_probe, full_support)
    fit = {key:spec[key] for key in ('face_tol_cells','short_face_support') if key in spec}
    cfg, data, rows = inputs(folder, split, spec['method'], fit, replication)
    cases = data['cases'] if split == 'dev' or full_last or full_support else [data['cases'][i] for i in spec['diagnostic_ids']]
    p, maps, _ = worker_inputs('qbot', load_profile('qbot').sensor.range)
    for c in cases:
        if geometry_hash(maps[c['world']]['w']) != data['worlds'][c['world']]:
            raise ValueError('map mismatch')
    out.mkdir(parents=True, exist_ok=False)
    settings = dict(controller=spec, study=cfg, split=split, ids=[c['id'] for c in cases],
                    manifest_sha256=digest(folder/'scenarios.json'), baseline=str(folder),
                    v0_sha256=digest(ROBOTS_DIR.parent/p.base_value))
    (out/'settings.yaml').write_text(yaml.safe_dump(settings))
    for arm in spec['arms']:
        (out/arm).mkdir()
    results = []
    with ProcessPoolExecutor(workers) as pool:
        jobs = [pool.submit(trial, folder, out, cfg, spec, c, rows[c['id']], arm)
                for c in cases for arm in spec['arms']]
        for job in as_completed(jobs):
            r = job.result()
            print(r['id'], r['arm'], r['status'], r['feedback_count'], flush=True)
            results.append(r)
            results.sort(key=lambda x:(x['id'],x['arm']))
            write_rows(out/'episodes.csv', results)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('baseline', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--split', choices=['test','dev'], required=True)
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--full-last', choices=['M4','M5'], help='all 120 test cases, arm D only')
    ap.add_argument('--support-probe', action='store_true', help='arm D on the seven short-face M5 diagnostics')
    ap.add_argument('--full-support', choices=['M4','M5'], help='paired last and mean on 120 short-face cases')
    ap.add_argument('--replication', action='store_true', help='require the full seed-43 baseline')
    args = ap.parse_args()
    run(args.baseline, args.out, args.split, args.workers, args.full_last, args.support_probe, args.full_support, args.replication)
