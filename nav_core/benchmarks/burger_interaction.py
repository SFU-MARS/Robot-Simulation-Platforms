"""Post-hoc 2x2 fitting/MPPI audit on all common-arm M4 arrivals lost to M5 collision."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from benchmarks.run import common_study, episode, worker_inputs
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import check_trace
from nav_core.robots import load_profile


def job(args):
    root, case, support, mean = args
    cfg = common_study()
    cfg['seed'] = 43
    if not support:
        del cfg['safety']['short_face_support'], cfg['safety']['face_tol_cells']
    if not mean:
        del cfg['executed_feedback']
    p, maps, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    spec = maps[case['world']]
    name = case['id']+'_M5.json'
    with TemporaryDirectory() as tmp:
        row = episode(p, spec, case, cfg, 'mppi', 'M5', v0, Path(tmp))
        log = json.loads((Path(tmp)/name).read_text())
    check_trace(row, case, log, p, spec['w'], cfg)
    if support == mean:
        folder = 'burger_common' if support else 'burger_extended'
        baseline = json.loads((root/folder/'trajectories'/name).read_text())
        np.testing.assert_allclose(log['trajectory'], baseline['trajectory'], rtol=0, atol=1e-9)
        for k in ('nominal', 'commands'):
            np.testing.assert_allclose([d[k] for d in log['decisions']],
                                       [d[k] for d in baseline['decisions']], rtol=0, atol=1e-9)
    if row['error']:
        raise ValueError(row['error'])
    return dict(id=case['id'], support=support, mean=mean, status=row['status'],
                time_s=round(row['time_s'], 3), strict_failures=row['cbf_infeasible'],
                min_clearance_mm=round(row['min_clearance_m']*1000, 3))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--workers', type=int, default=3)
    args = ap.parse_args()
    manifest = ROOT/'scenarios/seed43/burger_test.json'
    checked = json.loads((args.root/'burger_common.json').read_text())
    if checked['manifest_sha256'] != digest(manifest) or checked['variant'] != 'common':
        raise ValueError('need verified seed 43 common results')
    cases = json.loads(manifest.read_text())['cases']
    jobs = [(args.root, c, s, m) for c in cases if checked['changes'].get(c['id']) == ['reached','collision']
            for s in (False, True) for m in (False, True)]
    with ProcessPoolExecutor(args.workers) as pool:
        print(json.dumps(list(pool.map(job, jobs)), indent=2, allow_nan=False))
