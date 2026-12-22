"""Repeat timed-out MPPI controls to twice the original limit. No tuning or new seeds."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from benchmarks.run import episode, worker_inputs
from benchmarks.scenarios import ROOT
from benchmarks.study_report import check_trace, load_study
from nav_core.robots import load_profile


def extend(job):
    folder, case, row = job
    robot, method = row['robot'], row['method']
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg.update(t_max=2*cfg['t_max'], seed=43)
    p, maps, v0 = worker_inputs(robot, load_profile(robot).sensor.range)
    file = f"{case['id']}_{method}.json"
    base = json.loads((folder/'trajectories'/file).read_text())
    world = maps[case['world']]
    with TemporaryDirectory() as tmp:
        result = episode(p, world, case, cfg, 'mppi', method, v0, Path(tmp))
        new = json.loads((Path(tmp)/file).read_text())
    check_trace(result, case, new, p, world['w'], cfg)
    np.testing.assert_allclose(new['trajectory'][:len(base['trajectory'])], base['trajectory'], atol=1e-9, rtol=0)
    return dict(id=case['id'], method=method, world=case['world'], progress_last_10s_m=row['tail10_progress_m'],
                original_final_goal_m=row['final_goal_m'], status=result['status'], time_s=result['time_s'],
                extended_final_goal_m=float(np.linalg.norm(np.array(new['trajectory'][-1][:2])-case['goal'])))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    ap.add_argument('--burger', action='store_true', help='extend original Burger M5 instead of QBot M0')
    ap.add_argument('--workers', type=int, default=2)
    a = ap.parse_args()
    rows = (load_study(a.folder, 'burger', arms=['M0','M4','M5'], replication=True)
            if a.burger else load_study(a.folder, 'qbot', arms=['M0'], replication=True))
    method = 'M5' if a.burger else 'M0'
    cases = {c['id']: c for c in json.loads((a.folder/'scenarios.json').read_text())['cases']}
    jobs = [(a.folder, cases[r['id']], r) for r in rows if r['status']=='timeout' and r['method']==method]
    with ProcessPoolExecutor(a.workers) as pool:
        print(json.dumps(list(pool.map(extend, jobs)), indent=2, allow_nan=False))
