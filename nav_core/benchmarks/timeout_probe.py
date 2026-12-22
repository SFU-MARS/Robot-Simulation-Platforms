"""Extend one M5 timeout with unchanged MPPI seed, checking the complete original prefix."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from benchmarks.run import episode, worker_inputs
from benchmarks.swept_audit import inputs
from nav_core.robots import load_profile


def extend(folder, name, extension):
    _, row, case, cfg, _ = next(r for r in inputs(folder, 'M5', extension) if r[1]['id'] == name)
    if row['status'] != 'timeout':
        raise ValueError('expected timeout')
    p, maps, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    path = f'{name}_M5.json'
    original = json.loads((folder/'trajectories'/path).read_text())
    cfg['t_max'] *= 2
    with TemporaryDirectory() as tmp:
        new = episode(p, maps[case['world']], case, cfg, 'mppi', 'M5', v0, Path(tmp))
        longer = json.loads((Path(tmp)/path).read_text())
    if new['error']:
        raise ValueError(new['error'])
    n = len(original['trajectory'])
    np.testing.assert_allclose(longer['trajectory'][:n], original['trajectory'], atol=1e-9, rtol=0)
    distances = np.linalg.norm(np.asarray(original['trajectory'])[:, :2]-case['goal'], axis=1)
    return dict(id=name, original_best_goal_m=float(min(distances)),
                original_conflict_windows=len(original['flagged_window_indices']),
                original_modified_fraction=int(row['modified_periods'])/int(row['steps']),
                extended_status=new['status'], time_s=new['time_s'], min_clearance_m=new['min_clearance_m'])


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    ap.add_argument('name')
    ap.add_argument('--extension', action='store_true')
    a = ap.parse_args()
    print(json.dumps(extend(a.folder, a.name, a.extension), indent=2, allow_nan=False))
