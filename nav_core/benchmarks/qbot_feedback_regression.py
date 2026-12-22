"""Post-hoc replay of 080, a 4 cm M5 regression with last-action feedback."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from benchmarks.qbot_feedback import design, inputs, trial


def run(baseline, out):
    spec = design('test')
    cfg, data, rows = inputs(baseline, 'test', 'M5', {'face_tol_cells':1.})
    case = data['cases'][80]
    prior = rows[case['id']]
    out.mkdir(parents=True, exist_ok=False)
    results = {}
    with ProcessPoolExecutor(4) as pool:
        jobs = {}
        for arm in spec['arms']:
            (out/arm).mkdir()
            jobs[arm] = pool.submit(trial, baseline, out, cfg, spec, case, prior, arm)
        for arm, job in jobs.items():
            r = job.result()
            folder = baseline/'trajectories' if r['reused'] else out/arm
            log = json.loads((folder/(case['id']+'_M5.json')).read_text())['decisions']
            tail = log[-100:]
            states = np.array([d['state'] for d in tail])
            results[arm] = dict(status=r['status'], time_s=round(float(r['time_s']),3),
                                path_m=round(float(r['path_m']),3), modified=int(r['modified_periods']),
                                tail_modified=sum(d['modified'] for d in tail),
                                tail_failures=sum(d['infeasible'] for d in tail),
                                tail_x_m=[float(states[:,0].min()),float(states[:,0].max())],
                                tail_v_mps=[float(states[:,3].min()),float(states[:,3].max())],
                                tail_speed_sign_changes=int(np.count_nonzero(np.diff(np.signbit(states[:,3])))))
    return results


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('baseline',type=Path)
    ap.add_argument('out',type=Path)
    args = ap.parse_args()
    print(json.dumps(run(args.baseline,args.out), indent=2,allow_nan=False))
