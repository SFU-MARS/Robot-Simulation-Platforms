"""Why does the forward-only QBot stop as infeasible? Offline probes at the states where a recorded run stopped.

search: the best margin min_t ell(x(t)) over 10 s that a set of open-loop control sequences attains under the exact
        dynamics on the same observed map. It is a lower bound of the exact value (motion sampled every 50 ms).
grids:  h(z), max h(z') and the number of candidates that pass rule C, on the archived and on refined grids (T = 10 s).
ell:    'observed' as used online, 'true' from the simulated walls (diagnosis only, never used by a controller).
Run from nav_core after a14_cases.py.
"""
from argparse import ArgumentParser
from itertools import product
import json
from math import ceil
from pathlib import Path

import numpy as np

from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a13_timing import obs
from benchmarks.a14_cases import drive, scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import controller, prepare, sha, write_json

GRIDS = {'archived': (1, 1, 1), 'xy/2': (2, 1, 1), 'xy/3': (3, 1, 1), 'theta/2': (1, 2, 1), 'v/2': (1, 1, 2),
         'xy/2 theta/2': (2, 2, 1)}


def search(p, level, x, seconds=10., dt=.05):
    """Hold (a, w1) for tau, then (a, w2). level: metres at xy points."""
    lo, hi = p.model.u_low, p.model.u_high
    w = np.linspace(lo[1], hi[1], 9)
    par = np.array(list(product([lo[0], 0., hi[0]], w, np.arange(0, 6.5, .5), w)))
    z = np.repeat(np.asarray(x, float)[None], len(par), 0)
    best = level(z[:, :2])
    for i in range(int(seconds/dt)):
        u = np.column_stack((par[:, 0], np.where(i*dt < par[:, 2], par[:, 1], par[:, 3])))
        z = p.model.step_batch(z, u, dt)
        best = np.minimum(best, level(z[:, :2]))
    k = int(np.argmax(best))
    return float(best[k])/p.units.length, par[k].tolist()


def observed_level(p, occ):
    cells = np.argwhere(occ.state() == obs.OCCUPIED)
    centers = occ.origin+(cells[:, ::-1]+.5)*occ.res

    def level(xy):
        q = np.abs(xy[:, None]-centers[None])-occ.res/2
        d = np.linalg.norm(np.maximum(q, 0), axis=-1)+np.minimum(q.max(-1), 0)
        return d.min(1)-p.footprint_radius
    return level


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True)
    ap.add_argument('--runs', type=Path, required=True, help='records of a14_cases.py')
    ap.add_argument('--cases', nargs='+', required=True)
    ap.add_argument('--grids', nargs='+', default=list(GRIDS))
    args = ap.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    cases = {c['id']: c for c in obs.load()['cases']}
    for name in args.cases:
        case = cases[name]
        old = json.loads((args.runs/f'{name}_ell_T10.json').read_text())
        if old['summary']['outcome'] != 'infeasible':
            continue
        g, op, p, v0, _ = scene_inputs(case)
        pair = [Resident(args.lib, op, 32) for _ in range(2)]
        run, _ = drive(case, 'ell_T10', pair, None, g, p, 40, False)
        for d in pair:
            d.close()
        assert [r['state'] for r in run['rows']] == [r['state'] for r in old['rows']]
        world, goal, planner = obs.scene(case)['w'], np.array(case['goal']), make_nominal(p, 'pursuit')
        stop = run['rows'][-1]
        # The stop, and the last tick at which pursuit itself still passed the rule.
        first = next(r for r in run['rows'] if r['idx'] != 0)
        out = dict(case=name, stop=stop, first=first, probes=[])
        with controller(p) as gate:
            for tag, row in (('stop', stop), ('first', first)):
                sensors, scan = {}, row['scan']
                x = np.array(row['state'])
                nominal = np.atleast_1d(planner.control(x, goal)).tolist()
                sensor = ParallelMotion(g, p, case, 'probe')
                for i in range(scan+1):
                    sensor.captures[i] = np.array(run['captures'][str(i)] if str(i) in run['captures'] else run['captures'][i])
                    sensor.observe(i, 0.)
                margin, seq = search(p, observed_level(p, sensor.occ), x)
                true_margin, _ = search(p, lambda xy: world.distance(xy)-p.footprint_radius, x)
                res = dict(at=tag, ms=row['ms'], state=row['state'], search=margin, search_true=true_margin, sequence=seq, grids={})
                for grid in args.grids:
                    gg, oo, *_ = scene_inputs(case, GRIDS[grid])
                    fine = ParallelMotion(gg, p, case, 'probe')
                    fine.occ = sensor.occ
                    level, _ = fine.cache.update(sensor.occ, fine.xy, p.footprint_radius)
                    true = (world.distance(fine.xy.reshape(-1, 2)).reshape(fine.xy.shape[:2])-p.footprint_radius)/p.units.length
                    d = Resident(args.lib, oo, 32)
                    try:
                        q = prepare(gate, gg, dict(state=row['state'], nominal=nominal))
                        for kind, plane in (('observed', level/p.units.length), ('true', true)):
                            d.seed(plane)
                            d.run(int(ceil(10/(oo.dt*p.units.time))), 3)
                            h = q['w']@d.nodes(q['indices']).astype(float)
                            res['grids'][f'{grid}|{kind}'] = dict(h=float(h[0]), best=float(h[1:].max()),
                                                                 C=int((h[1:] >= .8*h[0]).sum()), positive=int((h[1:] > 0).sum()), n=len(h)-1)
                    finally:
                        d.close()
                out['probes'].append(res)
                print(name, tag, row['ms'], 'v %.2f' % x[3], 'search %.4f true %.4f' % (margin, true_margin),
                      {k: (round(v['h'], 4), round(v['best'], 4), v['C'], v['positive']) for k, v in res['grids'].items()}, flush=True)
        out['source'] = sha(Path(__file__))
        write_json(args.out/f'{name}.json', out)


if __name__ == '__main__':
    main()
