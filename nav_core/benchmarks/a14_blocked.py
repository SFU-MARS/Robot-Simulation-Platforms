"""Why does the filter block a scene that MPPI alone finishes? Offline probe along the recorded MPPI path.

The path itself bounds the exact value from below: V(x(t)) >= bound(t) = min over s >= t of ell(x(s)), as long as the
robot can stay safe after the goal. h(t) < bound(t) is therefore an error of the grid, not a real danger.
rule: ticks at which the path breaks the margin rule, h(t+1)-e < 0.8 (h(t)-e), on the field of the tick t.
ell: 'observed' from the map at that time (every second scan), 'true' from the simulated walls. T = 10 s from ell.
"""
from argparse import ArgumentParser
import json
from math import ceil
from pathlib import Path

import numpy as np

from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a13_timing import obs
from benchmarks.a14_cases import scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import controller, prepare, write_json

GRIDS = {'archived': (1, 1, 1), 'theta/2': (1, 2, 1), 'xy/2': (2, 1, 1), 'xy/2 theta/2': (2, 2, 1), 'xy/3 theta/2': (3, 2, 1)}


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True)
    ap.add_argument('--runs', type=Path, required=True)
    ap.add_argument('--scenes', type=Path, required=True)
    ap.add_argument('--cases', nargs='+', required=True)
    args = ap.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    cases = {c['id']: c for c in json.loads(args.scenes.read_text())['cases']}
    for name in args.cases:
        case, run = cases[name], json.loads((args.runs/f'{name}_mppi-none.json').read_text())
        p, world = scene_inputs(case)[2], obs.scene(case)['w']
        L, e, rows = p.units.length, .04/p.units.length, run['rows']
        X = np.array([r['state'] for r in rows])
        true = (world.distance(X[:, :2])-p.footprint_radius)/L
        bound = np.minimum.accumulate(true[::-1])[::-1]
        planner, goal = make_nominal(p, 'pursuit'), np.array(case['goal'])
        out = dict(case=name, L=L, e=e, ms=[r['ms'] for r in rows], true=true.tolist(), bound=bound.tolist(), grids={})
        with controller(p) as gate:
            for grid, refine in GRIDS.items():
                g, op, *_ = scene_inputs(case, refine)
                sensor = ParallelMotion(g, p, case, 'probe')
                d = Resident(args.lib, op, 32)
                k = ceil(10/(op.dt*p.units.time))

                def query(i):
                    q = prepare(gate, g, dict(state=X[i].tolist(), nominal=np.atleast_1d(planner.control(X[i], goal)).tolist()))
                    h = q['w']@d.nodes(q['indices']).astype(float)
                    return float(h[0]), float(h[1:].max()), int((h[1:]-e >= .8*(h[0]-e)).sum())
                plane = (world.distance(sensor.xy.reshape(-1, 2)).reshape(sensor.xy.shape[:2])-p.footprint_radius)/L
                kinds = {}
                d.seed(plane)
                d.run(k, 3)
                kinds['true'] = [(i, *query(i), query(i+1)[0]) for i in range(len(rows)-1)]
                if grid in ('archived', 'xy/2'):
                    kinds['observed'], last = [], None
                    for i, r in enumerate(rows[:-1]):
                        if r['scan'] != last:
                            for s in range(0 if last is None else last+1, r['scan']+1):
                                sensor.captures[s] = np.array(run['captures'][str(s)])
                                snap = sensor.observe(s, 0.)
                            last = r['scan']
                            if last % 2 == 0 or i == 0:
                                d.seed(snap.plane)
                                d.run(k, 3)
                        if last % 2 == 0 or i == 0:
                            kinds['observed'].append((i, *query(i), query(i+1)[0]))
                d.close()
                for kind, v in kinds.items():
                    v = np.array(v)
                    i, h, best, n, nxt = v.T
                    i = i.astype(int)
                    j = int(np.argmin(h))
                    bad = nxt-e < .8*(h-e)
                    out['grids'][f'{grid}|{kind}'] = v.tolist()
                    print(f"{name} {grid:13s} {kind:8s} dx {100*g.dx[0]*L:.1f}cm | path min gap {100*true.min()*L:.1f}cm | min h {100*h[j]*L:5.1f}cm at {rows[i[j]]['ms']}ms, bound there"
                          f" {100*bound[i[j]]*L:.1f} | max(bound-h) {100*L*(bound[i]-h).max():.1f}cm | h<0 {int((h<0).sum())} rule broken {int(bad.sum())}/{len(h)}"
                          f" first {rows[i[int(np.argmax(bad))]]['ms'] if bad.any() else None}", flush=True)
        write_json(args.out/f'{name}.json', out)


if __name__ == '__main__':
    main()
