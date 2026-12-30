"""What does the start field buy? Replay recorded trajectories and change only the start field and the sweep count N.

starts: ell        every map
        prim       min(ell, U) on every map
        prev       min(ell, previous field); first map from ell, so no primitive is used anywhere
        prev+prim  min(ell, U, previous field) on every map
Reference: T = 40 s from ell on the same map. The control is chosen by the 4 cm margin rule with its fallback. A choice
is wrong when it differs from the reference choice; it is unsafe when its reference value h(z') is not positive although
the reference still had a control with a positive value. missed: the reference replaces the nominal control, the choice
keeps it. extra: the opposite. fails: the choice breaks the margin rule on the reference field. Offline: the recorded states do not react to the choices.
"""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
import json
from math import ceil
from pathlib import Path

import numpy as np

from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a14_cases import Primitive, scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import controller, prepare, write_json

STARTS, BUDGETS = ('ell', 'prim', 'prev', 'prev+prim'), (0, 8, 32, 128)


def pick(h, e):
    good = np.flatnonzero(h[1:]-e >= .8*(h[0]-e))
    return int(good[0]) if len(good) else int(np.argmax(h[1:])) if h[1:].max() > 0 else -1


def replay(run, case, lib):
    g, op, p, v0, _ = scene_inputs(case)
    e, dt = .04/p.units.length, op.dt*p.units.time
    sensor, planner, goal = ParallelMotion(g, p, case, 'a14_cases'), make_nominal(p, 'pursuit'), np.array(case['goal'])
    rows = {}
    for r in run['rows']:
        rows.setdefault(r['scan'], []).append(r)
    out = {f'{s}_{n}': dict(wrong=0, missed=0, extra=0, fails=0, unsafe=0, optimistic=0, err=[]) for s in STARTS for n in BUDGETS}
    count = maps = 0
    with ExitStack() as stack:
        def field():
            d = Resident(lib, op, 32)
            stack.callback(d.close)
            return d
        ref = field()
        pairs = {(s, n): [field() for _ in range(2 if 'prev' in s else 1)] for s in STARTS for n in BUDGETS}
        prim = Primitive(lib, g, v0)
        stack.callback(prim.close)
        dll = ref.dll
        dll.lower_field.restype = ct.c_char_p
        gate = stack.enter_context(controller(p))
        last, j = None, 0
        for i in range(max(rows)+1):
            sensor.captures[i] = np.array(run['captures'][str(i)])
            snap = sensor.observe(i, 0.)
            if i not in rows:
                continue
            assert all(r['key'] == snap.key for r in rows[i])
            q = [prepare(gate, g, dict(state=r['state'], nominal=np.atleast_1d(
                planner.control(np.array(r['state']), goal)).tolist())) for r in rows[i]]
            values = lambda d: [t['w']@d.nodes(t['indices']).astype(float) for t in q]
            if snap.key != last:
                faces = gate.scene(np.array(snap.state), sensor.occ).faces
                ref.seed(snap.plane)
                ref.run(ceil(40/dt), 3)
                for (s, n), pair in pairs.items():
                    d = pair[(1-j) % len(pair)]
                    d.seed(snap.plane)
                    if 'prim' in s and len(faces):
                        prim.place(d, faces)
                    if 'prev' in s and last is not None:
                        Primitive.check(dll.lower_field(d.s, pair[j].s))
                    if n:
                        d.run(n, 3)
                j, last, maps = 1-j, snap.key, maps+1
            R = values(ref)
            count += len(q)
            for (s, n), pair in pairs.items():
                z = out[f'{s}_{n}']
                for h, r in zip(values(pair[j % len(pair)]), R):
                    a, b = pick(h, e), pick(r, e)
                    z['wrong'] += a != b
                    z['missed'] += a == 0 != b
                    z['extra'] += b == 0 != a
                    z['fails'] += bool(a >= 0 and r[1+a]-e < .8*(r[0]-e) and (r[1:]-e >= .8*(r[0]-e)).any())
                    z['unsafe'] += bool(a >= 0 and r[1+a] <= 0 < r[1:].max())
                    z['optimistic'] += bool(h[0] > r[0]+.01)
                    z['err'].append(float(h[0]-r[0]))
    return dict(case=case['id'], maps=maps, queries=count, arms=out)


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True, help='built from a14_starts.cu')
    ap.add_argument('--runs', type=Path, required=True, help='folder of pursuit runs of a14_cases.py')
    ap.add_argument('--scenes', type=Path, required=True)
    ap.add_argument('--cases', nargs='+', required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cases = {c['id']: c for c in json.loads(args.scenes.read_text())['cases']}
    for name in args.cases:
        r = replay(json.loads((args.runs/f'{name}_ell_T10M40.json').read_text()), cases[name], args.lib)
        write_json(args.out/f'{name}.json', r)
        print(name, r['maps'], r['queries'], {a: (z['wrong'], z['unsafe']) for a, z in r['arms'].items()}, flush=True)


if __name__ == '__main__':
    main()
