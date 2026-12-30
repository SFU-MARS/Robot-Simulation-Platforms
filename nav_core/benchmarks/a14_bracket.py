"""How many decisions do bounds settle without any sweep? Offline, exact geometry, forward-only QBot, 4 cm reference.

U(z)  minimum over all walls of the scene of the capsule tables (a14_capsule.py, slide=True) and ell. No online grid.
L(z)  best of a fixed family of controls simulated from z: min over time of the clearance. Every control ends in a full
      circle at the lowest speed that is repeated for ever, so L is a lower bound for the infinite horizon (continuous
      dynamics; the time step is checked by the step DT and the speed limit: the clearance changes by at most v DT / 2).
U is an upper bound of the continuous value up to the error of the tables. The reference J is a grid value (T = 40 s) and
is itself too low by its grid error, so L > J happens and is reported.

certain   the rule h(z')-e >= 0.8 (h(z)-e) is settled by the bounds for all candidates up to the first that passes
bounds    choice: first candidate with L(z')-e >= 0.8 (U(z)-e), else the largest L(z')
L only, U only: the same rule on one of the two
grid4, grid8: converged fields (T = 40 s) of the 4 cm and 8 cm grid
All choices, also those stored by a14_window.py, are graded on J and on a finer field (--fine, default xy 2 cm, theta 3
deg, 21 speeds, T = 12 s), because the 4 cm field is below L in many states.
States: rows of a14_window.py (sudden and path).
"""
from argparse import ArgumentParser
from contextlib import ExitStack
import json
from math import ceil
from pathlib import Path
from time import perf_counter

import numba as nb
import numpy as np

from benchmarks.a13_timing import obs
from benchmarks.a14_capsule import Capsules, edges
from benchmarks.a14_cases import scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_starts import pick
from benchmarks.a14_sweep import controller, prepare, write_json
from benchmarks.a14_window import HALVES

DT = .02                                                    # s
FIRST = [(w, a, t) for w in (-1., -.5, 0., .5, 1.) for a in (-1., 0., 1.) for t in (.25, .5, 1., 1.5, 2., 3.)]+[(0., 0., 0.)]
POLICIES = np.array([(*f, w) for f in FIRST for w in (-1., 1.)])      # turn, acceleration, duration, final turn


@nb.njit(cache=True, fastmath=False)
def lower(states, policies, boxes, r, vmin, vmax, amax, wmax, dt):
    """L in metres. states [x, y, theta, v] in SI; boxes [cx, cy, hx, hy, cos, sin]."""
    out, best = np.empty(len(states)), np.empty(len(states), np.int64)
    for i in range(len(states)):
        top, arg = -1e9, -1
        for k in range(len(policies)):
            w1, a1, t1, w2 = policies[k]
            x, y, th, v = states[i]
            low, t, turned = 1e9, 0., 0.
            while True:
                for b in range(len(boxes)):
                    dx, dy = x-boxes[b, 0], y-boxes[b, 1]
                    qx = abs(boxes[b, 4]*dx+boxes[b, 5]*dy)-boxes[b, 2]
                    qy = abs(-boxes[b, 5]*dx+boxes[b, 4]*dy)-boxes[b, 3]
                    d = np.hypot(max(qx, 0.), max(qy, 0.))+min(max(qx, qy), 0.)-r
                    if d < low:
                        low = d
                if low <= top or turned >= 2*np.pi:         # cannot win any more, or the circle is closed
                    break
                first = t < t1
                w = wmax*(w1 if first else w2)
                a = amax*(a1 if first else -1.)
                vn = min(max(v+a*dt, vmin), vmax)
                if not first and v <= vmin:
                    turned += wmax*dt
                vm, tm = .5*(v+vn), th+.5*w*dt
                x, y, th, v, t = x+vm*np.cos(tm)*dt, y+vm*np.sin(tm)*dt, th+w*dt, vn, t+dt
            if low > top:
                top, arg = low, k
        out[i], best[i] = top, arg
    return out, best


class Upper:
    """Direct queries of the capsule tables, multilinear, model units."""
    def __init__(self, caps, g, segments, speeds):
        a, b = (np.array([s[i] for s in segments], float) for i in (0, 1))
        self.f = [(s.data_np, f) for s, f in caps.groups(a, b, np.zeros(len(a)))]
        self.n, self.speeds = sum(len(f.center) for _, f in self.f), speeds

    def __call__(self, z):
        out = np.full(len(z), 1e6)
        fv = np.clip((z[:, 3]-self.speeds[0])/(self.speeds[1]-self.speeds[0]), 0, len(self.speeds)-1.)
        iv = np.minimum(fv.astype(int), len(self.speeds)-2)
        for (data, lo, dx), f in self.f:
            nx, ny, _, nt = data.shape
            for c, be, sh in zip(f.center, f.beta, f.shift):
                d = z[:, :2]-c
                px, py = np.cos(be)*d[:, 0]+np.sin(be)*d[:, 1], -np.sin(be)*d[:, 0]+np.cos(be)*d[:, 1]
                fx, fy = (px-lo[0])/dx[0], (py-lo[1])/dx[1]
                ok = (fx >= 0) & (fx <= nx-1) & (fy >= 0) & (fy <= ny-1)
                if not ok.any():
                    continue
                ft = ((z[ok, 2]-be-lo[2])/dx[2]) % nt
                ix, iy, it = np.minimum(fx[ok].astype(int), nx-2), np.minimum(fy[ok].astype(int), ny-2), ft.astype(int) % nt
                ax, ay, at, av, v = fx[ok]-ix, fy[ok]-iy, ft-np.floor(ft), (fv-iv)[ok], iv[ok]
                val = 0
                for m in range(16):
                    a, b, c2, e = m & 1, m >> 1 & 1, m >> 2 & 1, m >> 3
                    val = val+(ax if a else 1-ax)*(ay if b else 1-ay)*(at if c2 else 1-at)*(av if e else 1-av)*data[ix+a, iy+b, v+e, (it+c2) % nt]
                out[ok] = np.minimum(out[ok], val-sh)
        return out


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True)
    ap.add_argument('--scenes', type=Path, required=True)
    ap.add_argument('--rows', type=Path, required=True, help='output folder of a14_window.py')
    ap.add_argument('--fine', type=int, nargs=3, default=(4, 4, 2))
    ap.add_argument('--cases', nargs='+', required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cases = {c['id']: c for c in json.loads(args.scenes.read_text())['cases']}
    from benchmarks.a12_nav_pilot import make_nominal
    for name in args.cases:
        case, rows = cases[name], json.loads((args.rows/f'{name}.json').read_text())['rows']
        if not rows:
            continue
        g, op, p, v0, _ = scene_inputs(case, (2, 1, 1))
        L, r, dyn, T = p.units.length, p.footprint_radius, v0.dynamics_params, p.units.time
        e, boxes = .04/L, obs.scene(case)['w'].boxes
        B = np.array([[*b.center, *b.half, np.cos(b.yaw), np.sin(b.yaw)] for b in boxes], float)
        xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
        clear = lambda x: (np.min([b.distance(x) for b in boxes], 0)-r)/L
        out, planner = [], make_nominal(p, 'pursuit')
        with ExitStack() as stack, controller(p) as gate:
            d = Resident(args.lib, op, 32)
            stack.callback(d.close)
            d.seed(clear(xy).reshape(op.shape[:2]).astype(np.float32))
            d.run(ceil(40/(op.dt*T)), 3)
            J = d.field().reshape(-1)
            fields = {}
            for tag, ref, seconds in (('grid8', (1, 1, 1), 40), ('fine', tuple(args.fine), 12)):
                gf, of, *_ = scene_inputs(case, ref)
                xf = np.stack(np.meshgrid(*gf.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
                df = Resident(args.lib, of, 32)
                df.seed(clear(xf).reshape(of.shape[:2]).astype(np.float32))
                df.run(ceil(seconds/(of.dt*T)), 3)
                fields[tag] = gf, df
                stack.callback(df.close)
            caps = Capsules(args.lib, g, op, p, dyn, halves=HALVES, slide=True)
            stack.callback(caps.close)
            U = Upper(caps, g, [s for b in boxes for s in edges(b)], op.speeds)
            goal = np.array(case['goal'])
            for row in rows:
                x = np.array([row['x'][0]*L, row['x'][1]*L, row['x'][2], row['x'][3]*L/T])
                nominal = [0., 0.] if 'sudden' in args.rows.name else np.atleast_1d(planner.control(x, goal)).tolist()
                q = prepare(gate, g, dict(state=x.tolist(), nominal=nominal))
                h = q['w']@J[q['indices']].astype(float)
                Z = np.asarray(q['states'], float)          # model units: the state, then the candidates 50 ms ahead
                S = np.column_stack((Z[:, :2]*L, Z[:, 2], Z[:, 3]*L/T))
                t = perf_counter()
                lo, arg = lower(S, POLICIES, B, r, op.speeds[0]*L/T, op.speeds[-1]*L/T, dyn['aMax']*L/T/T, dyn['wMax']/T, DT)
                ms = 1000*(perf_counter()-t)
                lo = lo/L
                hi = np.minimum(U(Z), clear(S[:, :2]))
                ref = pick(h, e)
                hs = {}
                for tag, (gf, df) in fields.items():
                    qf = prepare(gate, gf, dict(state=x.tolist(), nominal=nominal))
                    np.testing.assert_array_equal(qf['actions'], q['actions'])
                    ids, back = np.unique(qf['indices'].reshape(-1), return_inverse=True)
                    hs[tag] = qf['w']@df.nodes(ids)[back].reshape(qf['indices'].shape).astype(float)
                f = hs['fine']
                good, bad = lo[1:]-e >= .8*(max(hi[0], e)-e), hi[1:]-e < .8*(lo[0]-e)
                k = int(np.argmax(good)) if good.any() else len(good)
                certain = bool(good.any() and bad[:k].all())
                none = bool(not good.any() and bad.all())   # certain that no candidate passes the rule
                def fail(a, h=h):
                    ok = (h[1:]-e >= .8*(h[0]-e)).any()
                    return bool(a < 0 or (h[1+a]-e < .8*(h[0]-e) if ok else h[1+a] < h[1:].max()-.01))
                both = k if good.any() else int(np.argmax(lo[1:]))
                choice = dict(bounds=both, L=pick(lo, e), U=pick(hi, e), grid4=ref, grid8=pick(hs['grid8'], e))
                stored = {k: v[0] for k, v in row['arms'].items()}
                fine = dict(ref=pick(f, e), J=float(f[0]*L), best=float(f[1:].max()*L), over=float((lo-f).max()*L), under=float((f-hi).max()*L),
                            fails={m: fail(a, f) for m, a in {**choice, **stored}.items()}, low={m: float(f[1+a]*L) if a >= 0 else None for m, a in {**choice, **stored}.items()},
                            picks={**choice, **stored})
                out.append(dict(ref=ref, certain=certain, none=none, safe=bool(lo[1+both] > 0), J=float(h[0]*L), L=float(lo[0]*L), U=float(hi[0]*L), ell=float(clear(S[:1, :2])[0]*L),
                                fine=fine, over=float((lo-h).max()*L), under=float((h-hi).max()*L), policy=int(arg[0]), ms=ms,
                                choice=choice, fails={m: fail(a) for m, a in choice.items()}))
        write_json(args.out/f'{name}.json', dict(case=name, rows=out, placements=U.n))
        c = [o for o in out if o['fine']['ref'] != 0]
        print(name, 'critical', len(c), 'easy', len(out)-len(c), 'certain', sum(o['certain'] for o in c), sum(o['certain'] for o in out if o['fine']['ref'] == 0),
              'fails', {m: sum(o['fine']['fails'][m] for o in c) for m in ('bounds', 'L', 'U', 'grid4', 'grid8')}, 'median cm fine-L, U-fine, fine-J4 %.1f %.1f %.1f' % tuple(100*np.median([(o['fine']['J']-o['L'], o['U']-o['fine']['J'], o['fine']['J']-o['J']) for o in out], 0)),
              'L ms %.0f' % np.median([o['ms'] for o in out]), flush=True)


if __name__ == '__main__':
    main()
