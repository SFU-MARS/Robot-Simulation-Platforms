"""How little computation gives the right decision on the 4 cm grid, and how long does a CPU need for it?

One decision (h(z) and h of the 50 candidates 50 ms ahead) is computed on a window around the robot (a14_cpu.cpp).
Sweep k of n updates only the states that the dynamics can reach in the time left, (n-k) dt, plus a margin of m cells
in x, y and MT slices in theta. Everything else stays at the start field.
starts   ell    min over the walls, no memory        prev  min(ell, converged field of the map without the new box)
         cap    prev lowered by the capsule tables (a14_capsule.py, slide=True) on the four sides of the new box
States   sudden: as a14_sudden.py (a box appears, the robot drives at it)
         path:   recorded pure MPPI paths through narrow gaps, the box nearest to the robot appears
Reference: whole grid, T = 40 s. fails: the choice breaks the margin rule on the reference where the reference replaces
the nominal control. Exact geometry, no detection, no closed loop.
"""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
import json
from math import ceil
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a13_timing import obs
from benchmarks.a14_capsule import Capsules, edges
from benchmarks.a14_cases import scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_starts import pick
from benchmarks.a14_sweep import controller, prepare, write_json

HALVES = [0., .1, .4]
FACE = np.dtype([('f', np.float32, 5), ('table', np.int32), ('ti', np.int32, 30), ('tw', np.float32, 30)])


class Op(ct.Structure):
    _fields_ = [(s, ct.c_int) for s in ('nx', 'ny', 'nv', 'nt')]+[(s, ct.c_float) for s in ('bt', 'bv', 'dx', 'dy')]+[('cx', ct.c_void_p), ('cy', ct.c_void_p)]


class Tab(ct.Structure):
    _fields_ = [('nx', ct.c_int), ('ny', ct.c_int)]+[(s, ct.c_float) for s in ('lx', 'ly', 'hx', 'hy')]+[('data', ct.c_void_p)]


class Cpu:
    def __init__(self, lib, g, op, dyn, caps=None):
        self.dll = ct.CDLL(str(Path(lib).resolve()))
        self.g, self.op, self.dyn, self.caps = g, op, dyn, caps
        self.cx, self.cy = (np.ascontiguousarray(a.reshape(-1), np.float32) for a in (op.cx, op.cy))
        self.o = Op(*op.shape, op.bt, op.bv, op.dx, op.dy, self.cx.ctypes.data, self.cy.ctypes.data)
        self.stores, self.tabs, self.keep = {}, [], []
        for row in caps.levels if caps else []:
            for c, s in row:
                t = s.data_np
                a = np.ascontiguousarray(t[0].transpose(2, 3, 0, 1), np.float32)
                self.keep.append(a)
                self.stores[id(s)] = len(self.tabs)
                self.tabs.append(Tab(*t[0].shape[:2], *t[1][:2], *t[2][:2], a.ctypes.data))
        self.tabs = (Tab*max(len(self.tabs), 1))(*self.tabs)

    def faces(self, segments):
        a, b = (np.array([s[i] for s in segments], float) for i in (0, 1))
        rows = []
        theta, nt = self.g.axes()[-1], self.op.shape[3]
        for store, f in self.caps.groups(a, b, np.zeros(len(a))):
            for c, be, sh in zip(f.center, f.beta, f.shift):
                q = ((theta-be-theta[0])/(2*np.pi/nt)) % nt
                r = np.zeros(1, FACE)
                r['f'], r['table'] = (*(c-self.g.lo[:2]), np.cos(be), np.sin(be), sh), self.stores[id(store)]
                r['ti'], r['tw'] = np.floor(q) % nt, q-np.floor(q)
                rows.append(r)
        return np.concatenate(rows)

    def boxes(self, x, ids, n, m, mt, full=False):
        """Cells of the sweeps 1..n for the query nodes ids and the state x (model units)."""
        nx, ny, nv, nt = self.op.shape
        out = np.zeros((n, 8), np.int32)
        j, xy = ids % (nv*nt), ids//(nv*nt)
        qx, qy, qv, qt = xy//ny, xy % ny, j//nt, j % nt
        if full:
            out[:] = 1, nx-1, 1, ny-1, 0, nt, 0, nv
            return out
        left = np.arange(n-1, -1, -1)                       # sweeps still to come after this one
        t = np.arange(n+1)*self.op.dt
        v0 = x[3] if nv > 1 else self.op.speeds[0]
        v = np.minimum(v0+self.dyn.get('aMax', 0.)*t+(self.op.speeds[1]-self.op.speeds[0] if nv > 1 else 0), self.op.speeds[-1])
        ext = []
        for d in (np.pi, 0., -np.pi/2, np.pi/2):            # -x, +x, -y, +y
            be = np.maximum(abs((x[2]-d+np.pi) % (2*np.pi)-np.pi)-self.dyn['wMax']*t, 0)
            ext.append(np.r_[0, np.cumsum(v*np.maximum(np.cos(be), 0))*self.op.dt][left+1])
        out[:, 0] = np.maximum(qx.min()-np.ceil(ext[0]/self.op.dx)-np.minimum(m, left), 1)
        out[:, 1] = np.minimum(qx.max()+np.ceil(ext[1]/self.op.dx)+np.minimum(m, left)+1, nx-1)
        out[:, 2] = np.maximum(qy.min()-np.ceil(ext[2]/self.op.dy)-np.minimum(m, left), 1)
        out[:, 3] = np.minimum(qy.max()+np.ceil(ext[3]/self.op.dy)+np.minimum(m, left)+1, ny-1)
        rel = (qt-qt[0]+nt//2) % nt-nt//2+qt[0]
        dt = np.minimum(np.ceil(self.dyn['wMax']*left*self.op.dt/(2*np.pi/nt))+mt, left)
        lo, hi = rel.min()-dt, rel.max()+dt+1
        whole = hi-lo >= nt
        out[:, 4], out[:, 5] = np.where(whole, 0, lo), np.where(whole, nt, hi)
        dv = np.minimum(np.ceil(self.dyn.get('aMax', 0.)*left*self.op.dt/(self.op.speeds[1]-self.op.speeds[0]))+1, left) if nv > 1 else 0*left
        out[:, 6], out[:, 7] = np.maximum(qv.min()-dv, 0), np.minimum(qv.max()+dv+1, nv)
        return out

    def solve(self, plane, old, faces, boxes, ids, threads):
        out, ms = np.empty(len(ids), np.float32), np.zeros(3)
        err = self.dll.solve(ct.byref(self.o), plane.ctypes, None if old is None else old.ctypes, 0 if faces is None else len(faces),
                             None if faces is None else faces.ctypes, self.tabs, len(boxes), boxes.ctypes, len(ids), ids.ctypes,
                             out.ctypes, ms.ctypes, threads)
        if err:
            raise RuntimeError(f'solve {err}')
        return out, ms


def sweeps_cost(b):
    """Updated cells in millions."""
    return float(np.prod((b[:, 1::2]-b[:, ::2]).astype(float), 1).sum()/1e6)


def new_box(boxes, near):
    return int(np.argmin([b.distance(near).min() for b in boxes]))


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True, help='GPU library built from a14_starts.cu')
    ap.add_argument('--cpu', type=Path, required=True)
    ap.add_argument('--scenes', type=Path, required=True)
    ap.add_argument('--paths', type=Path, help='recorded pure MPPI runs: use the path states')
    ap.add_argument('--budgets', type=int, nargs='+', default=(16, 32, 64, 96, 128, 192, 256, 384))
    ap.add_argument('--margins', nargs='+', default=['8,2'], help='cells in x, y and slices in theta')
    ap.add_argument('--states', type=int, default=24, help='critical states per scene, and half as many easy ones')
    ap.add_argument('--threads', type=int, default=8)
    ap.add_argument('--cases', nargs='+', required=True)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cases = {c['id']: c for c in json.loads(args.scenes.read_text())['cases']}
    for name in args.cases:
        case = cases[name]
        g, op, p, v0, _ = scene_inputs(case, (2, 1, 1))
        L, r, e, dyn = p.units.length, p.footprint_radius, .04/p.units.length, v0.dynamics_params
        boxes = obs.scene(case)['w'].boxes
        xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
        plane = lambda bs: ((np.min([b.distance(xy) for b in bs], 0)-r)/L).reshape(op.shape[:2]).astype(np.float32)
        clear = lambda bs, x: float((min(b.distance(np.array(x[:2])[None])[0] for b in bs)-r)/L)
        rng, inner = np.random.default_rng(int(case.get('scenario_seed', 7))+1), boxes[:len(case['boxes'])]
        with ExitStack() as stack, controller(p) as gate:
            d = Resident(args.lib, op, 32)
            stack.callback(d.close)

            def field(bs, seconds=40):
                d.seed(plane(bs))
                d.run(ceil(seconds/(op.dt*p.units.time)), 3)
                return d.field()
            caps = Capsules(args.lib, g, op, p, dyn, halves=HALVES, slide=True)
            stack.callback(caps.close)
            cpu = Cpu(args.cpu, g, op, dyn, caps)
            J, P = field(boxes), plane(boxes)
            Jf, events = J.reshape(-1), {}

            def add(x, nominal, box):
                """Keep the state if the danger is new and can be avoided."""
                try:
                    q = prepare(gate, g, dict(state=[float(v) for v in x], nominal=[float(v) for v in nominal]))
                except ValueError:
                    return None
                if box not in events:
                    W = field([b for i, b in enumerate(boxes) if i != box])
                    events[box] = W.reshape(-1), np.ascontiguousarray(W.transpose(2, 3, 0, 1)), cpu.faces(edges(boxes[box]))
                h, ho = (q['w']@F[q['indices']].astype(float) for F in (Jf, events[box][0]))
                if h[0] <= 0 or h[1:].max() <= 0 or pick(ho, e) != 0:
                    return None
                return dict(q=q, h=h, ref=pick(h, e), x=[float(x[0])/L, float(x[1])/L, float(x[2]), float(x[3])/p.units.length*p.units.time], box=box)

            crit, easy = [], []
            if args.paths:
                run = json.loads((args.paths/f'{name}_mppi-none.json').read_text())
                planner, goal = make_nominal(p, 'pursuit'), np.array(case['goal'])
                for row in run['rows']:
                    x = np.array(row['state'])
                    near = new_box(inner, x[None, :2])
                    if clear(inner, x)*L > .6:
                        continue
                    z = add(x, np.atleast_1d(planner.control(x, goal)), near)
                    if z:
                        (easy if z['ref'] == 0 else crit).append(z)
            else:
                line = np.array(case['start'][:2])+np.linspace(.1, .9, 60)[:, None]*(np.array(case['goal'])-np.array(case['start'][:2]))
                box = new_box(inner, line)
                for _ in range(20000):
                    if len(crit) >= args.states:
                        break
                    aim = boxes[box].center+rng.uniform(-1, 1)*np.array([np.cos(boxes[box].yaw), np.sin(boxes[box].yaw)])*boxes[box].half[0]
                    psi, dist = rng.uniform(-np.pi, np.pi), rng.uniform(r, r+1.4)
                    pos = aim-dist*np.array([np.cos(psi), np.sin(psi)])
                    if clear(boxes, pos) <= 0:
                        continue
                    z = add([*pos, psi+rng.uniform(-.3, .3), rng.uniform(p.model.v_min, p.model.v_max)], [0., 0.], box)
                    if z:
                        (easy if z['ref'] == 0 else crit).append(z)
            crit, easy = ([v[i] for i in np.linspace(0, len(v)-1, min(len(v), m)).astype(int)] for v, m in ((crit, args.states), (easy, args.states//2)))
            rows = []
            for z in crit+easy:
                q, h, (_, W, F) = z['q'], z['h'], events[z['box']]
                ids, back = np.unique(q['indices'].reshape(-1), return_inverse=True)
                ids = ids.astype(np.int32)
                back = back.reshape(q['indices'].shape)
                w = q['w']
                ok = (h[1:]-e >= .8*(h[0]-e)).any()
                row = dict(ref=z['ref'], h=float(h[0]*L), x=z['x'], box=z['box'], clear=clear(boxes, np.array(z['x'][:2])*L)*L, arms={})
                for margin in args.margins:
                    m, mt = (int(v) for v in margin.split(','))
                    for n in args.budgets:
                        b = cpu.boxes(z['x'], ids, n, m, mt)
                        for k, (old, faces) in dict(ell=(None, None), prev=(W, None), cap=(W, F)).items():
                            out, ms = cpu.solve(P, old, faces, b, ids, args.threads)
                            v = w@out[back].astype(float)
                            a = pick(v, e)
                            fail = bool(a < 0 or (h[1+a]-e < .8*(h[0]-e) if ok else h[1+a] < h[1:].max()-.01))
                            row['arms'][f'{k}|{margin}|{n}'] = [a, fail, bool(a >= 0 and h[1+a] <= 0), float(v[0]*L), *ms.round(3).tolist(), round(sweeps_cost(b), 3)]
                rows.append(row)
        write_json(args.out/f'{name}.json', dict(case=name, rows=rows, dt=op.dt*p.units.time, budgets=list(args.budgets), margins=args.margins))
        c = [r for r in rows if r['ref'] != 0]
        print(name, 'critical', len(c), 'easy', len(rows)-len(c), flush=True)
        for margin in args.margins:
            for k in ('ell', 'prev', 'cap'):
                print('  ', margin, k, ' '.join(f"{n}:{sum(r['arms'][f'{k}|{margin}|{n}'][1] for r in c)}/{np.median([sum(r['arms'][f'{k}|{margin}|{n}'][4:7]) for r in rows] or [0]):.0f}ms" for n in args.budgets), flush=True)


if __name__ == '__main__':
    main()
