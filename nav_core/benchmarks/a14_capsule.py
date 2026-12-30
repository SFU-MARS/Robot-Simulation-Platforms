"""Prototype of a V0 meant as a start field: a wall segment inflated by the round footprint (a capsule).

Terminal: distance to the segment minus the footprint radius, i.e. the real clearance. A segment on the surface of an
obstacle gives a terminal >= ell everywhere, so its converged value is an upper bound of the joint value J (continuous
problem). Tables exist for a few half lengths. A face takes the longest table that is not longer than the face and slides
it along the face (collapse); every piece lies on the face, so the bound stays valid. Outside a table a face says nothing.
slide=True takes the minimum over all shifts instead of the one nearest to the state. With V_c the minimum over shifts in
[-c, c], computed once when the tables are loaded for c = dx, 2 dx, 4 dx, ..., two placements give any wall length.

Tables come from the monotone scheme of the online grid (GPU, T = 40 s), not from the ODP pipeline of fast-brt. They are
read by the placement kernel of a14_cases.cu.
"""
import ctypes as ct
from math import ceil
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from benchmarks.a13_timing import obs
from benchmarks.a14_cases import Primitive, Table
from benchmarks.a14_feedback import Resident

HALVES = {'burger': (0., .05, .1, .2, .3), 'qbot_forward': (0., .1, .2, .4, .7)}     # metres
REACH = {'burger': .6, 'qbot_forward': 1.6}
SOLVED = {}                                 # tables of this process


class Store(Primitive):
    """One table [x, y, v, theta] on the GPU for one online grid. lo, dx in model units."""
    def __init__(self, lib, g, data, lo, dx):
        self.g, n = g, data.shape
        self.v0 = SimpleNamespace(n=n, lo=lo, dx=dx)
        self.dll = ct.CDLL(str(lib.resolve()))
        self.dll.open_store.restype = self.dll.place_store.restype = ct.c_char_p
        self.dll.close_store.restype = None
        self.theta, self.data_np = g.axes()[-1], (data, lo, dx)
        nv = n[2]
        vi = np.minimum(np.arange(nv), max(nv-2, 0)).astype(np.int32)       # the speeds of the online grid
        # reach = -1e6: a huge value outside the table. drop = 1e6: no pruning.
        t = Table(n[0], n[1], nv, n[3], *lo[:2], *dx[:2], *(-lo[:2]), -1e6, 1., 1e6, *g.dx[:2])
        self.s = ct.c_void_p()
        self.check(self.dll.open_store(ct.byref(self.s), ct.byref(t), np.ascontiguousarray(data, np.float32).ctypes, nv,
                                       vi.ctypes, (np.arange(nv)-vi).astype(np.float32).ctypes))


def solve(lib, op, p, half, dx, nt, reach, dyn, cfl):
    """Converged field of one capsule. half, dx, reach in model units."""
    n = [2*ceil((half+reach)/dx)+1, 2*ceil(reach/dx)+1]
    x, y = (dx*(np.arange(m)-m//2) for m in n)
    theta = -np.pi+2*np.pi/nt*np.arange(nt)
    table = obs.MonotoneReference((*n, len(op.speeds), nt), dx, dx, theta, op.speeds, dyn['wMax'], dyn.get('aMax', 0.), cfl)
    X, Y = np.meshgrid(x, y, indexing='ij')
    ell = np.hypot(np.maximum(np.abs(X)-half, 0), Y)-p.footprint_radius/p.units.length
    d = Resident(lib, table, 32)
    try:
        d.seed(ell.astype(np.float32))
        d.run(ceil(40/(table.dt*p.units.time)), 3)
        return d.field(), np.array([x[0], y[0], theta[0]]), np.array([dx, dx, 2*np.pi/nt])
    finally:
        d.close()


def window(table, m):
    """Minimum of a table over shifts of -m..m nodes along x."""
    v, lo, dx = table
    v = np.pad(v, ((2*m, 2*m), (0, 0), (0, 0), (0, 0)), constant_values=1e5)
    out = np.lib.stride_tricks.sliding_window_view(v, 2*m+1, 0).min(-1) if m < 3 else v
    if m >= 3:                                              # doubling: windows of 1, 2, 4, ... nodes
        w = 1
        while w < 2*m+1:
            s = min(w, 2*m+1-w)
            out, w = np.minimum(out[:-s], out[s:]), w+s
    return np.ascontiguousarray(out), lo-np.array([m*dx[0], 0, 0]), dx


class Capsules:
    def __init__(self, lib, g, op, p, dyn, fine=1, nt=30, halves=None, slide=False, longest=3.):
        self.L, self.g = p.units.length, g
        self.halves = np.array(halves or HALVES[p.name])
        key = (p.name, op.dx/fine, nt, len(op.speeds), tuple(self.halves))
        if key not in SOLVED:
            SOLVED[key] = [solve(lib, op, p, h/self.L, op.dx/fine, nt, REACH[p.name]/self.L, dyn, op.cfl) for h in self.halves]
        self.tables, self.slide = SOLVED[key], slide
        self.stores = [Store(lib, g, *t) for t in self.tables]
        self.bytes = sum(t[0].nbytes for t in self.tables)
        self.levels = []                                    # per table: [(c in metres, store)], c rising
        for k, t in enumerate(self.tables if slide else []):
            top = (self.halves[k+1] if k+1 < len(self.halves) else max(longest/2, self.halves[k]+.1))-self.halves[k]
            row, m, dx = [(0., self.stores[k])], 1, t[2][0]
            while m*dx*self.L <= top:
                w = window(t, m)
                row.append((m*dx*self.L, Store(lib, g, *w)))
                self.bytes += w[0].nbytes
                m *= 2
            self.levels.append(row)

    def groups(self, a, b, slack):
        """(store, faces) that together cover the segments."""
        half, center, beta = np.linalg.norm(b-a, axis=1)/2, (a+b)/2, np.arctan2(*(b-a).T[::-1])
        pick = np.searchsorted(self.halves, half+1e-9, side='right')-1
        if not self.slide:
            for k in np.unique(pick):
                m = pick == k
                yield self.stores[k], SimpleNamespace(center=center[m]/self.L, beta=beta[m], shift=-slack[m]/self.L,
                                                      collapse=(half[m]-self.halves[k])/self.L)
            return
        todo = {}
        for i, k in enumerate(pick):
            c = half[i]-self.halves[k]
            ck, store = [r for r in self.levels[k] if r[0] <= c+1e-9][-1]
            rest = max(c-ck, 0.)
            step = ck or self.tables[k][2][0]*self.L/2      # less than one node: explicit shifts, half a node apart
            n = int(np.ceil(rest/step-1e-9))+1 if rest > 1e-9 else 1
            for s in np.linspace(-rest, rest, n) if n > 1 else [0.]:
                todo.setdefault(id(store), (store, []))[1].append((*(center[i]+s*np.array([np.cos(beta[i]), np.sin(beta[i])])), beta[i], slack[i]))
        for store, r in todo.values():
            r = np.array(r)
            yield store, SimpleNamespace(center=r[:, :2]/self.L, beta=r[:, 2], shift=-r[:, 3]/self.L, collapse=np.zeros(len(r)))

    def close(self):
        for s in self.stores+[s for row in self.levels for c, s in row if c]:
            s.close()

    def add(self, d, a, b, slack=None):
        """Lower the present field of d by the segments a-b (metres). slack: metres by which a segment may leave the
        obstacle; raising its value by the slack keeps the upper bound."""
        for store, faces in self.groups(a, b, np.zeros(len(a)) if slack is None else slack):
            store.place(d, faces, keep=True)

    def field(self, d, segments):
        """min over segments (a, b) in metres; large where no table reaches. Overwrites d."""
        a, b = (np.array([s[i] for s in segments], float) for i in (0, 1))
        d.seed(np.full(d.op.shape[:2], 1e5, np.float32))
        t = perf_counter()
        for i, (store, faces) in enumerate(self.groups(a, b, np.zeros(len(a)))):
            store.place(d, faces, keep=i > 0)
        self.place_ms = 1000*(perf_counter()-t)
        return d.field()


def edges(box):
    """The four sides of a box as segments (a, b) in metres."""
    c, s = np.cos(box.yaw), np.sin(box.yaw)
    q = np.asarray(box.center)+np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])*np.asarray(box.half)@np.array([[c, s], [-s, c]])
    return [(q[i], q[(i+1) % 4]) for i in range(4)]
