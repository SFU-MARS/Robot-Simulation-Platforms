"""Experimental action intervals on the frozen-grid operator. Offline only."""
import ctypes as ct
from contextlib import contextmanager
from copy import deepcopy
from pathlib import Path

import numpy as np

from benchmarks.a13_query import CHECKPOINTS, query, obs

POLICIES = ('ordered', 'any', 'guard')
RADII = ((16, 4), (64, 10), (128, 18), (256, 32))


def choices(intervals):
    """-1 means all candidates rejected. None requires more computation."""
    if not np.isfinite(intervals).all() or np.any(intervals[:, 0] > intervals[:, 1]):
        raise ArithmeticError('invalid interval')
    lower, upper = intervals.T
    possible = np.flatnonzero(upper >= 0)
    if not len(possible):
        return dict.fromkeys(POLICIES, -1)
    passed = np.flatnonzero(lower >= 0)
    first = int(passed[0]) if len(passed) else None
    return dict(ordered=first if first == possible[0] else None,
                any=first, guard=first if first == 0 or upper[0] < 0 else None)


def shifts(old, plane):
    if old is None:
        return (0., 0.)
    if old.shape != plane.shape:
        raise ValueError('grid change')
    change = plane-old
    return tuple(float(np.nextafter(max(0., v), np.inf)) if v>0 else 0.
                 for v in (-change.min(), change.max()))


def box(shape, points, k, local):
    limit = np.array(shape[:2])-1
    radius = next((r for end,r in RADII if k<=end), None) if local else None
    if radius is None:
        return (1,1,shape[0]-2,shape[1]-2)
    left = np.maximum(1, points.min(axis=0)-radius)
    right = np.minimum(limit, points.max(axis=0)+radius+1)
    return tuple(int(v) for v in np.r_[left, right-left])


def prepare(gate, grid, probe):
    q = query(gate, grid, probe)
    states = q['states']
    if (not np.isfinite(states).all() or np.any(states[:,:2] < grid.lo[:2])
            or np.any(states[:,:2] > grid.lo[:2]+(grid.n[:2]-1)*grid.dx[:2])
            or (states.shape[1] == 4 and np.any((states[:,3]<grid.v_min)|(states[:,3]>grid.v_max)))):
        raise ValueError('query outside fixed grid')
    return q


def pack(queries):
    """Each row has at most 2*16 grid weights. Merge shared nodes before bounding."""
    stride = 32
    counts = [len(q['actions']) for q in queries]
    ids = np.full((sum(counts),stride),-1,dtype=np.int32)
    low, high = (np.zeros(ids.shape) for _ in range(2))
    start = 0
    for q, count in zip(queries, counts):
        w = q['w']
        mask = (w[0] != 0) | (w[1:] != 0)
        row,col = np.nonzero(mask)
        offset = np.arange(len(row))-np.repeat(np.cumsum(mask.sum(axis=1))-mask.sum(axis=1),
                                               mask.sum(axis=1))
        pos = (start+row, offset)
        ids[pos] = q['indices'][col]
        a,b = .8*w[0,col], w[1+row,col]
        low[pos] = np.nextafter(b-np.nextafter(a,np.inf),-np.inf)
        high[pos] = np.nextafter(b-np.nextafter(a,-np.inf),np.inf)
        start += count
    return ids, low, high, np.r_[0,np.cumsum(counts)]


@contextmanager
def controller(p):
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    kind,kw = obs.options(cfg,p.name,'M4')
    _,_,v0 = obs.worker_inputs(p.name,p.sensor.range)
    gate = obs.make_filter(p,kind,v0,**kw)
    try:
        yield gate
    finally:
        gate.close()


class Bounds:
    """Persistent device buffers for a single fixed grid. Never publishes fields."""
    def __init__(self, library, op):
        lib = self.lib = ct.CDLL(str(Path(library).resolve()))
        self.shape = op.shape
        self.handle = ct.c_void_p()
        self.capacity = 32*64*96
        p,i,d = ct.c_void_p,ct.c_int,ct.c_double
        for name,args in dict(create_bounds=[p,i,i,i,i,d,d,p,p,i], seed_bounds=[p,p,i,d,d,d],
                              advance_bounds=[p]+[i]*8, read_bounds=[p,p], save_bounds=[p],
                              load_actions=[p,i,i,p,p,p], get_slack=[p,i,i,p,p]).items():
            f = getattr(lib,name)
            f.argtypes = args
            f.restype = ct.c_char_p
        lib.free_bounds.argtypes = [p]
        lib.free_bounds.restype = None
        if (op.center_weight_min < 1e-12 or min(op.bt,op.bv)<0 or np.prod(op.shape)>=2**30
                or any(a.dtype!=np.float64 or not a.flags.c_contiguous or a.size!=np.prod(op.shape[2:])
                       for a in (op.cx,op.cy))):
            raise ValueError('unsupported stencil')
        error = lib.create_bounds(ct.byref(self.handle),*op.shape,op.bt,op.bv,op.cx.ctypes.data,
                                  op.cy.ctypes.data,self.capacity)
        if error:
            self.close()
            raise RuntimeError(error.decode())
        self.old = self.saved = None

    def close(self):
        if self.handle:
            self.lib.free_bounds(self.handle)
            self.handle = None

    def call(self, name, *args):
        if not self.handle:
            raise RuntimeError('closed session')
        error = getattr(self.lib,name)(self.handle,*args)
        if error:
            raise RuntimeError(error.decode())

    def save(self):
        self.call('save_bounds')
        self.saved = self.old

    def seed(self, plane, frozen=False):
        if plane.shape!=self.shape[:2] or plane.dtype!=np.float64 or not np.isfinite(plane).all():
            raise ValueError('invalid terminal')
        plane = np.ascontiguousarray(plane)
        prior = self.saved if frozen else self.old
        source = 0 if prior is None else (2 if frozen else 1)
        self.call('seed_bounds',plane.ctypes.data,source,float(plane.min()),*shifts(prior,plane))
        self.old = plane.copy()

    def read(self):
        data = np.empty((*self.shape,2))
        self.call('read_bounds',data.ctypes.data)
        if not np.isfinite(data).all() or np.any(data[...,0]>data[...,1]):
            raise ArithmeticError('invalid bounds')
        return data

    def solve(self, queries, *, local=False, two=False, policies=POLICIES,
              record=False, capture=False, budget=2048):
        if self.old is None or (local and len(queries)!=1):
            raise ValueError('seed first and use one query per spatial solve')
        ids,low,high,ends = pack(queries)
        if ids.size>self.capacity or ids.max()>=np.prod(self.shape):
            raise ValueError('query capacity')
        self.call('load_actions', *ids.shape, ids.ctypes.data, low.ctypes.data, high.ctypes.data)
        xy = np.array(np.unravel_index(queries[0]['indices'], self.shape)[:2]).T
        pairs = np.empty((len(ids),2))
        counter = ct.c_ulonglong()
        answers = [{} for q in queries]
        last = age = 0
        region = None
        for k in CHECKPOINTS:
            if k > budget:
                break
            if k:
                new = box(self.shape, xy, k, local)
                if region != new:
                    region,age = new,0
                self.call('advance_bounds', *region, k-last, int(two), max(0,2-age), int(record))
                age += k-last
            last = k
            self.call('get_slack', *ids.shape, pairs.ctypes.data, ct.byref(counter) if record else None)
            for j,result in enumerate(answers):
                if len(result)==len(policies):
                    continue
                intervals = pairs[ends[j]:ends[j+1]]
                if not np.isfinite(intervals).all():
                    raise ArithmeticError('invalid bound')
                candidates = choices(intervals)
                for policy in policies:
                    idx = candidates[policy]
                    if idx is None or policy in result:
                        continue
                    edge = intervals[idx,0] if idx>=0 else intervals[:,1].max()
                    result[policy] = dict(k=k,index=idx,edge=float(edge),
                                          evaluations=int(2*counter.value) if record else None)
                    if capture and j==0 and policy=='ordered':
                        self.save()
            if all(len(r)==len(policies) for r in answers):
                break
        return answers
