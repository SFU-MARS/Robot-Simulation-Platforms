"""P2.5–P2.6. Single-query scheduling on the P2.4 outward-rounded CUDA stencil."""
from fractions import Fraction
from time import perf_counter

import numpy as np

from benchmarks.a13_bounds import CHECKPOINTS, box, choices, pack, prepare


def scales(gate):
    limits = np.ones(1) if gate.plant_model is None else gate.plant_model.u_high
    return np.atleast_1d(gate.controls_to_phys(limits[None])[0])


def close_enough(u, others, scale, rho):
    """Bound physical component differences relative to stored positive control limits."""
    if not np.isfinite(scale).all() or np.any(scale<=0) or not np.isfinite(rho) or rho<0:
        raise ValueError('bad deviation bound')
    distance = np.abs(others-u)
    limit = rho*scale
    if not np.isfinite(distance).all() or not np.isfinite(limit).all():
        raise ValueError('nonfinite control difference')
    # Strictly ordered rounded results preserve the order of the exact operands.
    # Equality can hide rounding in either direction. Compare represented reals exactly.
    if np.any(distance>limit):
        return False
    return all(abs(Fraction(others[i,j])-Fraction(u[j]))<=Fraction(rho)*Fraction(scale[j])
               for i,j in zip(*np.nonzero(distance==limit)))


def bounded(intervals, actions, scale, rho):
    pick = choices(intervals)
    if rho is None or pick['guard'] is None:
        return pick['guard']
    if rho==0 or pick['ordered'] is not None:
        return pick['ordered']
    i = pick['guard']
    earlier = np.flatnonzero(intervals[:i,1]>=0)
    return i if close_enough(actions[i],actions[earlier],scale,rho) else None


def next_radius(radius, k, width, previous, small):
    """Only expand. A stall advances a stage. A finite deadline forces global sweeps."""
    if radius is None or k<32:
        return radius
    if k>=(96 if small else 640):
        return None
    if previous is not None and width>=.85*previous:
        return {10:None if small else 18,18:32,32:48,48:None}[radius]
    return radius


def region(shape,xy,radius):
    if radius is None:
        return (1,1,shape[0]-2,shape[1]-2)
    low = np.maximum(1,xy.min(axis=0)-radius)
    high = np.minimum(np.array(shape[:2])-1,xy.max(axis=0)+radius+1)
    return tuple(int(v) for v in (*low,*(high-low)))


def request(b,gate,g,plane,probe,schedule,rho,*,frozen=False,trace=None,budget=2048,two=True):
    if schedule not in ('local','adaptive','global'):
        raise ValueError('unknown schedule')
    start = perf_counter()
    b.seed(plane,frozen=frozen)
    q = prepare(gate,g,probe)
    ids,lo,hi,_ = pack([q])
    if ids.size>b.capacity or ids.max()>=np.prod(b.shape):
        raise ValueError('query capacity')
    b.call('load_actions',*ids.shape,ids.ctypes.data,lo.ctypes.data,hi.ctypes.data)
    xy = np.array(np.unravel_index(q['indices'],b.shape)[:2]).T
    pairs = np.empty((len(ids),2))
    actions = q['actions'].reshape(len(ids),-1)
    scale = scales(gate)
    radius = 10 if schedule=='adaptive' else None
    prior = active = full_at = None
    age = last = 0
    whole = region(b.shape,xy,None)
    for k in CHECKPOINTS:
        if k>budget:
            break
        if k:
            new = box(b.shape,xy,k,True) if schedule=='local' else region(b.shape,xy,radius)
            if new!=active:
                active,age = new,0
            if active==whole and full_at is None:
                full_at = last+1
            b.call('advance_bounds',*active,k-last,int(two),max(0,2-age),0)
            age += k-last
        last = k
        b.call('get_slack',*ids.shape,pairs.ctypes.data,None)
        idx = bounded(pairs,actions,scale,rho)
        if trace is not None:
            trace.append(dict(k=k,box=active,nominal=pairs[0].tolist(),
                              best=pairs.max(axis=0).tolist(),possible=int((pairs[:,1]>=0).sum()),
                              passed=int((pairs[:,0]>=0).sum()),index=idx))
        if idx is not None:
            command = actions[idx].tolist() if idx>=0 else None
            edge = pairs[idx,0] if idx>=0 else pairs[:,1].max()
            return dict(k=k,index=idx,command=command,full_at=full_at,edge=float(edge),
                        ms=1000*(perf_counter()-start))
        if schedule=='adaptive' and k>=16 and radius is not None:
            uncertain = (pairs[:,0]<0)&(pairs[:,1]>=0)
            width = float(np.max(pairs[uncertain,1]-pairs[uncertain,0]))
            radius = next_radius(radius,k,width,prior,b.shape[2]==1)
            prior = width
    raise ArithmeticError('unresolved at budget')
