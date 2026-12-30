"""Individually selectable navigation policies on the same ordered candidate set."""
from itertools import product

import numpy as np

from benchmarks.a13_bounds import prepare

RULES = ('N','S','C','G','M','F','MF')


def gradient_slacks(gate, grid, q, values, current):
    """Cell derivative in x,y,[v],theta order, evaluated only at interpolation nodes."""
    z = q['states'][0]
    model = gate.plant_model
    point = z if model is None else z[[0,1,3,2]]
    f = (point-grid.lo)/grid.dx
    f[-1] %= grid.n[-1]
    left = np.floor(f).astype(int)
    left[:-1] = np.clip(left[:-1],0,grid.n[:-1]-2)
    corners = np.array(list(product((0,1),repeat=len(f))))
    ids = left+corners
    ids[:,-1] %= grid.n[-1]
    keys = np.ravel_multi_index(tuple(ids.T),grid.shape)
    ix = np.searchsorted(q['indices'],keys)
    if not np.array_equal(q['indices'][ix],keys):
        raise ValueError('missing derivative nodes')
    weights = np.where(corners,f-left,1-(f-left))
    grad = np.empty(len(f))
    for j in range(len(f)):
        w = weights.copy()
        w[:,j] = 2*corners[:,j]-1
        grad[j] = (values[ix]@w.prod(axis=1))/grid.dx[j]
    units = gate.units
    if model is None:
        speed = 1.
        act = grad[2]*units.rate_to_model(q['actions'].reshape(-1))
    else:
        speed = z[3]
        a = units.accel_to_model(q['actions'][:,0])
        if speed<=model.v_min:
            a = np.maximum(a,0.)
        if speed>=model.v_max:
            a = np.minimum(a,0.)
        act = grad[2]*a+grad[3]*units.rate_to_model(q['actions'][:,1])
    rate = speed*(grad[0]*np.cos(z[2])+grad[1]*np.sin(z[2]))+act
    return (.05/units.time)*rate+.2*current


def select(rule,h,length,linear=None):
    if rule not in RULES[1:]+('MFS',):
        raise ValueError(rule)
    if not np.isfinite(h).all() or len(h)<2 or length<=0:
        raise ArithmeticError('invalid field sample')
    step = h[1:]-.8*h[0]
    good = step>=0
    current_bad = False
    if rule=='S':
        current_bad = bool(h[0]<=0)
        good = (h[1:]>0) & (h[0]>0)
    elif rule=='G':
        if linear is None or not np.isfinite(linear).all() or linear.shape!=step.shape:
            raise ArithmeticError('invalid derivative')
        good = linear>=0
    elif rule in ('M','MF','MFS'):
        e = .04/length
        good = h[1:]-e>=.8*(h[0]-e)
    if rule=='MFS':
        current_bad = bool(h[0]<=0)
        good &= (h[1:]>0) & (h[0]>0)
    feasible = np.flatnonzero(good)
    idx = int(feasible[0]) if len(feasible) else -1
    fallback = idx<0 and not current_bad and rule in ('F','MF','MFS') and bool(h[1:].max()>0)
    if fallback:
        idx = int(np.argmax(h[1:]))
    return dict(index=idx,fallback=fallback,h=float(h[0]),max_slack=float(step.max()),
                positive=int((h[1:]>0).sum()),count=len(step),current_bad=current_bad,
                next_h=float(h[idx+1]) if idx>=0 else None,
                slack=float(step[idx]) if idx>=0 else None)


def decide(rule,gate,g,device,x,nominal):
    if rule=='N':
        return nominal,dict(index=0,fallback=False,current_bad=False,slack=None,next_h=None)
    q = prepare(gate,g,dict(state=x,nominal=nominal))
    v = device.nodes(q['indices']).astype(float)
    h = q['w']@v
    linear = gradient_slacks(gate,g,q,v,h[0]) if rule=='G' else None
    result = select(rule,h,gate.units.length,linear)
    idx = result['index']
    return (None if idx<0 else np.atleast_1d(q['actions'][idx])),result
