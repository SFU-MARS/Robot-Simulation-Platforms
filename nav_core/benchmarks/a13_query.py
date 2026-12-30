"""Offline decision checkpoints on detected A1.2 fields. No online publication.

Real-arithmetic comparison motivates the intervals. Ordinary binary64 sweeps
and interpolation here are numerical diagnostics, not certified enclosures.
"""
from argparse import ArgumentParser
from copy import deepcopy
from itertools import product
from pathlib import Path

import numpy as np

from benchmarks.a12_p0_compare import cases, audit, methods, obs, read, sha, write_json
from nav_core.safety.witness import arc_step

BASE = Path(__file__).parent / 'results/experiment_a/a12_m69/pack8.json'
CHECKPOINTS = (0, 1, 2, 4, 8, 16, *range(32, 2049, 32))


def weights(grid, states):
    """Row-wise sparse interpolation matrix over the union of queried grid nodes."""
    points = states if states.shape[1] == 3 else states[:, [0, 1, 3, 2]]
    f = (points-grid.lo)/grid.dx
    f[:, -1] %= grid.n[-1]
    f[:, :-1] = np.clip(f[:, :-1], 0, grid.n[:-1]-1)
    left = np.floor(f).astype(int)
    left[:, :-1] = np.minimum(left[:, :-1], grid.n[:-1]-2)
    t = f-left
    corner = np.array(list(product((0,1), repeat=len(grid.shape))))
    ids = left[:, None, :] + corner
    ids[:, :, -1] %= grid.n[-1]
    coeff = np.where(corner, t[:, None, :], 1-t[:, None, :]).prod(axis=-1)
    keys = np.ravel_multi_index(tuple(ids.transpose(2,0,1)), grid.shape)
    union, inverse = np.unique(keys.ravel(), return_inverse=True)
    w = np.zeros((len(points), len(union)))
    np.add.at(w, (np.arange(len(points))[:, None], inverse.reshape(keys.shape)), coeff)
    return union, w


def query(gate, grid, probe):
    """Replicate the deterministic step action ordering, without a reference field."""
    z = gate.to_model(np.array(probe['state']))
    u = np.atleast_1d(gate.control_to_model(np.array(probe['nominal'])))
    plant = gate.plant_model
    hi = np.ones(1) if plant is None else plant.u_high
    axes = [np.unique(np.r_[np.linspace(-m,m,n),a])
            for m,n,a in zip(hi, [9] if plant is None else [5,9], u)]
    cand = np.array(list(product(*axes)))
    cand = cand[np.argsort(np.sum(((cand-u)/hi)**2,axis=1), kind='stable')]
    successors = np.repeat(z[None], len(cand), axis=0)
    dt = .05/gate.units.time
    if plant is None:
        arc_step(successors, cand[:,0], dt)
    else:
        successors = plant.step_batch(successors, cand, dt)
    states = np.vstack([z, successors])
    indices, w = weights(grid, states)
    diff = w[1:]-.8*w[0]
    return dict(indices=indices, w=w, states=states, actions=gate.controls_to_phys(cand),
                pos=np.maximum(diff,0), neg=np.minimum(diff,0))


def bounds(q, lo, hi):
    """Two relaxations of the same slack. Merge shared weights before taking extrema."""
    l, h = lo.ravel()[q['indices']], hi.ravel()[q['indices']]
    a, b = q['w']@l, q['w']@h
    independent = (a[1:]-.8*b[0], b[1:]-.8*a[0])
    shared = (q['pos']@l+q['neg']@h, q['pos']@h+q['neg']@l)
    return dict(independent=independent, shared=shared)


def decide(lower, upper):
    """None means unresolved. -1 denotes an empty feasible set."""
    if not (np.isfinite(lower).all() and np.isfinite(upper).all()) or np.any(lower > upper):
        return None
    possible = np.flatnonzero(upper >= 0)
    if not len(possible):
        return -1
    i = int(possible[0])
    return i if lower[i] >= 0 else None


def advance(gpu, c, ell, start, steps):
    op = c.op
    w = np.empty_like(ell)
    count = np.zeros(1, np.int32)
    history = np.empty((steps,3), np.int32)
    delta = np.empty(steps)
    error = gpu.run(*op.shape, op.bt, op.bv, c.lower, op.cx, op.cy, c.center_upper,
                    start, ell, 4, steps, 0., 0., w, count, history, delta)
    if error:
        raise RuntimeError(error.decode())
    n = int(count[0])
    assert n == steps or delta[n-1] == 0
    return w, int(history[:n,0].sum())


def initialize(ell, previous):
    floor = np.full_like(ell, ell.min())
    if previous is None:
        return methods.clamp(floor, ell), ell, None
    old, low, high = previous
    if np.any(ell > old):
        raise ValueError('Additions only')
    shift = float(np.max(old-ell))
    # Monotonicity and constant translations for the same grid and horizon.
    return (methods.clamp(np.maximum(floor, low-shift), ell),
            methods.clamp(high, ell), shift)


def evaluate(gpu, g, c, item, gate, base, previous):
    ell = item['ell']
    lo, hi, shift = initialize(ell, previous)
    snapshot = None
    probes = item['probes']
    queries = [query(gate, g, p) for p in probes]
    answers = [dict(group=p['group'], id=p['id']) for p in probes]
    first = next(a for a in answers if a['group']=='event')
    evaluations = last = 0
    for k in CHECKPOINTS:
        if k:
            lo, m = advance(gpu, c, ell, lo, k-last)
            hi, n = advance(gpu, c, ell, hi, k-last)
            evaluations += m+n
        last = k
        for q, answer in zip(queries, answers):
            if 'independent' in answer and 'shared' in answer:
                continue
            for key, pair in bounds(q, lo, hi).items():
                if key not in answer:
                    choice = decide(*pair)
                    if choice is not None:
                        answer[key] = dict(k=k, index=choice, evaluations=evaluations)
        if snapshot is None and 'shared' in first:
            # advance allocates fresh outputs. Later diagnostic work never feeds the next frame.
            snapshot = (ell, lo, hi)
        if all('shared' in a and 'independent' in a for a in answers):
            break

    # Only post-hoc checks use the saved field, commands and work counts.
    ref = item['j']
    field = audit.motion.Field(g,ref)
    for q, p, answer in zip(queries, probes, answers):
        values = field.hj_margin(q['states'])
        np.testing.assert_allclose(q['w']@ref.ravel()[q['indices']], values, atol=1e-14, rtol=1e-14)
        slack = values[1:]-.8*values[0]
        choice = decide(slack,slack)
        prior = p['decisions']['M0']
        assert choice is not None and (choice == -1) == bool(prior['failed'])
        assert (None if choice == -1 else np.atleast_1d(q['actions'][choice]).tolist()) == prior['command']
        assert prior['h'] == values[0] and prior['slack'] == slack.max()
        answer['reference'] = choice
        for method in ['shared','independent']:
            if method in answer:
                assert answer[method]['index'] == choice, (item['tag'],answer)
    return dict(kind=item['kind'], shift=shift, two=base['arms']['Two']['n'],
                previous=base['arms']['Previous']['n'], answers=answers), snapshot


def run(root, out, inherit):
    if not __debug__ or out.exists():
        raise ValueError('Enable assertions and choose a new directory')
    out.mkdir(parents=True)
    lib = root/'gpu/full.so'
    gpu = methods.CudaJacobi(lib)
    base = read(BASE)['rows']
    results = dict(inherit=inherit, checkpoints=CHECKPOINTS, rows={}, sources={f.name:sha(f) for f in (
        lib, Path(__file__), BASE, root/'replay/complete.json', root/'check_replay/manifest.json')})
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    for name in obs.SELECTED:
        g,c,p,items = cases(root,name)
        _,_,v0 = obs.worker_inputs(p.name,p.sensor.range)
        kind,kw = obs.options(cfg,p.name,'M4')
        gate = obs.make_filter(p,kind,v0,**kw)
        try:
            previous = None
            for item in items:
                if item['kind'] == 'deletion':
                    continue
                key = item['tag']
                result, snapshot = evaluate(gpu,g,c,item,gate,base[key],previous)
                if inherit:
                    previous = snapshot
                results['rows'][key] = result
                print(key, [(a['id'], a.get('shared')) for a in result['answers'] if a['group']=='event'],
                      result['two'], flush=True)
        finally:
            gate.close()
    write_json(out/'query.json', results)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--inherit', action='store_true')
    args = parser.parse_args()
    run(args.run,args.out,args.inherit)
