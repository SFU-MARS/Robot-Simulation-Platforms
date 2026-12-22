"""A1 A06 stopping audit: larger cap versus global residual reactivation.

Does not change runtime defaults or overwrite the frozen A1/A2 results.
All comparisons retain geometry, grid, frozen nodes, global CFL and 4D bounds.
"""
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from numba import njit, set_num_threads

from benchmarks.a_scenarios import axis, load, load_profile
from benchmarks.a_values import compare
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from fast_brt.corner_numba import _new_3d, _new_4d, grid_min_value
from nav_core.safety import Scene, make_filter


@njit(cache=True)
def residual3(W, ell, frozen, n, dx, dt, cos, sin, w):
    out = np.zeros(W.size, np.float32)
    for j in range(W.size):
        if not frozen[j]:
            out[j] = W[j] - _new_3d(W, ell, j, n[0], n[1], n[2], dx, dt, cos, sin, w, True)
    return out


@njit(cache=True)
def residual4(W, ell, frozen, n, dx, dt, cos, sin, speeds, a, w, vmin, vmax, lo, hi):
    out = np.zeros(W.size, np.float32)
    for j in range(W.size):
        if not frozen[j]:
            out[j] = W[j] - _new_4d(W, ell, j, n[0], n[1], n[2], n[3], dx, dt,
                cos, sin, speeds, a, w, vmin, vmax, lo, hi, True)
    return out


def evaluate(case, cfg, args):
    p, _, v = worker_inputs(case['robot'], load_profile(case['robot']).sensor.range)
    kind, kw = options(cfg, case['robot'], 'M5')
    gate = make_filter(p, kind, v, **dict(kw, corner_mode='sync', corner_delay='measured'))
    a, b, normal = np.asarray(case['faces']).transpose(1, 0, 2)
    faces = v.place(a/gate.units.length, b/gate.units.length, normal)
    specs = corner.corner_windows(v, faces, dx=gate.corner_dx, n_theta=gate.corner_theta,
        grouping=gate.corner_grouping, convex=gate.corner_convex != 'skip',
        max_half=gate._max_half(), reach=gate.corner_reach)
    if len(specs) != 1:
        raise ValueError('This paired pilot expects one A06 window')
    spec = specs[0]
    baseline = gate._solve_window(faces, spec, None)
    extra = dict(reach=v.reach) if gate.corner_reach is not None else {}
    larger = corner.solve_window(v, faces, spec, warm_start=gate.corner_warm,
        max_sweeps=args.max_sweeps, **extra)
    g = spec.grid
    sub = type(faces)(*(getattr(faces, f)[list(spec.faces)] for f in
        ('center', 'beta', 'length', 'half_len', 'half_wid', 'collapse', 'shift')))
    U = grid_min_value(v, g, sub).astype(np.float32)
    ell = corner.rectangles_terminal(g, [faces.rectangles()[i] for i in spec.faces], v.alpha)
    par = v.dynamics_params
    four = v.dynamics == 'dubins_4d'
    if four:
        step = corner.Stepper4D(g, corner.cfl_dt_4d(g, par['aMax'], par['wMax']),
            par['aMax'], par['wMax'], v_limits=(par['vMin'], par['vMax']))
        step.fixed_bounds = step.deriv_bounds_v(U)
    else:
        step = corner.Stepper(g, corner.cfl_dt(g, par['v'], par['wMax']), par['v'], par['wMax'])
    frozen = ell <= 0
    frozen[:2] = frozen[-2:] = True
    frozen[:, :2] = frozen[:, -2:] = True
    X, Y = np.meshgrid(*g.axes()[:2], indexing='ij')
    inside = g.contains(np.column_stack((X.ravel(), Y.ravel())), baseline.edge).reshape(X.shape)
    usable = np.broadcast_to(inside.reshape(X.shape+(1,)*(len(g.shape)-2)), g.shape) & ~frozen
    def residual(W):
        inputs = (W.ravel(), ell.ravel(), frozen.ravel(), np.array(g.shape),
            np.asarray(step.dxs), step.dt, step.cos, step.sin)
        if four:
            result = residual4(*inputs, step.v, np.float32(step.a_max), np.float32(step.w_max),
                np.float32(step.v_min), np.float32(step.v_max), *step.fixed_bounds)
        else:
            result = residual3(*inputs, np.float32(step.w_max))
        return result.reshape(g.shape)
    W = baseline.value.copy()
    r = residual(W)  # Warm the compiled audit before recording continuation time.
    expected = np.maximum(W-step.step(W, ell), 0)
    np.testing.assert_array_equal(r[~frozen], expected[~frozen])
    def metrics(field, res):
        return dict(global_down_max=float(res.max()), global_over_tol=int((res>args.tol).sum()),
            usable_down_max=float(res[usable].max()), usable_over_tol=int((res[usable]>args.tol).sum()),
            usable_max_drop=float((baseline.value-field)[usable].max()),
            usable_nonnegative_to_negative=int((usable & (baseline.value>=0) & (field<0)).sum()),
            usable_negative_to_nonnegative=int((usable & (baseline.value<0) & (field>=0)).sum()))
    history = [dict(pass_index=0, **metrics(W,r))]
    sweeps = updates = 0
    begun = time.perf_counter()
    for number in range(1, args.max_passes+1):
        if not np.any(r>args.tol) or sweeps >= args.max_sweeps:
            break
        old = W
        W, stats = corner.stationary_update(W, ell, step, tol=args.tol,
            max_sweeps=args.max_sweeps-sweeps, edge=2, region=r>args.tol,
            frozen=ell<=0, backend='numba')
        if np.any(W>old) or not np.array_equal(W[frozen], U[frozen]):
            raise AssertionError('Continuation changed monotonicity or frozen data')
        sweeps += stats.sweeps
        updates += stats.point_updates
        r = residual(W)
        history.append(dict(pass_index=number, sweeps=int(stats.sweeps), queue_empty=bool(stats.converged),
            **metrics(W,r)))
        if number==1 or number%10==0 or not np.any(r>args.tol):
            print(case['id'], 'pass', number, 'max residual', float(r.max()), flush=True)
    seconds = time.perf_counter()-begun
    # Compare the same interpolated A1 queries with the archived finite-horizon reference.
    archived = np.load(args.reference/'values'/(case['id']+'.npz'))
    s = archived['xy_m']/gate.units.length
    xx, yy = np.meshgrid(s, s)
    rot = case['rotation']
    xy = np.asarray(case['focus'])/gate.units.length + xx[...,None]*axis(rot)+yy[...,None]*axis(rot+np.pi/2)
    z = np.empty((3, *xx.shape, p.model.n_state))
    z[..., :2] = xy
    z[..., 2] = (rot+np.pi+np.deg2rad([-15.,0.,15.]))[:,None,None]
    if four:
        z[..., 3] = gate.to_model(case['start'])[3]
    scene = Scene(v, faces, None, gate.clearance, gate.horizon)
    scene.window_extension = scene.primitive_extension = True
    def query(window):
        scene.corners = [window]
        return scene.hj_margin(z.reshape(-1,p.model.n_state)).reshape(archived['repair'].shape)
    before = query(baseline)
    np.testing.assert_allclose(before, archived['repair'], atol=1e-9, rtol=0)
    after = query(replace(baseline, value=W, _dtheta=None, _dv=None))
    mask = np.broadcast_to(archived['mask'], before.shape)
    row = dict(case=case['id'],shape=list(g.shape),dt=float(step.dt),usable_nodes=int(usable.sum()),
        baseline=dict(sweeps=int(baseline.stats.sweeps),queue_empty=bool(baseline.stats.converged)),
        increased_cap=dict(sweeps=int(larger.stats.sweeps),queue_empty=bool(larger.stats.converged),
            bitwise_equal=bool(np.array_equal(baseline.value,larger.value))),
        continuation=dict(residual_converged=bool(np.max(r)<=args.tol),additional_sweeps=int(sweeps),
            point_updates=int(updates),warm_wall_seconds=seconds,**metrics(W,r)),history=history,
        a1_before=compare(archived['primitive'],before,archived['direct'],mask),
        a1_after=compare(archived['primitive'],after,archived['direct'],mask))
    gate.close()
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=Path('outputs/experiment_a/convergence_a06.json'))
    ap.add_argument('--reference',type=Path,default=Path('outputs/experiment_a'))
    ap.add_argument('--max-sweeps',type=int,default=20000)
    ap.add_argument('--max-passes',type=int,default=200)
    ap.add_argument('--tol',type=float,default=1e-4)
    args = ap.parse_args()
    if args.tol<=0 or args.max_sweeps<8000 or args.max_passes<1:
        ap.error('Require tol>0, max-sweeps>=8000, max-passes>=1')
    set_num_threads(1)
    data = load()
    result = dict(scope='A1 A06 fixed-window convergence pilot; not a stationary-reference proof',
        settings=dict(tol=args.tol,max_sweeps=args.max_sweeps,max_passes=args.max_passes,threads=1),records=[])
    root = Path(__file__).resolve().parents[2]
    names = ['fast-brt/fast_brt/corner.py','fast-brt/fast_brt/corner_numba.py',
        'nav_core/nav_core/safety/scene.py','nav_core/benchmarks/scenarios/experiment_a.json']
    result['input_sha256']={n:hashlib.sha256((root/n).read_bytes()).hexdigest() for n in names}
    args.out.parent.mkdir(parents=True,exist_ok=True)
    for case in data['cases']:
        if case['id'].endswith('_A06'):
            result['records'].append(evaluate(case,data['study'],args))
            args.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print('Saved',args.out,flush=True)


if __name__ == '__main__':
    main()
