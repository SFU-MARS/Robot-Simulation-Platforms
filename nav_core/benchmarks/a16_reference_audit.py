"""One-factor audit of the archived A16 finite-horizon physical reference.

No navigation defaults or historical arrays are changed. All variants use the
same physical terminal, domain, query state and elapsed horizon. Refined grids
are nested. A continuous straight-control witness is independent of the PDE.
"""
import argparse
import itertools
import json
from pathlib import Path
import time

import numpy as np
from numba import njit

from benchmarks.a_scenarios import load, load_profile, scene
from benchmarks.a_theory_validation import sha, write_json
from fast_brt import corner
from fast_brt.corner_numba import _new_4d
from fast_brt.theory_reference import MonotoneReference

OUT = Path('benchmarks/results/experiment_a/a1_reference_witness')
CACHE = Path('outputs/a16_reference_audit')
CONFIGS = {
    'legacy': (1, 30, 11, False),
    'constrained': (1, 30, 11, True),
    'theta60': (1, 60, 11, True),
    'speed21': (1, 30, 21, True),
    'xy_half': (2, 30, 11, True),
    'time_fine': (1, 30, 11, True),
}


@njit(cache=True)
def sweep(src, dst, terminal, n, dx, dt, c, s, v, a, w, lo, hi, constrained):
    for i in range(src.size):
        dst[i] = _new_4d(src, terminal, i, n[0], n[1], n[2], n[3], dx,
                         dt, c, s, v, a, w, v[0], v[-1], lo, hi, True, constrained)


def straight_bound(world, radius, state, horizon):
    x, y, theta, speed = state
    t = np.linspace(0, horizon, int(np.ceil(horizon / .0005)) + 1)
    path = np.array([x, y]) + t[:, None] * speed * np.array([np.cos(theta), np.sin(theta)])
    return float((world.distance(path) - radius).min() - speed * np.diff(t).max() / 2)


def stencil_report(g, value, q, world, p, horizon):
    f = (q - g.lo) / g.dx
    i0 = np.floor(f).astype(int)
    weights = f - i0
    records = []
    for bits in itertools.product((0, 1), repeat=4):
        idx = i0 + bits
        idx[-1] %= g.n[-1]
        state = np.array([a[i] for a, i in zip(g.axes(), idx)])
        physical = [state[0]*p.units.length, state[1]*p.units.length,
                    state[3], state[2]*p.units.length/p.units.time]
        weight = float(np.prod([weights[d] if b else 1-weights[d] for d, b in enumerate(bits)]))
        bound = straight_bound(world, p.footprint_radius, physical, horizon)
        records.append(dict(index=idx.tolist(), state_xy_theta_v=physical, weight=weight,
                            value=float(value[tuple(idx)]), straight_clearance_lower_m=bound))
    return records


def run(label):
    factor, nt, nv, constrained = CONFIGS[label]
    archive = Path('outputs/experiment_a1_overlay/qbot_forward_A16.npz')
    with np.load(archive) as a:
        meta = json.loads(str(a['metadata']))
        xs, ys, archived = a['xs'], a['ys'], a['reference']
    case = next(c for c in load()['cases'] if c['id'] == 'qbot_forward_A16')
    p = load_profile(case['robot']); world = scene(case)['w']
    witness = json.loads((OUT/'qbot_forward_A16.json').read_text())
    state = np.array(witness['state_xy_theta_v'])
    q = np.array([state[0]/p.units.length, state[1]/p.units.length,
                  state[3]*p.units.time/p.units.length, state[2]])
    center = np.array([(xs[0]+xs[-1])/2, (ys[0]+ys[-1])/2])/p.units.length
    half = (meta['reference']['grid'][0]-1) * .05 / 2
    g = corner.WindowGrid4D.around(center, half, .05/factor, nt, nv, .125, 1.)
    amax = p.phys['a_max'] * p.units.time**2/p.units.length
    wmax = p.phys['w_max'] * p.units.time
    # Reproduce the legacy arithmetic exactly, including float32 dt.
    target = float(np.float32(meta['reference']['dt_model'])) * meta['reference']['steps']
    dt_cfl = corner.cfl_dt_4d(g, amax, wmax)
    steps = meta['reference']['steps'] if factor == 1 and nt == 30 and nv == 11 else int(np.ceil(target/dt_cfl))
    if label == 'time_fine':
        # Match the finer-XY time step while retaining the coarse spatial grid.
        fine_grid = corner.WindowGrid4D.around(center, half, .025, 30, 11, .125, 1.)
        steps = int(np.ceil(target/corner.cfl_dt_4d(fine_grid, amax, wmax)))
    dt = target/steps
    st = corner.Stepper4D(g, dt, amax, wmax, speed_boundary='constrained' if constrained else 'legacy')
    elapsed = float(st.dt)*steps*p.units.time
    gx, gy = np.meshgrid(*g.axes()[:2], indexing='ij')
    plane = ((world.distance(np.column_stack([gx.ravel(), gy.ravel()])*p.units.length)
              - p.footprint_radius)/p.units.length).reshape(gx.shape)
    terminal = np.broadcast_to(plane[:, :, None, None], g.shape).astype(np.float32).copy()
    src = terminal.copy(); dst = np.empty_like(src)
    started = time.perf_counter()
    n, dx = np.array(g.shape), np.array(st.dxs)
    for k in range(steps):
        lo, hi = st.deriv_bounds_v(src)
        sweep(src.ravel(), dst.ravel(), terminal.ravel(), n, dx, st.dt, st.cos, st.sin,
              st.v, np.float32(amax), np.float32(wmax), lo, hi, constrained)
        src, dst = dst, src
    solve_seconds = time.perf_counter()-started
    xx, yy = np.meshgrid(xs, ys)
    queries = np.column_stack([xx.ravel()/p.units.length, yy.ravel()/p.units.length,
                              np.full(xx.size, q[2]), np.full(xx.size, q[3])])
    field = g.interpolate(src, queries).reshape(xx.shape)
    result = dict(variant=label, grid=list(g.shape), dx_m=g.dx[0]*p.units.length,
                  nt=nt, nv=nv, speed_boundary=st.speed_boundary,
                  steps=steps, horizon_s=elapsed, target_horizon_s=target*p.units.time,
                  query_state_xy_theta_v=state.tolist(), query_value=float(g.interpolate(src, q[None])[0]),
                  query_terminal_interpolated=float(g.interpolate(terminal, q[None])[0]),
                  query_terminal_exact=float(world.distance(state[None,:2])[0]-p.footprint_radius)/p.units.length,
                  straight_clearance_lower_m=straight_bound(world,p.footprint_radius,state,elapsed),
                  interpolation_nodes=stencil_report(g,src,q,world,p,elapsed),
                  seconds=solve_seconds, archive_sha256=sha(archive),
                  source_sha256={str(f):sha(f) for f in [Path(__file__),Path('../fast-brt/fast_brt/corner.py'),Path('../fast-brt/fast_brt/corner_numba.py')]})
    if label == 'legacy':
        result['full_display_replay_max_error'] = float(abs(field-archived).max())
        assert result['full_display_replay_max_error'] < 1e-12
    if label == 'constrained':
        # Independent float64 vectorized operator; keep fixed XY terminal data.
        # This control checks kernel algebra and remote XY boundary effects.
        op = MonotoneReference(g.shape,g.dx[0],g.dx[1],g.axes()[-1],g.axes()[2],wmax,amax)
        ratio = float(st.dt)/op.dt
        op.cx *= ratio; op.cy *= ratio; op.bt *= ratio; op.bv *= ratio; op.dt=float(st.dt)
        independent = terminal.astype(float)
        for k in range(steps):
            independent = np.minimum(independent, op.step_numpy(independent, terminal))
        independent_value = float(g.interpolate(independent,q[None])[0])
        result['independent_float64_fixed_xy_value'] = independent_value
        result['independent_query_abs_difference'] = abs(independent_value-result['query_value'])
    CACHE.mkdir(parents=True,exist_ok=True);OUT.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(CACHE/(label+'.npz'),xs=xs,ys=ys,field=field,clearance=(world.distance(np.column_stack([xx.ravel(),yy.ravel()]))-p.footprint_radius).reshape(xx.shape))
    write_json(OUT/('audit_'+label+'.json'),result)
    print(label, 'value', result['query_value'], 'seconds', solve_seconds, flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--variants',nargs='+',choices=CONFIGS,default=list(CONFIGS))
    args=ap.parse_args()
    for label in args.variants:
        print('START',label,flush=True)
        run(label)


if __name__=='__main__':main()
