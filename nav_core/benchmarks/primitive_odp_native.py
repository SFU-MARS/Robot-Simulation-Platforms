"""Burger ODP validation against analytic bounds on common native nodes.

Run in the offline Python 3.8 environment. The only outputs are under --out.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform

import numpy as np
from scipy.optimize import brentq

from fast_brt.query import PrimitiveV0

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / 'fast-brt'
RELEASE = BASE / 'results/v0/v0_dubins_3d_linear_alpha20_low.npz'
SHAPES = {'base': (241, 241, 60), 'theta': (241, 241, 120), 'xy': (481, 481, 60)}
A = np.sqrt(20.)
GUARD = 1.e-6  # Used only to count well separated sign disagreements.


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def solve(folder):
    from fast_brt.config import Config
    from fast_brt.v0 import export_v0, solve_v0, v0_initial_value
    folder.mkdir()
    for axis, shape in SHAPES.items():
        c = Config.from_json('configs/v0_dubins_3d.json')
        if axis != 'base':
            c.grid_points = list(shape)
            c.t_step = .008  # config validation only, ODP chooses its own CFL steps
            c.validate()
        for acc in ('low', 'medium'):
            export_v0(c, 20., 'linear', acc, folder / (acc + '_' + axis + '.npz'), solver='odp')
            if axis == 'base':
                v, steps = solve_v0(c, v0_initial_value(c, 20., 'linear') - .5, acc)
                np.savez(folder / (acc + '_direct.npz'), value=v, steps=steps)


def bounds(states):
    """Unit-speed Burger. Inner/outer tests are sufficient and may leave a gap."""
    x, y, theta = states.T
    c, s = np.cos(theta), np.sin(theta)

    def level(x, y):
        return np.maximum(abs(x), A * abs(y)) - .5

    ell = level(x, y)
    upper = ell.copy()
    # For t <= pi/2, forward displacement belongs to [sin(t), t].
    # The absolute lateral displacement is at most 1-cos(t).
    for t in np.arange(1, 158) / 100:
        mid, half = (t + np.sin(t)) / 2, (t - np.sin(t)) / 2
        lat = 1 - np.cos(t)
        xmax = abs(x + c * mid) + half * abs(c) + lat * abs(s)
        ymax = abs(y + s * mid) + half * abs(s) + lat * abs(c)
        upper = np.minimum(upper, level(xmax, ymax))
    # Three feasible controls. Account for motion between sample times.
    lower = np.full_like(x, -np.inf)
    dt = .005
    for w in (-1., 0., 1.):
        m = ell.copy()
        for t in np.arange(1, 401) * dt:
            f, b = (np.sin(t), w * (1 - np.cos(t))) if w else (t, 0.)
            m = np.minimum(m, level(x + c * f - s * b, y + s * f + c * b))
        lower = np.maximum(lower, m - A * dt / 2)
    assert np.all(lower <= upper + 1.e-12)
    return ell, lower, upper


def evaluate(folder, out):
    release = PrimitiveV0.load(RELEASE)
    assert sha(RELEASE) == 'aa634c3c7175134e67b22f41e5f75e6a0410ec8bf4aa10cb231bbcc92b197c39'
    ix = np.arange(96, 145)
    idx = np.stack(np.meshgrid(ix, ix, np.arange(60), indexing='ij'), axis=-1).reshape(-1, 3)
    states = release.lo + release.dx * idx
    ell, lo, hi = bounds(states)
    outside = ell > GUARD
    unsafe = outside & (hi < -GUARD)
    safe = outside & (lo > GUARD)
    unresolved = outside & ~(safe | unsafe)
    arrays = dict(states=states, ell=ell, lower=lo, upper=hi, unsafe=unsafe, safe=safe)
    # At this head-on state the full-rate turn achieves the all-control bound.
    t = brentq(lambda t: 1 - np.cos(t) - A * (.9 - np.sin(t)), 0., np.pi/2)
    assert A * abs(.9 - t) <= 1 - np.cos(t)
    report = dict(analytic_probe=1 - np.cos(t) - .5, sha256=sha(RELEASE), analysis_sha256=sha(Path(__file__)),
                  nodes=len(idx), outside=int(outside.sum()), unsafe=int(unsafe.sum()),
                  safe=int(safe.sum()), unresolved=int(unresolved.sum()), guard=GUARD,
                  analytic_zero=float(np.sin(np.pi/3) + .5/A), rows=[])
    for axis, shape in SHAPES.items():
        factor = (np.array(shape) - [1, 1, 0]) // [240, 240, 60]
        for acc in ('low', 'medium'):
            key = acc + '_' + axis
            tab = PrimitiveV0.load(folder / (key + '.npz'))
            assert tab.data.shape == shape and tab.data.dtype == np.float32
            assert np.isfinite(tab.data).all() and tab.horizon == 2. and tab.alpha == 20.
            assert tab.encoding == 'linear' and tab.meta['accuracy'] == acc
            assert tab.meta['target_set_mode'] == 'brt' and tab.meta['solver'] == 'odp'
            assert tab.dynamics_params == dict(v=1, wMax=1, uMode='max')
            np.testing.assert_allclose(tab.lo + tab.dx * (idx * factor), states, rtol=0, atol=1.e-13)
            v = tab.data[tuple((idx * factor).T)].astype(float) - .5
            faces = tab.place([-.5, .5/A], [.5, .5/A], [0., 1.])
            assert faces.collapse[0] == 0 and np.all(tab.local(states, faces)[1])
            err = float(np.max(abs(tab.value(states, faces) - v)))
            assert err < 1.e-12
            arrays[key] = v
            # Check the unique zero on the head-on slice inside [0.5,1.2].
            k = (shape[0] - 1) // 2
            y = (np.arange(shape[1]) - k) * tab.dx[1]
            m = (y >= .5) & (y <= 1.2 + 1.e-12)
            z = tab.data[k, m, shape[2] // 4].astype(float) - .5
            assert z[0] < 0 < z[-1] and np.count_nonzero(np.diff(z > 0)) == 1
            j = np.flatnonzero(z > 0)[0]
            zero = np.interp(0., z[j-1:j+1], y[m][j-1:j+1])
            row = dict(key=key, steps=tab.meta['solver_steps'], shape=shape, query_error=err,
                       zero=float(zero), probe=float(tab.data[k, k+18*factor[1], shape[2]//4])-.5,
                       false_safe=int(np.sum(unsafe & (v > GUARD))),
                       false_unsafe=int(np.sum(safe & (v < -GUARD))),
                       near_zero=int(np.sum(outside & (abs(v) <= GUARD))))
            if axis == 'base':
                with np.load(folder / (acc + '_direct.npz')) as f:
                    direct = f['value']
                    assert int(f['steps']) == row['steps'] and np.isfinite(direct).all()
                diff = tab.data.astype(float) - .5 - direct
                row['shift_max'] = float(np.max(abs(diff)))
                row['shift_sign'] = int(np.sum((tab.data > .5) != (direct > 0)))
                row['direct_probe'] = float(direct[120, 138, 15])
                if acc == 'low':
                    row['different_bits'] = int(np.sum(tab.data.view('u4') != release.data.view('u4')))
            report['rows'].append(row)
            print(row, flush=True)
    np.savez_compressed(out / 'bounds.npz', **arrays)
    (out / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')


def main():
    import odp.solver
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--inputs', type=Path, help='Reaudit an existing local tables directory')
    args = ap.parse_args()
    if not __debug__:
        raise RuntimeError('Validation requires Python assertions')
    args.out.mkdir(parents=True, exist_ok=False)
    folder = args.inputs or args.out / 'tables'
    if args.inputs is None:
        solve(folder)
    odp = Path(odp.solver.__file__).resolve().parent
    saved = BASE.parent / 'nav_core/benchmarks/results/experiment_a/a1_odp_reference/summary.json'
    old = json.loads(saved.read_text())['environment']['odp_python_sources']
    current = {str(f.relative_to(odp)): sha(f) for f in sorted(odp.rglob('*.py'))}
    info = dict(python=platform.python_version(), numpy=np.__version__, omp=os.getenv('OMP_NUM_THREADS'),
                tables={p.name: sha(p) for p in sorted(folder.glob('*.npz'))}, odp=current,
                historical_differences=sorted(k for k in set(old) | set(current) if old.get(k) != current.get(k)),
                source={s: sha(BASE / s) for s in ('fast_brt/v0.py', 'fast_brt/query.py',
                        'configs/v0_dubins_3d.json', 'HJ_local_update/dynamics/dubins_3d.py')})
    (args.out / 'provenance.json').write_text(json.dumps(info, indent=2) + '\n')
    evaluate(folder, args.out)


if __name__ == '__main__':
    main()
