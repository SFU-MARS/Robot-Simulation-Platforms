"""ODP controls and optional diagnostic CUDA replica for fixed Burger grids.

Run in the private ODP environment from a fresh output directory. The caller
provides the linear controls from primitive_odp_native.py. Never export GPU
tables as ODP releases.
"""
import argparse
import ctypes
import json
from pathlib import Path

import numpy as np
from fast_brt.config import Config
from fast_brt.v0 import solve_v0, v0_initial_value, export_v0
from primitive_odp_native import SHAPES, sha


def order_probe():
    c = Config.from_json('configs/v0_dubins_3d.json')
    c.grid_points = [21, 21, 16]
    c.grid_min[:2], c.grid_max[:2] = [-1., -1.], [1., 1.]
    c.lookback_length = c.t_step = .01
    a = np.broadcast_to(2+np.exp(-c.grid().vs[0]), c.grid_points).astype('f')
    b = a.copy()
    b[12] += 1e-4
    assert np.all(a <= b)
    result = {}
    for acc in ('low', 'medium'):
        x, i = solve_v0(c, a, acc)
        y, j = solve_v0(c, b, acc)
        assert i == j == 1
        result[acc] = [float(v[10, 10, 8]) for v in (x, y, y-x)]
    return result


def quadratic():
    for n, _, m in SHAPES.values():
        c = Config.from_json('configs/v0_dubins_3d.json')
        c.grid_points = [n, n, m]
        while c.t_step > c.cfl_bound():
            c.t_step /= 2
        c.validate()
        for acc in ('low', 'medium'):
            path = Path.cwd()/f'quadratic_{acc}_{n}_{m}.npz'
            if path.exists():
                raise FileExistsError(path)
            export_v0(c, 20., 'quadratic', acc, path, solver='odp')


def gpu(previous):
    run = ctypes.CDLL('./medium.so').run
    run.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
    rows = []
    for label, (n, _, m) in dict(SHAPES, fine=(961, 961, 120)).items():
        c = Config.from_json('configs/v0_dubins_3d.json')
        c.grid_points = [n, n, m]
        a = c.grid().vs[2].ravel().astype('f').astype(float)
        vel = np.column_stack([np.cos(a), np.sin(a)]).astype('f')
        for enc in ('linear', 'quadratic'):
            u = np.array(v0_initial_value(c, 20., enc), dtype='f', order='C')
            assert u.shape == (n, n, m) and vel.shape == (m, 2) and vel.flags.c_contiguous
            steps = run(u.ctypes.data, vel.ctypes.data, n, m)
            assert steps > 0 and np.isfinite(u).all()
            row = dict(grid=list(u.shape), encoding=enc, steps=steps)
            if label != 'fine':
                path = (previous/'initial'/f'medium_{label}.npz' if enc == 'linear'
                        else Path(f'quadratic_medium_{n}_{m}.npz'))
                with np.load(path) as table:
                    ref = table['value']
                    assert steps == json.loads(str(table['meta']))['solver_steps']
                    assert ref.shape == u.shape and ref.dtype == u.dtype
                    row['different_bits'] = int(np.count_nonzero(u.view('u4') != ref.view('u4')))
                    if row['different_bits']:
                        raise ValueError(f'CUDA control differs from native ODP: {row}')
            else:
                path = Path(enc+'_gpu.npy')
                with path.open('xb') as f:
                    np.save(f, u)
            row['reference_or_output_sha256'] = sha(path)
            rows.append(row)
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['quadratic', 'gpu', 'probe'])
    parser.add_argument('--previous', type=Path)
    args = parser.parse_args()
    if args.mode == 'quadratic':
        quadratic()
    else:
        if args.mode == 'gpu' and not args.previous:
            parser.error('--previous required for gpu')
        result = gpu(args.previous) if args.mode == 'gpu' else order_probe()
        with open(args.mode+'.json', 'x') as file:
            json.dump(result, file, indent=2)
            file.write('\n')
