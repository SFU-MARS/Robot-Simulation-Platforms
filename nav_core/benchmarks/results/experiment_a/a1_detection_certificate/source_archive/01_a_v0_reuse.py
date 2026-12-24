"""Initializer-only ablation: real exported V0 on the frozen theory A1 grid.

Retains the reference operator, joint terminal, boundary and full-grid G solve.
Records raw query errors before the existing terminal cap. No detection/windows.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from functools import lru_cache
import json
from pathlib import Path
import time

import numpy as np
from numba import set_num_threads

from benchmarks.a_scenarios import load, load_profile, MANIFEST
from benchmarks.a_theory_validation import comparison, digest_array, sha, write_json
from benchmarks.run import worker_inputs
from fast_brt.corner import WindowGrid, WindowGrid4D, rectangles_plane
from fast_brt.corner_numba import grid_min_value
from fast_brt.theory_reference import MonotoneReference


def problem(old, v0):
    """Reconstruct and verify the archived problem, without changing its grid."""
    meta, case = old['grid'], old['case']
    scale = meta['physical_length_per_model']
    center = np.asarray(case['focus']) / scale
    n = meta['shape']
    if n[2] > 1:
        g = WindowGrid4D(tuple(center), meta['half'], n[0], n[-1], meta['lo'][-1],
                         n_v=n[2], v_min=meta['speeds'][0], v_max=meta['speeds'][-1])
    else:
        g = WindowGrid(tuple(center), meta['half'], n[0], n[-1], meta['lo'][-1])
    np.testing.assert_array_equal(g.lo, meta['lo'])
    np.testing.assert_array_equal(g.dx, meta['dx'])
    a, b, normal = np.asarray(case['faces']).transpose(1, 0, 2)
    faces = v0.place(a / scale, b / scale, normal)
    for frame, saved in zip(faces.rectangles(), old['rectangles']):
        np.testing.assert_array_equal(frame[0], saved['center'])
        np.testing.assert_array_equal(frame[1:], [saved['half_length'], saved['half_width'], saved['beta']])
    ell = np.broadcast_to(rectangles_plane(g, faces.rectangles(), v0.alpha)[:, :, None, None], n).copy()
    assert digest_array(ell) == old['initializer']['ell_sha256']
    p = v0.dynamics_params
    op = MonotoneReference(tuple(n), g.dx[0], g.dx[1], g.axes()[-1], np.array(meta['speeds']),
                           w_max=p['wMax'], a_max=p.get('aMax', 0.), cfl=meta['cfl'])
    assert op.dt == meta['dt']
    return g, faces, ell, op


def query_diagnostics(v0, g, faces, raw):
    """Independent query parity and winner provenance on EVERY grid node."""
    axes = g.axes()
    inside = np.empty(raw.size, bool)
    parity = 0.
    for lo in range(0, raw.size, 32768):
        hi = min(lo + 32768, raw.size)
        indices = np.unravel_index(np.arange(lo, hi), g.shape)
        states = np.column_stack([a[i] for a, i in zip(axes, indices)])
        pts, flags = v0.local(states, faces)
        vals, _ = v0._face_values(pts, flags, faces)
        winner = np.argmin(vals, axis=0)
        inside[lo:hi] = flags[winner, np.arange(hi - lo)]
        parity = max(parity, float(np.max(abs(vals.min(axis=0) - raw.ravel()[lo:hi]))))
    if parity > 1e-10:
        raise AssertionError(('compiled vs numpy V0 query mismatch', parity))
    return inside.reshape(raw.shape), parity


def ordering(U, ell, J, mask, op):
    d = U[mask] - J[mask]
    violation = U[mask] - ell[mask]
    F = op.step_numpy(U, ell)
    return dict(max_U_minus_ell=float(violation.max()),
                above_ell_count=int((violation > 1e-12).sum()), min_U_minus_reference=float(d.min()),
                below_reference_count=int((d < -1e-12).sum()),
                below_reference_1e4_count=int((d < -1e-4).sum()),
                below_terminal_global_min_count=int((U[mask] < ell.min() - 1e-12).sum()),
                F_minus_U_max=float(np.max((F - U)[mask])),
                **comparison(U, J, mask))


def by_mask(W, J, masks):
    return {name: comparison(W, J, mask) for name, mask in masks.items() if mask.any()}


def evaluate(task):
    old, settings, provenance, out = task
    set_num_threads(1)
    start = time.perf_counter()
    name = old['robot']
    p, _, v0 = worker_inputs(name, load_profile(name).sensor.range)
    g, faces, ell, op = problem(old, v0)
    raw = grid_min_value(v0, g, faces).reshape(ell.shape)
    inside, parity = query_diagnostics(v0, g, faces, raw)
    U = np.minimum(raw, ell)
    # Common boundary is part of the unchanged problem, not a V0 boundary query.
    U[[0, -1]] = ell[[0, -1]]
    U[:, [0, -1]] = ell[:, [0, -1]]
    interior = np.ones(ell.shape, bool)
    interior[[0, -1]] = False
    interior[:, [0, -1]] = False
    center = np.asarray(old['case']['focus']) / old['grid']['physical_length_per_model']
    X, Y = np.meshgrid(g.axes()[0] - center[0], g.axes()[1] - center[1], indexing='ij')
    yaw = old['case']['rotation']; width = old['grid']['roi_half_model']
    roi = np.broadcast_to(((abs(X * np.cos(yaw) + Y * np.sin(yaw)) <= width)
                           & (abs(-X * np.sin(yaw) + Y * np.cos(yaw)) <= width))[:, :, None, None], ell.shape)
    masks = dict(all=np.ones(ell.shape, bool), interior=interior, roi=roi,
                 interpolated_winner=interior & inside, fallback_winner=interior & ~inside,
                 represented_free=interior & (ell >= 0))
    J, W = ell.copy(), U.copy()
    levels = []
    for tol in settings['tolerances']:
        J, sj = op.solve(J, ell, tol=tol, budget=settings['max_sweeps'], mode='full_f')
        W, sw = op.solve(W, ell, tol=tol, budget=settings['max_sweeps'], mode='full_g')
        levels.append(dict(tolerance=tol, joint=sj, reuse=sw, comparison=by_mask(W, J, masks)))
        if tol in old['settings']['tolerances']:
            k = old['settings']['tolerances'].index(tol)
            # Holds for this experiment's identical tolerance sequence.
            if settings['tolerances'][:len(levels)] == old['settings']['tolerances'][:len(levels)]:
                assert sj['sweeps'] == old['levels'][k]['joint']['sweeps']
                np.testing.assert_allclose(sj['residual_F'], old['levels'][k]['joint']['residual_F'], rtol=0, atol=1e-12)
        print(old['id'], tol, 'err', levels[-1]['comparison']['all']['max_abs'],
              'miss/extra', levels[-1]['comparison']['all']['miss'], levels[-1]['comparison']['all']['extra'],
              'rG/rF', sw['residual_down'], sw['residual_F'], flush=True)
    # A separate finite continuation checks that tolerance refinement isn't
    # concealing a persistent bad initializer. No modified initializer is used.
    Jlong, sjlong = op.solve(J, ell, tol=0., budget=200, mode='full_f')
    Wlong, swlong = op.solve(W, ell, tol=0., budget=200, mode='full_g')
    result = dict(id=old['id'], robot=name, world=old['world'], case=old['case'], grid=old['grid'],
                  rectangles=old['rectangles'], settings=settings, provenance=provenance,
                  initializer=dict(source='Production grid_min_value, float64 query; existing min(raw,ell); common XY boundary',
                  primitive_extension=False, query_parity_max=parity, U_sha256=digest_array(U),
                  raw_sha256=digest_array(raw), ell_sha256=digest_array(ell),
                  raw_upper_violation_max=float(np.max((raw - ell)[interior])),
                  raw_upper_violation_count=int(np.sum(interior & (raw > ell + 1e-12))),
                  raw_positive_obstacle_count=int(np.sum(interior & (raw >= 0) & (ell < 0))),
                  ordering=ordering(U, ell, J, interior, op), by_mask=by_mask(U, J, masks),
                  reliable_model=v0.reliable.tolist(), l_min=v0.l_min, l_ref=v0.l_ref,
                  face_lengths=faces.length.tolist(), face_collapse=faces.collapse.tolist()),
                  levels=levels, continuation=dict(joint=sjlong, reuse=swlong,
                  joint_change=float(np.max(abs(Jlong-J))), reuse_change=float(np.max(abs(Wlong-W))),
                  comparison=by_mask(Wlong, Jlong, masks)), seconds=time.perf_counter()-start,
                  scope='Only initializer changed from theory baseline. Fixed ideal rectangles; no detection, active set, finite local windows or runtime speed-ghost kernel.')
    folder = Path(out)
    if old['id'] in settings['save_cases']:
        np.savez_compressed(folder/(old['id']+'.npz'), raw=raw, U=U, ell=ell, joint=J, union=W,
                            inside=inside, continued_joint=Jlong, continued_union=Wlong)
    write_json(folder/(old['id']+'.json'), result)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=Path('benchmarks/results/experiment_a/v0_reuse'))
    ap.add_argument('--baseline', type=Path, default=Path('benchmarks/results/experiment_a/theory_validation'))
    ap.add_argument('--cases', nargs='*')
    ap.add_argument('--tolerances', type=float, nargs='+', default=[1e-4, 1e-5, 1e-6])
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--save-cases', nargs='*', default=['burger_A09','burger_A15','qbot_forward_A04','qbot_forward_A15'])
    args = ap.parse_args()
    all_cases = load()['cases']
    cases = [c for c in all_cases if args.cases is None or c['id'] in args.cases]
    if not cases or (args.cases and len(cases) != len(set(args.cases))):
        ap.error('unknown or empty cases')
    if any(t <= 0 for t in args.tolerances) or any(a <= b for a,b in zip(args.tolerances,args.tolerances[1:])):
        ap.error('positive descending tolerances required')
    settings = dict(tolerances=args.tolerances, max_sweeps=30000, save_cases=args.save_cases)
    sources = [Path(__file__), Path('../fast-brt/fast_brt/theory_reference.py'),
               Path('../fast-brt/fast_brt/query.py'), Path('../fast-brt/fast_brt/corner_numba.py'),
               Path('../fast-brt/fast_brt/corner.py'), MANIFEST]
    provenance = dict(date='2026-12-23', sources={str(p):sha(p) for p in sources},
                      v0={r:dict(path=load_profile(r).base_value, sha256=sha(Path('..')/load_profile(r).base_value))
                          for r in ('burger','qbot_forward')})
    args.out.mkdir(parents=True, exist_ok=True)
    pending, done = [], {}
    for c in cases:
        dest = args.out/(c['id']+'.json')
        old = json.loads((args.baseline/(c['id']+'.json')).read_text())
        if dest.exists():
            result = json.loads(dest.read_text())
            assert result['settings'] == settings and result['provenance'] == provenance, 'use a new output directory'
            done[c['id']] = result
        else:
            pending.append(old)
    with ProcessPoolExecutor(args.workers) as pool:
        futures = [pool.submit(evaluate, (old, settings, provenance, str(args.out))) for old in pending]
        for future in as_completed(futures):
            r = future.result(); done[r['id']] = r
            print('completed', r['id'], round(r['seconds'], 2), flush=True)
    write_json(args.out/'summary.json', dict(completed=len(done), settings=settings, provenance=provenance,
               cases=[done[k] for k in sorted(done)]))


if __name__ == '__main__':
    main()
