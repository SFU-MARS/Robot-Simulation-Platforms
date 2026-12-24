"""T0/T1/T2: frozen A1 rectangles, common operator and full-domain iteration.

No table interpolation, detection, candidate windows, controllers or deadlines.
Checkpoint each case; existing results must match source/config hashes to resume.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from numba import set_num_threads

from benchmarks.a_scenarios import load, load_profile, MANIFEST
from benchmarks.run import worker_inputs, options
from nav_core.safety import make_filter
from fast_brt.corner import WindowGrid, WindowGrid4D, rectangles_plane
from fast_brt.theory_reference import MonotoneReference
import fast_brt.theory_reference as reference_module


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def digest_array(x):
    return hashlib.sha256(np.ascontiguousarray(x).tobytes()).hexdigest()


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def comparison(W, R, mask):
    d = W[mask] - R[mask]
    a, b = W[mask], R[mask]
    missed = (a >= 0) & (b < 0)
    extra = (a < 0) & (b >= 0)
    flip = missed | extra
    return dict(samples=int(len(d)), max_abs=float(np.max(abs(d))), mean_abs=float(np.mean(abs(d))),
                min_difference=float(d.min()), max_difference=float(d.max()),
                miss=int(missed.sum()), extra=int(extra.sum()), reference_negative=int((b < 0).sum()),
                sign_disagreement_reference_abs_max=float(np.max(abs(b[flip]))) if flip.any() else 0.,
                reference_abs_quantiles=np.quantile(abs(b), [0., .001, .01, .1, .5, 1.]).tolist())


def evaluate(task):
    case, cfg, settings, out, provenance = task
    set_num_threads(1)
    began = time.perf_counter()
    p, _, v0 = worker_inputs(case['robot'], load_profile(case['robot']).sensor.range)
    kind, kw = options(cfg, case['robot'], 'M5')
    gate = make_filter(p, kind, v0, **kw)
    scale = gate.units.length
    a, b, n = np.asarray(case['faces']).transpose(1, 0, 2)
    frames = v0.place(a / scale, b / scale, n).rectangles()
    center = np.asarray(case['focus']) / scale
    four = p.model.n_state == 4
    dx, half, width = (.05, 2.45, .45) if four else (.1, 4.2, 1.4)
    # Retain at least the original A1 domain/resolution, and contain every
    # represented rectangle with one model-unit margin. No clipped obstacles.
    for c, hl, hw, beta in frames:
        axis = np.array([np.cos(beta), np.sin(beta)])
        perp = np.array([-axis[1], axis[0]])
        vertices = np.array([c + s * hl * axis + t * hw * perp for s in (-1, 1) for t in (-1, 1)])
        half = max(half, float(np.max(abs(vertices - center))) + 1.)
    params = v0.dynamics_params
    g = (WindowGrid4D.around(center, half, dx, 30, 11, params['vMin'], params['vMax']) if four
         else WindowGrid.around(center, half, dx, 30))
    shape = g.shape if four else (g.shape[0], g.shape[1], 1, g.shape[2])
    speeds = g.axes()[2] if four else np.array([params['v']])
    op = MonotoneReference(shape, g.dx[0], g.dx[1], g.axes()[-1], speeds,
                           w_max=params['wMax'], a_max=params.get('aMax', 0.))
    planes = [rectangles_plane(g, [frame], v0.alpha).astype(np.float64) for frame in frames]
    joint_plane = np.minimum.reduce(planes)
    ell = np.broadcast_to(joint_plane[:, :, None, None], shape).copy()
    U = np.full(shape, np.inf)
    single_steps = int(np.ceil(v0.horizon / op.dt))
    single = []
    for plane in planes:
        term = np.broadcast_to(plane[:, :, None, None], shape).copy()
        term[[0, -1]] = ell[[0, -1]]
        term[:, [0, -1]] = ell[:, [0, -1]]
        V, stats = op.solve(term, term, budget=single_steps, tol=0., mode='full_f')
        single.append(stats)
        np.minimum(U, V, out=U)
    full_mask = np.ones(shape, bool)
    X, Y = np.meshgrid(g.axes()[0] - center[0], g.axes()[1] - center[1], indexing='ij')
    yaw = case['rotation']
    roi_xy = ((abs(X * np.cos(yaw) + Y * np.sin(yaw)) <= width)
              & (abs(-X * np.sin(yaw) + Y * np.cos(yaw)) <= width))
    roi = np.broadcast_to(roi_xy[:, :, None, None], shape)
    rows, previous = [], None
    J, W, A = ell.copy(), U.copy(), U.copy()
    for tol in settings['tolerances']:
        J, sj = op.solve(J, ell, tol=tol, budget=settings['max_sweeps'], mode='full_f')
        W, sw = op.solve(W, ell, tol=tol, budget=settings['max_sweeps'], mode='full_g')
        A, sa = op.solve(A, ell, tol=tol, budget=settings['max_sweeps'], mode='active')
        row = dict(tolerance=tol, joint=sj, union_full=sw, union_active=sa,
                   union_vs_joint=comparison(W, J, full_mask), active_vs_joint=comparison(A, J, full_mask),
                   active_vs_full=comparison(A, W, full_mask),
                   roi_union_vs_joint=comparison(W, J, roi), roi_active_vs_joint=comparison(A, J, roi),
                   U_minus_reference_min=float(np.min(U - J)),
                   U_below_reference_count=int(np.count_nonzero(U < J - 1e-12)))
        if previous is not None:
            row['refinement'] = {key: comparison(value, old, full_mask)
                                 for key, value, old in zip(('joint', 'union_full', 'union_active'), (J, W, A), previous)}
        rows.append(row)
        previous = (J.copy(), W.copy(), A.copy())
        print(case['id'], 'tol', tol, 'sweeps', sj['sweeps'], sw['sweeps'], sa['sweeps'],
              'dT1', row['union_vs_joint']['max_abs'], 'dT2', row['active_vs_full']['max_abs'], flush=True)
    # One extra block tests stability beyond the final residual-based stop.
    longer, sl = op.solve(J, ell, tol=0., budget=settings['extra_sweeps'], mode='full_f')
    result = dict(id=case['id'], robot=case['robot'], world=case['world'], settings=settings,
                  provenance=provenance, case=case, grid=dict(shape=shape, lo=g.lo.tolist(), dx=g.dx.tolist(),
                  half=g.half, physical_length_per_model=scale, dt=op.dt, cfl=op.cfl,
                  center_weight_min=op.center_weight_min, speeds=speeds.tolist(), roi_half_model=width),
                  operator='monotone_max_neighbor_v1', precision='float64',
                  boundary='XY fixed joint-terminal for ALL single/joint/union runs; theta periodic; v self-neighbor endpoint',
                  rectangles=[dict(center=np.asarray(c).tolist(), half_length=hl, half_width=hw, beta=beta)
                              for c, hl, hw, beta in frames],
                  initializer=dict(single_steps_budget=single_steps, horizon_source=v0.horizon,
                  single_solves=single, max_U_minus_ell=float(np.max(U - ell)),
                  ell_sha256=digest_array(ell), U_sha256=digest_array(U)),
                  levels=rows, longer_joint=dict(stats=sl, difference=comparison(longer, J, full_mask)),
                  seconds=time.perf_counter() - began,
                  scope='Stationary finite discrete rectangle-union problem. Not physical obstacle BRT, continuous BRT, production kernel or finite-window validation.')
    dest = Path(out)
    if settings['save_arrays']:
        np.savez_compressed(dest / (case['id'] + '.npz'), ell=ell, U=U, joint=J, union=W, active=A)
    write_json(dest / (case['id'] + '.json'), result)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=Path('benchmarks/results/experiment_a/theory_validation'))
    ap.add_argument('--cases', nargs='*')
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--tolerances', type=float, nargs='+', default=[1e-4, 1e-5, 1e-6])
    ap.add_argument('--max-sweeps', type=int, default=30000)
    ap.add_argument('--extra-sweeps', type=int, default=200)
    ap.add_argument('--save-arrays', action='store_true')
    args = ap.parse_args()
    if any(t <= 0 for t in args.tolerances) or any(a <= b for a, b in zip(args.tolerances, args.tolerances[1:])):
        ap.error('tolerances must be positive and strictly decreasing')
    data = load()
    selected = [c for c in data['cases'] if args.cases is None or c['id'] in args.cases]
    if not selected or (args.cases and len(selected) != len(set(args.cases))):
        ap.error('unknown or empty case selection')
    settings = dict(tolerances=args.tolerances, max_sweeps=args.max_sweeps,
                    extra_sweeps=args.extra_sweeps, save_arrays=args.save_arrays)
    provenance = dict(date='2026-12-22', source_sha256={str(p): sha(p) for p in
                      [Path(__file__), Path(reference_module.__file__), MANIFEST,
                       Path('../fast-brt/fast_brt/query.py'), Path('../fast-brt/fast_brt/corner.py'),
                       Path('../robots/burger.yaml'), Path('../robots/qbot_forward.yaml')]})
    args.out.mkdir(parents=True, exist_ok=True)
    results, pending = {}, []
    for c in selected:
        path = args.out / (c['id'] + '.json')
        if path.exists():
            r = json.loads(path.read_text())
            if r['settings'] != settings or r['provenance'] != provenance:
                raise ValueError('checkpoint differs: use a new --out directory: ' + str(path))
            results[c['id']] = r
            print('resume', c['id'], flush=True)
        else:
            pending.append(c)
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = {pool.submit(evaluate, (c, data['study'], settings, str(args.out), provenance)): c for c in pending}
        for future in as_completed(jobs):
            result = future.result()
            results[result['id']] = result
            print('completed', result['id'], round(result['seconds'], 2), 's', flush=True)
    write_json(args.out / 'summary.json', dict(settings=settings, provenance=provenance,
               expected_cases=[c['id'] for c in selected], completed=len(results),
               cases=[dict(id=k, levels=v['levels'], seconds=v['seconds'],
                           longer_joint=v['longer_joint'], initializer=v['initializer'], grid=v['grid'])
                      for k, v in sorted(results.items())]))


if __name__ == '__main__':
    main()
