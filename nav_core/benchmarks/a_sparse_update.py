"""Paired sparse/batched execution of the unchanged frozen-detection A1 PDE.

Reconstruct actual detection/cached V0, verify archived initializer hashes,
and compare against full max/full min on all interior states. No new reference
PDE or physical diagnostic is needed to test scheduling equivalence. Baseline
and variant checkpoints are immutable under their input/source signatures.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import deepcopy
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from numba import set_num_threads

from benchmarks.a_detection_certificate import OUT as BASELINE
from benchmarks.a1_gallery import detected
from benchmarks.a_scenarios import load, load_profile, MANIFEST
from benchmarks.a_theory_validation import digest_array, sha, write_json
from benchmarks.a_v0_reuse import problem
from benchmarks.run import options, worker_inputs
from fast_brt.corner import rectangles_plane
from fast_brt.corner_numba import grid_min_value
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.sparse_update import solve_sparse
from fast_brt.theory_reference import MonotoneReference
from nav_core.safety import make_filter


def warmup():
    start = perf_counter()
    op = MonotoneReference((5, 5, 3, 8), .2, .2,
        np.linspace(-np.pi, np.pi, 8, endpoint=False), np.linspace(.125, 1, 3), a_max=1.25)
    ell = np.ones(op.shape)
    U = ell.copy(); U[2, 2] = 0.
    UpwardInitializer(U, ell, op).advance(2)
    op.solve(U, ell, budget=2)
    for phase in ('min', 'max'):
        solve_sparse(U, ell, op, phase=phase, budget=2)
    return perf_counter() - start


def reconstruct(name):
    saved = json.loads((BASELINE / (name + '.json')).read_text())
    old = json.loads((BASELINE.parent / 'theory_validation' / (name + '.json')).read_text())
    profile, _, v0 = worker_inputs(saved['robot'], load_profile(saved['robot']).sensor.range)
    g, _, _, op = problem(old, v0)
    data = load()
    case = next(c for c in data['cases'] if c['id'] == name)
    cfg = deepcopy(data['study']); cfg['safety']['unknown'] = 'free'
    det = detected(case, cfg, profile, v0)
    kind, kw = options(cfg, profile.name, 'M4')
    gate = make_filter(profile, kind, v0, **kw)
    try:
        faces = gate.scene(np.asarray(case['start']), det['grid']).faces
        ell = np.broadcast_to(rectangles_plane(g, faces.rectangles(), v0.alpha)[:, :, None, None], op.shape).copy()
        raw = grid_min_value(v0, g, faces).reshape(op.shape)
        U = np.minimum(raw, ell)
        U[[0, -1]] = ell[[0, -1]]; U[:, [0, -1]] = ell[:, [0, -1]]
        hashes = dict(raw_sha256=digest_array(raw), U_sha256=digest_array(U), ell_sha256=digest_array(ell))
        for key, value in hashes.items():
            if value != saved['initializer'][key]:
                raise ValueError('archived initializer changed: ' + name + ' ' + key)
        if digest_array(det['grid'].state()) != saved['snapshot']['map_state_sha256']:
            raise ValueError('scan/map mismatch')
    finally:
        gate.close()
    return saved, op, ell, U, hashes


def exact_comparison(actual, expected):
    view = (slice(1, -1), slice(1, -1), slice(None), slice(None))
    A, B = actual[view], expected[view]
    return dict(bitwise_equal=bool(np.array_equal(actual, expected)),
        max_abs=float(np.max(abs(A - B))), mean_abs=float(np.mean(abs(A - B))),
        miss=int(np.count_nonzero((A >= 0) & (B < 0))),
        extra=int(np.count_nonzero((A < 0) & (B >= 0))), samples=int(A.size))


def execute(task):
    name, settings, source, output = task
    set_num_threads(1)
    out = Path(output); start = perf_counter()
    jit_seconds = warmup()
    saved, op, ell, U, hashes = reconstruct(name)
    identity = dict(settings=settings, source=source, initializer=hashes,
                    baseline_sha256=sha(BASELINE/(name+'.json')))
    base_path = out/(name+'_full.json')
    arrays = out/(name+'_full.npz')
    if base_path.exists():
        full = json.loads(base_path.read_text())
        if full['identity'] != identity or not arrays.exists():
            raise ValueError('incompatible baseline checkpoint: '+name)
        with np.load(arrays) as z:
            B, W = z['B'], z['W']
        if digest_array(B) != full['B_sha256'] or digest_array(W) != full['W_sha256']:
            raise ValueError('baseline array checksum mismatch: '+name)
    else:
        begun = perf_counter()
        projection = UpwardInitializer(U, ell, op)
        cert = projection.advance(settings['max_budget'])
        max_stats = dict(**cert, sweeps=projection.sweeps, seconds=perf_counter()-begun,
            evaluations=projection.sweeps * (op.shape[0]-2)*(op.shape[1]-2)*op.shape[2]*op.shape[3])
        if not cert['certified']:
            raise RuntimeError('full max failed certificate: '+name)
        B = projection.value; del projection
        print(name, 'full max', max_stats['sweeps'], round(max_stats['seconds'], 3), flush=True)
        W, min_stats = op.solve(B, ell, mode='full_g', tol=settings['tol'], budget=settings['min_budget'])
        full = dict(id=name, identity=identity, max=max_stats, min=min_stats,
                    B_sha256=digest_array(B), W_sha256=digest_array(W))
        with arrays.with_suffix('.npz.tmp').open('wb') as f:
            np.savez_compressed(f, B=B, W=W)
        arrays.with_suffix('.npz.tmp').replace(arrays)
        write_json(base_path, full)
        print(name, 'full min', min_stats['sweeps'], round(min_stats['seconds'], 3), flush=True)
    variants = {}
    for batch in settings['batches']:
        path = out/(name+f'_batch{batch}.json')
        if path.exists():
            r = json.loads(path.read_text())
            if r['identity'] != identity:
                raise ValueError('incompatible variant checkpoint: '+str(path))
            variants[str(batch)] = r
            continue
        Bs, up = solve_sparse(U, ell, op, phase='max', budget=settings['max_budget'],
            batch_sweeps=batch, dense_fraction=settings['dense_fraction'])
        max_compare = exact_comparison(Bs, B)
        if not up['certified'] or not max_compare['bitwise_equal']:
            raise AssertionError(('sparse max differs from full', name, batch, up, max_compare))
        # Identical certified B isolates full-max+sparse-min and validates the
        # end-to-end sparse-max+sparse-min arm without recomputing min twice.
        Ws, down = solve_sparse(Bs, ell, op, phase='min', budget=settings['min_budget'],
            tol=settings['tol'], batch_sweeps=batch, dense_fraction=settings['min_dense_fraction'])
        min_compare = exact_comparison(Ws, W)
        passed = bool(min_compare['bitwise_equal'] and down['sweeps'] == full['min']['sweeps']
                      and down['converged'] == full['min']['converged'])
        r = dict(id=name, identity=identity, batch_sweeps=batch, max=up, min=down,
            max_comparison=max_compare, min_comparison=min_compare, passed=passed,
            max_speedup=full['max']['seconds']/up['seconds'],
            min_speedup=full['min']['seconds']/down['seconds'],
            full_max_sparse_min_speedup=(full['max']['seconds']+full['min']['seconds'])/(full['max']['seconds']+down['seconds']),
            sparse_max_sparse_min_speedup=(full['max']['seconds']+full['min']['seconds'])/(up['seconds']+down['seconds']),
            max_work_ratio=up['evaluations']/full['max']['evaluations'],
            min_work_ratio=down['evaluations']/full['min']['evaluations'])
        write_json(path, r); variants[str(batch)] = r
        print(name, 'batch', batch, 'exact', passed,
              'seconds', round(up['seconds'], 3), round(down['seconds'], 3),
              'speedup', round(r['sparse_max_sparse_min_speedup'], 3), flush=True)
        if not passed:
            raise AssertionError(('scheduling mismatch', name, batch, min_compare))
    result = dict(id=name, shape=list(op.shape), initializer=hashes,
        archived_strict_passed=saved['passed'], archived_min_sweeps=saved['joint_update']['sweeps'],
        settings=settings, source=source, full=full, variants=variants,
        passed=all(v['passed'] for v in variants.values()), jit_warmup_seconds=jit_seconds,
        seconds=perf_counter()-start,
        scope='Scheduling equivalence to matched full max/min, not a new claim of fixed-point or physical accuracy. Timings exclude JIT warmup; report concurrent worker count.')
    write_json(out/(name+'.json'), result)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=Path('outputs/a1_sparse_update'))
    ap.add_argument('--cases', nargs='+')
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--batches', nargs='+', type=int, default=[1, 2, 4])
    ap.add_argument('--min-budget', type=int, default=30000)
    ap.add_argument('--max-budget', type=int, default=30000)
    ap.add_argument('--dense-fraction', type=float, default=.5)
    ap.add_argument('--min-dense-fraction', type=float, default=.1,
                    help='Pilot-selected min-stage fallback; max uses --dense-fraction')
    args = ap.parse_args()
    if min(args.workers, args.min_budget, args.max_budget, *args.batches) < 1:
        ap.error('positive workers, budgets and batches required')
    if not (0 < args.dense_fraction <= 1 and 0 < args.min_dense_fraction <= 1):
        ap.error('dense fractions must be in (0, 1]')
    names = sorted(p.stem for p in BASELINE.glob('*_A??.json'))
    if args.cases:
        if not set(args.cases) <= set(names): ap.error('unknown case IDs')
        names = [n for n in names if n in args.cases]
    settings = dict(tol=1e-11, min_budget=args.min_budget, max_budget=args.max_budget,
                    batches=args.batches, dense_fraction=args.dense_fraction,
                    min_dense_fraction=args.min_dense_fraction, unknown='free', workers=args.workers)
    code = [Path(__file__), Path('benchmarks/a_v0_reuse.py'), Path('benchmarks/a1_gallery.py'),
        Path('benchmarks/a_scenarios.py'), Path('benchmarks/run.py'), MANIFEST,
        *[Path('../fast-brt/fast_brt')/n for n in ('sparse_update.py', 'theory_reference.py',
            'initializer_certificate.py', 'upper_envelope.py', 'query.py', 'corner.py', 'corner_numba.py')],
        *[Path('nav_core')/n for n in ('safety/scene.py', 'mapping/occupancy.py', 'mapping/obstacles.py')]]
    source = dict(code={str(p): sha(p) for p in code},
        assets={r:sha(Path('..')/load_profile(r).base_value) for r in ('burger','qbot_forward')})
    args.out.mkdir(parents=True, exist_ok=True)
    # Preserve exact experimental source even before the new backend is committed.
    archive = args.out/'sources'
    archive.mkdir(exist_ok=True)
    for i, p in enumerate(code):
        dest = archive/(str(i).zfill(2)+'_'+p.name)
        if dest.exists() and sha(dest) != sha(p):
            raise ValueError('source changed; use a fresh output directory: '+str(dest))
        if not dest.exists(): dest.write_bytes(p.read_bytes())
    # Schedule long cases first, without changing within-case paired settings.
    order = sorted(names, key=lambda n: json.loads((BASELINE/(n+'.json')).read_text())['joint_update']['seconds'], reverse=True)
    rows = {}
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = [pool.submit(execute, (name, settings, source, str(args.out))) for name in order]
        for future in as_completed(jobs):
            r = future.result(); rows[r['id']] = r
            write_json(args.out/'summary.json', dict(completed=len(rows), requested=len(names),
                workers=args.workers, settings=settings, passed=sum(r['passed'] for r in rows.values()),
                cases=[rows[n] for n in sorted(rows)]))
    print('DONE',len(rows), '/',len(names), 'exact',sum(r['passed'] for r in rows.values()),flush=True)


if __name__ == '__main__':
    main()
