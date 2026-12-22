"""Matched QBot window experiment. Count both distinct grid sites and repeated evaluations."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.warm_start import replay


def compare(kernel, v0, history, halo_cells=None, *, tol=1e-4, max_sweeps=2000):
    arm = 'local' if halo_cells is None else 'halo'
    rows = []
    parents = {False: None, True: None}
    for j, (period, faces, spec, _) in enumerate(history):
        if not j:
            kernel.solve_window(v0, faces, spec, warm_start='cold', max_sweeps=1)
        row = dict(period=period, tol=tol, max_sweeps=max_sweeps, nodes=int(np.prod(spec.grid.shape)))
        for local in ([True, False] if j % 2 else [False, True]):
            start = perf_counter()
            window = kernel.solve_window(v0, faces, spec, previous=parents[local],
                                         warm_start='active_set', local_cfl=local and halo_cells is None,
                                         halo_cells=halo_cells if local else None, track_nodes=True,
                                         tol=tol, max_sweeps=max_sweeps)
            elapsed = perf_counter() - start
            parents[local] = window
            stats = window.stats
            row[arm if local else 'global'] = dict(solve_s=elapsed, sweep_s=stats.seconds,
                unique=stats.unique_nodes, evaluations=int(stats.point_updates), sweeps=stats.sweeps,
                converged=bool(stats.converged))
        ref, trial = parents[False], parents[True]
        diff = np.abs(trial.value - ref.value)
        optimistic = (ref.value < 0) & (trial.value >= 0)
        inside = spec.grid.contains(np.stack(np.meshgrid(*spec.grid.axes()[:2], indexing='ij'), -1)
                                    .reshape(-1, 2), ref.edge).reshape(spec.grid.shape[:2])
        row.update(equal=bool(np.array_equal(ref.value, trial.value)), halo_cells=halo_cells, inside_max_abs=float(diff[inside].max()),
                   inside_positive_to_negative=int(((ref.value[inside] >= 0) & (trial.value[inside] < 0)).sum()),
                   max_abs=float(diff.max()), p99_abs=float(np.quantile(diff, .99)),
                   positive_to_negative=int(((ref.value >= 0) & (trial.value < 0)).sum()),
                   negative_to_positive=int(optimistic.sum()), inside_negative_to_positive=int(optimistic[inside].sum()),
                   max_optimistic_change=float(diff[optimistic].max()) if optimistic.any() else 0.)
        rows.append(row)
    return rows


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', type=Path, required=True, help='original M5 value-mode directory')
    ap.add_argument('--indices', type=int, nargs='+', default=[1, 17, 21])
    ap.add_argument('--tol', type=float, default=1e-4)
    ap.add_argument('--max-sweeps', type=int, default=2000)
    ap.add_argument('--periods', type=int, nargs='+', help='restrict the audit to recorded submission ticks')
    ap.add_argument('--halo-cells', type=int, help='test a narrower XY halo instead of local CFL')
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    if not np.isfinite(args.tol) or args.tol <= 0 or args.max_sweeps < 1:
        ap.error('expected positive tol and sweep limit')
    if args.out.exists():
        ap.error('choose a fresh output path')
    results = {}
    for index in args.indices:
        trace = args.run / 'trajectories' / f'qbot_dev_{index:03d}_M5.json'
        gate, kernel, _, chain, _, _ = replay(index, trace, 500)
        history = [(n.period, n.faces, n.spec, n.warm) for n in chain
                   if args.periods is None or n.period in args.periods]
        if not history:
            ap.error(f'no matching window for {index}')
        results[index] = compare(kernel, gate.v0, history, args.halo_cells,
                                 tol=args.tol, max_sweeps=args.max_sweeps)
    with args.out.open('x') as f:
        json.dump(results, f, allow_nan=False, indent=2)
