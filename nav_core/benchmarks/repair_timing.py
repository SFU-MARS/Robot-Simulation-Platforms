"""Time whole solves and stationary sweeps on matched QBot v1 value histories."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.warm_start import replay


def compare(kernel, v0, history):
    """history is a sequence of (period, faces, spec, original value-mode window)."""
    modes = ('active_set', 'value', 'cold')
    parents = dict.fromkeys(modes)
    rows = []
    for j, (period, faces, spec, original) in enumerate(history):
        if j == 0:
            kernel.solve_window(v0, faces, spec, max_sweeps=1, warm_start='active_set')
        row = dict(period=period, nodes=int(np.prod(spec.grid.shape)))
        # Rotate the first mode to spread temporal drift over all arms.
        offset = j % len(modes)
        for mode in modes[offset:] + modes[:offset]:
            start = perf_counter()
            window = kernel.solve_window(v0, faces, spec, previous=parents[mode], warm_start=mode)
            elapsed = perf_counter() - start
            parents[mode] = window
            row[mode] = dict(solve_s=elapsed, sweep_s=window.stats.seconds,
                             points=int(window.stats.point_updates), converged=bool(window.stats.converged))
        np.testing.assert_array_equal(parents['value'].value, original.value)
        np.testing.assert_array_equal(parents['active_set'].value, parents['cold'].value)
        if row['active_set']['points'] != row['cold']['points']:
            raise AssertionError('active-set work differs from cold')
        rows.append(row)
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True, help='original M5 value-mode run directory')
    parser.add_argument('--indices', type=int, nargs='+', default=[1, 17, 21])
    parser.add_argument('--period', type=int, default=500)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        parser.error('choose a fresh output path')
    results = {}
    for index in args.indices:
        trace = args.run / 'trajectories' / f'qbot_dev_{index:03d}_M5.json'
        gate, kernel, _, chain, _, _ = replay(index, trace, args.period)
        history = [(node.period, node.faces, node.spec, node.warm) for node in chain]
        results[index] = compare(kernel, gate.v0, history)
    with args.out.open('x') as dst:
        json.dump(results, dst, indent=2, allow_nan=False)
