"""Diagnostic only: replay failed M5 cases with instant window publication."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from benchmarks.run import episode, worker_inputs


def compare(folder, names):
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    if (cfg['robot'] != 'burger' or cfg['nominal'] != 'mppi' or cfg['repair']['corner_mode'] != 'delayed'
            or cfg['repair']['corner_queue'] != 'fifo' or cfg['noise_std']):
        raise ValueError('requires noiseless Burger MPPI with delayed FIFO')
    profile, maps, v0 = worker_inputs('burger', cfg['effective_sensing_range'])
    cases = {c['id']: c for c in json.loads((folder/'scenarios.json').read_text())['cases']}
    delay = cfg['repair']['corner_delay']
    results = {}
    with TemporaryDirectory() as tmp:
        for name in names:
            case = cases[name]
            path = Path(tmp)/f'{name}_M5.json'
            recorded = json.loads((folder/'trajectories'/path.name).read_text())
            results[name] = {}
            for mode in ('delayed', 'sync'):
                cfg['repair']['corner_mode'] = mode
                cfg['repair']['corner_delay'] = delay if mode == 'delayed' else 'measured'
                r = episode(profile, maps[case['world']], case, cfg, 'mppi', 'M5', v0, Path(tmp))
                if r['error']:
                    raise ValueError(r['error'])
                if mode == 'delayed':
                    actual = json.loads(path.read_text())
                    for key in ('commands', 'state', 'nominal'):
                        np.testing.assert_allclose([d[key] for d in actual['decisions']],
                                                   [d[key] for d in recorded['decisions']], atol=1e-9, rtol=0)
                results[name][mode] = {k: r[k] for k in ('status', 'time_s', 'min_clearance_m', 'cbf_infeasible')}
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('names', nargs='+')
    args = parser.parse_args()
    print(json.dumps(compare(args.folder, args.names), indent=2, allow_nan=False))
