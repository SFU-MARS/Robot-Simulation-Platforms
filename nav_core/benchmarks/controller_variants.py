"""Generate isolated exploratory overrides of study.yaml and probe Burger regressions."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from benchmarks.run import episode, worker_inputs
from benchmarks.scenarios import ROOT
from nav_core.robots import load_profile


def config(name):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    if name == 'planner':
        cfg['robots']['qbot']['mppi_margin'] = load_profile('qbot').map.resolution
    elif name == 'slack':
        cfg['cbf']['penalize_slack'] = True
    elif name == 'extended_slack':
        cfg['cbf'].update(penalize_slack=True, primitive_extension=True)
        cfg['methods']['M5']['window_extension'] = True
    elif name != 'baseline':
        raise ValueError(name)
    return cfg


def probe(reference=None):
    p, worlds, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    cases = json.loads((ROOT/'scenarios/burger_test.json').read_text())['cases']
    with TemporaryDirectory() as tmp:
        for i in (2, 108, 116):
            c = cases[i]
            r = episode(p, worlds[c['world']], c, config('extended_slack'), 'mppi', 'M5', v0, Path(tmp))
            if r['error']:
                raise ValueError(r['error'])
            result = {k:r[k] for k in ['id', 'status', 'time_s', 'min_clearance_m', 'cbf_infeasible']}
            if reference is not None:
                from benchmarks.repair_regression import first_difference
                from benchmarks.window_counterfactual import experiment
                from benchmarks.run import options
                filename = c['id'] + '_M5.json'
                old, new = [json.loads((f/filename).read_text())['decisions']
                            for f in (reference/'trajectories', Path(tmp))]
                if all(a['commands'] == b['commands'] for a, b in zip(old, new)) and len(old) == len(new):
                    result['first_change'] = None
                else:
                    event = first_difference(new, old)
                    j, k = event['tick'], event['k']
                    result['first_change'] = dict(t=round(old[j]['t'] + .05*k, 4),
                                                  old=old[j]['commands'][k], new=new[j]['commands'][k])
                    baseline = config('extended_slack')
                    del baseline['cbf']['penalize_slack']
                    setup = (p, v0, worlds, *options(baseline, 'burger', 'M5'))
                    result['swap_once'] = experiment(reference, c, event, True, inputs=setup)
            print(json.dumps(result), flush=True)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('mode', choices=['planner', 'slack', 'extended_slack', 'probe'])
    ap.add_argument('--reference', type=Path, help='matched extended Burger M5 logs for single-step swaps')
    args = ap.parse_args()
    mode = args.mode
    if mode == 'probe':
        probe(args.reference)
    else:
        print(yaml.safe_dump(config(mode)), end='')
