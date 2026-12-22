"""One-command counterfactuals at the first matched M4/M5 divergence."""
import argparse
from copy import copy
import json
from pathlib import Path

import numpy as np

from benchmarks.run import options, worker_inputs
from benchmarks.swept_audit import inputs
from benchmarks.window_boundary import advance, candidates
from benchmarks.window_counterfactual import experiment
from nav_core.robots import load_profile
from nav_core.safety.swept import constant_turns


def first_difference(left, right):
    for tick, (a, b) in enumerate(zip(left, right)):
        for key in ('state', 'nominal'):
            np.testing.assert_allclose(a[key], b[key], atol=1e-9, rtol=0)
        diff = np.flatnonzero(np.any(np.abs(np.asarray(a['commands'])-b['commands']) > 1e-9, axis=1))
        if len(diff):
            k = int(diff[0])
            return dict(tick=tick, k=k, without_entry=dict(u=a['commands'][k]))
    raise ValueError('no differing command')


def inspect(g, x, u, commands, k, event):
    z = g.to_model(x)
    for w in np.ravel(commands)[:k]:
        z = advance(g, z, np.array([[w]]))[0]
    m4, m5 = copy(g.model), g.model
    m4.corners = []
    turns = candidates(g, g.control_to_model(u))
    rates = np.array([event['without_entry']['u'][0], np.ravel(commands)[k]])
    pair = advance(g, z, rates[:, None])
    points = np.vstack([z, pair, advance(g, z, turns)])
    out = dict(t=round(.2*event['tick']+.05*k, 4), nominal=float(np.ravel(u)[0]),
               rates=rates.tolist(), windows=len(m5.corners))
    for key, scene in [('M4', m4), ('M5', m5)]:
        h, left, right, *next_h = scene.hj_margin(points)*1000*g.units.length
        target = (1.-g.gamma)*h
        out[key] = dict(h=h, target=target, m4_next=left, m5_next=right, best=max(next_h),
                        passing=int(np.count_nonzero(next_h >= target)))
    out['clear_turns'] = [int(constant_turns(m5.faces, q, np.linspace(-1., 1., 9))[0].sum())
                          for q in (z, *pair)]
    return out


def run(left, right, extension):
    arms = [inputs(folder, m, extension) for folder, m in [(left, 'M4'), (right, 'M5')]]
    original = {r['id']:r['status'] for _, r, *_ in arms[0]}
    p, maps, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    for _, row, case, cfg, _ in arms[1]:
        name = row['id']
        if original[name] != 'reached' or row['status'] == 'reached':
            continue
        logs = [json.loads((f/'trajectories'/f'{name}_{m}.json').read_text())['decisions']
                for f, m in [(left, 'M4'), (right, 'M5')]]
        event = first_difference(*logs)
        setup = (p, v0, maps, *options(cfg, 'burger', 'M5'))
        result = {}
        def observe(*args):
            result.update(inspect(*args, event))
        result['original'] = experiment(right, case, event, False, inputs=setup, observe=observe)
        result['changed'] = experiment(right, case, event, True, inputs=setup)
        if result['original']['status'] != row['status']:
            raise ValueError('original episode mismatch')
        print(json.dumps(dict(id=name, **result), allow_nan=False), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('m4', type=Path)
    parser.add_argument('m5', type=Path)
    parser.add_argument('--extension', action='store_true')
    a = parser.parse_args()
    run(a.m4, a.m5, a.extension)
