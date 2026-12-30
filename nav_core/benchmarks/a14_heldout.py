"""Scenes that were not used to choose the margin of the control rule. Same feasibility checks as a_scenarios.py.

S<seed>: the generator of experiment A with another seed (12 L corners, wall, convex, corridor, separated).
C<seed>: clutter, five random boxes in the same room, a scene type that experiment A does not contain. The straight
         line from start to goal is blocked, so pursuit alone cannot reach the goal.
"""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from benchmarks.a_scenarios import generate, reference, settings, study
from nav_core.robots import load_profile
from nav_core.sim.world import Box


def clutter(name, index, cfg, design):
    p, scale, h = load_profile(name), design['scale'][name], design['scale'][name]*design['room_half_m']
    r = p.footprint_radius
    rng = np.random.default_rng([design['seed'], p.model.n_state, index, 5])
    for attempt in range(1, 2001):
        boxes = []
        while len(boxes) < 5:
            half = scale*rng.uniform([.08, .03], [.30, .12])
            c = rng.uniform(-.6*h, .6*h, 2)
            boxes.append(Box(c.tolist(), half.tolist(), float(rng.uniform(-np.pi, np.pi))))
        th = rng.uniform(-np.pi, np.pi)
        a = np.array([np.cos(th), np.sin(th)])
        start, goal = -.72*h*a, .72*h*a
        x = [*start, float((th+np.deg2rad(rng.uniform(-30, 30))+np.pi) % (2*np.pi)-np.pi)]
        if p.model.n_state == 4:
            x.append(float(rng.uniform(design['velocity_edges'][0], design['velocity_edges'][-1])))
        case = dict(id='', robot=name, world='clutter', room_half=h, boxes=[asdict(b) for b in boxes], focus=[0., 0.],
                    start=x, goal=goal.tolist(), attempt=attempt)
        ref = reference(p, case, cfg)
        clearance = ref.world.distance([start, goal])-r
        if clearance[0] <= 2*cfg['sampling']['start_clearance'] or clearance[1] <= ref.robot['goal_radius']:
            continue
        if ref.world.distance(np.linspace(start, goal, 301)).min()-r > 0:
            continue
        grid = ref.heuristic(x, goal)
        plan = None if grid is None else ref.search(np.array(x), goal, grid)
        if plan is None:
            continue
        case.update(reference=plan)
        case['reference_m'] = ref.validate(case)
        return case
    raise RuntimeError(f'unresolved {name} {index}')


def make(job):
    kind, seed, name, index = job
    cfg, design = dict(study(), seed=seed), dict(settings(), seed=seed)
    try:
        case = (generate if kind == 'S' else clutter)(name, index, cfg, design)
    except RuntimeError as exc:
        return dict(failed=f'{name}_{kind}{seed}_{index+1:02}', reason=str(exc))
    return dict(case, id=f'{name}_{kind}{seed}_{index+1:02}')


if __name__ == '__main__':
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--seeds', type=int, nargs='+', default=[2027, 2028])
    ap.add_argument('--clutter', type=int, nargs='+', default=[2027])
    ap.add_argument('--workers', type=int, default=10)
    args = ap.parse_args()
    jobs = [(k, s, n, i) for k, seeds in (('S', args.seeds), ('C', args.clutter)) for s in seeds
            for n in ('burger', 'qbot_forward') for i in range(16)]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(make, jobs))
    failed = [r for r in rows if 'failed' in r]
    args.out.write_text(json.dumps(dict(cases=[r for r in rows if 'failed' not in r], failed=failed), indent=1)+'\n')
    print(len(rows)-len(failed), 'scenes', 'failed', failed)
