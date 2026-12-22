"""A2 forward-only QBot. Matched first-scan PDE timing and real paced FIFO tests."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
from time import perf_counter, sleep

import numba
import numpy as np

from benchmarks.a_scenarios import load, scene, load_profile
from benchmarks.run import options, worker_inputs
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.safety import make_filter
from nav_core.sim import run_episode


def setup(data, case, mode):
    name = case['robot']
    p, _, v0 = worker_inputs(name, load_profile(name).sensor.range)
    spec = scene(case)
    grid = OccupancyGrid(*spec['grid'], p.map.resolution)
    kind, kw = options(data['study'], name, 'M5')
    kw.update(corner_mode=mode, corner_delay='measured')
    return p, v0, spec['w'], grid, make_filter(p, kind, v0, **kw)


def initial(data, case):
    p, v0, world, grid, gate = setup(data, case, 'sync')
    x = np.asarray(case['start'])
    pose, s = p.sensor_pose(x), p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    ranges = world.raycast(pose[:2], pose[2]+angles, s.range)
    grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
    jobs = []
    gate._submit = lambda slot, faces, spec, mine, now: jobs.append((faces, spec))
    gate.scene(x, grid)
    faces, spec = jobs[0]
    return gate, faces, spec


def solve(gate, faces, spec, previous, backend, cap=8000):
    return gate._corner.solve_window(gate.v0, faces, spec, previous=previous, warm_start='active_set',
                                     reach=gate.v0.reach, max_sweeps=cap, backend=backend)


def timed(data, cases, choices, repeats, dest):
    gate, faces, spec = initial(data, cases[0])
    for backend, n in choices:
        numba.set_num_threads(n)
        solve(gate, faces, spec, None, backend, cap=3)
    rows = []
    for i, case in enumerate(cases):
        gate, faces, spec = initial(data, case)
        ref = None
        for j in range(repeats):
            arms = choices if (i+j)%2 == 0 else choices[::-1]
            for backend, n in arms:
                numba.set_num_threads(n)
                start = perf_counter()
                window = solve(gate, faces, spec, None, backend)
                seconds = perf_counter()-start
                if ref is None:
                    ref = window
                if (window.value.tobytes() != ref.value.tobytes()
                        or not np.array_equal(window.active, ref.active)
                        or any(getattr(window.stats, k) != getattr(ref.stats, k)
                               for k in ('point_updates', 'sweeps', 'converged'))):
                    raise ValueError('solver results differ')
                row = dict(id=case['id'], backend=backend, threads=n, repeat=j, wall_s=seconds,
                           value_sha256=sha256(window.value.tobytes()).hexdigest(),
                           exact_match=True, shape=list(window.value.shape), numba_version=numba.__version__,
                           sweep_s=float(window.stats.seconds), updates=int(window.stats.point_updates),
                           sweeps=int(window.stats.sweeps), converged=bool(window.stats.converged))
                rows.append(row)
                print(row['id'], backend, n, round(seconds, 3), row['updates'], flush=True)
                dest.write_text(json.dumps(rows, indent=2)+'\n')


def paced(data, case, backend, n):
    """Run one real wall-clock worker. Log completion separately from first finite read."""
    cfg = data['study']
    p, v0, world, grid, gate = setup(data, case, 'thread')
    robot = cfg['robots'][p.name]
    planner = make_nominal(p, 'local_mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    jobs, ticks = [], []
    origin = release = 0.

    def worker(faces, spec, previous):
        # Numba thread masks are thread-local.
        numba.set_num_threads(n)
        job = dict(begin_s=perf_counter()-origin, first_query_s=None)
        jobs.append(job)
        win = solve(gate, faces, spec, previous, backend)
        job.update(done_s=perf_counter()-origin, queried=False, converged=bool(win.stats.converged),
                   updates=int(win.stats.point_updates))
        win.query_audit = job
        return win

    gate._solve_window = worker

    def pace(k, t):
        nonlocal origin, release
        if not k:
            origin = perf_counter()
        release = origin + k*p.ctrl_dt
        wait = release-perf_counter()
        if wait > 0:
            sleep(wait)

    def record(t, x, u, us, mapping, planning, filtering):
        elapsed = perf_counter()-release
        ticks.append(elapsed)
        for win in gate.model.corners:
            job = win.query_audit
            if job['queried'] and job['first_query_s'] is None:
                job['first_query_s'] = round(t, 8)

    try:
        ep = run_episode(p, world, case['start'], case['goal'], planner, safety=gate, grid=grid,
                         goal_radius=robot['goal_radius'], seed=case['lidar_seed'], noise_std=cfg['noise_std'],
                         t_max=cfg['t_max'], before_scan=pace, on_decision=record)
        end_s = perf_counter()-origin
        if ep.error or not ticks:
            raise RuntimeError(ep.error or 'empty episode')
    finally:
        gate.close()
    if not jobs or any('done_s' not in j for j in jobs):
        raise ValueError('missing solve completion')
    return dict(id=case['id'], backend=backend, threads=n, status=ep.status, end_wall_s=end_s,
                ticks=len(ticks), missed=sum(v>p.ctrl_dt for v in ticks), p95_ms=np.percentile(ticks,95)*1000,
                max_ms=max(ticks)*1000, jobs=jobs)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out', type=Path)
    ap.add_argument('--cases', nargs='+', default=['A01','A06','A07'])
    ap.add_argument('--threads', nargs='+', type=int, default=[1,4])
    ap.add_argument('--repeats', type=int, default=2)
    ap.add_argument('--paced', action='store_true')
    args = ap.parse_args()
    data = load()
    by_id = {c['id']:c for c in data['cases']}
    cases = [by_id['qbot_forward_'+k] for k in args.cases]
    choices = [(b, n) for b in ('numba','packed') for n in args.threads]
    if not args.paced:
        timed(data, cases, choices, args.repeats, args.out)
    else:
        rows = []
        gate, faces, spec = initial(data, cases[0])
        for backend, n in choices:
            numba.set_num_threads(n)
            solve(gate, faces, spec, None, backend, cap=3)
        for case in cases:
            for i in range(args.repeats):
                for b, n in (choices if i%2==0 else choices[::-1]):
                    r = paced(data, case, b, n)
                    rows.append(r)
                    print(b, n, r['status'], r['missed'], r['jobs'][0], flush=True)
                    args.out.write_text(json.dumps(rows, indent=2)+'\n')
