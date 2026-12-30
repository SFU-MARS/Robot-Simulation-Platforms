"""All 32 archived scenes (16 per robot) with the pursuit nominal: closed loop, complete FP32 update per changed map.

arms: none          pursuit alone
      ell_T<s>      start the sweeps from ell
      prim_T<s>     start from B0 = min(ell, U), U = union of the cached V0 placed at the detected faces
      prev_N<n>     n sweeps from min(ell, previous field); the first map starts from min(ell, U)
      prevT_N<n>    the same, but the first map is swept for T = 10 s from ell before the clock starts
      prevell_N<n>  the same, but the first map starts from ell. All need a library built from a14_budget.cu
A trailing F (prim_T5F) adds a fallback: when no candidate passes rule C, take the largest h(z') if it is positive.
A trailing M<mm> (ell_T10M20) keeps a margin e: h(z')-e >= 0.8 (h(z)-e), with the same fallback.
A prefix mppi- (mppi-none, mppi-ell_T10M40) replaces pursuit by the map-aware MPPI with the settings of the study.
MPPI starts when the scan is mapped, from the state predicted for the control tick, while the GPU updates the field.
Rule C, 10 Hz scans, 20 Hz control. --clock runs on a fixed clock: a control tick never waits for the update, and a
command acts when its decision is ready. Without it, simulated time pauses during each computation.
Simulated robots. Run from nav_core.
"""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from copy import copy
from dataclasses import replace
import ctypes as ct
import gc
import json
from math import ceil
import multiprocessing
import os
from pathlib import Path
import subprocess
from threading import Event
from time import perf_counter, sleep
from types import SimpleNamespace
from zlib import crc32

import numpy as np

from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal, motion
from benchmarks.a13_fixed_clock import AGE, RESPONSE, Body
from benchmarks.a13_timing import obs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_fixed_clock import choose, spread
from benchmarks.a14_sweep import controller, prepare, sha, write_json
from nav_core.nominal import make_nominal as make_planner

FACE = np.dtype([('f', np.float32, 6), ('ti', np.int32, 30), ('tw', np.float32, 30)])


def planner_process(conn, parent):
    """MPPI in its own process, so that it does not share the Python interpreter lock with mapping and face extraction.
    Its plan has 0.1 s steps and control runs every 0.05 s: shift it on every second call."""
    parent.close()
    grid = None
    while True:
        kind, *msg = conn.recv()
        if kind == 'new':
            p, case, cfg = msg
            mppi = make_planner(p, 'mppi', seed=case.get('mppi_seed', crc32(case['id'].encode())), margin=cfg['robots'][p.name]['mppi_margin'], **cfg['mppi'])
            calls = 0
            continue
        x, goal, new = msg
        if new is not None:
            origin, res, state = new
            grid = SimpleNamespace(origin=origin, res=res, state=lambda state=state: state)
        out = mppi.control(x, goal, grid)
        calls += 1
        if calls % 2:
            mppi.u = np.concatenate([np.atleast_1d(out) if mppi.m == 1 else out[None], mppi.u[:-1]])
        conn.send(out)


class Planner:
    conn = None                             # opened once in main, before CUDA starts

    def __init__(self, p, case, cfg):
        self.old = None
        self.merge = round(obs.load_profile(p.name).map.resolution/p.map.resolution)     # MPPI keeps its own cell size
        self.conn.send(('new', p, case, cfg))

    def control(self, x, goal, occ):
        state, k = occ.state(), self.merge
        if k > 1:                           # a merged cell is occupied, then free, then unknown (2, 1, 0)
            state = np.pad(state, [(0, -n % k) for n in state.shape])
            state = state.reshape(state.shape[0]//k, k, state.shape[1]//k, k).max((1, 3))
        new = None if self.old is not None and np.array_equal(state, self.old) else (occ.origin, occ.res*k, state.copy())
        self.old = state.copy()
        self.conn.send(('plan', np.array(x), goal, new))
        return self.conn.recv()


class Table(ct.Structure):
    _fields_ = [(s, ct.c_int) for s in ('nx', 'ny', 'nv', 'nt')] + [(s, ct.c_float) for s in
                ('lx', 'ly', 'hx', 'hy', 'rx', 'ry', 'reach', 'sa', 'drop', 'dx', 'dy')]


class Primitive:
    """The cached V0 on the GPU, placed at faces of one grid."""
    def __init__(self, lib, g, v0):
        assert v0.encoding == 'linear' and v0.data.dtype == np.float32
        self.g, self.v0 = g, v0
        self.dll = ct.CDLL(str(lib.resolve()))
        self.dll.open_store.restype = self.dll.place_store.restype = ct.c_char_p
        self.dll.close_store.restype = None
        axes, four = g.axes(), len(g.shape) == 4
        self.theta = axes[-1]
        fv = np.clip((axes[2]-v0.lo[2])/v0.dx[2], 0., v0.n[2]-1.) if four else np.zeros(1)
        vi = np.minimum(fv.astype(np.int32), v0.n[2]-2).astype(np.int32) if four else np.zeros(1, np.int32)
        t = Table(*v0.n[:2], v0.n[2] if four else 1, v0.n[-1], *v0.lo[:2], *v0.dx[:2], *v0.reliable[:2], v0.reach,
                  np.sqrt(v0.alpha), v0.value_drop(), *g.dx[:2])
        self.s = ct.c_void_p()
        self.check(self.dll.open_store(ct.byref(self.s), ct.byref(t), np.ascontiguousarray(v0.data).ctypes, len(vi),
                                       vi.ctypes, (fv-vi).astype(np.float32).ctypes))

    @staticmethod
    def check(err):
        if err:
            raise RuntimeError(err.decode())

    def place(self, d, faces, keep=False):
        """keep: the minimum with the present field instead of with ell."""
        beta = np.asarray(faces.beta, float)
        order = np.argsort(np.hypot(*(faces.center-self.g.center).T))
        f = ((self.theta[None]-beta[:, None]-self.v0.lo[-1])/self.v0.dx[-1]) % self.v0.n[-1]
        ti = np.floor(f)
        a = np.zeros(len(beta), FACE)
        a['f'] = np.column_stack((faces.center-self.g.lo[:2], np.cos(beta), np.sin(beta), faces.collapse, faces.shift))
        a['ti'], a['tw'] = ti % self.v0.n[-1], f-ti
        a = np.ascontiguousarray(a[order])
        call = self.dll.add_store if keep else self.dll.place_store
        call.restype = ct.c_char_p
        self.check(call(d.s, self.s, len(a), a.ctypes))

    def close(self):
        self.dll.close_store(self.s)


def reuse(new, old):
    """Start field min(ell, previous field) in the interior; the fixed XY boundary stays ell."""
    new.dll.reuse_field.restype = ct.c_char_p
    Primitive.check(new.dll.reuse_field(new.s, old.s))


def scene_inputs(case, refine=(1, 1, 1)):
    """The archived grid of the scene, enlarged by whole cells until it holds every collision-free position.
    refine = (xy, theta, v) divides the archived spacings."""
    p, _, v0 = obs.worker_inputs(case['robot'], obs.load_profile(case['robot']).sensor.range)
    path = obs.BASE/(case['id']+'.json')
    new = not path.exists()                 # a held-out scene: same spacing and axes around its own focus
    m = json.loads((obs.BASE/(case['robot']+'_A01.json') if new else path).read_text())['grid']
    n, speeds, dyn = m['shape'], np.array(m['speeds']), v0.dynamics_params
    n = [(n[0]-1)*refine[0]+1, (n[1]-1)*refine[0]+1, (n[2]-1)*refine[2]+1, n[3]*refine[1]]
    speeds = np.linspace(speeds[0], speeds[-1], n[2]) if refine[2] > 1 else speeds
    center = tuple(np.array(case['focus'])/p.units.length)
    if n[2] > 1:
        original = obs.WindowGrid4D(center, m['half'], n[0], n[-1], m['lo'][-1], n_v=n[2], v_min=speeds[0], v_max=speeds[-1])
    else:
        original = obs.WindowGrid(center, m['half'], n[0], n[-1], m['lo'][-1])
    if new:
        m = dict(m, lo=[*original.lo[:2], *m['lo'][2:]])
    np.testing.assert_allclose(np.r_[original.lo, original.dx], np.r_[m['lo'], np.array(m['dx'])/np.array([refine[0]]*2+[refine[2]]*(n[2] > 1)+[refine[1]])], rtol=0, atol=1e-12)
    r = (case['room_half']-p.footprint_radius)/p.units.length
    g, pad = obs.covering_grid(original, np.array([[r, r], [-r, -r]]), 2)
    op = obs.MonotoneReference((g.n_xy, g.n_xy, len(speeds), g.n_theta), *g.dx[:2], g.axes()[-1], speeds,
                               dyn['wMax'], dyn.get('aMax', 0.), m['cfl'])
    assert refine != (1, 1, 1) or np.isclose(op.dt, m['dt'], rtol=1e-12)
    return g, op, p, v0, pad


def drive(case, arm, pair, prim, g, p, phase, clock, oracle=None):
    """oracle: diagnosis only, a fixed plane of the simulated walls used instead of the observed ell."""
    cfg = obs.load()['study']
    name, arm = arm, arm.replace('mppi-', '')
    mppi = name != arm
    init, budget = (None, None) if arm == 'none' else arm.split('_')
    amount = float(budget[1:].split('M')[0].rstrip('F')) if init else 0
    e = float(arm.split('M')[1])/1000/p.units.length if 'M' in arm else 0.
    sensor = ParallelMotion(g, p, case, 'a14_cases')
    planner = Planner(p, case, cfg) if mppi else make_nominal(p, 'pursuit')
    goal, radius = np.array(case['goal']), cfg['robots'][p.name]['goal_radius']
    body = Body(p, obs.scene(case)['w'], sensor.start.copy(), np.zeros(p.model.n_control))
    end = int(cfg['t_max']*1000)
    k = int(ceil(amount/(pair[0].op.dt*p.units.time))) if init and budget[0] == 'T' else int(amount)
    jobs, rows, planes = [], [], {}

    mapped = Event()
    with controller(p) as gate:             # a new face tracker for every run
        def update(i, target, prev):
            t = perf_counter()
            snap = sensor.observe(i, target)
            mapped.set()
            if oracle is not None:
                snap = replace(snap, plane=oracle, key='oracle')
            t1 = t2 = t3 = perf_counter()
            key, j = prev
            n = None
            if key != snap.key and init:
                j = 1-j
                if init == 'prim' or (init == 'prev' and key is None):
                    faces = gate.scene(np.array(snap.state), sensor.occ).faces
                    n = len(faces)
                    t2 = perf_counter()
                pair[j].seed(snap.plane)
                if n:
                    prim.place(pair[j], faces)
                if init.startswith('prev') and key is not None:
                    reuse(pair[j], pair[1-j])
                t3 = perf_counter()
                pair[j].run(int(ceil(10/(pair[0].op.dt*p.units.time))) if init == 'prevT' and key is None else k, 3)
            return dict(snap=snap, scan=i, buffer=j, changed=key != snap.key, faces=n, done=perf_counter(),
                        ms=[1000*(t1-t), 1000*(t2-t1), 1000*(t3-t2), 1000*(perf_counter()-t3)])

        def decide(job, nominal=None):
            if nominal is None:
                nominal = planner.control(body.x, goal, sensor.occ)
            nominal = np.atleast_1d(nominal)
            if init is None:
                return nominal, 0, None
            q = prepare(gate, g, dict(state=body.x.tolist(), nominal=nominal.tolist()))
            idx, h = choose(pair[job['buffer']], q)
            if e:
                good = np.flatnonzero(h[1:]-e >= .8*(h[0]-e))
                idx = int(good[0]) if len(good) else -1
            if idx < 0 and (e or arm.endswith('F')) and h[1:].max() > 0:
                idx = 1000+int(np.argmax(h[1:]))
            return np.atleast_1d(q['actions'][max(idx, 0) % 1000]), idx, float(h[0])

        job = None
        if init or mppi:
            sensor.captures[0] = body.x.copy()
            job = update(0, 0., (None, 0))   # the t=0 field exists before the clock starts
            planes[job['snap'].key] = job['snap'].plane
            for _ in range(3):
                decide(job)
            if mppi:
                planner = Planner(p, case, cfg)      # forget the warm-up calls
        ticks = motion.ol.events(end//100, phase)+[(end, 0, end//100)]
        future = {}

        def predict(n):
            """Motion up to the next control tick. Its commands are fixed, so the simulator can compute it before the
            next scan instead of competing with the mapping thread."""
            b = copy(body)
            for ms, query, _ in ticks[n:]:
                future[ms] = b.peek(ms)
                if b.commit(ms, future[ms])[1] or query:
                    break
        predict(0)
        gap, outcome, late, plans = np.inf, 'timeout', None, []
        gc.collect()
        gc.disable()
        t0 = perf_counter()+.02
        try:
            with ThreadPoolExecutor(max_workers=1) as pool:
                task = None
                for n, (ms, query, i) in enumerate(ticks):
                    target = t0+ms/1000
                    ahead, nominal = future.pop(ms), None
                    if mppi and query:
                        if clock:
                            mapped.wait(max(0., target-perf_counter()))
                        if mapped.is_set():
                            t = perf_counter()
                            nominal = planner.control(ahead[0], goal, sensor.occ)
                            plans.append(1000*(perf_counter()-t))
                    if clock:
                        sleep(max(0., target-perf_counter()))
                    d, flag = body.commit(ms, ahead)
                    gap = min(gap, d)
                    if flag or np.linalg.norm(body.x[:2]-goal) <= radius:
                        outcome = flag or 'reach'
                        break
                    if ms == end:
                        break
                    if not query:
                        if init is None and not mppi:
                            continue
                        if task is not None:
                            if not task.done():
                                outcome = 'backlog'
                                break
                            job = task.result()
                        sensor.captures[i] = body.x.copy()
                        mapped.clear()
                        task = pool.submit(update, i, target, (job['snap'].key, job['buffer']))
                        if not clock:
                            task.result()
                        continue
                    if task is not None:
                        if not task.done():
                            outcome = 'update_pending'
                            break
                        job = task.result()
                        if not jobs or jobs[-1]['scan'] != i:
                            planes[job['snap'].key] = job['snap'].plane
                            jobs.append(dict(scan=i, key=job['snap'].key, changed=job['changed'], faces=job['faces'],
                                             ms=job['ms'], ready_ms=1000*(job['done']-t0-i/10)))
                    wake = perf_counter()
                    try:
                        cmd, idx, h = decide(job, nominal)
                    except ValueError as exc:
                        if 'outside' not in str(exc):
                            raise
                        outcome = 'out_of_grid'
                        break
                    now = perf_counter()
                    row = dict(ms=ms, scan=i, key=job and job['snap'].key, state=body.x.tolist(), idx=idx, h=h,
                               decision_ms=1000*(now-wake), response_ms=1000*(now-target), age_ms=1000*(now-t0-i/10))
                    row['status'] = ('expired' if clock and row['age_ms'] > 1000*AGE else
                                     'late' if clock and row['response_ms'] > 1000*RESPONSE else
                                     'infeasible' if idx < 0 else 'available')
                    rows.append(row)
                    if row['status'] != 'available':
                        outcome = row['status']
                        break
                    body.pending = (ms+(ceil(row['response_ms']) if clock else 0), cmd)
                    predict(n+1)
                if task is not None and outcome in ('update_pending', 'backlog'):
                    missed = task.result()
                    late = 1000*(missed['done']-t0-missed['scan']/10)
        finally:
            gc.enable()
    new = [j for j in jobs if j['changed']]
    s = dict(case=case['id'], arm=name, late_ms=late, clock=clock, phase=phase, outcome=outcome, ms=body.ms, gap=gap,
             controls=len(rows), interventions=sum(r['idx'] > 0 for r in rows),
             fallbacks=sum(r['idx'] >= 1000 for r in rows), updates=len(new), sweeps=k,
             grid=list(pair[0].op.shape) if pair else None, goal_distance=float(np.linalg.norm(body.x[:2]-goal)),
             max_faces=max([j['faces'] or 0 for j in new], default=0))
    if clock:
        s.update(plan_ms=spread(plans), response_ms=spread([r['response_ms'] for r in rows]), age_ms=spread([r['age_ms'] for r in rows]))
    if clock and new:
        s.update(ready_ms=spread([j['ready_ms'] for j in new]), decision_ms=spread([r['decision_ms'] for r in rows]),
                 parts_ms={n: spread([j['ms'][m] for j in new]) for m, n in enumerate(('map', 'faces', 'start', 'sweeps'))})
    return dict(summary=s, rows=rows, jobs=jobs, final=body.x.tolist(),
                captures={i: x.tolist() for i, x in sensor.captures.items()}), planes


def audit(run, planes, d, gate, g, p, goal):
    """Test every chosen control on the field of its map after T = 40 s of sweeps, close to converged. last_change is
    the largest nodal change of its final 32 sweeps."""
    planner = make_nominal(p, 'pursuit')
    out = dict(differ=0, fails_converged=0, unsafe_converged=0, last_change=0.)
    n = int(ceil(40/(d.op.dt*p.units.time)))//32*32
    groups = {}
    for r in run['rows']:
        groups.setdefault(r['key'], []).append(r)
    for key, mine in groups.items():
        d.seed(planes[key])
        d.run(n, 3)
        out['last_change'] = max(out['last_change'], float(d.run(32, 2).max()))
        for r in mine:
            q = prepare(gate, g, dict(state=r['state'], nominal=np.atleast_1d(
                planner.control(np.array(r['state']), goal)).tolist()))
            idx, h = choose(d, q)
            r['ref'] = idx
            out['differ'] += idx != r['idx']
            if r['idx'] >= 0:
                out['fails_converged'] += bool(h[1+r['idx'] % 1000] < .8*h[0])
                out['unsafe_converged'] += bool(h[1+r['idx'] % 1000] < 0)
    return out


def check(pair, prim, g, op, p, v0, case):
    """GPU start field against the CPU lookup of fast_brt on the first map."""
    sensor = ParallelMotion(g, p, case, 'a14_cases')
    sensor.captures[0] = sensor.start.copy()
    snap = sensor.observe(0, 0.)
    with controller(p) as gate:
        faces = gate.scene(np.array(snap.state), sensor.occ).faces
    if not len(faces):
        return None
    d = pair[0]
    d.seed(snap.plane)
    prim.place(d, faces)
    if hasattr(d.dll, 'reuse_field'):       # a lower plane on the left half and a higher one on the right half
        old, plane = d.field(), snap.plane+np.where(np.arange(op.shape[0]) < op.shape[0]//2, -.3, .3)[:, None]
        pair[1].seed(plane)
        reuse(pair[1], d)
        cap = np.broadcast_to(plane.astype(np.float32)[:, :, None, None], op.shape)
        want = np.minimum(old, cap)
        for e in (0, -1):
            want[e], want[:, e] = cap[e], cap[:, e]
        np.testing.assert_array_equal(pair[1].field(), want)
        print('reuse start field: exact', flush=True)
    ell = np.broadcast_to(snap.plane[:, :, None, None], op.shape)
    ref = np.minimum(obs.grid_min_value(v0, g, faces).reshape(op.shape), ell)
    for e in (0, -1):
        ref[e], ref[:, e] = ell[e], ell[:, e]
    return float(np.max(np.abs(d.field()-ref)))


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True, help='built from a14_cases.cu when missing')
    ap.add_argument('--scenes', type=Path, help='held-out scenes of a14_heldout.py')
    ap.add_argument('--cases', nargs='+', required=True)
    ap.add_argument('--arms', nargs='+', required=True)
    ap.add_argument('--phase', type=int, default=40)
    ap.add_argument('--refine', type=int, nargs=3, default=(1, 1, 1), metavar=('XY', 'THETA', 'V'))
    ap.add_argument('--true-walls', action='store_true', help='diagnosis: ell from the simulated walls')
    ap.add_argument('--map-res', type=float, help='map cell size in metres for HJ; MPPI merges cells back to the size of the study')
    ap.add_argument('--clock', action='store_true')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--audit', action='store_true')
    args = ap.parse_args()
    if any(a.startswith('mppi-') for a in args.arms):
        Planner.conn, child = multiprocessing.Pipe()
        multiprocessing.Process(target=planner_process, args=(child, Planner.conn), daemon=True).start()
        child.close()                       # so that recv fails at once if the planner stops
    args.out.mkdir(exist_ok=True, parents=True)
    if not args.lib.exists():
        subprocess.run(['/usr/local/cuda/bin/nvcc', '-O3', '-arch=sm_86', '--fmad=false', '--ftz=false',
                        '-Xcompiler=-fPIC', '--shared', str(Path(__file__).with_suffix('.cu')), '-o', str(args.lib)], check=True)
    cases = {c['id']: c for c in obs.load()['cases']}
    if args.scenes:
        cases.update({c['id']: c for c in json.loads(args.scenes.read_text())['cases']})
    for name in args.cases:
        case = cases[name]
        g, op, p, v0, pad = scene_inputs(case, tuple(args.refine))
        if args.map_res:
            p = replace(p, map=replace(p.map, resolution=args.map_res))
        oracle = None
        if args.true_walls:
            xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*p.units.length
            oracle = ((obs.scene(case)['w'].distance(xy)-p.footprint_radius)/p.units.length).reshape(op.shape[:2])
        with ExitStack() as stack:
            pair, prim = [], None
            if args.check or any(a != 'none' for a in args.arms):
                for _ in range(2):
                    pair.append(Resident(args.lib, op, 32))
                    stack.callback(pair[-1].close)
                if args.check or any('prim' in a or 'prev_' in a for a in args.arms):
                    prim = Primitive(args.lib, g, v0)
                    stack.callback(prim.close)
            if args.check:
                print(name, 'grid', op.shape, 'pad', pad, 'start field max difference', check(pair, prim, g, op, p, v0, case), flush=True)
            for arm in args.arms:
                run, planes = drive(case, arm, pair, prim, g, p, args.phase, args.clock, oracle)
                if args.audit and arm != 'none':
                    with controller(p) as gate:
                        run['summary']['audit'] = audit(run, planes, pair[0], gate, g, p, np.array(case['goal']))
                print(json.dumps(run['summary']), flush=True)
                run['sources'] = {f: sha(Path(__file__).with_name(f)) for f in
                                  ('a14_cases.py', 'a14_cases.cu', 'a14_budget.cu', 'a14_feedback.py', 'a14_feedback.cu', 'a14_sweep.cu')}
                write_json(args.out/f'{name}_{arm}.json', run)


if __name__ == '__main__':
    main()
