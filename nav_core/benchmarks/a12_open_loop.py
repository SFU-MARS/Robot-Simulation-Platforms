"""Fixed-grid A1.2 open loop. Generate every scan from the prescribed dynamics.

The frozen native reference enters only the post-run audit. Scenario configuration
and the grid contract are selected before starting the clock. No feedback control.
"""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks import a12_acceleration as acc, a12_native as native, a12_observation as obs
from benchmarks.a12_async import LatestWorker, Publication, Snapshot, immutable, query_status
from benchmarks.a_theory_validation import sha, digest_array, write_json
from fast_brt.a12_resident import Resident
from nav_core.mapping.reuse import OccupiedLevelCache


class Sensor:
    """Serial scan integration. The map belongs exclusively to this producer."""
    def __init__(self, g, p, case, contract):
        spec = obs.scene(case)
        self.world = spec['w']
        self.occ = obs.OccupancyGrid(*spec['grid'], p.map.resolution)
        self.cache = OccupiedLevelCache()
        self.p = p
        self.xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1)*p.units.length
        self.angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
        self.start = np.array(case['start'])
        self.control = np.zeros(p.model.n_control)
        self.contract = contract
        self.previous_map = None
        self.map_version = 0
        self.scans = []

    def state(self, t):
        # Exact constant control flow from t=0 avoids accumulating pose roundoff.
        return self.p.model.step(self.start, self.control, t)

    def observe(self, index, deadline):
        begin = perf_counter()
        state = self.state(index/10)
        pose = self.p.sensor_pose(state)
        ray = perf_counter()
        sensor = self.p.sensor
        ranges = self.world.raycast(pose[:2], self.angles+pose[2], sensor.range)
        mapping = perf_counter()
        self.occ.integrate_scan(pose, self.angles, ranges, sensor.range, sensor.range_min)
        map_hash = digest_array(self.occ.state())
        self.map_version += int(map_hash != self.previous_map)
        self.previous_map = map_hash
        geo = perf_counter()
        level, info = self.cache.update(self.occ, self.xy, self.p.footprint_radius)
        plane = immutable(level/self.p.units.length)
        if not np.isfinite(plane).all():
            raise ValueError('requires a nonempty finite observed map')
        key = obs.signature(dict(contract=self.contract, plane=digest_array(plane)))
        snap = Snapshot(f's{index:02d}', self.map_version, self.cache.revision, key,
                        tuple(state), plane, deadline)
        end = perf_counter()
        stats = dict(index=index, state=state.tolist(), map_hash=map_hash, geometry=info,
                     map_version=snap.map_version, ell_version=snap.ell_version, key=key,
                     dispatch_s=begin-deadline, dynamics_s=ray-begin, raycast_s=mapping-ray,
                     mapping_s=geo-mapping, geometry_s=end-geo, ready_s=end-deadline)
        self.scans.append((snap, stats))
        return snap


def legacy_seed(library, c, raw, ell):
    """Legacy outward projection uses no shifted anchor, even for QBot A15."""
    gpu = acc.CudaJacobi(library)
    initial = acc.warm.clamp(raw, ell)
    op = c.op
    up = obs.UpwardInitializer(initial, ell, op)
    before = up.check()
    count = np.zeros(1, dtype=np.int32)
    budget = obs.SETTINGS['max_sweeps']
    if before['certified']:
        b = initial
    else:
        b = np.empty_like(initial)
        error = gpu.run(*op.shape, op.bt, op.bv, c.lower, op.cx, op.cy, c.center_upper,
                        initial, ell, 2, budget, 0., .1, b, count,
                        np.empty((budget, 3), np.int32), np.empty(budget, np.float64))
        if error:
            raise RuntimeError(error.decode())
    check = obs.UpwardInitializer(b, ell, op).check()
    if not check['certified']:
        raise ArithmeticError('legacy max failed')
    w, s = gpu.solve(c, b, ell, legacy=True, dense_fraction=.1)
    if not s['converged'] or s['residual_F'] > obs.SETTINGS['residual']:
        raise ArithmeticError('legacy descent failed')
    return w, dict(initial=before, projected=check, up=int(count[0]), down=s['sweeps'])


def bootstrap(args, sensor, c, g, gate, v0):
    start = perf_counter()
    first = sensor.observe(0, start)
    t = perf_counter()
    faces = gate.scene(np.asarray(first.state), sensor.occ).faces
    raw = obs.grid_min_value(v0, g, faces).reshape(c.op.shape)
    ell = np.broadcast_to(first.plane[:, :, None, None], c.op.shape).copy()
    u = perf_counter()
    seed, legacy = legacy_seed(args.library, c, raw, ell)
    v = perf_counter()
    session = Resident(args.library, c, seed, fraction=.5, split=True)
    try:
        _, w, conversion = session.update(first.plane)
        field = immutable(w)
        end = perf_counter()
        stats = dict(scan_s=t-start, placement_union_s=u-t, legacy_s=v-u, conversion_s=end-v,
                     total_s=end-start, legacy=legacy, conversion=conversion, raw=digest_array(raw),
                     native_seed=digest_array(seed))
        return first, field, session, stats
    except BaseException:
        session.close()
        raise


def deterministic(sensor, session, first, field, n):
    publications = [Publication(first, field, perf_counter())]
    steps = []
    for k in range(1, n):
        snap = sensor.observe(k, perf_counter())
        prev = publications[-1]
        if prev.snapshot.key == snap.key:
            field, stats = prev.field, dict(action='reuse')
        else:
            _, field, stats = session.update(snap.plane)
        publications.append(Publication(snap, immutable(field), perf_counter()))
        steps.append(stats)
    return publications, dict(steps=steps)


def events(n, phase_ms):
    if phase_ms not in range(50):
        raise ValueError('expected phase in [0,50) ms')
    scans = [(k*100, 0, k) for k in range(1, n)]
    queries = [(k*50+phase_ms, 1, k//2) for k in range(2*n)]
    return sorted(scans+queries)


def timed(sensor, session, first, field, n, g, phase):
    def solve(prev, snap):
        if prev.snapshot.key == snap.key:
            return prev.field, dict(action='reuse')
        _, value, stats = session.update(snap.plane)
        return value, stats

    def submit(index, deadline):
        snap = sensor.observe(index, deadline)
        worker.submit(snap)
        return snap

    queries, pending = [], {}
    ticks = events(n, phase)
    # The simulated clock is paused during measured startup. Start from a ready
    # t=0 field, as in the frozen benchmark. Do not infer cold-start feasibility.
    t0 = perf_counter()
    first = replace(first, observed=t0)
    initial = Publication(first, field, t0)
    worker = LatestWorker(solve, initial)
    try:
        with ThreadPoolExecutor(max_workers=1) as mapping:
            for ms, query, k in ticks:
                deadline = t0+ms/1000
                sleep(max(0., deadline-perf_counter()))
                if not query:
                    pending[k] = mapping.submit(submit, k, deadline)
                    continue
                start = perf_counter()
                state = sensor.state(ms/1000)
                desired = first if k==0 else pending[k].result() if pending[k].done() else None
                pub, depth = worker.latest()
                now = perf_counter()
                status = 'mapping_pending' if desired is None else query_status(pub, desired, now, .1)
                value = None
                if status=='available':
                    value = obs.checked_query(g, pub.field, obs.model_query(sensor.p, state))
                queries.append(dict(ms=ms, scan=k, state=state.tolist(), status=status,
                                    source=pub.snapshot.tag, backlog=depth, value=value,
                                    jitter_s=start-deadline, verified_age_s=now-pub.snapshot.observed,
                                    field_age_s=now-pub.origin, response_s=perf_counter()-deadline))
            for future in pending.values():
                future.result()
    finally:
        worker.close()
    assert worker.current.snapshot.tag == f's{n-1:02d}'
    return [initial]+worker.results, dict(phase_ms=phase, queries=queries, jobs=worker.jobs,
                                         t0=t0, drain_finished_s=perf_counter()-t0)

def audit(args, name, c, g, p, sensor, pubs, boot, stream):
    meta, *_ = acc.load_case(args.native, name)
    scans = [r for r in meta['events'] if r['action']=='scan']
    assert len(scans)==len(sensor.scans)
    refs, by_key = [], {}
    for r, (snap, metrics) in zip(scans, sensor.scans):
        np.testing.assert_array_equal(snap.state, r['state'])
        assert metrics['map_hash']==r['map_sha'] and snap.map_version==r['map_version']
        assert snap.ell_version==r['ell_version']
        ell, seed, J, low, _ = acc.snapshot(args.native/name, r)
        acc.bitwise(ell, np.broadcast_to(snap.plane[:, :, None, None], c.op.shape))
        assert by_key.setdefault(snap.key, r['key'])==r['key']
        if not refs:
            assert boot['raw']==r['raw_sha'] and boot['native_seed']==digest_array(seed)
        refs.append((ell, J, low))
    audits = []
    for pub in pubs:
        s = pub.snapshot
        i = int(s.tag[1:])
        ell, J, low = refs[i]
        point = obs.model_query(p, np.array(s.state))
        check = acc.reuse.evaluate(pub.field, ell, J, low, c.op, c, g, point)
        assert check['passed'] and check['certificate']['negative_residual'] <= 1e-11
        assert s.key == sensor.scans[i][0].key
        audits.append(dict(tag=s.tag, W=digest_array(pub.field), audit=check))
    for q in stream.get('queries', []):
        if q['status']!='available':
            assert q['value'] is None
            continue
        k, source = q['scan'], int(q['source'][1:])
        assert scans[k]['key']==scans[source]['key'] and 0 <= q['verified_age_s'] <= .1
        point = obs.model_query(p, np.array(q['state']))
        j = obs.checked_query(g, refs[k][1], point)
        assert abs(q['value']-j)<=obs.SETTINGS['max_abs'] and (q['value']<0)==(j<0)
        q['reference'] = j
    return audits


def experiment(args, name):
    g, c, p, _ = native.grid(name)
    data = obs.load()
    case = next(r for r in data['cases'] if r['id']==name)
    _, _, v0 = obs.worker_inputs(p.name, p.sensor.range)
    cfg = deepcopy(data['study'])
    cfg['safety']['unknown'] = 'free'
    kind, kw = obs.options(cfg, p.name, 'M4')
    contract = obs.signature(dict(grid=obs.contract(g,c.op,p.units.length),
                                  coefficients={k:digest_array(a) for k,a in native.coefficients(c).items()}))
    n = sum(e['action']=='scan' for e in obs.schedule(p.name))
    # Every trial includes a fresh map, initial V0 placement, bootstrap and solver.
    plans = [('deterministic', None)]
    for i in range(args.repeats):
        for phase in ([0,30] if i%2==0 else [30,0]):
            plans.append((f'p{phase}_{i}', phase))
    baseline = {}
    for tag, phase in plans:
        sensor = Sensor(g, p, case, contract)
        gate = obs.make_filter(p, kind, v0, **kw)
        try:
            first, field, session, boot = bootstrap(args, sensor, c, g, gate, v0)
        finally:
            gate.close()
        with session:
            if phase is None:
                pubs, stream = deterministic(sensor, session, first, field, n)
            else:
                pubs, stream = timed(sensor, session, first, field, n, g, phase)
        checks = audit(args, name, c, g, p, sensor, pubs, boot, stream)
        if phase is None:
            baseline = {row['tag']:row['W'] for row in checks}
        elif len(pubs)==n:
            assert {row['tag']:row['W'] for row in checks}==baseline
        row = dict(case=name, mode=tag, boot=boot, scans=[v for _,v in sensor.scans],
                   stream=stream, audits=checks, all_published=len(pubs)==n)
        write_json(args.out/f'{name}_{tag}.json', row)
        print(name, tag, 'boot', round(boot['total_s'],3), 'audits', len(checks),
              'available', sum(q['status']=='available' for q in stream.get('queries',[])), flush=True)


def main():
    ap = acc.parser()
    ap.add_argument('--repeats', type=int, default=3)
    args = ap.parse_args()
    if not __debug__ or args.repeats < 0 or args.fraction!=.1:
        raise ValueError('require assertions, nonnegative repeats, fixed method settings')
    args.out.mkdir(parents=True, exist_ok=False)
    protocol = acc.provenance(args)
    protocol.update(scan_ms=100, query_ms=50, max_age_ms=100, phases_ms=[0,30],
                    motion='prescribed constant zero control', startup='paused simulation clock',
                    method='split50', repeats=args.repeats, legacy_fraction=protocol.pop('fraction'))
    paths = [Path(__file__), Path('benchmarks/a12_async.py'), Path('benchmarks/a12_native.py'),
             Path('benchmarks/a12_observation.py'), Path('benchmarks/a_scenarios.py'), obs.MANIFEST,
             Path('nav_core/robots/dynamics.py'), Path('nav_core/mapping/occupancy.py'),
             Path('nav_core/mapping/reuse.py'), Path('nav_core/mapping/collision.py'),
             Path('nav_core/sim/world.py'), Path('../fast-brt/fast_brt/a12_resident.cu'),
             Path('../fast-brt/fast_brt/a12_resident.py')]
    protocol['inputs'].update({str(f):sha(f) for f in paths})
    write_json(args.out/'protocol.json', protocol)
    for name in args.cases:
        experiment(args, name)
    assert all(sha(f)==v for f,v in protocol['inputs'].items())
    write_json(args.out/'acceptance.json', dict(numerical=True,
               hashes={f.name:sha(f) for f in args.out.glob('*.json')}))


if __name__=='__main__':
    main()

