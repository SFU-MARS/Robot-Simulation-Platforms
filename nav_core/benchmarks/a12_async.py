"""A1.2 P3: bounded asynchronous replay of frozen scans, without a controller.

A query reports unavailable for a different problem or an expired observation.
No stale value is used as a control. Final audits run after the timed replay.
"""
from dataclasses import dataclass
from threading import Thread, Condition
from time import perf_counter, sleep
import math

from fast_brt import a12_worker

import numpy as np

from benchmarks import a12_acceleration as acc, a12_observation as obs
from benchmarks.a_theory_validation import write_json, digest_array


def immutable(array):
    a = np.ascontiguousarray(array, dtype=np.float64)
    return np.frombuffer(a.tobytes(), dtype=np.float64).reshape(a.shape)


@dataclass(frozen=True)
class Snapshot:
    tag: str
    map_version: int
    ell_version: int
    key: str
    state: tuple
    plane: np.ndarray
    observed: float


@dataclass(frozen=True)
class Publication:
    snapshot: Snapshot
    field: np.ndarray
    published: float
    computed_from: float = None

    @property
    def origin(self):
        return self.snapshot.observed if self.computed_from is None else self.computed_from


class LatestWorker:
    """One in flight + one latest pending. Never cancel a Jacobi sweep."""
    def __init__(self, solve, initial):
        self.solve = solve
        self.current = initial
        self.cv = Condition()
        self.pending = self.running = self.error = None
        self.closed = False
        self.jobs = []
        self.results = []
        self.thread = Thread(target=self._work, name='a12-worker')
        self.thread.start()

    def submit(self, snapshot):
        with self.cv:
            self._check()
            if self.closed:
                raise RuntimeError('closed')
            if self.pending:
                self.pending[1]['status'] = 'superseded'
            row = dict(tag=snapshot.tag, map_version=snapshot.map_version,
                       ell_version=snapshot.ell_version, problem=snapshot.key,
                       observed=snapshot.observed, submitted=perf_counter(),
                       backlog=1+int(self.running is not None), status='pending')
            self.jobs.append(row)
            self.pending = (snapshot,row)
            self.cv.notify()

    def _check(self):
        if self.error is not None:
            raise RuntimeError('PDE worker failed') from self.error

    def latest(self):
        with self.cv:
            self._check()
            return self.current, int(self.pending is not None)+int(self.running is not None)

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify()
        self.thread.join()
        self._check()

    def _work(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.closed or self.pending is not None)
                if not self.pending:
                    return
                snap, row = self.pending
                self.pending = None
                self.running = snap
                prev = self.current
                row.update(started=perf_counter(), seed=prev.snapshot.tag)
            try:
                value, stats = self.solve(prev, snap)
                row.update(completed=perf_counter(), stats=stats)
                field = immutable(value)
                with self.cv:
                    origin = prev.origin if stats.get('action')=='reuse' else snap.observed
                    self.current = Publication(snap, field, perf_counter(), origin)
                    self.results.append(self.current)
                    row.update(status='published', published=self.current.published,
                               latency_s=self.current.published-snap.observed,
                               wait_s=row['started']-row['submitted'])
                    self.running = None
            except BaseException as exc:
                with self.cv:
                    self.error = exc
                    row['status'] = 'failed'
                return


def query_status(pub, desired, now, timeout):
    if pub.snapshot.key != desired.key:
        return 'different_problem'
    if now-pub.snapshot.observed > timeout:
        return 'expired'
    return 'available'


def replay(args, name, gpu):
    meta, g, c, p = acc.load_case(args.native, name)
    scans = [r for r in meta['events'] if r['action']=='scan']
    folder = args.native/name
    # I/O and the initial certified conversion precede the timed stream.
    planes = {}
    for r in scans:
        with np.load(folder/(r['source']+'_input.npz')) as z:
            ell = z['ell']
        assert digest_array(ell)==r['ell_sha']
        planes[r['tag']] = immutable(ell[:,:,0,0])
    first, seed, _, _, startup = acc.snapshot(folder, scans[0])
    _, W, init = acc.update(gpu, c, seed, None, first, args.fraction)
    W = immutable(W)
    # Numba specializes read-only and writable arrays separately. Compile and
    # verify both paths before starting the fixed-period clock.
    prep = perf_counter()
    if not args.cold_thread:
        old_c = c
        c = a12_worker.WorkerOperator(old_c.op,old_c.lower)
        for state in (W, W.copy()):
            expected = old_c.check(state,first)
            assert expected['certified'] and expected == c.check(state,first)
    prep_seconds = perf_counter()-prep

    def make(r, when):
        return Snapshot(r['tag'], r['map_version'], r['ell_version'], r['key'],
                        tuple(r['state']), planes[r['tag']], when)

    def expand(s):
        return np.broadcast_to(s.plane[:,:,None,None], c.op.shape).copy()

    def solve(prev, s):
        if s.key == prev.snapshot.key:
            return prev.field, dict(action='reuse')
        # Coalescing can skip multiple revisions. Compare to the actual seed.
        _, value, stats = acc.update(gpu,c,prev.field,expand(prev.snapshot),expand(s),args.fraction)
        return value, stats

    period = args.control_period
    end = scans[-1]['time_s']+args.tail
    ticks = [(k*period, 1, None) for k in range(math.floor(end/period+1e-9)+1)]
    ticks += [(r['time_s'], 0, r) for r in scans[1:]]
    ticks.sort(key=lambda x:(round(x[0],12),x[1]))
    t0 = perf_counter()
    desired = make(scans[0], t0)
    initial = Publication(desired, W, t0)
    worker = LatestWorker(solve,initial)
    queries = []
    try:
        for t, control, r in ticks:
            deadline = t0+t
            sleep(max(0.,deadline-perf_counter()))
            if not control:
                desired = make(r,deadline)
                worker.submit(desired)
                continue
            pub, backlog = worker.latest()
            now = perf_counter()
            status = query_status(pub, desired, now, args.timeout)
            value = None
            if status=='available':
                point = obs.model_query(p,np.asarray(desired.state))
                value = obs.checked_query(g, pub.field, point)
            queries.append(dict(scheduled=t, actual_s=now-t0, jitter_s=now-deadline,
                                desired=desired.tag, field=pub.snapshot.tag, status=status,
                                field_age_s=now-pub.origin, verified_observation_age_s=now-pub.snapshot.observed,
                                backlog=backlog, value=value))
    finally:
        worker.close()
    jobs = worker.jobs
    for j in jobs:
        if j['status']=='published':
            j['late'] = j['latency_s']>args.timeout
    assert worker.current.snapshot.tag==scans[-1]['tag']
    # Check each publication against its own native reference, even if stale by publication.
    audits = []
    for pub in [initial]+worker.results:
        s = pub.snapshot
        r = next(r for r in scans if r['tag']==s.tag)
        ell, _, J, low, _ = acc.snapshot(folder,r)
        point = obs.model_query(p,np.asarray(s.state))
        audit = acc.reuse.evaluate(pub.field,ell,J,low,c.op,c,g,point)
        assert audit['passed']
        audits.append(dict(tag=s.tag, W=digest_array(pub.field), audit=audit))
    by_tag = {r['tag']:r for r in scans}
    refs = {}
    for q in queries:
        if q['status']!='available':
            assert q['value'] is None
            continue
        r = by_tag[q['desired']]
        assert r['key']==by_tag[q['field']]['key']
        if r['key'] not in refs:
            refs[r['key']] = acc.snapshot(folder,r)[2]
        point = obs.model_query(p,np.array(r['state']))
        j = obs.checked_query(g,refs[r['key']],point)
        assert abs(q['value']-j)<=obs.SETTINGS['max_abs'] and (q['value']<0)==(j<0)
        q['reference'] = j
    summary = dict(case=name, t0=t0, check_warmup_s=prep_seconds, original_startup_s=startup, conversion=init,
                   observation='frozen inputs; bootstrap before t0; queries use latest sampled state',
                   queries=queries, jobs=jobs, audits=audits, passed=True,
                   published=len(worker.results), superseded=sum(j['status']=='superseded' for j in jobs),
                   available=sum(q['status']=='available' for q in queries),
                   late=sum(j.get('late',False) for j in jobs),
                   max_backlog=max(j['backlog'] for j in jobs))
    print(name, summary['available'], '/', len(queries), 'available;', summary['late'],
          'late;', summary['superseded'],'superseded', flush=True)
    write_json(args.out/(name+'.json'), summary)


if __name__=='__main__':
    ap = acc.parser()
    ap.add_argument('--cold-thread',action='store_true',
                    help='Original check, with no explicit read-only JIT warmup')
    ap.add_argument('--control-period',type=float,default=.05)
    ap.add_argument('--timeout',type=float,default=.1)
    ap.add_argument('--tail',type=float,default=.2)
    args = ap.parse_args()
    if not __debug__ or not all(0 < x < math.inf for x in
                                (args.control_period,args.timeout,args.tail)):
        raise ValueError('requires assertions and positive finite durations')
    args.out.mkdir(parents=True,exist_ok=False)
    gpu = acc.CudaJacobi(args.library)
    write_json(args.out/'protocol.json', dict(**acc.provenance(args), source=acc.sha(__file__),
               worker_source=acc.sha(a12_worker.__file__),cold_thread=args.cold_thread,
               control_s=args.control_period, timeout_s=args.timeout, tail_s=args.tail,
               scan_s=.1, policy='one running and one latest pending; drain after timed queries'))
    for case in args.cases:
        replay(args,case,gpu)
