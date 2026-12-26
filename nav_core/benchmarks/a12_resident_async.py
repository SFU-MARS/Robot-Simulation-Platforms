"""Timed fixed-scan comparison with one resident session per bounded worker."""
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks import a12_acceleration as acc
from benchmarks.a12_async import LatestWorker, Publication, Snapshot, immutable, query_status
from benchmarks.a12_resident import METHODS, Resident, inputs
from benchmarks.a_theory_validation import sha, write_json, digest_array


def replay(args, name, dataset, method):
    events, g, c, profile, data = dataset
    scans = [r for r in events if r['action']=='scan']
    first = scans[0]
    planes = {k:immutable(v[0]) for k,v in data.items()}
    assert all(abs(r['time_s']-.1*i)<1e-9 for i,r in enumerate(scans))

    def snapshot(r, when):
        return Snapshot(r['tag'], r['map_version'], r['ell_version'], r['key'],
                        tuple(r['state']), planes[r['key']], when)

    def solve(prev, snap):
        if snap.key == prev.snapshot.key:
            return prev.field, dict(action='reuse')
        _, W, stats = session.update(snap.plane)
        return W, stats

    queries = []
    with Resident(args.library, c, data[first['key']][2], **METHODS[method]) as session:
        _, W, init = session.update(planes[first['key']])
        W = immutable(W)
        t0 = perf_counter()
        desired = snapshot(first, t0)
        initial = Publication(desired, W, t0)
        worker = LatestWorker(solve, initial)
        try:
            # Simultaneous scan and query ticks always submit the scan first.
            for i in range(2*(len(scans)-1)+5):
                deadline = t0+.05*i
                sleep(max(0., deadline-perf_counter()))
                if i and i%2 == 0 and i//2 < len(scans):
                    desired = snapshot(scans[i//2], deadline)
                    worker.submit(desired)
                pub, backlog = worker.latest()
                now = perf_counter()
                status = query_status(pub, desired, now, .1)
                value = None
                if status == 'available':
                    point = acc.obs.model_query(profile, np.array(desired.state))
                    value = acc.obs.checked_query(g, pub.field, point)
                queries.append(dict(tick=i, jitter_s=now-deadline, backlog=backlog,
                                    desired=desired.tag, field=pub.snapshot.tag, status=status,
                                    value=value, verified_age_s=now-pub.snapshot.observed,
                                    field_age_s=now-pub.origin))
        finally:
            worker.close()
    assert worker.current.snapshot.tag == scans[-1]['tag']
    audits = []
    for pub in [initial]+worker.results:
        snap = pub.snapshot
        _, ell, _, J, low = data[snap.key]
        point = acc.obs.model_query(profile, np.array(snap.state))
        audit = acc.reuse.evaluate(pub.field, ell, J, low, c.op, c, g, point)
        assert audit['passed'] and audit['certificate']['negative_residual'] <= 1e-11
        audits.append(dict(tag=snap.tag, W=digest_array(pub.field), audit=audit))
    by_tag = {r['tag']:r for r in scans}
    for q in queries:
        if q['status'] != 'available':
            assert q['value'] is None
            continue
        r = by_tag[q['desired']]
        assert r['key'] == by_tag[q['field']]['key'] and q['verified_age_s'] <= .1
        point = acc.obs.model_query(profile, np.array(r['state']))
        ref = acc.obs.checked_query(g, data[r['key']][3], point)
        assert abs(q['value']-ref) <= acc.obs.SETTINGS['max_abs'] and (q['value']<0)==(ref<0)
    published = [j for j in worker.jobs if j['status']=='published']
    assert max(j['backlog'] for j in worker.jobs) <= 2
    return dict(case=name, method=method, t0=t0, init=init, audits=audits, jobs=worker.jobs,
                queries=queries, published=len(published), late=sum(j['latency_s']>.1 for j in published),
                superseded=len(worker.jobs)-len(published),
                available=sum(q['status']=='available' for q in queries),
                max_jitter_s=max(q['jitter_s'] for q in queries))


def main():
    ap = acc.parser()
    ap.add_argument('--repeats', type=int, default=3)
    args = ap.parse_args()
    if not __debug__ or args.repeats < 1 or args.fraction != .1:
        raise ValueError('use assertions and the specified method settings')
    args.out.mkdir(parents=True, exist_ok=False)
    methods = ['compact50', 'split50']
    protocol = acc.provenance(args)
    protocol.pop('fraction')
    for f in [Path(__file__), Path('benchmarks/a12_async.py'), Path('benchmarks/a12_resident.py'),
              Path('../fast-brt/fast_brt/a12_resident.py'), Path('../fast-brt/fast_brt/a12_resident.cu')]:
        protocol['inputs'][str(f)] = sha(f)
    protocol.update(methods={m:METHODS[m] for m in methods}, repeats=args.repeats,
                    control_s=.05, timeout_s=.1, scan_s=.1, tail_s=.2, frozen=True)
    write_json(args.out/'protocol.json', protocol)
    for name in args.cases:
        dataset = inputs(args, name)
        for i in range(args.repeats):
            for method in (methods if i%2==0 else methods[::-1]):
                result = replay(args, name, dataset, method)
                write_json(args.out/f'{name}_{method}_{i}.json', result)
                print(name, method, i, result['available'], '/', len(result['queries']),
                      'late', result['late'], flush=True)
    assert all(sha(f)==v for f,v in protocol['inputs'].items())
    write_json(args.out/'acceptance.json', dict(audited=True, hashes={f.name:sha(f) for f in args.out.iterdir()}))


if __name__ == '__main__':
    main()

