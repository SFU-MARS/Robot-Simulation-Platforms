from threading import Event
from time import perf_counter

import numpy as np
import pytest

from benchmarks.a12_async import LatestWorker, Snapshot, Publication, immutable, query_status


def snap(i):
    return Snapshot(str(i),i,i,str(i),(),immutable(np.ones((2,2))*i),perf_counter())


def test_bounded_latest_and_immutable_versions():
    started, release = Event(), Event()
    def solve(old, new):
        started.set()
        assert release.wait(5)
        return old.field+1, {}
    a = np.zeros((2,2))
    seed = Publication(snap(0),immutable(a),perf_counter())
    a[:] = 5
    assert not seed.field.any()
    with pytest.raises(ValueError):
        seed.field.setflags(write=True)
    worker = LatestWorker(solve,seed)
    try:
        worker.submit(snap(1))
        assert started.wait(5)
        for i in (2,3,4):
            worker.submit(snap(i))
        current, backlog = worker.latest()
        assert current is seed and backlog == 2
        assert query_status(current,snap(4),perf_counter(),.1)=='different_problem'
    finally:
        release.set()
        worker.close()
    assert [s.snapshot.tag for s in worker.results]==['1','4']
    assert [j['status'] for j in worker.jobs]==['published','superseded','superseded','published']
    assert worker.jobs[-1]['seed']=='1'
    now = worker.current.snapshot.observed
    assert query_status(worker.current,worker.current.snapshot,now,.1)=='available'
    assert query_status(worker.current,worker.current.snapshot,now+.2,.1)=='expired'
    with pytest.raises(RuntimeError):
        worker.submit(snap(5))


def test_failed_solver_never_publishes():
    def fail(old, new):
        raise ValueError('uncertified')
    worker = LatestWorker(fail,Publication(snap(0),immutable(np.zeros(2)),perf_counter()))
    worker.submit(snap(1))
    with pytest.raises(RuntimeError, match='failed'):
        worker.close()
    assert not worker.results
    assert worker.current.snapshot.tag=='0'
