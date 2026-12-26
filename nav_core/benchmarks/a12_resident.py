"""Paired A1.2 GPU-resident validation and timing. All studies are opt-in."""
from contextlib import ExitStack
from pathlib import Path
from time import perf_counter
from statistics import median

import numpy as np

from benchmarks import a12_acceleration as acc
from benchmarks.a12_native import read
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.a12_resident import Resident

METHODS = {
    'gather10': dict(schedule='gather'),
    'compact10': dict(),
    'compact50': dict(fraction=.5),
    'split50': dict(fraction=.5, split=True),
}


def compare_check(c, w, ell, gpu):
    check = c.check(w, ell)
    assert all(check[k] == gpu[k] for k in check), (check, gpu)
    assert np.max(abs(c.op.step_numpy(w, ell)-w)) == gpu['residual_F']


def inputs(args, name):
    meta, g, c, profile = acc.load_case(args.native, name)
    events = meta['events']
    data = {}
    for r in events:
        if r['key'] not in data:
            ell, w, j, low, _ = acc.snapshot(args.native/name, r)
            plane = ell[:, :, 0, 0].copy()
            acc.bitwise(ell, np.broadcast_to(plane[:, :, None, None], ell.shape))
            data[r['key']] = (plane, ell, w, j, low)
    return events, g, c, profile, data


def validate(args, name, dataset):
    events, g, c, p, data = dataset
    accepted = read(args.paired/'acceptance.json')
    path = args.paired/(name+'.json')
    assert accepted['passed'] and sha(path) == accepted['hashes'][name]
    prior = read(path)['events']
    assert len(prior) == len(events)+1
    result = {}
    for method, config in METHODS.items():
        logs = []
        previous = None
        with Resident(args.library, c, data[events[0]['key']][2], **config) as gpu:
            for i, r in enumerate(events+[events[0]]):
                deletion = i == len(events)
                tag = 'deletion' if deletion else r['tag']
                key = r['key']
                plane, ell, seed, J, low = data[key]
                base = prior[i]
                assert base['tag'] == tag and base['key'] == key
                row = dict(tag=tag, key=key, action=base['action'])
                if previous == key:
                    assert base['action'] == 'reuse'
                else:
                    initial = seed if previous is None else W
                    row['seed'] = digest_array(initial)
                    B, W, stats = gpu.update(plane, record=True)
                    assert stats['action'] == base['action']
                    clipped = acc.warm.clamp(initial, ell)
                    compare_check(c, clipped, ell, stats['initial'])
                    if deletion:
                        assert stats['initial']['increase'] and stats['up']['sweeps'] > 0
                    if base['action'] == 'inherit':
                        assert np.all(ell <= data[previous][1]) and 'up' not in stats
                        acc.bitwise(clipped, B)
                    compare_check(c, B, ell, stats['B'])
                    compare_check(c, W, ell, stats['final'])
                    assert np.max(low-B) <= 1e-12
                    if not config.get('split'):
                        f = args.paired/(name+'_'+tag+'.npz')
                        assert sha(f) == base['arrays_sha256']
                        with np.load(f) as saved:
                            acc.bitwise(saved['B'], B)
                            acc.bitwise(saved['W'], W)
                        for k in ('up', 'down'):
                            old = base['frontier'][k]
                            assert stats.get(k, {}).get('sweeps', 0) == old['sweeps']
                            if old['sweeps']:
                                hist = old['sweeps_evaluated_changed_sparse']
                                actual = stats[k]['history']
                                assert [v[1] for v in hist] == [v[1] for v in actual]
                                if method != 'compact50':
                                    assert actual == hist
                    else:
                        f = args.out/(name+'_'+tag+'_split.npz')
                        with f.open('xb') as stream:
                            np.savez(stream, B=B, W=W)
                        row['arrays_sha256'] = sha(f)
                    row.update(B=digest_array(B), stats=stats)
                point = acc.obs.model_query(p, np.asarray((events[-1] if deletion else r)['state']))
                audit = acc.reuse.evaluate(W, ell, J, low, c.op, c, g, point)
                assert audit['passed'] and audit['certificate']['positive_residual'] == 0
                assert audit['certificate']['negative_residual'] <= 1e-11
                row.update(W=digest_array(W), audit=audit,
                           decimal_samples=acc.decimal_audit(W, ell, c.op, seed=31225+i))
                if not config.get('split'):
                    assert row['W'] == base['W']
                logs.append(row)
                previous = key
        result[method] = logs
        print(name, method, len(logs), 'validated', flush=True)
    return result


def measure(args, dataset, accepted):
    # Preload frozen inputs, warm up all methods and rotate order by event and round.
    # Each session follows its own preceding field, with no evaluator input.
    events, g, c, p, data = dataset
    seed = data[events[0]['key']][2]
    gpu = acc.CudaJacobi(args.baseline)
    names = ['previous'] + list(METHODS)
    rows = []
    for rep in range(args.repeats):
        with ExitStack() as stack:
            sessions = {k:stack.enter_context(Resident(args.library, c, seed, **config))
                        for k, config in METHODS.items()}
            old = None
            prev = seed
            for i, r in enumerate(events):
                if accepted['gather10'][i]['action'] == 'reuse':
                    continue
                plane, ell, *_ = data[r['key']]
                start = (rep+i) % len(names)
                order = names[start:]+names[:start]
                for method in order:
                    tick = perf_counter()
                    if method == 'previous':
                        _, W, stats = acc.update(gpu, c, prev, old, ell, .1)
                        prev = W
                    else:
                        _, W, stats = sessions[method].update(plane)
                    elapsed = perf_counter()-tick
                    check = accepted['gather10' if method == 'previous' else method][i]
                    assert digest_array(W) == check['W']
                    if old is not None:
                        rows.append(dict(rep=rep, method=method, tag=r['tag'], seconds=elapsed,
                                         stats=stats, W=check['W']))
                old = ell
    per_event = {}
    for tag in sorted({r['tag'] for r in rows}):
        per_event[tag] = {m:median(r['seconds'] for r in rows if r['tag']==tag and r['method']==m)
                          for m in names}
    return dict(runs=rows, per_event=per_event,
                median_s={m:median(r[m] for r in per_event.values()) for m in names})


def main():
    ap = acc.parser()
    ap.add_argument('--paired', required=True, type=Path)
    ap.add_argument('--baseline', required=True, type=Path)
    ap.add_argument('--repeats', type=int, default=3)
    args = ap.parse_args()
    if not __debug__ or args.repeats < 1 or args.fraction != .1:
        raise ValueError('enable assertions, use a positive repeat count and default baseline')
    args.out.mkdir(parents=True, exist_ok=False)
    protocol = acc.provenance(args)
    for f in [Path(__file__), Path('../fast-brt/fast_brt/a12_resident.py'),
              Path('../fast-brt/fast_brt/a12_resident.cu'), args.paired/'acceptance.json', args.baseline]:
        protocol['inputs'][str(f)] = sha(f)
    protocol.update(methods=METHODS, repeats=args.repeats, baseline='previous CUDA with CPU checks',
                    timing='per-event median then case median, initialization and evaluator excluded')
    write_json(args.out/'protocol.json', protocol)
    summary = {}
    for name in args.cases:
        dataset = inputs(args, name)
        accepted = validate(args, name, dataset)
        write_json(args.out/(name+'_audit.json'), accepted)
        timing = measure(args, dataset, accepted)
        write_json(args.out/(name+'_timing.json'), timing)
        summary[name] = timing['median_s']
        print(name, summary[name], flush=True)
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    write_json(args.out/'acceptance.json', dict(passed=True, median_s=summary,
               hashes={p.name:sha(p) for p in args.out.iterdir()}))


if __name__ == '__main__':
    main()

