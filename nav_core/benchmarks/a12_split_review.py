"""Cross-check archived Split fields against the independent M0 replay and its probes."""
from argparse import ArgumentParser
from collections import Counter
from copy import deepcopy
from pathlib import Path

import numpy as np
from benchmarks import a12_methods_audit as audit
from benchmarks.a12_native import coefficients, read, obs
from benchmarks.a12_seed_study import samples
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.initializer_certificate import _proposal_up


def ordering(op, seed, ell, ref):
    """Use analytic bounds on J_h. M0 only supplies the histogram."""
    assert np.all(seed <= ell) and op.center_weight_min > 0
    # Search with ordinary arithmetic, then check the selected upper bound outward.
    i = int(np.argmin(seed))
    j = int(np.argmax(seed - op.step_numpy(ell, ell)))
    assert 0 < np.unravel_index(j, ell.shape)[0] < ell.shape[0]-1
    assert 0 < np.unravel_index(j, ell.shape)[1] < ell.shape[1]-1
    bound = min(ell.flat[j], _proposal_up(ell.ravel(), j, op.shape, op.cx, op.cy, op.bt, op.bv))
    floor = float(ell.min())
    def witness(k, limit):
        return dict(index=list(map(int, np.unravel_index(k, ell.shape))),
                    seed=float(seed.flat[k]), bound=float(limit))
    d = (seed-ref)[1:-1, 1:-1]
    return dict(n=d.size, below=int((d < -1e-8).sum()), above=int((d > 1e-8).sum()),
                below_floor=int((seed < floor).sum()), low=witness(i, floor), high=witness(j, bound))


def check_case(name, run, resident, meta_hash, probe_hash):
    rows = read(resident/(name+'_audit.json'))['split50']
    timing = read(resident/(name+'_timing.json'))['per_event']
    by_tag = {r['tag']: r for r in rows}
    result = {}
    for key, meta, grid, c, profile, raw, ell, ref in samples(run, name):
        assert sha(run/'replay'/(key+'.json')) == meta_hash[key+'.json']
        assert meta['coeff'] == {k:digest_array(v) for k,v in coefficients(c).items()}
        tag = meta['events'][0]['source']
        r = by_tag[tag]
        assert all(by_tag[e['tag']]['W'] == r['W'] and by_tag[e['tag']]['key'] == e['key']
                   for e in meta['events'])
        file = resident/f'{name}_{tag}_split.npz'
        assert sha(file) == r['arrays_sha256']
        with np.load(file) as data:
            start, field = data['B'], data['W']
        assert digest_array(field) == r['W'] and digest_array(start) == r['B']
        assert c.check(start, ell)['certified']
        cert = c.check(field, ell)
        assert cert['certified'] and cert['negative_residual'] <= 1e-11
        check = audit.residual(c.op, field, ell, ref)
        assert check['max_abs'] <= 1e-8 and check['full'] <= 1e-10
        assert all(check[k] == 0 for k in ('cap','boundary','miss','extra','miss_closed','extra_closed'))
        seed = audit.clamp(raw, ell)
        assert digest_array(seed) == meta['seed']
        bounds = ordering(c.op, seed, ell, ref)
        probes = run/'check_replay'/(key+'_probes.json')
        assert sha(probes) == probe_hash[probes.name]
        cfg = deepcopy(obs.load()['study'])
        cfg['safety']['unknown'] = 'free'
        kind, kw = obs.options(cfg, profile.name, 'M4')
        _, _, table = obs.worker_inputs(profile.name, profile.sensor.range)
        gate = obs.make_filter(profile, kind, table, **kw)
        counts, changed = Counter(), Counter()
        try:
            for p in read(probes):
                test = audit.motion.decision(gate, grid, field, np.array(p['state']), np.array(p['nominal']))
                counts[p['group']] += 1
                baseline = p['decisions']['M0']
                if any(test[k] != baseline[k] for k in ('failed','command')):
                    changed[p['group']] += 1
        finally:
            gate.close()
        stats = r['stats']
        item = dict(ordering=bounds, action=r['action'], field=r['W'], check=check, certificate=cert,
                    probes=dict(counts), changed=dict(changed))
        if r['action'] == 'inherit':
            assert 'up' not in stats and stats['repaired']['certified']
            item.update(sweeps={k:stats.get(k, {}).get('sweeps',0) for k in ('nearest','repair','down')},
                        candidate=stats['candidate'], seconds=timing[tag])
        result[key] = item
    return result


def main(run, resident, out):
    if not __debug__ or out.exists():
        raise ValueError('Enable assertions and choose a new output path')
    acceptance = read(resident/'acceptance.json')
    assert acceptance['passed']
    assert all(sha(resident/f) == h for f,h in acceptance['hashes'].items())
    inputs = [Path(__file__), resident/'acceptance.json', run/'replay/complete.json',
              run/'check_replay/manifest.json', Path(audit.__file__)]
    rows = {}
    for name in obs.SELECTED:
        rows.update(check_case(name, run, resident, read(inputs[2])['hashes'], read(inputs[3])['hashes']))
    assert len(rows) == 15 and sum(v['action']=='inherit' for v in rows.values()) == 11
    assert sum((Counter(v['probes']) for v in rows.values()),Counter()) == dict(event=24,stress=960)
    write_json(out, dict(inputs={str(f):sha(f) for f in inputs}, rows=rows))


if __name__ == '__main__':
    parser = ArgumentParser()
    for option in ['run','resident','out']:
        parser.add_argument('--'+option, type=Path, required=True)
    main(**vars(parser.parse_args()))
