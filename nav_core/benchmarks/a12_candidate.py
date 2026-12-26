"""Diagnostics only. Never publish the ordinary candidate or feed a reference to a solve."""
from math import frexp, ldexp, isfinite
from pathlib import Path

import numpy as np

from benchmarks import a12_acceleration as acc
from benchmarks.a12_native import read
from benchmarks.a12_resident import compare_check
from benchmarks.a_theory_validation import sha, digest_array, write_json
from fast_brt.a12_resident import Resident


def descent_allowance(lower, upper, sweeps):
    """Bound max(J_h-X,0) from a certified start. See 03 section 4.4.
    M is an exact power of two bounding every iterate (capped, descending).
    """
    if not (isfinite(lower) and isfinite(upper) and lower <= upper and
            type(sweeps) is int and 0 <= sweeps <= 30000):
        raise ValueError('invalid range or sweep count')
    mantissa, power = frexp(max(1., abs(lower), abs(upper)))
    power -= int(mantissa == .5)
    if power > 1020:
        raise ValueError('insufficient arithmetic headroom')
    return ldexp(24*sweeps, power-53)


class Trace(Resident):
    def _advance(self, mode, record):
        stats = super()._advance(mode, record)
        if mode == 3:
            self.candidate = self._read()
        if mode == 0:
            self.raised = self._read()
        return stats


def run(args, name):
    meta, _, c, _ = acc.load_case(args.native, name)
    events = meta['events']
    folder = args.native/name
    plane0, seed, *_ = acc.snapshot(folder, events[0])
    with np.load(folder/'e00_input.npz') as z:
        raw = z['raw']
    assert digest_array(raw) == events[0]['raw_sha']
    capped = acc.warm.clamp(raw, plane0)
    legacy = acc.obs.UpwardInitializer(capped, plane0, c.op).check()
    boot = dict(raw_above_cap=int(np.count_nonzero(raw > plane0)),
                clipped_min=float(capped.min()), anchor=c.lower, clipped_legacy=legacy,
                clipped_shifted=c.check(capped, plane0) if capped.min() >= c.lower else None,
                native_seed_shifted=c.check(seed, plane0))
    print(name, boot, flush=True)
    rows = []
    with Trace(args.library, c, seed, fraction=.5, split=True) as gpu:
        prior = None
        for event in events:
            if event['key'] == prior:
                continue
            ell, _, ref, _, _ = acc.snapshot(folder, event)
            b, w, s = gpu.update(ell[:, :, 0, 0], record=True)
            prior = event['key']
            path = args.paired/(name+'_'+event['tag']+'_split.npz')
            assert sha(path) == read(args.paired/'acceptance.json')['hashes'][path.name]
            with np.load(path) as z:
                acc.bitwise(b, z['B'])
                acc.bitwise(w, z['W'])
            if s['action']=='conversion':
                boot['conversion'] = s.get('up', {}).get('sweeps', 0)
                continue
            assert s['action']=='inherit'
            x = gpu.candidate
            r = gpu.raised if 'repair' in s else x
            compare_check(c, x, ell, s['candidate'])
            compare_check(c, r, ell, s['repaired'])
            assert np.all(x <= r) and np.all(r <= b) and s['repaired']['certified']
            n = s['nearest']['sweeps']
            bound = descent_allowance(c.lower, float(ell.max()), n)
            witness = float(np.nextafter(np.max(r-x), np.inf)) if np.any(r>x) else 0.
            row = dict(tag=event['tag'], X=digest_array(x), R=digest_array(r),
                       B=digest_array(b), W=digest_array(w), nearest=n,
                       repair=s.get('repair', {}).get('sweeps',0), strict_min=s['down']['sweeps'],
                       candidate=s['candidate'], repaired=s['repaired'], final=s['final'],
                       sweep_allowance=bound, witness_allowance=witness,
                       candidate_signs=int(np.count_nonzero((x<0)!=(ref<0))),
                       candidate_max_abs=float(np.max(abs(x-ref))))
            rows.append(row)
            print(name, row['tag'], n, row['repair'], row['strict_min'], bound, witness,
                  row['candidate_signs'], flush=True)
    return dict(boot=boot, additions=rows)


def main():
    ap = acc.parser()
    ap.add_argument('--paired', type=Path, required=True)
    args = ap.parse_args()
    if not __debug__ or args.fraction != .1:
        raise ValueError('use assertions and fixed Split 50% settings')
    args.out.mkdir(parents=True, exist_ok=False)
    protocol = read(args.paired/'protocol.json')
    acceptance = read(args.paired/'acceptance.json')
    assert acceptance['passed'] and sha(args.paired/'protocol.json') == acceptance['hashes']['protocol.json']
    assert all(sha(p)==h for p,h in protocol['inputs'].items())
    assert sha(args.library) in protocol['inputs'].values()
    data = {name:run(args,name) for name in args.cases}
    write_json(args.out/'diagnostics.json', dict(cases=data, source=sha(__file__),
               paired=sha(args.paired/'acceptance.json'), library=sha(args.library)))


if __name__=='__main__':
    main()

