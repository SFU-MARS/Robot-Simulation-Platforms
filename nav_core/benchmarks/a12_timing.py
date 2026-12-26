"""Matched timings. CPU shift probe and CPU/CUDA paired min with identical B."""
from time import perf_counter
from pathlib import Path
import numpy as np
from benchmarks import a12_acceleration as acc
from benchmarks.a_theory_validation import sha, write_json
from fast_brt.a12_shifted import dense_shifted
from fast_brt.certificate_reuse import _dense


def probe(c, B, ell):
    op = c.op
    changed = np.empty(B.size, np.int64)
    dst = B.copy().ravel()
    base = (B.ravel(), dst, ell.ravel(), op.shape, op.cx, op.cy, op.bt, op.bv,
            c.center_upper, c.lower)
    original = (_dense, base+(False, changed, B.size))
    shifted = (dense_shifted, base+(changed, B.size, np.empty(B.size)))
    times = [[],[]]
    for r in range(-2,10):
        for i in ([0,1] if r%2==0 else [1,0]):
            fn, params = (original,shifted)[i]
            start = perf_counter()
            result = fn(*params)
            elapsed = perf_counter()-start
            if r==-2 and not i:
                expected = dst.copy(), result, changed[:result[1]].copy()
            else:
                acc.bitwise(dst,expected[0])
                assert result==expected[1]
                np.testing.assert_array_equal(changed[:result[1]],expected[2])
            if r>=0:
                times[i].append(elapsed)
    return dict(original_s=times[0],shifted_s=times[1],median_s=np.median(times,axis=1).tolist())


def benchmark(args, name, gpu):
    meta, g, c, p = acc.load_case(args.native,name)
    record = args.paired/(name+'.json')
    assert sha(record)==acc.native.read(args.paired/'acceptance.json')['hashes'][name]
    trace = acc.native.read(record)['events']
    target = next(e for e in trace if e['action']=='inherit')
    path = args.paired/(name+'_'+target['tag']+'.npz')
    assert sha(path)==target['arrays_sha256']
    with np.load(path) as z:
        B, W = z['B'], z['W']
    event = next(r for r in meta['events'] if r['tag']==target['tag'])
    ell, _, J, low, _ = acc.snapshot(args.native/name,event)
    dense = probe(c,B,ell)
    print(name, 'dense probe',dense['median_s'],flush=True)
    # Fixed prefixes are for cost attribution only and never published.
    budget = args.budget
    def run(method, limit):
        if method=='cpu_sparse':
            return c.solve(B,ell,budget=limit)
        return gpu.solve(c,B,ell,budget=limit,
                         dense_fraction=0. if method=='gpu_dense' else args.fraction)
    methods = ['cpu_sparse','gpu_dense','gpu_frontier']
    warmup = {}
    for method in methods:
        _, stats = run(method,8)
        warmup[method] = stats['seconds']
    times = {method:[] for method in methods}
    for r in range(args.repeats):
        for method in methods[r%3:]+methods[:r%3]:
            field, stats = run(method,budget)
            if r==0 and method==methods[0]:
                expected = field
            acc.bitwise(field,expected)
            assert stats['sweeps']==min(budget,target['dense']['down']['sweeps'])
            if stats['converged']:
                acc.bitwise(field,W)
            if budget==30000:
                assert stats['converged']
            times[method].append(stats)
    median = {k:float(np.median([s['seconds'] for s in rows])) for k,rows in times.items()}
    print(name, 'paired min seconds',median,flush=True)
    write_json(args.out/(name+'.json'), dict(tag=target['tag'],input_sha256=sha(path),
               dense_probe=dense, warmup_s=warmup, methods=times, median_s=median,
               bitwise=True, converged=stats['converged']))


if __name__=='__main__':
    ap = acc.parser()
    ap.add_argument('--paired',type=Path,required=True)
    ap.add_argument('--budget',type=int,default=30000)
    ap.add_argument('--repeats',type=int,default=3)
    args = ap.parse_args()
    if not __debug__ or args.repeats<1 or not 0<args.fraction<=1:
        raise ValueError('invalid timing settings')
    args.out.mkdir(parents=True,exist_ok=False)
    write_json(args.out/'protocol.json',dict(**acc.provenance(args), source=sha(__file__),
               paired=sha(args.paired/'acceptance.json'), budget=args.budget, repeats=args.repeats,
               shifted=sha('../fast-brt/fast_brt/a12_shifted.py')))
    gpu = acc.CudaJacobi(args.library)
    for name in args.cases:
        benchmark(args,name,gpu)
