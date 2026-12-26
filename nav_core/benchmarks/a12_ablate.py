"""Startup ablation and paired CUDA successor test on native A1.2 inputs."""
import ctypes as ct
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np

from benchmarks import a12_acceleration as acc, a12_open_loop as ol, a12_resident as res
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.a12_resident import Resident


def successor(library):
    fn = ct.CDLL(str(library.resolve())).probe
    fn.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_int]
    fn.restype = ct.c_char_p
    powers = np.ldexp(np.ones(2098), np.arange(-1074,1024))
    positive = np.r_[0., powers, np.nextafter(powers,0.), np.nextafter(powers,np.inf),
                     np.finfo(float).max, np.inf]
    rng = np.random.default_rng(429)
    random = rng.bit_generator.random_raw(1000000).view('f8')
    x = np.r_[positive,-positive,random[np.isfinite(random)]]
    y = np.empty_like(x)
    error = fn(x.ctypes.data,y.ctypes.data,x.size)
    if error:
        raise RuntimeError(error.decode())
    with np.errstate(over='ignore'):
        acc.bitwise(np.nextafter(x,np.inf),y)
    return x.size


def audit(w, item, event, g, c, p):
    _, ell, _, j, low = item
    point = acc.obs.model_query(p,np.array(event['state']))
    checks = acc.reuse.evaluate(w,ell,j,low,c.op,c,g,point)
    assert checks['passed'] and checks['certificate']['negative_residual']<=1e-11
    return checks


def startup(args, name, dataset):
    events,g,c,p,data = dataset
    e = events[0]
    plane,ell,_,_,_ = data[e['key']]
    with np.load(args.native/name/'e00_input.npz') as z:
        raw = z['raw']
    assert digest_array(raw)==e['raw_sha']
    methods = ['union','ell_matched','ell_direct']
    rows, checks = [], {}
    for i in range(args.repeats+1):
        for key in methods[i%3:]+methods[:i%3]:
            tick = perf_counter()
            if key=='ell_direct':
                seed, legacy = ell, {}
            else:
                seed, legacy = ol.legacy_seed(args.library,c,raw if key=='union' else ell,ell)
            with Resident(args.library,c,seed,fraction=.5,split=True) as gpu:
                _, w, stats = gpu.update(plane)
            elapsed = perf_counter()-tick
            digest = digest_array(w)
            if i==0:
                checks[key] = dict(W=digest, audit=audit(w,data[e['key']],e,g,c,p))
            else:
                assert digest==checks[key]['W']
                rows.append(dict(method=key,rep=i,seconds=elapsed,legacy=legacy,
                                 shifted_max=stats.get('up',{}).get('sweeps',0),
                                 shifted_min=stats['down']['sweeps']))
    return dict(records=rows, validation=checks, median_s={
        k:median(r['seconds'] for r in rows if r['method']==k) for k in methods})


def pair(args, name, dataset):
    events,g,c,p,data = dataset
    keys = ['original','successor']
    rows = []
    gold = {}
    for i in range(args.repeats+1):
        for method in (keys if i%2==0 else keys[::-1]):
            lib = args.library if method=='original' else args.variant
            seed = data[events[0]['key']][2]
            prior = None
            with Resident(lib,c,seed,fraction=.5,split=True) as gpu:
                for j,e in enumerate(events+[events[0]]):
                    if e['key']==prior:
                        continue
                    deletion = j==len(events)
                    if i and deletion:
                        continue
                    prior = e['key']
                    tick = perf_counter()
                    b,w,s = gpu.update(data[prior][0], record=i==0)
                    elapsed = perf_counter()-tick
                    tag = 'deletion' if deletion else e['tag']
                    digest = digest_array(w)
                    if not i:
                        result = (digest_array(b),digest,{k:v['history'] for k,v in s.items()
                                                        if isinstance(v,dict) and 'history' in v})
                        if method=='original':
                            gold[tag] = result
                            audit(w,data[prior],events[-1] if deletion else e,g,c,p)
                        else:
                            assert gold[tag]==result
                            res.compare_check(c,w,data[prior][1],s['final'])
                    else:
                        assert digest==gold[tag][1]
                        if j:
                            rows.append(dict(rep=i,method=method,tag=tag,seconds=elapsed,
                                             repair=s.get('repair',{}).get('seconds',0.),
                                             nearest=s.get('nearest',{}).get('seconds',0.)))
    tags = sorted(set(r['tag'] for r in rows))
    summary = {k:{m:median(median(r[k] for r in rows if r['method']==m and r['tag']==t)
                          for t in tags) for m in keys} for k in ('seconds','repair','nearest')}
    return dict(records=rows, median=summary, matched={k:v[:2] for k,v in gold.items()})


def main():
    ap = acc.parser()
    ap.add_argument('--variant',type=Path,required=True)
    ap.add_argument('--repeats',type=int,default=3)
    args = ap.parse_args()
    if not __debug__ or args.repeats<1 or args.fraction!=.1:
        raise ValueError('use default fraction, positive repeats and assertions')
    args.out.mkdir(parents=True,exist_ok=False)
    protocol = acc.provenance(args)
    protocol.update(probe_values=successor(args.variant), repeats=args.repeats, split_fraction=.5,
                    startup='from arrays, no sensing, geometry or primitive placement')
    for f in [Path(__file__),args.variant,Path(ol.__file__),Path(res.__file__),
              Path('../fast-brt/benchmarks/a12_successor.py'),Path('../fast-brt/fast_brt/a12_resident.cu'),
              Path('../fast-brt/fast_brt/a12_resident.py')]:
        protocol['inputs'][str(f)] = sha(f)
    write_json(args.out/'protocol.json',protocol)
    for name in args.cases:
        d = res.inputs(args,name)
        init = startup(args,name,d)
        print(name,init['median_s'],flush=True)
        both = pair(args,name,d)
        print(name,both['median'],flush=True)
        write_json(args.out/(name+'.json'),dict(startup=init,paired=both))
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    write_json(args.out/'acceptance.json',dict(passed=True,hashes={f.name:sha(f) for f in args.out.iterdir()}))


if __name__=='__main__':
    main()

