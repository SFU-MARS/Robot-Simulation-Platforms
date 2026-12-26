"""P1/P2. Paired dense/frontier CUDA replay on accepted native observations.

Method fields never consume J or lower. CPU acceptance and GPU solve timings
are separate. The exact arithmetic controls compare binary64 bytes.
"""
import argparse
import os
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from benchmarks import a12_native as native, a12_observation as obs
from benchmarks import a12_certificate_reuse as reuse, a12_warm_update as warm
from benchmarks.a12_certificate_report import decimal_audit
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.a12_cuda import CudaJacobi


def load_case(root, name):
    folder = root/name
    accepted = native.read(root/'acceptance.json')
    protocol = native.read(root/'protocol.json')
    assert accepted['passed'] and accepted['protocol']==protocol['signature']
    assert obs.signature({k:v for k,v in protocol.items() if k!='signature'})==protocol['signature']
    assert all(sha(f)==s for f,s in protocol['source'].items())
    assert all(sha(root/f)==s for f,s in accepted['hashes'].items() if Path(f).parent.name==name)
    return native.inputs(folder)


def snapshot(folder, r):
    tag = r['source']
    path = folder/(tag+'_fields.npz')
    meta = native.read(path.with_suffix('.json'))
    assert meta['key']==r['key'] and meta['info']['passed'] and sha(path)==meta['arrays_sha256']
    with np.load(folder/(tag+'_input.npz')) as z:
        ell = z['ell']
    assert digest_array(ell)==r['ell_sha']
    with np.load(path) as z:
        return ell, z['W'], z['J'], z['lower'], meta['info']['method_seconds']


def update(gpu, c, seed, old, ell, fraction, *, legacy=False, force=False, record=False):
    start = perf_counter()
    if old is not None and not legacy and not force and np.all(ell<=old):
        B, check = c.inherit_additions(seed, old, ell)
        up = dict(sweeps=0, certificate=check, seconds=check['seconds'], evaluations=0)
        action = 'inherit'
    else:
        action = 'max'
        B, up = gpu.solve(c, warm.clamp(seed, ell), ell, phase='max', legacy=legacy,
                          dense_fraction=fraction, record=record)
        if not up['converged']:
            raise RuntimeError('max failed')
    W, down = gpu.solve(c, B, ell, legacy=legacy, dense_fraction=fraction, record=record)
    if not down['converged'] or down['residual_F']>obs.SETTINGS['residual']:
        raise RuntimeError('min failed')
    return B, W, dict(action=action, up=up, down=down, seconds=perf_counter()-start)


def bitwise(a, b):
    np.testing.assert_array_equal(a.view(np.uint64), b.view(np.uint64))


def replay(root, name, gpu, out, fraction):
    meta, g, c, p = load_case(root, name)
    events = meta['events']
    cache, rows = {}, []
    previous = previous_warm = old = None
    for i, r in enumerate(events+[events[0]]):
        deletion = i==len(events)
        tag = 'deletion' if deletion else r['tag']
        state = events[-1]['state'] if deletion else r['state']
        point = obs.model_query(p, np.asarray(state))
        ell, archived, J, low, startup = snapshot(root/name,r)
        row = dict(tag=tag, key=r['key'], synthetic_deletion=deletion)
        if r['key'] in cache and not deletion:
            W, Ww, Bw = cache[r['key']]
            row['action'] = 'reuse'
        else:
            if deletion:
                assert np.any(ell>old)
            if previous is None:
                row['inherited_startup_s'] = startup
                Ww = archived
                Bw = None
            else:
                for j, threshold in enumerate((0., fraction)):
                    b, w, stats = update(gpu,c,previous_warm,old,ell,threshold,legacy=True)
                    row['warm_frontier' if j else 'warm_dense'] = stats
                    if j:
                        bitwise(Bw,b)
                        bitwise(Ww,w)
                    else:
                        Bw, Ww = b, w
            if not deletion:
                cold, stats = gpu.solve(c,ell,ell,legacy=True)
                assert stats['converged']
                cold_audit = warm.evaluate(ell,cold,J,low,ell,c.op,g,point)
                assert cold_audit['passed']
                row.update(cold=stats,cold_audit=cold_audit)
            seed = archived if previous is None else previous
            for j, threshold in enumerate((0.,fraction)):
                b,w,stats = update(gpu,c,seed,old,ell,threshold,force=deletion,record=True)
                row['frontier' if j else 'dense'] = stats
                if j:
                    bitwise(B,b)
                    bitwise(W,w)
                    assert stats['down']['sweeps']==row['dense']['down']['sweeps']
                    assert stats['up']['sweeps']==row['dense']['up']['sweeps']
                else:
                    B,W = b,w
            assert np.max(low-B)<=1e-12
            row['action'] = 'conversion' if previous is None else stats['action']
            if deletion:
                assert stats['action']=='max' and stats['up']['sweeps']>0
            elif previous is not None:
                assert stats['action']=='inherit'
            row.update(seed=digest_array(seed), B=digest_array(B), full_frontier_equal=True)
            path = out/(name+'_'+tag+'.npz')
            with path.open('xb') as stream:
                np.savez(stream, B=B, W=W, warm_W=Ww, **({} if Bw is None else {'warm_B':Bw}))
            row['arrays_sha256'] = sha(path)
            cache[r['key']] = W,Ww,Bw
        audit_start = perf_counter()
        audit = reuse.evaluate(W,ell,J,low,c.op,c,g,point)
        assert audit['passed'] and audit['certificate']['positive_residual']==0
        assert audit['certificate']['negative_residual'] <= obs.SETTINGS['method_tolerance']
        row.update(audit=audit, decimal_samples=decimal_audit(W,ell,c.op,seed=31225+i))
        if Bw is not None:
            row['warm_audit'] = warm.evaluate(Bw,Ww,J,low,ell,c.op,g,point)
            assert row['warm_audit']['passed']
        else:
            bitwise(Ww,archived)
        row.update(W=digest_array(W), warm_W=digest_array(Ww), evaluator_s=perf_counter()-audit_start)
        previous, previous_warm, old = W,Ww,ell
        rows.append(row)
        print(name, tag, row['action'], 'PASS', audit['comparison']['max_abs'],
              [round(row[k]['seconds'],4) for k in ('dense','frontier') if k in row], flush=True)
    write_json(out/(name+'.json'), dict(case=name, events=rows, passed=True))
    return rows


def provenance(args):
    files = [Path(__file__), Path(args.library), Path('benchmarks/a12_warm_update.py'),
             Path('benchmarks/a12_certificate_reuse.py'), Path('benchmarks/a12_certificate_report.py'),
             Path('..')/'fast-brt/fast_brt/a12_cuda.py', Path('../fast-brt/fast_brt/a12_cuda.cu'),
             args.native/'acceptance.json']
    return dict(environment=native.environment(), affinity=sorted(os.sched_getaffinity(0)),
                gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version',
                                             '--format=csv,noheader'],text=True).strip(),
                inputs={str(f):sha(f) for f in files}, cases=args.cases,
                fraction=args.fraction, settings=obs.SETTINGS)


def parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--native', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--library', type=Path, required=True)
    ap.add_argument('--cases', nargs='+', choices=obs.SELECTED, default=obs.SELECTED)
    ap.add_argument('--fraction', type=float, default=.1)
    return ap


if __name__=='__main__':
    args = parser().parse_args()
    if not __debug__ or not 0 < args.fraction <= 1:
        raise ValueError('enable assertions and specify a positive frontier threshold')
    args.out.mkdir(parents=True,exist_ok=False)
    gpu = CudaJacobi(args.library)
    protocol = provenance(args)
    write_json(args.out/'protocol.json', protocol)
    n = sum(len(replay(args.native,name,gpu,args.out,args.fraction)) for name in args.cases)
    write_json(args.out/'acceptance.json',dict(passed=True, events=n, protocol=obs.signature(protocol),
               hashes={name:sha(args.out/(name+'.json')) for name in args.cases}))
