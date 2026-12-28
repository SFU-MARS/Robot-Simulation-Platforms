"""P0. Compare full-F schedulers with identical fixed-grid inputs and audits."""
from argparse import ArgumentParser
from collections import Counter
from contextlib import ExitStack
from copy import deepcopy
from pathlib import Path
from statistics import median
import os
import subprocess
from time import perf_counter

import numpy as np

from benchmarks import a12_native as native, a12_methods as methods, a12_methods_audit as audit
from benchmarks.a12_native import read, obs
from benchmarks.a12_seed_study import samples
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.a12_frontier import FullFrontier

ARMS = FullFrontier.policies


def cases(run, name):
    meta = read(run/'replay/complete.json')['hashes']
    probes = read(run/'check_replay/manifest.json')['hashes']
    data = []
    for key,item,g,c,p,_,ell,j in samples(run,name):
        assert sha(run/'replay'/(key+'.json'))==meta[key+'.json']
        assert {k:digest_array(v) for k,v in native.coefficients(c).items()}==item['coeff']
        with np.load(run/'replay'/(key+'.npz')) as z:
            lower = z['lower']
        assert digest_array(lower)==item['hashes']['lower']
        plane = ell[:,:,0,0].copy()
        methods.acc.bitwise(ell,np.broadcast_to(plane[:,:,None,None],ell.shape))
        if data:
            assert np.all(ell<=data[-1]['ell']) and np.any(ell<data[-1]['ell'])
        path = run/'check_replay'/(key+'_probes.json')
        assert sha(path)==probes[path.name]
        data.append(dict(tag=key,kind='addition' if data else 'startup',
                         plane=plane,ell=ell,j=j,lower=lower,meta=item,probes=read(path)))
    assert np.any(data[0]['ell']>data[-1]['ell'])
    data.append(dict(data[0],tag=name+'_deletion',kind='deletion',probes=[]))
    return g,c,p,data


def reference(gpu, dataset):
    """Check the warm trajectory against dense scheduling and both M0 starts."""
    g,c,p,data = dataset
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    kind,kw = obs.options(cfg,p.name,'M4')
    _,_,v0 = obs.worker_inputs(p.name,p.sensor.range)
    gate = obs.make_filter(p,kind,v0,**kw)
    prev = None
    try:
        for s in data:
            ell,j,lower = s['ell'],s['j'],s['lower']
            seed = ell if prev is None else methods.clamp(prev,ell)
            w,stats = methods.phase(gpu,c,seed,ell,4,methods.TOL,0.)
            if prev is None:
                assert digest_array(w)==s['meta']['hashes']['E']
            prev = w
            d = audit.residual(c.op,w,ell,j)
            bracket = float(abs(j-lower).max())
            assert bracket<=1e-8 and float(abs(w-lower).max())<=1e-8 and d['max_abs']<=1e-8
            assert d['full']<=1e-10 and all(d[k]==0 for k in
                    ['boundary','cap','miss','extra','miss_closed','extra_closed'])
            commands = Counter()
            for r in s['probes']:
                z = audit.motion.decision(gate,g,w,np.array(r['state']),np.array(r['nominal']))
                original = r['decisions']['M0']
                assert (z['command'],z['failed'])==(original['command'],original['failed'])
                commands[r['group']]+=1
            s['check'] = dict(**d,bracket=bracket,commands=dict(commands),hash=digest_array(w),
                              sweeps=stats['sweeps'],dense_evaluations=stats['evaluations'])
    finally:
        gate.close()


def compare(library,folder,dataset):
    _,c,_,data = dataset
    result = {}
    # Independent sessions per arm and repetition. No reference enters any arm.
    for rep in range(-1,len(ARMS)+1):
        profile = rep==len(ARMS)
        with ExitStack() as stack:
            sessions = {}
            setup = {}
            for policy in ARMS:
                t = perf_counter()
                sessions[policy] = stack.enter_context(FullFrontier(
                    library,c,data[0]['ell'],policy=policy))
                setup[policy] = (perf_counter()-t)*1000
            for idx,s in enumerate(data):
                key = s['tag']
                offset = (rep+idx)%len(ARMS)
                order = ARMS[offset:]+ARMS[:offset]
                runs = {}
                for policy in order:
                    t = perf_counter()
                    h,w,stats = sessions[policy].update(s['plane'],record=profile)
                    runs[policy] = (h,w,stats,(perf_counter()-t)*1000)
                # Hashing happens outside measurement, after the paired block.
                item = result.setdefault(key,dict(kind=s['kind'],check=s['check'],arms={}))
                for policy,(hist,w,stats,wall) in runs.items():
                    row = item['arms'].setdefault(policy,dict(trials=[]))
                    assert digest_array(w)==s['check']['hash'],(key,policy)
                    assert stats['sweeps']==s['check']['sweeps']
                    assert stats['final']['residual_F']==s['check']['full']
                    assert stats['initial']['increase']==(s['kind']=='deletion')
                    if 'history' not in item:
                        item['history']=digest_array(hist)
                        item['evaluated'],item['changed'],item['sparse']=map(int,hist.sum(axis=0))
                    assert digest_array(hist)==item['history'],(key,policy)
                    if profile:
                        a = stats['profile']
                        assert np.all(np.isfinite(a)) and np.all(a>=0.)
                        row['instrumented_ms'] = dict(zip(('setup','update','host_wait'),a.sum(axis=0).tolist()))
                        np.savez(folder/f'{key}_{policy}.npz',history=hist,profile_ms=a)
                    elif rep>=0:
                        trial = {k:v for k,v in stats.items() if k.endswith('_ms')}
                        trial.update(wall_ms=wall,position=order.index(policy))
                        if not idx:
                            trial['session_ms']=setup[policy]
                        row['trials'].append(trial)
    for k,s in result.items():
        for row in s['arms'].values():
            assert sorted(t['position'] for t in row['trials'])==list(range(len(ARMS)))
            row['median']={key:median(t[key] for t in row['trials'])
                           for key in row['trials'][0] if key!='position'}
        print(k, [round(a['median']['wall_ms'],2) for a in s['arms'].values()],flush=True)
    return result


def main(run,library,out):
    if not __debug__:
        raise ValueError('Enable assertions')
    out.mkdir(exist_ok=False)
    inputs = [Path(__file__),library,run/'gpu/full.so',run/'replay/complete.json',
              run/'check_replay/manifest.json',Path(methods.__file__),Path(audit.__file__),
              Path('../fast-brt/benchmarks/a12_frontier.py'),Path('benchmarks/a12_seed_study.py')]
    for stem in ['a12_frontier','a12_cuda','a12_resident']:
        inputs.extend(Path('../fast-brt/fast_brt')/(stem+suffix) for suffix in ['.cu','.py'])
    inputs.extend(sorted(library.parent.glob('*.cu')))
    hashes={str(f):sha(f) for f in inputs}
    env=dict(gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version',
                   '--format=csv,noheader'],text=True).strip(), affinity=sorted(os.sched_getaffinity(0)),
             cuda=subprocess.check_output(['/usr/local/cuda/bin/nvcc','--version'],text=True).splitlines()[-1])
    gpu = methods.CudaJacobi(run/'gpu/full.so')
    results = {}
    for name in obs.SELECTED:
        dataset = cases(run,name)
        reference(gpu,dataset)
        print(name,'dense references and CPU checks passed',flush=True)
        rows = compare(library,out,dataset)
        write_json(out/(name+'.json'),rows)
        results.update(rows)
    assert Counter(s['kind'] for s in results.values())==dict(startup=4,addition=11,deletion=4)
    assert sum((Counter(s['check']['commands']) for s in results.values()),Counter())==dict(event=24,stress=960)
    assert all(sha(f)==h for f,h in hashes.items())
    write_json(out/'frontier.json',dict(environment=env,inputs=hashes,order=ARMS,rows=results,
               logs={f.name:sha(f) for f in sorted(out.glob('*.npz'))}))


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ['run','library','out']:
        ap.add_argument('--'+flag,type=Path,required=True)
    main(**vars(ap.parse_args()))
