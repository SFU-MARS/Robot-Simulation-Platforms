"""Frozen A1.2 diagnostics. Separate post-hoc reference splits from deployable solves."""
from argparse import ArgumentParser
from copy import deepcopy
from pathlib import Path
from statistics import median
from time import perf_counter
import numpy as np

from benchmarks import a12_methods as methods, a12_methods_audit as audit
from benchmarks.a12_native import read, obs, grid
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.query import PrimitiveV0


def samples(run,name):
    g,c,p,_ = grid(name)
    for f in sorted((run/'replay').glob('A12_'+name+'_*.json')):
        meta = read(f)
        with np.load(f.with_suffix('.npz')) as z:
            raw,ell,j = z['M1'],z['ell'],z['M0']
        assert [digest_array(a) for a in (raw,ell,j)]==[meta['hashes'][k] for k in ('M1','ell','M0')]
        yield f.stem,meta,g,c,p,raw,ell,j


def seed_stats(w,j,op,ell):
    step=op.step_numpy(w,ell)
    d=(w-j)[1:-1,1:-1]
    change=(step-w)[1:-1,1:-1]
    return dict(initial_mae=float(abs(d).mean()),initial_below=int((d < -1e-8).sum()),
                initial_above=int((d > 1e-8).sum()),up=int((change>0).sum()),down=int((change<0).sum()),
                max_increase=float(change.max()),max_decrease=float(-change.min()))


def diagnose(args,gpu):
    rows={}
    for name in obs.SELECTED:
        for key,meta,g,c,p,raw,ell,j in samples(args.run,name):
            seed=methods.clamp(raw,ell)
            arms=dict(E=ell,M4=seed,below_only=np.minimum(seed,j),above_only=np.maximum(seed,j))
            item={}
            for arm,u in arms.items():
                w,stats=methods.phase(gpu,c,u,ell,4,methods.TOL,methods.FRACTION)
                if arm in ('E','M4'):
                    assert digest_array(w)==meta['hashes'][arm]
                error=float(np.max(abs(w-j)))
                assert error<=obs.SETTINGS['max_abs']
                item[arm]=dict(**seed_stats(u,j,c.op,ell),sweeps=stats['sweeps'],
                               dense=stats['sweeps']-stats['sparse'],error=error)
            rows[key]=item
            print(key,[v['sweeps'] for v in item.values()],flush=True)
    return rows


def paired(args,gpu):
    data=obs.load()
    rows={}
    for name in obs.SELECTED:
        previous=None
        path=args.burger if name.startswith('burger') else args.qbot
        medium=PrimitiveV0.load(path)
        sets = list(samples(args.run,name))
        g,c,p=sets[0][2:5]
        _,_,low=obs.worker_inputs(p.name,p.sensor.range)
        assert medium.meta['accuracy']=='medium' and medium.meta['target_set_mode']=='brt'
        for attr in ['n','dx','lo','alpha','dynamics_params','encoding','horizon','l_min','l_ref','reliable']:
            np.testing.assert_equal(getattr(low,attr),getattr(medium,attr))
        cfg=deepcopy(data['study'])
        cfg['safety']['unknown']='free'
        kind,kw=obs.options(cfg,p.name,'M4')
        gate=obs.make_filter(p,kind,low,**kw)
        try:
            for k,(key,meta,g,c,p,raw,ell,j) in enumerate(sets):
                old=read(obs.BASE/(name+'.json'))
                _,_,faces=audit.problem(meta,old,p,low,data,args.native)
                assert digest_array(obs.grid_min_value(low,g,faces).reshape(ell.shape))==meta['raw']
                med=obs.grid_min_value(medium,g,faces).reshape(ell.shape)
                assert np.isfinite(med).all()
                seeds=dict(E=ell,low=methods.clamp(raw,ell),medium=methods.clamp(med,ell))
                if k:
                    seeds['previous']=methods.clamp(previous,ell)
                results={}
                rows[key]=results
                estimates={a:[] for a in seeds}
                outputs={}
                arms=list(seeds)
                for rep in range(len(arms)+1):
                    for arm in arms:
                        w,stats=methods.phase(gpu,c,seeds[arm],ell,4,methods.TOL,methods.FRACTION)
                        if not rep:
                            outputs[arm]=w
                            results[arm]=dict(sweeps=stats['sweeps'],evaluations=stats['evaluations'])
                        else:
                            estimates[arm].append(stats['seconds']*1000)
                            methods.acc.bitwise(w,outputs[arm])
                    arms=arms[1:]+arms[:1]
                assert digest_array(outputs['low'])==meta['hashes']['M4']
                assert digest_array(outputs['E'])==meta['hashes']['E']
                previous=outputs.get('previous',outputs['medium'])
                probes=read(args.run/'check_replay'/(key+'_probes.json'))
                for arm,w in outputs.items():
                    d=audit.residual(c.op,w,ell,j)
                    assert d['max_abs']<=obs.SETTINGS['max_abs'] and d['full']<=obs.SETTINGS['residual']
                    assert d['miss_closed']==d['extra_closed']==0
                    changes=0
                    for r in probes:
                        test=audit.motion.decision(gate,g,w,np.array(r['state']),np.array(r['nominal']))
                        changes+=test['command']!=r['decisions']['M0']['command']
                    results[arm].update(ms=median(estimates[arm]),trials=estimates[arm],max_abs=d['max_abs'],
                        residual=d['full'],changed=changes,n=len(probes),**seed_stats(seeds[arm],j,c.op,ell))
                for arm,u in [('low',raw),('medium',med)]:
                    r=audit.residual(c.op,u,ell,j)
                    results[arm].update(raw_miss=r['miss_closed'],raw_extra=r['extra_closed'],
                                        raw_mae=r['mae'],raw_hash=digest_array(u))
                print(key,{k:(v['sweeps'],round(v['ms'],1)) for k,v in results.items()},flush=True)
            # Reverse-control check. Force a solve on the original terminal with no cache hit.
            key,meta,g,c,p,raw,ell,j=sets[0]
            assert np.any(ell>sets[-1][-2])
            w,s=methods.phase(gpu,c,methods.clamp(previous,ell),ell,4,methods.TOL,methods.FRACTION)
            d=audit.residual(c.op,w,ell,j)
            assert d['max_abs']<=obs.SETTINGS['max_abs'] and d['full']<=obs.SETTINGS['residual']
            assert d['miss_closed']==d['extra_closed']==0
            rows[key]['reverse_control']=dict(sweeps=s['sweeps'],max_abs=d['max_abs'],full=d['full'])
        finally:
            gate.close()
    return rows


if __name__=='__main__':
    ap=ArgumentParser()
    for option in ['native','run','out','burger','qbot']:
        ap.add_argument('--'+option,type=Path,required=option not in ('burger','qbot'))
    ap.add_argument('mode',choices=['diagnose','paired'])
    args=ap.parse_args()
    if not __debug__ or args.out.exists():
        raise ValueError('Enable assertions and choose a new output')
    lib=args.run/'gpu/full.so'
    files=[Path(__file__),lib,args.run/'replay/complete.json',Path(methods.__file__),Path(audit.__file__)]
    if args.mode=='paired':
        files.extend([args.burger,args.qbot])
    hashes={str(f):sha(f) for f in files}
    gpu=methods.CudaJacobi(lib)
    results=(diagnose if args.mode=='diagnose' else paired)(args,gpu)
    assert len(results)==15 and all(sha(f)==h for f,h in hashes.items())
    write_json(args.out,dict(inputs=hashes,rows=results))
