"""Fixed-grid A1.2 replay. Time raw placement separately and run four paired spatial solves."""
from argparse import ArgumentParser
from collections import Counter
from contextlib import ExitStack
from copy import deepcopy
from dataclasses import fields
from pathlib import Path
from statistics import median
from time import perf_counter
import os
import subprocess

import numpy as np

from benchmarks.a12_p0_compare import (cases, audit, methods, obs, digest_array, sha,
                                       FullFrontier, write_json)
from benchmarks.a12_seed_study import seed_stats
from fast_brt.query import Faces
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.a12_placement import Placement, terminal_start, finish_placement

ARMS = ('E', 'M4', 'Previous', 'Hybrid')


def changed_faces(old, new):
    """Multiset difference by exact represented geometry, including signed zero."""
    def keys(faces):
        a = np.column_stack([getattr(faces,f.name) for f in fields(Faces)])
        if a.shape!=(len(faces),8) or not np.isfinite(a).all():
            raise ValueError('invalid faces')
        return [row.tobytes() for row in a]
    left = Counter(keys(old))
    ids = []
    for i,key in enumerate(keys(new)):
        if left[key]:
            left[key] -= 1
        else:
            ids.append(i)
    return Faces(*(getattr(new,f.name)[ids] for f in fields(Faces))),sum(left.values())


def measure_placement(session, table, faces, v0, g, target):
    """Alternate order. Synchronize the isolated GPU result before timing its retrieval."""
    rows = []
    for rep in range(-1,4):
        times = {}
        for arm in (('cpu','gpu') if rep%2 else ('gpu','cpu')):
            t = perf_counter()
            if arm=='cpu':
                cpu = obs.grid_min_value(v0,g,faces)
                times['cpu'] = (perf_counter()-t)*1000
            else:
                table.place(faces)
                finish_placement(session)
                times['gpu'] = (perf_counter()-t)*1000
                gpu = session._read()
                times['retrieved'] = (perf_counter()-t)*1000
        assert digest_array(cpu)==digest_array(gpu)==target
        if rep>=0:
            rows.append(times)
    return dict(trials=rows,hash=target,**{k:median(r[k] for r in rows) for k in rows[0]})


def prepare(dataset, native, library, v0):
    g,c,p,items = dataset
    with FullFrontier(library,c,items[0]['ell'],policy='spatial') as session:
        start = perf_counter()
        with Placement(session,g,v0) as table:
            finish_placement(session)
            init_ms = (perf_counter()-start)*1000
            for idx,r in enumerate(items):
                _,_,faces = audit.problem(r['meta'],None,p,v0,None,native)
                r['faces'] = faces
                if r['kind']=='deletion':
                    continue
                r['placement'] = measure_placement(session,table,faces,v0,g,r['meta']['raw'])
                if idx:
                    delta,lost = changed_faces(items[idx-1]['faces'],faces)
                    r['delta'], r['lost'] = delta,lost
                    if len(delta):
                        raw = obs.grid_min_value(v0,g,delta).reshape(c.op.shape)
                        r['delta_raw'] = raw
                        r['subset'] = measure_placement(session,table,delta,v0,g,digest_array(raw))
    return init_ms


def validate(dataset, gpu, v0, run, original):
    """Each arm has independent dense predecessors. No reference enters timed seeds."""
    g,c,p,items = dataset
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    kind,kw = obs.options(cfg,p.name,'M4')
    gate = obs.make_filter(p,kind,v0,**kw)
    prev = {}
    try:
        for r in items:
            ell,j,lower = r['ell'],r['j'],r['lower']
            tag = items[0]['tag'] if r['kind']=='deletion' else r['tag']
            with np.load(run/'replay'/(tag+'.npz')) as z:
                raw = z['M1']
            assert digest_array(raw)==r['meta']['raw']
            assert abs(j-lower).max()<=1e-8
            r['checks'] = {}
            for arm in ARMS:
                if arm=='M4':
                    seed = methods.clamp(raw,ell)
                elif arm=='E' or arm not in prev:
                    seed = ell
                else:
                    seed = methods.clamp(prev[arm],ell)
                    if arm=='Hybrid' and 'delta_raw' in r:
                        seed = methods.clamp(np.minimum(prev[arm],r['delta_raw']),ell)
                c.validate(seed,ell)
                result,stats = methods.phase(gpu,c,seed,ell,4,methods.TOL,0.)
                prev[arm] = result
                d = audit.residual(c.op,result,ell,j)
                assert d['full']<=1e-10 and d['max_abs']<=1e-8 and abs(result-lower).max()<=1e-8
                assert all(d[k]==0 for k in ['boundary','cap','miss','extra','miss_closed','extra_closed'])
                if arm in ('E','M4'):
                    assert digest_array(result)==r['meta']['hashes'][arm]
                probes = Counter()
                for row in r['probes']:
                    z = audit.motion.decision(gate,g,result,np.array(row['state']),np.array(row['nominal']))
                    ref = row['decisions']['M0']
                    assert (z['command'],z['failed'])==(ref['command'],ref['failed'])
                    probes[row['group']] += 1
                r['checks'][arm] = dict(**d,original_anchor=original.check(result,ell),hash=digest_array(result),sweeps=stats['sweeps'],
                    probes=dict(probes),seed=digest_array(seed),**seed_stats(seed,j,c.op,ell))
    finally:
        gate.close()


def timed(dataset, library, v0):
    g,c,_,items = dataset
    result = {}
    for rep in range(-1,len(ARMS)):
        with ExitStack() as stack:
            sessions = {a:stack.enter_context(FullFrontier(library,c,items[0]['ell'],policy='spatial'))
                        for a in ARMS}
            tables = {a:stack.enter_context(Placement(sessions[a],g,v0)) for a in ('M4','Hybrid')}
            for idx,r in enumerate(items):
                offset = (rep+idx)%len(ARMS)
                order = ARMS[offset:]+ARMS[:offset]
                runs = {}
                for arm in order:
                    s = sessions[arm]
                    t = perf_counter()
                    if arm=='E':
                        terminal_start(s)
                    elif arm=='M4':
                        tables[arm].place(r['faces'])
                    elif arm=='Hybrid' and r['kind']=='addition':
                        batch,_ = changed_faces(items[idx-1]['faces'],r['faces'])
                        if len(batch):
                            tables[arm].place(batch,reuse=True)
                    hist,w,stats = s.update(r['plane'])
                    runs[arm] = ((perf_counter()-t)*1000,hist,w,stats)
                record = result.setdefault(r['tag'],dict(kind=r['kind'],faces=len(r['faces']),
                    lost=r.get('lost'),unmatched=len(r.get('delta',())),placement=r.get('placement'),
                    subset=r.get('subset'),arms={}))
                for arm,(wall,hist,w,stats) in runs.items():
                    check = r['checks'][arm]
                    assert digest_array(w)==check['hash'] and stats['sweeps']==check['sweeps']
                    assert stats['final']['residual_F']==check['full']
                    assert stats['initial']['increase']==(r['kind']=='deletion')
                    row = record['arms'].setdefault(arm,dict(check=check,trials=[],history=digest_array(hist),
                                eval=int(hist[:,0].sum()),changed=int(hist[:,1].sum())))
                    assert digest_array(hist)==row['history']
                    if rep>=0:
                        row['trials'].append(dict(position=order.index(arm),ms=wall,
                            **{k:v for k,v in stats.items() if k.endswith('_ms')}))
                    if rep==len(ARMS)-1:
                        assert sorted(x['position'] for x in row['trials'])==list(range(len(ARMS)))
                        row['ms'] = median(x['ms'] for x in row['trials'])
                if rep==len(ARMS)-1:
                    print(r['tag'],[(a,round(record['arms'][a]['ms'],2),
                                    r['checks'][a]['sweeps']) for a in ARMS],flush=True)
    return result


def main(run,native,library,out):
    if not __debug__:
        raise RuntimeError('assertions required')
    out.mkdir(exist_ok=False)
    files = [Path(__file__),library,run/'gpu/full.so',run/'replay/complete.json',
             run/'check_replay/manifest.json',native/'acceptance.json',Path(methods.__file__),
             Path(audit.__file__),Path('benchmarks/a12_p0_compare.py'),
             Path('../fast-brt/fast_brt/a12_placement.py'),Path('../fast-brt/fast_brt/corner_numba.py'),
             Path('../fast-brt/benchmarks/a12_placement.py'),*sorted(library.parent.glob('*.cu'))]
    hashes = {str(f):sha(f) for f in files}
    gpu = methods.CudaJacobi(run/'gpu/full.so')
    meta = {}
    rows = {}
    for name in obs.SELECTED:
        dataset = cases(run,name)
        _,_,v0 = obs.worker_inputs(dataset[2].name,dataset[2].sensor.range)
        assert v0.meta['accuracy']=='low'
        # The original shifted audit anchor covers accepted fields but can exclude
        # raw primitive seeds. Declare one fixed table-based domain for all arms.
        # The extra unit is padding, not a certificate. Check every actual seed.
        g,original,p,items = dataset
        bound = min(original.lower,min(0.,float(v0.data.min()))-v0.l_ref/2-1.)
        dataset = g,CertificateOperator(original.op,bound),p,items
        init = prepare(dataset,native,library,v0)
        meta[name] = dict(anchor=bound,original=original.lower,table_ms=init,table_bytes=v0.data.nbytes,table_hash=digest_array(v0.data))
        print(name,'placement passed',flush=True)
        validate(dataset,gpu,v0,run,original)
        print(name,'dense audits passed',flush=True)
        batch = timed(dataset,library,v0)
        write_json(out/(name+'.json'),batch)
        rows.update(batch)
    assert Counter(r['kind'] for r in rows.values())==dict(addition=11,startup=4,deletion=4)
    for arm in ARMS:
        assert sum((Counter(r['arms'][arm]['check']['probes']) for r in rows.values()),
                   Counter())==dict(event=24,stress=960)
    assert all(sha(f)==h for f,h in hashes.items())
    write_json(out/'incremental.json',dict(inputs=hashes,rows=rows,setup=meta,arms=ARMS,
        affinity=sorted(os.sched_getaffinity(0)),gpu=subprocess.check_output(
        ['nvidia-smi','--query-gpu=name,driver_version','--format=csv,noheader'],text=True).strip()))


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ('run','native','library','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    main(**vars(ap.parse_args()))
