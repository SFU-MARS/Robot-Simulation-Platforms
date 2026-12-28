"""Same spatial layout, vary only the dense/sparse switch in full F."""
from argparse import ArgumentParser
from contextlib import ExitStack
from pathlib import Path
from statistics import median
from time import perf_counter
import numpy as np

from benchmarks.a12_p0_compare import FullFrontier, cases, digest_array, obs, read, sha, write_json


def study(run,library,main,out):
    if not __debug__ or out.exists():
        raise ValueError('Enable assertions and choose a new output')
    base=read(main/'frontier.json')
    assert sha(library)==base['inputs'][str(library)]
    rows={}
    arms={'dense':0., 'half':.5, 'one':1.}
    for name in obs.SELECTED:
        _,c,_,data=cases(run,name)
        expected={}
        for s in data:
            k=s['tag']
            trace=main/(k+'_spatial.npz')
            assert sha(trace)==base['logs'][trace.name]
            with np.load(trace) as z:
                expected[k]=z['history']
            rows[k]={a:dict(ms=[]) for a in arms}
        for rep in range(-1,len(arms)):
            with ExitStack() as stack:
                solvers={a:stack.enter_context(FullFrontier(library,c,data[0]['ell'],
                            policy='spatial',fraction=f)) for a,f in arms.items()}
                for i,s in enumerate(data):
                    order=list(arms)
                    pos=(i+rep)%len(arms)
                    runs={}
                    for a in order[pos:]+order[:pos]:
                        start=perf_counter()
                        h,w,stats=solvers[a].update(s['plane'])
                        runs[a]=(h,w,stats,(perf_counter()-start)*1000)
                    k=s['tag']
                    ref=base['rows'][k]['check']
                    for a,(h,w,stats,ms) in runs.items():
                        assert digest_array(w)==ref['hash'] and stats['final']['residual_F']==ref['full']
                        np.testing.assert_array_equal(h[:,1],expected[k][:,1])
                        if a=='half':
                            np.testing.assert_array_equal(h,expected[k])
                        total=int(h[:,0].sum())
                        if a=='dense':
                            assert total==ref['dense_evaluations']
                        entry=rows[k][a]
                        if rep<0:
                            entry.update(evaluations=total,sparse=int(h[:,2].sum()))
                        else:
                            assert entry['evaluations']==total
                            entry['ms'].append(ms)
        for s in data:
            k=s['tag']
            for arm in rows[k].values():
                arm['median_ms']=median(arm['ms'])
            print(k,[round(v['median_ms'],2) for v in rows[k].values()],flush=True)
    write_json(out,dict(main=sha(main/'frontier.json'),source=sha(__file__),rows=rows))


if __name__=='__main__':
    ap=ArgumentParser()
    for k in ['run','library','main','out']:
        ap.add_argument('--'+k,type=Path,required=True)
    study(**vars(ap.parse_args()))
