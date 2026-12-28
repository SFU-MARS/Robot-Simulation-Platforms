"""Compare native ODP and the stationary solver without treating either as continuous truth."""
from argparse import ArgumentParser
from pathlib import Path
import numpy as np

from benchmarks.a12_native import read,grid,obs
from benchmarks.a12_methods import CudaJacobi
from benchmarks.a_theory_validation import digest_array,sha,write_json


def diff(a,b):
    a,b=a[1:-1,1:-1],b[1:-1,1:-1]
    error=abs(a.astype(float)-b)
    return dict(n=a.size,mae=float(error.mean()),max_abs=float(error.max()),
                plus=int(((a>0)&(b<=0)).sum()),minus=int(((a<=0)&(b>0)).sum()),
                sign=int(((a<=0)!=(b<=0)).sum()),
                separated=int((((a>1e-6)&(b< -1e-6))|((b>1e-6)&(a< -1e-6))).sum()))


def finite(gpu,c,ell,t):
    # Same stored-coefficient stencil and fixed boundary. A shortened last
    # Euler step is used only for this auxiliary finite-time diagnostic.
    op=c.op
    n=int(t/op.dt)
    start=ell.copy()
    for count,scale in [(n,1.),(1,t/op.dt-n)]:
        if scale<=0 or not count:
            continue
        w=np.empty_like(ell)
        it=np.zeros(1,np.int32)
        err=gpu.run(*op.shape,op.bt*scale,op.bv*scale,c.lower,op.cx*scale,op.cy*scale,
                    c.center_upper,start,ell,4,count,0.,0.,w,it,
                    np.empty((count,3),np.int32),np.empty(count))
        if err:
            raise RuntimeError(err.decode())
        assert 0<it[0]<=count and np.isfinite(w).all() and np.all(w<=ell)
        start=w
    return start


def run(folder,resident,odp,out):
    if out.exists() or not __debug__:
        raise RuntimeError('fresh output and assertions required')
    gpu=CudaJacobi(folder/'gpu/full.so')
    rows={}
    for name in obs.SELECTED:
        g,c,p,_=grid(name)
        verified={r['tag']:r for r in read(resident/(name+'_audit.json'))['split50']}
        for idx,task in enumerate(read(odp/(name+'.json'))['tasks']):
            key=task['key']
            meta=read(folder/'replay'/(key+'.json'))
            tag=meta['events'][0]['source']
            with np.load(folder/'replay'/(key+'.npz')) as f:
                w={a:f[a] for a in ('M0','M1','M2','M3','M4','E','ell')}
            assert all(digest_array(v)==meta['hashes'][k] for k,v in w.items())
            ell=w.pop('ell')
            assert digest_array(ell)==task['ell']
            with np.load(resident/f'{name}_{tag}_split.npz') as f:
                w['M5']=f['W']
            assert digest_array(w['M5'])==verified[tag]['W']
            item={}
            for method in (['low1','medium1','medium2'] if not idx else ['low1','medium1']):
                m=read(odp/(key+'_'+method+'.json'))
                v=np.load(odp/(key+'_'+method+'.npy')).reshape(c.op.shape)
                assert digest_array(v)==m['output'] and digest_array(ell.astype('f'))==m['initial']
                step=finite(gpu,c,ell,m['t'])
                baseline=diff(w['M0'],v)
                item[method]=dict(metadata=m,arms={k:diff(a,v) for k,a in w.items()},
                      finite_vs_odp=diff(step,v),finite_vs_stationary=diff(step,w['M0']),
                      residual=float(abs(c.op.step_numpy(v.astype(float),ell)-v).max()))
                if method=='low1':
                    low=v
                if method=='medium1':
                    medium=v
                    item['scheme']=diff(low,medium)
                if method=='medium2':
                    item['horizon']=diff(medium,v)
            rows[key]=item
            print(key,item['medium1']['arms']['M0'],flush=True)
    assert len(rows)==15
    write_json(out,dict(rows=rows,sources=[sha(Path(__file__)),sha(Path('benchmarks/a12_odp_control.py'))]))


if __name__=='__main__':
    ap=ArgumentParser()
    for k in ('folder','resident','odp','out'):
        ap.add_argument('--'+k,type=Path,required=True)
    run(**vars(ap.parse_args()))
