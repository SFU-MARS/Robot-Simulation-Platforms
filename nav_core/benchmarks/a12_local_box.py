"""P4 fixed-grid subdomain diagnostic, never publishes a cropped result."""
from argparse import ArgumentParser
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

import numpy as np

from benchmarks.a12_p0_compare import cases, methods, obs, audit, write_json, sha, digest_array
from fast_brt.certificate_reuse import CertificateOperator


def window(g,point,radius):
    lo=np.maximum(0,np.floor((point[:2]-radius-g.lo[:2])/g.dx[:2]).astype(int))
    hi=np.minimum(g.n[:2]-1,np.ceil((point[:2]+radius-g.lo[:2])/g.dx[:2]).astype(int))
    if (hi-lo<2).any():
        raise ValueError('insufficient stencil')
    return tuple(slice(int(a),int(b+1)) for a,b in zip(lo,hi))


def diagnostic(gpu,c,ell,seed,box):
    # Fixed original grid, crop only XY. Supply a one-node fixed ring to the
    # existing CUDA stencil. Every real outer node keeps its true Dirichlet value.
    term=ell[box].copy()
    sub=CertificateOperator(replace(c.op,shape=term.shape),c.lower)
    assert sub.op.dt==c.op.dt
    for attr in ('cx','cy','bt','bv'):
        np.testing.assert_array_equal(getattr(sub.op,attr),getattr(c.op,attr))
    lower=np.full_like(term,float(ell.min()))
    for axis,s in enumerate(box):
        for i,keep in [(0,s.start==0),(-1,s.stop==ell.shape[axis])]:
            if keep:
                sl=(slice(None),)*axis+(i,)
                lower[sl]=term[sl]
    arrays={}
    costs={}
    for k,start in [('frozen',seed[box].copy()),('lower',lower),('upper',term)]:
        y,s=methods.phase(gpu,sub,start,term,4,methods.TOL,.5)
        assert np.array_equal(y[[0,-1]],start[[0,-1]]) and np.array_equal(y[:,[0,-1]],start[:,[0,-1]])
        assert abs(sub.op.step_numpy(y,term)-y).max()<=1e-10
        arrays[k]=y
        costs[k]=dict(evals=s['evaluations'],sweeps=s['sweeps'])
    return arrays,costs


def main(run,previous,out,stress=False):
    if not __debug__ or out.exists():
        raise ValueError('use fresh outputs and enable assertions')
    gpu=methods.CudaJacobi(run/'gpu/full.so')
    import json
    reference=json.loads(previous.read_text())['rows']
    rows={}
    for name in obs.SELECTED:
        g,c,p,items=cases(run,name)
        cfg=deepcopy(obs.load()['study'])
        cfg['safety']['unknown']='free'
        kind,kw=obs.options(cfg,p.name,'M4')
        _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
        gate=obs.make_filter(p,kind,v0,**kw)
        prev=None
        try:
            for r in items:
                if r['kind']=='deletion':
                    continue
                key=r['tag']
                ell=r['ell']
                seed=ell if prev is None else methods.clamp(prev,ell)
                prev,s=methods.phase(gpu,c,seed,ell,4,methods.TOL,.5)
                assert digest_array(prev)==reference[key]['arms']['Previous']['check']['hash']
                if r['kind']=='startup':
                    continue
                probes=[a for a in r['probes'] if a['group']=='event']
                if stress:
                    # Offline challenge set only. Never use M0 in the seed or solver.
                    near=[a for a in r['probes'] if a['group']=='stress']
                    probes=[min(near,key=lambda a:abs(a['decisions']['M0']['h']))]
                assert len(probes)>0
                state=np.array(probes[0]['state'])
                z=obs.model_query(p,state)
                def margin(field):
                    return obs.checked_query(g,field,z)
                j=r['j']
                baseline=margin(j)
                result=rows[key]=dict(full_evals=s['evaluations'],state=state.tolist(),reference=baseline,boxes={})
                for radius in (.5,1.,2.):
                    box=window(g,z,radius)
                    arrays,costs=diagnostic(gpu,c,ell,seed,box)
                    assert np.max(arrays['lower']-j[box])<=1e-8 and np.max(j[box]-arrays['upper'])<=1e-8
                    w=seed.copy()
                    margins={}
                    for k in ('upper','lower','frozen'):
                        w[box]=arrays[k]
                        margins[k]=margin(w)
                    quality=audit.residual(c.op,w,ell,j)
                    actions=[]
                    for probe in probes:
                        assert np.array_equal(state,probe['state'])
                        a=audit.motion.decision(gate,g,w,state,np.array(probe['nominal']))
                        b=probe['decisions']['M0']
                        actions.append((a['command'],a['failed'])==(b['command'],b['failed']))
                    result['boxes'][str(radius)]=dict(margins=margins,costs=costs,
                         width=margins['upper']-margins['lower'],radius_m=radius*p.units.length,
                         local_error=abs(margins['frozen']-baseline),shape=list(ell[box].shape),
                         query_matched=actions,full_audit=quality)
                print(key,[round(r['local_error'],7) for r in result['boxes'].values()],flush=True)
        finally:
            gate.close()
    assert len(rows)==11
    write_json(out,dict(rows=rows,stress=stress,script=sha(Path(__file__)),previous=sha(previous)))


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ('run','previous','out'):
        ap.add_argument('--'+flag,required=True,type=Path)
    ap.add_argument('--stress',action='store_true')
    main(**vars(ap.parse_args()))
