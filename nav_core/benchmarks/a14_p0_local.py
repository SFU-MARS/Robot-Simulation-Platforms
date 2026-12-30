"""A1.4 P0. Cold-start enclosures of a finite FP32 reference by two local solves.

Run from nav_core. The generated kernels modify only private copies. For finite
inputs with gradual underflow, round-to-nearest and no reassociation or FMA, the
reference stencil is bracketed by two real monotone operators F- and F+. Their
local floating evaluations include a second allowance for endpoint roundoff.
The lower solve corrects only stale halo reads, avoiding large shifted fields.
A blank action is unresolved and must never authorize a control.
"""
import argparse
import csv
import json
import subprocess
from collections import defaultdict
from pathlib import Path
from time import perf_counter

import numpy as np
from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a14_query_audit import digest
from benchmarks.a14_shift_audit import ARCHIVE, RESULTS, GUARD64, DELTA, K, bound_actions, guards
from benchmarks.a14_window import Cpu, controller, obs, prepare, scene_inputs

SOURCE = Path('benchmarks/a14_cpu.cpp')
BASELINE = RESULTS.parent/'a14_shift_audit'/'decisions.csv'
SCENES = Path('outputs/a14-heldout/scenes.json')
U = 2.**-24
FLAGS = ['-O3', '-mavx2', '-ffp-contract=off', '-fno-math-errno',
         '-fno-trapping-math', '-fopenmp', '-shared', '-fPIC']

# At step k+1, the input buffer is at layer k. Each one-axis halo has
# a common age because the boxes are nested across all four dimensions.
# r=0 means either initialized buffer. True XY boundaries are fixed.
AGE = """
    if(n<1 || n>256 || nf || old) return 2;
    float adj[256][8]={};
    for(int k=0;k<n;k++){
        const Box b=box[k];
        auto gap=[&](int side,int i){
            for(int r=k;r>0;r-=2){
                const Box z=box[r-1];
                const bool active=side<2?(z.x0<=i && i<z.x1):
                    side<4?(z.y0<=i && i<z.y1):
                    side<6?((i-z.t0+4*nt)%nt<z.t1-z.t0):(z.v0<=i && i<z.v1);
                if(active) return (k-r)*0.015625f;
            }
            return k*0.015625f;
        };
        if(b.x0>1) adj[k][0]=gap(0,b.x0-1);
        if(b.x1<g->nx-1) adj[k][1]=gap(1,b.x1);
        if(b.y0>1) adj[k][2]=gap(2,b.y0-1);
        if(b.y1<g->ny-1) adj[k][3]=gap(3,b.y1);
        if(b.t1-b.t0<nt){
            adj[k][4]=gap(4,b.t0-1);
            adj[k][5]=gap(5,b.t1);
        }
        if(b.v0>0) adj[k][6]=gap(6,b.v0-1);
        if(b.v1<nv) adj[k][7]=gap(7,b.v1);
    }
"""
CORRECT = """
                    const float *s=adj[k];
                    const float ex=cx<0?(x+X0==b.x0?s[0]:0.f):(x+X0+1==b.x1?s[1]:0.f);
                    const int edge=cy<0?b.y0-Y0:b.y1-Y0-1;
                    const float ey=cy<0?s[2]:s[3];
                    const float el=q%nth==0?s[4]:0.f, er=q%nth+1==nth?s[5]:0.f;
                    const float ed=v==b.v0?s[6]:0.f, eu=v+1==b.v1?s[7]:0.f;
"""
PAD = """
                        const float M=std::max(std::max(std::fabs(c),0x1p-48f),
                            std::max(std::max(std::fabs(xx),std::fabs(yy)),std::max(std::fabs(tt),std::fabs(vv))));
                        O[y]=std::min(P[y], z SIGN 0x1p-19f*M);
"""


def instrument(source, lower):
    """Keep the original stencil expression and compile with the same operation order."""
    def replace(old, new):
        nonlocal source
        if source.count(old)!=1:
            raise ValueError(f'Unexpected CPU source at {old}')
        source=source.replace(old,new)
    if lower:
        replace('const size_t cells=',AGE+'    const size_t cells=')
        replace('float *O=o+r;', 'float *O=o+r;'+CORRECT)
    terms = {'HX[y]':('xx','HX[y]-ex'), 'HY[y]':('yy','HY[y]-(y==edge?ey:0.f)'),
             'std::max(L[y],R[y])':('tt','std::max(L[y]-el,R[y]-er)'),
             'std::max(D[y],U[y])':('vv','std::max(D[y]-ed,U[y]-eu)')}
    for term,(name,_) in terms.items():
        replace(term,name)
    loc='const float c=H[y];'
    replace(loc,loc+''.join(f'\n                        const float {name}={expr if lower else term};'
                             for term,(name,expr) in terms.items()))
    replace('O[y]=P[y]<=z?P[y]:z;',PAD.replace('SIGN','-' if lower else '+'))
    return source


def build(out):
    libs=[]
    for lower in (True,False):
        src=out/('lo.cpp' if lower else 'hi.cpp')
        src.write_text(instrument(SOURCE.read_text(),lower))
        lib=src.with_suffix('.so')
        subprocess.run(['g++',*FLAGS,str(src),'-o',str(lib)],check=True)
        libs.append(lib)
    return libs


def check_plane(cpu,plane):
    guards(cpu,plane)
    D=max(np.abs(np.diff(plane.astype(float),axis=i)).max() for i in (0,1))
    qxy=(np.abs(cpu.cx.astype(float))+np.abs(cpu.cy.astype(float))).max()
    # E=7u(|c|+sum q_j|x_j|+2^-64). For F-, the initial downward step
    # grows by at most 1+14u per layer. 2e-6 also covers RN(t-age/64).
    delta=(D*qxy+7*U*17)*(1+14*U)**K
    assert delta<DELTA-2.e-6
    return delta


def check_boxes(b,shape,ids):
    """Prove required nesting and query coverage, including periodic theta."""
    nx,ny,nv,nt=shape
    assert len(b)<=K and np.all(b[:,1::2]>b[:,::2])
    assert (b[:,::2]>=[1,1,-nt,0]).all() and (b[:,1::2]<=[nx-1,ny-1,2*nt,nv]).all()
    assert (b[:,5]-b[:,4]<=nt).all()
    assert (np.diff(b[:,[0,2,6]],axis=0)>=0).all() and (np.diff(b[:,[1,3,7]],axis=0)<=0).all()
    mask=(np.arange(nt)-b[:,4:5])%nt < b[:,5:6]-b[:,4:5]
    assert not np.any(mask[1:] & ~mask[:-1])
    x,y,v,t=np.unravel_index(ids,shape)
    for a,j in ((x,0),(y,2),(v,6)):
        assert a.min()>=b[-1,j] and a.max()<b[-1,j+1]
    assert mask[-1,t].all()


def evaluate(paths,case,libs,full,old):
    g,op,p,v0,_=scene_inputs(case,(2,1,1))
    lower,upper=[Cpu(lib,g,op,v0.dynamics_params) for lib in libs]
    L=p.units.length
    assert L==1.6
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
    dist=np.min([b.distance(xy) for b in obs.scene(case)['w'].boxes],0)
    plane=((dist-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
    delta=check_plane(lower,plane)
    planner=make_nominal(p,'pursuit')
    with controller(p) as gate:
        for path in paths:
            group=path.parent.name
            for j,row in enumerate(json.loads(path.read_text())['rows']):
                x=np.array(row['x'])
                z=x*np.array([L,L,1.,L/p.units.time])
                u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(case['goal']))).tolist()
                q=prepare(gate,g,dict(state=z.tolist(),nominal=u))
                ids,back=np.unique(q['indices'].ravel(),return_inverse=True)
                ids=ids.astype(np.int32)
                assert q['indices'].ndim==1 and len(ids)==len(back) and len(q['w'])<=61
                w=q['w'][:,np.argsort(back)]
                assert np.allclose(w.sum(1),1,atol=1.e-12,rtol=0)
                assert np.count_nonzero(w,axis=1).max()<=16
                key=(group,path.stem,j)
                exact=full[key]
                baseline=old[key]
                start=perf_counter()
                boxes=upper.boxes(x,ids,K,2,1)
                check_boxes(boxes,op.shape,ids)
                bot,t1=lower.solve(plane,None,None,boxes,ids,8)
                top,t2=upper.solve(plane,None,None,boxes,ids,8)
                lo,hi=bot.astype(float),top.astype(float)
                assert np.max(np.abs([lo,hi]))<16
                sel=bound_actions(lo,hi,w)
                elapsed=(perf_counter()-start)*1e3
                sep=bound_actions(lo,hi,w,shared=False)
                assert sep is None or sel==sep
                assert w[0]@lo-GUARD64<=float(exact['h_full'])/L<=w[0]@hi+GUARD64
                assert int(baseline['full'])==int(exact['full'])
                yield dict(group=group,case=path.stem,row=j,steps=K,full=int(exact['full']),
                           nominal=int(exact['full'])==0,shared=sel,separate=sep,
                           naive=int(exact['window']),width=L*(w[0]@(hi-lo)),shift=baseline['shared'],
                           shift_width=baseline['width'],delta=delta,
                           wrong=int(sel is not None and sel!=int(exact['full'])),
                           kernel_ms=t1.sum()+t2.sum(),partial_ms=elapsed)


def records(path,column):
    with path.open() as f:
        return {(r['group'],r['case'],int(r['row'])):r for r in csv.DictReader(f)
                if int(r[column])==K and r.get('m','2')=='2'}


def main(builder=build):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--limit',type=int)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    libs=builder(args.out)
    hashes=json.loads((RESULTS/'manifest.json').read_text())['sha256']
    for key,h in hashes.items():
        if key.startswith(('outputs/','benchmarks/')):
            assert digest(Path(key))==h,key
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    full=records(RESULTS/'paired.csv','K')
    old=records(BASELINE,'steps')
    assert len(full)==859 and full.keys()==old.keys()
    groups=defaultdict(list)
    for g in ('sudden','path'):
        for path in sorted((ARCHIVE/g).glob('*.json')):
            groups[path.stem].append(path)
    with (args.out/'decisions.csv').open('x') as f:
        writer=None
        for name in sorted(groups)[:args.limit]:
            rows=list(evaluate(groups[name],cases[name],libs,full,old))
            if not rows: continue
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
                writer.writeheader()
            writer.writerows(rows)
            f.flush()
            print(name,len(rows),sum(r['shared'] is not None for r in rows),flush=True)


if __name__=='__main__':
    main()
