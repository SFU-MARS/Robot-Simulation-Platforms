"""Actual V0, frozen ideal A1 grids, production kernel over the complete domain.

All nodes initially active; no corner selection, finite windows or detection.
Both speed modes get their own terminal-start baseline. Full-domain residual
closure is retained; this tests production active execution, not full Jacobi.
"""
import argparse,json,time
from concurrent.futures import ProcessPoolExecutor,as_completed
from dataclasses import asdict
from pathlib import Path
import numpy as np
from numba import set_num_threads
from benchmarks.a_v0_reuse import problem
from benchmarks.a_scenarios import load_profile
from benchmarks.run import worker_inputs
from benchmarks.a_theory_validation import comparison,write_json,sha
from fast_brt.corner import Stepper,Stepper4D,stationary_update
from fast_brt.corner_numba import grid_min_value
OUT=Path('benchmarks/results/experiment_a/production_boundary')
BASE=Path('benchmarks/results/experiment_a/theory_validation')

def residual(W,ell,st,mask):
    idx=np.flatnonzero(mask);largest=up=down=0.
    for start in range(0,len(idx),32768):
        ii=idx[start:start+32768];q=np.minimum(ell.ravel()[ii],W.ravel()[ii]+st.change_at(W,ii))
        d=q-W.ravel()[ii];largest=max(largest,float(abs(d).max()));up=max(up,float(d.max()));down=max(down,float(-d.min()))
    return dict(full_F=largest,up=up,down=down)

def evaluate(task):
    path,provenance=task;set_num_threads(1);begin=time.perf_counter()
    old=json.loads(path.read_text());robot=old['robot'];name=old['id']
    _,_,v0=worker_inputs(robot,load_profile(robot).sensor.range)
    g,faces,ell,op=problem(old,v0)
    J,sj=op.solve(ell,ell,tol=1e-6,mode='full_f')
    U=np.minimum(grid_min_value(v0,g,faces).reshape(ell.shape),ell)
    U[[0,-1]]=ell[[0,-1]];U[:,[0,-1]]=ell[:,[0,-1]]
    U=U.reshape(g.shape).astype('f');term=ell.reshape(g.shape).astype('f');J=J.reshape(g.shape)
    mask=np.ones(g.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    X,Y=np.meshgrid(g.axes()[0],g.axes()[1],indexing='ij');center=np.array(old['case']['focus'])/old['grid']['physical_length_per_model'];X-=center[0];Y-=center[1]
    yaw=old['case']['rotation'];width=old['grid']['roi_half_model']
    xy=(abs(X*np.cos(yaw)+Y*np.sin(yaw))<=width)&(abs(-X*np.sin(yaw)+Y*np.cos(yaw))<=width)
    roi=np.broadcast_to(xy.reshape(xy.shape+(1,)*(U.ndim-2)),U.shape)&mask
    rows=[];slices={};st_axes=g.axes();start=old['case']['start'];kt=int(np.argmin(abs(np.angle(np.exp(1j*(st_axes[-1]-start[2]))))))
    kv=0 if robot=='burger' else int(np.argmin(abs(st_axes[2]-start[3]*load_profile(robot).units.time/load_profile(robot).units.length)))
    def cut(A):return A[:,:,kt] if A.ndim==3 else A[:,:,kv,kt]
    slices.update(U=cut(U),reference=cut(J),ell=cut(term))
    for mode in (['legacy','constrained'] if robot!='burger' else ['legacy']):
        def step():
            return Stepper(g,op.dt,v=op.speeds[0],w_max=op.w_max) if robot=='burger' else Stepper4D(g,op.dt,a_max=op.a_max,w_max=op.w_max,speed_boundary=mode)
        sols={};stats={};res={}
        for label,initial in [('cold',term),('reuse',U)]:
            st=step();st.fixed_bounds=st.deriv_bounds_v(initial) if robot!='burger' else None
            W,s=stationary_update(initial,term,st,region=mask,frozen=~mask,edge=0,tol=1e-6,max_sweeps=30000,backend='numba',commit_small_changes=False)
            sols[label]=W;stats[label]=asdict(s);res[label]=residual(W,term,st,mask);slices[mode+'_'+label]=cut(W)
            print(name,mode,label,'seconds',s.seconds,'converged',s.converged,'rF',res[label],flush=True)
        rows.append(dict(mode=mode,stats=stats,residuals=res,initializer_ordering=dict(min_U_minus_cold=float((U-sols['cold'])[mask].min()),below_cold_1e4=int(((U-sols['cold'] < -1e-4)&mask).sum())),
            reuse_vs_cold={k:comparison(sols['reuse'],sols['cold'],m) for k,m in [('interior',mask),('roi',roi)]},
            cold_vs_reference=comparison(sols['cold'],J,mask),reuse_vs_reference=comparison(sols['reuse'],J,mask)))
    np.savez_compressed(OUT/(name+'.npz'),x=st_axes[0],y=st_axes[1],theta=st_axes[-1][kt],speed=op.speeds[kv],**slices)
    result=dict(id=name,robot=robot,case=old['case'],grid=old['grid'],rectangles=old['rectangles'],provenance=provenance,settings=dict(tolerance=1e-6,max_sweeps=30000,edge=1,commit_small_changes=False,execution='complete-domain active queue, all interior nodes seeded, exhaustive residual closure; float32 production'),reference_stats=sj,cases=rows,seconds=time.perf_counter()-begin)
    write_json(OUT/(name+'.json'),result);return result

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--cases',nargs='*');ap.add_argument('--workers',type=int,default=2);args=ap.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    files=sorted(p for p in BASE.glob('*.json') if p.stem.startswith(('burger_A','qbot_forward_A')) and (args.cases is None or p.stem in args.cases))
    if not files or (args.cases and len(files)!=len(set(args.cases))):ap.error('unknown/empty cases')
    sources=[Path(__file__),Path('../fast-brt/fast_brt/corner.py'),Path('../fast-brt/fast_brt/corner_numba.py'),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/query.py'),Path('benchmarks/a_v0_reuse.py')]
    provenance=dict(date='2026-12-23',sources={str(p):sha(p) for p in sources},v0={r:sha(Path('..')/load_profile(r).base_value) for r in ('burger','qbot_forward')})
    pending=[];results=[]
    for p in files:
        dest=OUT/p.name
        if dest.exists():
            d=json.loads(dest.read_text());assert d['provenance']==provenance,'stale result';results.append(d)
        else:pending.append((p,provenance))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for f in as_completed([pool.submit(evaluate,t) for t in pending]):results.append(f.result())
    write_json(OUT/'summary.json',dict(provenance=provenance,cases=sorted(results,key=lambda x:x['id'])))
if __name__=='__main__':main()
