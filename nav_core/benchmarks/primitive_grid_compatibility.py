"""Four-stage primitive/target-grid controls, with explicit boundary diagnostics.

Local float64 tables, common time step and state axes. No ODP asset changes.
Numerical J is a tightly stopped terminal-start reference, not continuum truth.
"""
import argparse
from copy import copy
from functools import lru_cache
import json
import math
from pathlib import Path
import time
import numpy as np
from benchmarks.a_primitive_validation import table, metrics
from benchmarks.a_theory_validation import write_json, sha, digest_array
from fast_brt.primitive_audit import finite_reference
from fast_brt.theory_reference import MonotoneReference

OUT = Path('benchmarks/results/experiment_a/grid_compatibility')
ALPHA = 20.
THETA = np.linspace(-np.pi, np.pi, 48, endpoint=False)


def settings(robot):
    return (3.2, 1., np.ones(1), 0.) if robot == 'burger' else (2.4, .8, np.linspace(.125, 1., 7), 1.25)


def grid(robot, dx=.1, expansion=1.):
    half, horizon, speeds, acceleration = settings(robot)
    half *= expansion
    xy = np.arange(-round(half/dx), round(half/dx)+1)*dx
    axes = [xy, xy.copy(), speeds, THETA]
    op = MonotoneReference(tuple(map(len, axes)), dx, dx, THETA, speeds, a_max=acceleration)
    # Every source and target uses the SAME exact finite-horizon time partition.
    bound = .8/(2/.05 + 1/(2*np.pi/len(THETA)) + (acceleration/(speeds[1]-speeds[0]) if len(speeds)>1 else 0))
    dt = horizon/math.ceil(horizon/bound)
    ratio = dt/op.dt
    op.cx *= ratio; op.cy *= ratio; op.bt *= ratio; op.bv *= ratio; op.dt = dt
    return axes, op


def terminal(axes, face):
    x, y = np.meshgrid(axes[0]-face['center'][0], axes[1]-face['center'][1], indexing='ij')
    angle = np.deg2rad(face['angle']); c, s = np.cos(angle), np.sin(angle)
    ell = np.maximum(abs(c*x+s*y), np.sqrt(ALPHA)*abs(-s*x+c*y))-face['length']/2
    return np.broadcast_to(ell[:,:,None,None], tuple(map(len, axes))).copy()


def face(center=(0.,0.), angle=0., length=1.):
    return dict(center=list(center), angle=float(angle), length=float(length))


def configurations():
    pair = [face((-.4,0)), face((0,.4),90)]
    a=np.deg2rad(37);rot=np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
    rotated=[face(rot@np.array(f['center']), f['angle']+37) for f in pair]
    return [
        dict(name='matched_h01', stage=1, source_dx=.1, target_dx=.1, faces=[face()]),
        dict(name='matched_h02', stage=1, source_dx=.2, target_dx=.2, faces=[face()]),
        dict(name='nested_h005_to_h01', stage=2, source_dx=.05, target_dx=.1, faces=[face()], exact_restriction=True),
        dict(name='nested_h01_to_h02', stage=2, source_dx=.1, target_dx=.2, faces=[face()], exact_restriction=True),
        dict(name='integer_translation', stage=3, source_dx=.1, target_dx=.1, faces=[face((.1,.1))]),
        dict(name='half_translation', stage=3, source_dx=.1, target_dx=.1, faces=[face((.05,.05))]),
        dict(name='rotation_90', stage=4, source_dx=.1, target_dx=.1, faces=[face(angle=90)]),
        dict(name='rotation_37', stage=4, source_dx=.1, target_dx=.1, faces=[face(angle=37)]),
        dict(name='parallel_pair', stage=4, source_dx=.1, target_dx=.1, faces=[face((-.4,-.3)),face((.4,.3))]),
        dict(name='orthogonal_pair', stage=4, source_dx=.1, target_dx=.1, faces=pair),
        dict(name='rotated_pair_37', stage=4, source_dx=.1, target_dx=.1, faces=rotated),
        dict(name='oblique_pair_37', stage=4, source_dx=.1, target_dx=.1, faces=[face((-.4,0)),face((.4*np.cos(a),.4*np.sin(a)),37)]),
    ]


@lru_cache(maxsize=5)
def canonical(robot, dx, expansion):
    axes,op=grid(robot,dx,expansion);ell=terminal(axes,face(length=0.))
    V,stats=finite_reference(ell,op,settings(robot)[1])
    return axes, table(V,axes,robot,settings(robot)[1]), stats


def transport(robot, cfg, axes, ell, expansion=1.):
    src, tab, stats = canonical(robot,cfg['source_dx'],expansion)
    shape=ell.shape;native_axes=[axes[0],axes[1],axes[3]] if robot=='burger' else axes
    out=np.full(ell.size,np.inf);valid_all=np.ones(ell.size,bool)
    offgrid_max=0.;offset_count=0;total=0
    for f in cfg['faces']:
        vals=np.full(ell.size,np.inf);valid=np.zeros(ell.size,bool)
        a=np.deg2rad(f['angle']);c,s=np.cos(a),np.sin(a)
        for low in range(0,ell.size,32768):
            high=min(low+32768,ell.size);ii=np.unravel_index(np.arange(low,high),tuple(map(len,native_axes)))
            st=np.column_stack([ax[ix] for ax,ix in zip(native_axes,ii)])
            x=st[:,0]-f['center'][0];y=st[:,1]-f['center'][1]
            st[:,0]=c*x+s*y;st[:,1]=-s*x+c*y;st[:,-1]-=a
            inside=(abs(st[:,0])<=src[0][-1]+1e-10)&(abs(st[:,1])<=src[1][-1]+1e-10)
            fraction=(st-tab.lo)/tab.dx
            distance=np.max(abs(fraction-np.rint(fraction)),axis=1)
            offgrid_max=max(offgrid_max,float(distance[inside].max()) if inside.any() else 0.)
            offset_count+=int((distance[inside]>1e-9).sum());total+=int(inside.sum())
            if cfg.get('exact_restriction'):
                assert inside.all() and distance.max()<1e-9
                idx=np.rint(fraction).astype(int);idx[:,-1]%=tab.n[-1]
                v=tab.data[tuple(idx.T)]  # no interpolator on this path
                np.testing.assert_allclose(v,tab.interpolate(tab.data,st),rtol=0,atol=2e-13)
                vals[low:high]=v-f['length']/2
            else:
                piece=vals[low:high];piece[inside]=tab.interpolate(tab.data,st[inside])-f['length']/2
            valid[low:high]=inside
        out=np.minimum(out,vals);valid_all &= valid
    # Only use the primitive union where EVERY face is queryable. Else use ell,
    # an explicit valid upper completion, never the production lower fallback.
    out[~valid_all]=ell.ravel()[~valid_all]
    return out.reshape(shape),valid_all.reshape(shape),dict(source_shape=list(tab.data.shape),source_half=float(src[0][-1]),source_solve=stats,offgrid_max=offgrid_max,offgrid_samples=offset_count,queried_samples=total,outside_complete_union=int((~valid_all).sum()),transfer='exact node restriction' if cfg.get('exact_restriction') else 'multilinear; theta periodic; all queries inside table')


def impose_boundary(W,ell):
    W=W.copy();W[[0,-1]]=ell[[0,-1]];W[:,[0,-1]]=ell[:,[0,-1]];return W


def measure(U,J,ell,mask,op):
    d=(U-J)[mask];F=op.step_numpy(U,ell)
    return dict(**metrics(U[mask],J[mask]),below_reference_1e6=int((d < -1e-6).sum()),
                max_lower_violation=float(max(0.,-d.min())),above_terminal_max=float(max(0.,(U-ell)[mask].max())),
                strict_below_terminal_min=int((U[mask]<ell.min()-1e-10).sum()),
                below_terminal_min_max=float(max(0.,ell.min()-U[mask].min())),
                F_up_max=float(max(0.,(F-U)[mask].max())))


def evaluate(robot,cfg,expand_target=1.):
    begin=time.perf_counter();axes,op=grid(robot,cfg['target_dx'],expand_target)
    terms=[terminal(axes,f) for f in cfg['faces']];ell=np.minimum.reduce(terms)
    mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    xy=(abs(axes[0])[:,None]<=1.2+1e-10)&(abs(axes[1])[None,:]<=1.2+1e-10)
    roi=np.broadcast_to(xy[:,:,None,None],op.shape)&mask
    J,sj=op.solve(ell,ell,tol=1e-9,mode='full_f');assert sj['converged']
    Jlong,sl=op.solve(J,ell,tol=0.,budget=200,mode='full_f')
    # Same-grid single-face oracle shares the JOINT XY boundary at EVERY step.
    singles=[];single_stats=[]
    for term in terms:
        a,stats=finite_reference(impose_boundary(term,ell),op,settings(robot)[1]);singles.append(a);single_stats.append(stats)
    oracle=np.minimum.reduce(singles)
    oracle_update,so=op.solve(oracle,ell,tol=1e-9,mode='full_g');assert so['converged']
    raw,valid,transfer=transport(robot,cfg,axes,ell,expansion=expand_target)
    assert valid[roi].all(), 'ROI must never use terminal completion'
    U=impose_boundary(np.minimum(raw,ell),ell)
    W,sw=op.solve(U,ell,tol=1e-9,mode='full_g');assert sw['converged']
    # Source-domain expansion isolates contamination from the finite source box.
    bigger_raw,bigger_valid,big_info=transport(robot,cfg,axes,ell,expansion=expand_target*1.5)
    assert bigger_valid[roi].all()
    bigger_U=impose_boundary(np.minimum(bigger_raw,ell),ell)
    # Same target grid/operator/boundary, only expanded canonical source history.
    bigW,sb=op.solve(bigger_U,ell,tol=1e-9,mode='full_g');assert sb['converged']
    result=dict(robot=robot,config=cfg,target_expansion=expand_target,grid=dict(shape=list(op.shape),half=float(axes[0][-1]),dx=op.dx,dt=op.dt,theta=THETA.tolist(),speeds=axes[2].tolist()),
        horizon=settings(robot)[1],precision='float64',reference=sj,reference_continuation=sl,
        reference_200_sweep_change=float(abs(Jlong-J).max()),reference_200_sweep_roi_change=float(abs(Jlong-J)[roi].max()),
        source=transfer,expanded_source=big_info,terminal_min=float(ell.min()),
        raw_upper_violation_roi=float(max(0.,(raw-ell)[roi].max())),
        oracle=dict(solves=single_stats,initial=measure(oracle,J,ell,roi,op),updated=metrics(oracle_update[roi],J[roi]),solve=so),
        reuse=dict(initial=measure(U,J,ell,roi,op),initial_interior=measure(U,J,ell,mask,op),updated=metrics(W[roi],J[roi]),solve=sw),
        source_boundary_control=dict(raw_roi_change=float(abs(bigger_raw-raw)[roi].max()),updated_roi_change=float(abs(bigW-W)[roi].max()),initial=measure(bigger_U,J,ell,roi,op),updated=metrics(bigW[roi],J[roi]),solve=sb),
        finite_reuse_vs_same_grid_single_min=metrics(raw[roi],oracle[roi]),
        sha256=dict(terminal=digest_array(ell),initializer=digest_array(U),reference=digest_array(J)),seconds=time.perf_counter()-begin)
    kt=12;kv=len(axes[2])//2
    arrays=dict(x=axes[0],y=axes[1],U=U[:,:,kv,kt],reference=J[:,:,kv,kt],updated=W[:,:,kv,kt],oracle=oracle[:,:,kv,kt],ell=ell[:,:,kv,kt],speed=axes[2][kv],heading=THETA[kt],
                roi_initial=U[roi],roi_reference=J[roi],roi_updated=W[roi],roi_oracle=oracle[roi])
    if cfg['stage']==1:
        assert result['finite_reuse_vs_same_grid_single_min']['max_abs']<1e-12
    assert result['oracle']['initial']['max_lower_violation'] < 2e-6
    return result,arrays


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward']);ap.add_argument('--cases',nargs='*');ap.add_argument('--target-expansion-controls',action='store_true');args=ap.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    sources=[Path(__file__),Path('benchmarks/a_primitive_validation.py'),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/primitive_audit.py'),Path('../fast-brt/fast_brt/query.py')]
    provenance=dict(date='2026-12-23',sources={str(p):sha(p) for p in sources})
    for robot in args.robots:
        for cfg in configurations():
            if args.cases and cfg['name'] not in args.cases:continue
            expansions=[1.,1.5] if args.target_expansion_controls and cfg['name'] in ['half_translation','rotation_37','rotated_pair_37'] else [1.]
            for e in expansions:
                key=robot+'_'+cfg['name']+('_larger_target' if e>1 else '');path=OUT/(key+'.json')
                if path.exists():assert json.loads(path.read_text())['provenance']==provenance;continue
                result,arrays=evaluate(robot,cfg,e);result['provenance']=provenance
                np.savez_compressed(OUT/(key+'.npz'),**arrays);write_json(path,result)
                print(key,'lower',result['reuse']['initial']['max_lower_violation'],'strict',result['reuse']['initial']['strict_below_terminal_min'],'post',result['reuse']['updated']['max_abs'],'source-boundary',result['source_boundary_control']['raw_roi_change'],flush=True)
        canonical.cache_clear()
if __name__=='__main__':main()
