"""Per-face transfer gap, direct-union controls, reference-free upper envelopes.

The bound API receives cached fields, terminals and the operator only. Direct
and stationary fields below are independent evaluators, never bound inputs.
"""
import argparse,json,math,time
from pathlib import Path
import numpy as np
from nav_core.robots import load_profile,ROBOTS_DIR
from fast_brt.query import PrimitiveV0,Faces
from fast_brt.aligned import PrimitiveFrame,PrimitiveAlignedPatch
from fast_brt.upper_envelope import CachedUpperEnvelope
from fast_brt.primitive_audit import _reference
from benchmarks.primitive_aligned import make_faces
from benchmarks.a_theory_validation import write_json,sha,digest_array

OUT=Path('benchmarks/results/experiment_a/primitive_initializer_bound')
OLD=Path('benchmarks/results/experiment_a/primitive_aligned')
BUDGETS=[8,32,128,256]


def measure(W,J,mask):
    d=(W-J)[mask]
    return dict(max_abs=float(abs(d).max()),mean_abs=float(abs(d).mean()),
        max_lower_gap=float(max(0.,-d.min())),below_1e6=int((d < -1e-6).sum()),
        miss=int(((W>=0)&(J<0)&mask).sum()),extra=int(((W<0)&(J>=0)&mask).sum()))


def evaluate(robot,name,angle,v0,profile,source):
    begin=time.perf_counter();config=[((0,0),0,1.),((.4,.4),angle,1.)]
    faces=make_faces(v0,PrimitiveFrame((1.234,-.789),np.deg2rad(37)),config)
    frame=PrimitiveFrame(tuple(faces.center[0]),float(faces.beta[0]))
    slices=[]
    for d in (0,1):
        c=int(round(-v0.lo[d]/v0.dx[d]));r=int(round(1.2/v0.dx[d]));slices.append(slice(c-r,c+r+1))
    patch=PrimitiveAlignedPatch(v0,frame,slices);op=patch.operator;shape=patch.shape4
    Punion,ell,raw,transfers=patch.initialize(faces)
    ell=patch.boundary(ell,Punion);Punion=patch.boundary(Punion,ell)
    old=json.loads((OLD/(robot+'_'+name+'_primitive.json')).read_text())
    assert digest_array(Punion)==old['hashes']['initial'] and digest_array(ell)==old['hashes']['terminal']
    ell=ell.reshape(shape);U=Punion.reshape(shape);mask=np.ones(shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    local=frame.faces_to_local(faces);X,Y=np.meshgrid(patch.axes[0],patch.axes[1],indexing='ij')
    fields=[];terms=[];direct=[];face_stats=[];snapshots=[]
    steps=int(math.ceil(v0.horizon/op.dt));print('START',robot,name,shape,'direct steps',steps,flush=True)
    for j in range(2):
        if j==0: P=patch.anchor_values(faces.shift[j])
        else:
            one=Faces(**{k:getattr(faces,k)[j:j+1] for k in faces.__dataclass_fields__})
            P=np.empty(np.prod(patch.shape))
            for lo in range(0,P.size,32768):
                hi=min(lo+32768,P.size);P[lo:hi]=v0.min_value(patch.states(lo,hi,world=True),one)
            P=P.reshape(patch.shape)
        x=X-local.center[j,0];y=Y-local.center[j,1];c,s=np.cos(local.beta[j]),np.sin(local.beta[j])
        plane=np.maximum(abs(c*x+s*y),np.sqrt(v0.alpha)*abs(-s*x+c*y))-local.shift[j]
        terminal=np.broadcast_to(plane[:,:,None,None],shape).copy()
        terminal=patch.boundary(terminal.reshape(patch.shape),ell.reshape(patch.shape)).reshape(shape)
        P=patch.boundary(np.minimum(P.reshape(shape),terminal).reshape(patch.shape),ell.reshape(patch.shape)).reshape(shape)
        fields.append(P);terms.append(terminal)
        t=time.perf_counter()
        D=_reference(terminal.ravel().copy(),terminal.ravel(),shape,op.cx,op.cy,op.bt,op.bv,steps).reshape(shape)
        direct.append(D)
        face_stats.append(dict(face=j,scaled_vs_direct=measure(P,D,mask),direct_seconds=time.perf_counter()-t,
            direct_steps=steps,direct_horizon=steps*op.dt,export_horizon=v0.horizon))
        print(' face',j,'max direct-minus-cache',face_stats[-1]['scaled_vs_direct']['max_lower_gap'],flush=True)
    np.testing.assert_allclose(np.minimum.reduce(fields),U,atol=2e-14,rtol=0)

    # All bounds are constructed BEFORE computing any stationary reference.
    bound_unions={};bound_stats=[]
    envelopes=[CachedUpperEnvelope(P,T,op) for P,T in zip(fields,terms)]
    previous=0
    for budget in BUDGETS:
        t=time.perf_counter()
        for env in envelopes:env.advance(budget-previous)
        B=np.minimum(ell,np.minimum(envelopes[0].value,envelopes[1].value));bound_unions[budget]=B.copy()
        correction=(B-U)[mask]
        assert correction.min()>=-3e-14
        bound_stats.append(dict(budget=budget,actual_sweeps=[e.sweeps for e in envelopes],
            total_bound_seconds=sum(e.seconds for e in envelopes),block_seconds=time.perf_counter()-t,
            max_correction=float(correction.max()),mean_correction=float(correction.mean()),
            unchanged_fraction_1e6=float(np.mean(correction<=1e-6)),
            equals_terminal_fraction_1e6=float(np.mean(abs((B-ell)[mask])<=1e-6))))
        previous=budget
        print(' bound',budget,'mean lift',bound_stats[-1]['mean_correction'],'retained',bound_stats[-1]['unchanged_fraction_1e6'],flush=True)
    # Oracle evaluation, never used above.
    J,sj=op.solve(ell,ell,mode='full_f',tol=1e-11,budget=12000)
    low=patch.boundary(np.full(patch.shape,float(ell.min())),ell.reshape(patch.shape)).reshape(shape)
    lower,sl=op.solve(low,ell,mode='full_f',tol=1e-11,budget=12000)
    assert sj['converged'] and sl['converged']
    bracket=float(abs(J-lower)[mask].max());assert bracket<1e-7
    hybrids={}
    for a,b in [(0,0),(1,0),(0,1),(1,1)]:
        H=np.minimum(ell,np.minimum(direct[0] if a else fields[0],direct[1] if b else fields[1]))
        hybrids[str(a)+str(b)]=measure(H,J,mask)
    for row in bound_stats:
        B=bound_unions[row['budget']];row['vs_reference']=measure(B,J,mask)
        row['below_reference_lower_max']=float(np.maximum(lower-B,0)[mask].max())
        assert row['below_reference_lower_max']<1e-12
    Dunion=np.minimum(ell,np.minimum.reduce(direct))
    Wd,sd=op.solve(Dunion,ell,mode='full_g',tol=1e-11,budget=12000)
    B=bound_unions[BUDGETS[-1]]
    Wb,sb=op.solve(B,ell,mode='full_g',tol=1e-11,budget=12000)
    assert sd['converged'] and sb['converged']
    assert max(measure(Wd,J,mask)['max_abs'],measure(Wb,J,mask)['max_abs'])<2e-8
    idx=np.unravel_index(np.argmax(np.where(mask,J-U,-np.inf)),shape)
    witness=dict(index=list(map(int,idx)),cached_faces=[float(P[idx]) for P in fields],
        direct_faces=[float(D[idx]) for D in direct],joint_reference=float(J[idx]),
        bound_faces=[float(e.value[idx]) for e in envelopes],bound_union=float(B[idx]))
    result=dict(robot=robot,name=name,angle=angle,date='2026-12-23',source=source,
        initial_sha256=digest_array(U.reshape(patch.shape)),transfers=transfers,
        grid=patch.contract(profile.units.length,profile.units.time),
        scope='full interior; fixed common cached boundary; no online deadlines or detection',
        faces=face_stats,hybrids=hybrids,hybrid_key='first/second face: 0=actual scaled cache, 1=finite direct evaluator',
        bounds=bound_stats,bound_inputs='actual capped P_i, single-face ell_i with common b, operator, step budget; no direct/reference arrays',
        bound_cost_note='cold-seeded upper-envelope propagation; not an algebraic transfer or a free warm start',
        reference=sj,reference_lower=sl,bracket_width=bracket,witness=witness,
        direct_union_update=dict(solve=sd,error=measure(Wd,J,mask)),
        bounded_union_update=dict(solve=sb,error=measure(Wb,J,mask)),seconds=time.perf_counter()-begin)
    write_json(OUT/(robot+'_'+name+'.json'),result)
    kv,kt=idx[2:]
    np.savez_compressed(OUT/(robot+'_'+name+'.npz'),x=patch.axes[0],y=patch.axes[1],
        U=U[:,:,kv,kt],D=Dunion[:,:,kv,kt],B=B[:,:,kv,kt],updated=Wb[:,:,kv,kt],J=J[:,:,kv,kt],
        P0=fields[0][:,:,kv,kt],P1=fields[1][:,:,kv,kt],D0=direct[0][:,:,kv,kt],D1=direct[1][:,:,kv,kt],
        B0=envelopes[0].value[:,:,kv,kt],B1=envelopes[1].value[:,:,kv,kt],theta=op.theta[kt],speed=op.speeds[kv])
    if name=='oblique37':
        np.savez_compressed(OUT/(robot+'_oblique37_full.npz'),U=U,J=J,lower=lower,B=B,
            P0=fields[0],P1=fields[1],D0=direct[0],D1=direct[1],terminal=ell,updated=Wb)
    print('DONE',robot,name,'hybrids',hybrids,'bound final error',result['bounded_union_update']['error']['max_abs'],flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward']);ap.add_argument('--cases',nargs='+',default=['parallel','orthogonal','oblique37']);args=ap.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    files=[Path(__file__),Path('benchmarks/primitive_aligned.py'),Path('../fast-brt/fast_brt/upper_envelope.py'),Path('../fast-brt/fast_brt/query.py'),Path('../fast-brt/fast_brt/aligned.py'),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/primitive_audit.py')]
    code={str(p):sha(p) for p in files}
    for robot in args.robots:
        profile=load_profile(robot);path=ROBOTS_DIR.parent/profile.base_value;v0=PrimitiveV0.load(path);source=dict(asset=str(path),sha256=sha(path),code=code)
        for name in args.cases:
            angle={'parallel':0,'orthogonal':90,'oblique37':37}[name];dest=OUT/(robot+'_'+name+'.json')
            if dest.exists():
                assert json.loads(dest.read_text())['source']==source;continue
            evaluate(robot,name,angle,v0,profile,source)


if __name__=='__main__':main()
