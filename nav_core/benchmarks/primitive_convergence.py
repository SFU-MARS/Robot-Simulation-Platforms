"""Theory-first convergence traces from actual cached V0 unions.

Raw initializer is never replaced by a direct field. A separately labelled
reference-assisted scalar-lift control tests the ordering hypothesis only.
"""
import argparse
import json
from pathlib import Path
import time
import numpy as np

from benchmarks.a_theory_validation import write_json, sha, digest_array
from benchmarks.primitive_aligned import make_faces
from fast_brt.aligned import PrimitiveFrame, PrimitiveAlignedPatch
from fast_brt.query import PrimitiveV0, Faces
from fast_brt.transfer_diagnostics import canonical_step_query
from nav_core.robots import load_profile, ROBOTS_DIR

OUT = Path('benchmarks/results/experiment_a/primitive_convergence')
PREVIOUS = Path('benchmarks/results/experiment_a/primitive_aligned')
SCHEDULE = [0, 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192]


def diagnostics(W, ell, upper, lower, mask, op):
    F = op.step_numpy(W, ell)
    delta = W-upper
    return dict(max_error_to_upper=float(abs(delta)[mask].max()),
        distance_outside_bracket=float(np.maximum(np.maximum(lower-W, W-upper), 0)[mask].max()),
        lower_gap=float(np.maximum(upper-W, 0)[mask].max()),
        full_F_residual=float(abs(F-W)[mask].max()),
        downward_G_residual=float(np.maximum(W-F, 0)[mask].max()),
        max_upper_violation=float(np.maximum(W-ell, 0)[mask].max()),
        miss=int(((W>=0)&(upper<0)&mask).sum()), extra=int(((W<0)&(upper>=0)&mask).sum()))


def trace(initial, ell, upper, lower, mask, op, label):
    W = initial.copy(); rows = []; sweeps = 0; evaluations = 0; started = time.perf_counter()
    for requested in SCHEDULE:
        if requested:
            old = W
            W, stats = op.solve(W, ell, mode='full_g', tol=0., budget=requested-sweeps)
            assert np.max(W-old) <= 1e-14
            assert np.array_equal(W[[0,-1]], initial[[0,-1]])
            assert np.array_equal(W[:,[0,-1]], initial[:,[0,-1]])
            sweeps += stats['sweeps']; evaluations += stats['evaluations']
        row = dict(sweeps=sweeps, seconds=time.perf_counter()-started,
                   **diagnostics(W,ell,upper,lower,mask,op))
        rows.append(row)
        if requested >= 128: print(' ',label,sweeps,'error',row['max_error_to_upper'],'rF',row['full_F_residual'],flush=True)
        if row['downward_G_residual'] == 0.: break
    return W, dict(trace=rows, evaluations=evaluations, seconds=time.perf_counter()-started,
        stopped_at_float64_G_fixed_point=rows[-1]['downward_G_residual']==0.,
        reached_full_F_tolerance=rows[-1]['full_F_residual']<=1e-10)


def evaluate(robot, name, config, v0, source):
    began=time.perf_counter()
    desired=PrimitiveFrame((1.234,-.789),np.deg2rad(37))
    faces=make_faces(v0,desired,config)
    frame=PrimitiveFrame(tuple(faces.center[0]),float(faces.beta[0]))
    slices=[]
    for d in (0,1):
        mid=int(round(-v0.lo[d]/v0.dx[d])); r=int(round(1.2/v0.dx[d])); slices.append(slice(mid-r,mid+r+1))
    patch=PrimitiveAlignedPatch(v0,frame,slices)
    U,ell,raw,transfers=patch.initialize(faces)
    ell=patch.boundary(ell,U); U=patch.boundary(U,ell)
    old=json.loads((PREVIOUS/(robot+'_'+name+'_primitive.json')).read_text())
    assert digest_array(U)==old['hashes']['initial']
    assert digest_array(ell)==old['hashes']['terminal']
    shape=patch.shape4; U=U.reshape(shape); ell=ell.reshape(shape); op=patch.operator
    mask=np.ones(shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    print('START',robot,name,shape,flush=True)
    upper,su=op.solve(ell,ell,mode='full_f',tol=1e-12,budget=12000)
    print(' upper',su['sweeps'],su['residual_F'],flush=True)
    seed=patch.boundary(np.full(patch.shape,float(ell.min())),ell.reshape(patch.shape)).reshape(shape)
    lower,sl=op.solve(seed,ell,mode='full_f',tol=1e-12,budget=12000)
    print(' lower',sl['sweeps'],sl['residual_F'],flush=True)
    assert su['converged'] and sl['converged']
    bracket=float(abs(upper-lower)[mask].max())
    assert bracket < 1e-8, bracket

    # A scalar diagnostic, not a deployable correction: its calibration uses a
    # cold upper iterate. Actual V0 remains the initializer's source field.
    gap=float(np.maximum(upper-U,0)[mask].max())
    lift=float(np.nextafter(gap+1e-12,np.inf))
    ordered=np.minimum(ell,U+lift)
    ordered=patch.boundary(ordered.reshape(patch.shape),ell.reshape(patch.shape)).reshape(shape)
    assert (ordered-upper)[mask].min() >= 0
    assert (ordered-ell)[mask].max() <= 0
    raw_final,raw_stats=trace(U,ell,upper,lower,mask,op,'cached_union')
    ordered_final,ordered_stats=trace(ordered,ell,upper,lower,mask,op,'ordering_control')
    assert ordered_stats['trace'][-1]['distance_outside_bracket']<1e-8
    assert ordered_stats['reached_full_F_tolerance']

    # Locate a lower-order witness across the COMPLETE calculation domain.
    delta=np.where(mask,lower-U,-np.inf); index=np.unravel_index(np.argmax(delta),shape)
    native_index=index if v0.dims==4 else (index[0],index[1],index[3])
    local=np.array([[a[i] for a,i in zip(patch.axes,native_index)]])
    world=frame.to_world(local)
    pts,inside=v0.local(world,faces); vals,_=v0._face_values(pts,inside,faces)
    winner=int(np.argmin(vals[:,0])); one=Faces(**{k:getattr(faces,k)[winner:winner+1] for k in faces.__dataclass_fields__})
    f=(pts[winner,0]-v0.lo)/v0.dx
    # Same actual winning primitive, two one-step paths: place then propagate
    # versus propagate canonical V0 then place. Only inspect an interior node.
    i,j=index[:2]; neigh=[]
    for dx,dy,dv,dt in [(0,0,0,0),(-1,0,0,0),(1,0,0,0),(0,-1,0,0),(0,1,0,0),(0,0,0,-1),(0,0,0,1),(0,0,-1,0),(0,0,1,0)]:
        ix=(i+dx,j+dy,max(0,min(shape[2]-1,index[2]+dv)),(index[3]+dt)%shape[3])
        ni=ix if v0.dims==4 else (ix[0],ix[1],ix[3])
        neigh.append([axis[k] for axis,k in zip(patch.axes,ni)])
    values=v0.min_value(frame.to_world(np.array(neigh)),one)
    h=values[0];kv,kt=index[2:];cx,cy=op.cx[kv,kt],op.cy[kv,kt]
    proposal=h+abs(cx)*(values[1 if cx<0 else 2]-h)+abs(cy)*(values[3 if cy<0 else 4]-h)+op.bt*(max(values[5],values[6])-h)+op.bv*(max(values[7],values[8])-h)
    q=pts[winner,0];single_ell=max(abs(q[0]),np.sqrt(v0.alpha)*abs(q[1]))-faces.shift[winner]
    place_then_step=float(min(single_ell,proposal))
    step_then_place=float(canonical_step_query(v0,q,op.dt)[0]-faces.shift[winner])
    witness=dict(index=list(map(int,index)),local_state=local[0].tolist(),world_state=world[0].tolist(),
        winner=winner,canonical_state=q.tolist(),off_node_fraction=(f-np.rint(f)).tolist(),
        raw_union=float(U[index]),reference_lower=float(lower[index]),reference_upper=float(upper[index]),
        lower_witness_gap=float(lower[index]-U[index]),winning_primitive_value=float(vals[winner,0]),
        other_values=vals[:,0].tolist(),place_then_step=place_then_step,step_then_place=step_then_place,
        one_step_commutator=place_then_step-step_then_place)
    result=dict(robot=robot,name=name,date='2026-12-23',source=source,
        initial_sha256=digest_array(U.reshape(patch.shape)),terminal_sha256=digest_array(ell.reshape(patch.shape)),
        geometry=config,transfers=transfers,reference_upper=su,reference_lower=sl,
        reference_bracket_width=bracket,scope='complete interior of the fixed aligned domain; frozen cached boundary; all heading/speed nodes',
        raw=raw_stats,ordering_control=ordered_stats,lift=lift,
        lift_role='reference-assisted scalar diagnostic only; not deployable and not a production epsilon',
        ordering_control_min_above_upper=float((ordered-upper)[mask].min()),witness=witness,seconds=time.perf_counter()-began)
    write_json(OUT/(robot+'_'+name+'.json'),result)
    np.savez_compressed(OUT/(robot+'_'+name+'.npz'),x=patch.axes[0],y=patch.axes[1],
        U=U[:,:,index[2],index[3]],raw_final=raw_final[:,:,index[2],index[3]],
        ordered=ordered[:,:,index[2],index[3]],ordered_final=ordered_final[:,:,index[2],index[3]],
        reference=upper[:,:,index[2],index[3]],theta=op.theta[index[3]],speed=op.speeds[index[2]])
    print('DONE',robot,name,'lift',lift,'raw error',raw_stats['trace'][-1]['max_error_to_upper'],
          'ordered error',ordered_stats['trace'][-1]['max_error_to_upper'],'commutator',witness['one_step_commutator'],flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward']);ap.add_argument('--cases',nargs='*');args=ap.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    configs={'single_L1.0':[((0,0),0,1.)],**{n:[((0,0),0,1.),((.4,.4),a,1.)] for n,a in [('parallel',0),('orthogonal',90),('oblique37',37)]}}
    code={str(p):sha(p) for p in [Path(__file__),Path('benchmarks/primitive_aligned.py'),Path('../fast-brt/fast_brt/aligned.py'),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/transfer_diagnostics.py')]}
    for robot in args.robots:
        profile=load_profile(robot);path=ROBOTS_DIR.parent/profile.base_value;v0=PrimitiveV0.load(path)
        source=dict(asset=str(path),sha256=sha(path),code=code)
        for name,config in configs.items():
            if args.cases and name not in args.cases:continue
            result=OUT/(robot+'_'+name+'.json')
            if result.exists():
                assert json.loads(result.read_text())['source']==source,'source changed; archive checkpoint explicitly'
                continue
            evaluate(robot,name,config,v0,source)


if __name__=='__main__':main()
