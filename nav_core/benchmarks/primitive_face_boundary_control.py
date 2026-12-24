"""Separate single-face transfer discrepancy from the common joint boundary.

Diagnostic direct solves only; no initializer or bound construction changes.
"""
import argparse,json,math,time
from pathlib import Path
import numpy as np
from nav_core.robots import load_profile,ROBOTS_DIR
from fast_brt.query import PrimitiveV0,Faces
from fast_brt.aligned import PrimitiveFrame,PrimitiveAlignedPatch
from fast_brt.primitive_audit import _reference
from benchmarks.primitive_aligned import make_faces
from benchmarks.primitive_initializer_bound import measure
from benchmarks.a_theory_validation import write_json,sha

OUT=Path('benchmarks/results/experiment_a/primitive_initializer_bound')


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward']);args=ap.parse_args()
    for robot in args.robots:
        profile=load_profile(robot);asset=ROBOTS_DIR.parent/profile.base_value;v0=PrimitiveV0.load(asset)
        faces=make_faces(v0,PrimitiveFrame((1.234,-.789),np.deg2rad(37)),[((0,0),0,1.),((.4,.4),37,1.)])
        frame=PrimitiveFrame(tuple(faces.center[0]),float(faces.beta[0]));slices=[]
        for d in (0,1):
            c=int(round(-v0.lo[d]/v0.dx[d]));r=int(round(1.2/v0.dx[d]));slices.append(slice(c-r,c+r+1))
        patch=PrimitiveAlignedPatch(v0,frame,slices);op=patch.operator;shape=patch.shape4
        local=frame.faces_to_local(faces);X,Y=np.meshgrid(patch.axes[0],patch.axes[1],indexing='ij')
        mask=np.ones(shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
        roi=np.broadcast_to(((abs(X)<=.6+1e-9)&(abs(Y)<=.6+1e-9))[:,:,None,None],shape)&mask
        rows=[];steps=int(math.ceil(v0.horizon/op.dt))
        for j in range(2):
            one=Faces(**{k:getattr(faces,k)[j:j+1] for k in faces.__dataclass_fields__})
            P=np.empty(np.prod(patch.shape))
            for lo in range(0,P.size,32768):
                hi=min(lo+32768,P.size);P[lo:hi]=v0.min_value(patch.states(lo,hi,world=True),one)
            P=P.reshape(shape)
            x=X-local.center[j,0];y=Y-local.center[j,1];c,s=np.cos(local.beta[j]),np.sin(local.beta[j])
            plane=np.maximum(abs(c*x+s*y),np.sqrt(v0.alpha)*abs(-s*x+c*y))-local.shift[j]
            T=np.broadcast_to(plane[:,:,None,None],shape).copy();P=np.minimum(P,T)
            T=patch.boundary(T.reshape(patch.shape),P.reshape(patch.shape)).reshape(shape)
            t=time.perf_counter();D=_reference(T.ravel().copy(),T.ravel(),shape,op.cx,op.cy,op.bt,op.bv,steps).reshape(shape)
            rows.append(dict(face=j,relative_angle=[0,37][j],full_interior=measure(P,D,mask),roi=measure(P,D,roi),seconds=time.perf_counter()-t))
            print(robot,j,rows[-1],flush=True)
        write_json(OUT/(robot+'_own_boundary_control.json'),dict(robot=robot,date='2026-12-23',asset_sha256=sha(asset),
            source_sha256=sha(__file__),boundary='each single face freezes its own capped cached boundary; NOT the common boundary used in main union theorem',
            steps=steps,horizon=steps*op.dt,faces=rows))


if __name__=='__main__':main()
