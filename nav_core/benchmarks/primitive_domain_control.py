"""Domain expansion control for P2 finite-horizon rotation; same grid spacing."""
from pathlib import Path
import numpy as np
from benchmarks.a_primitive_validation import grid,terminal,table,query,metrics,OUT
from benchmarks.a_theory_validation import write_json,sha
from fast_brt.theory_reference import MonotoneReference
from fast_brt.primitive_audit import finite_reference

records=[]
for robot in ['burger','qbot_forward']:
    axes,op=grid(robot,1);dx=op.dx;half=axes[0][-1]*1.5
    n=int(round(2*half/dx))+1;axes[0]=axes[1]=np.linspace(-half,half,n)
    op=MonotoneReference(tuple(map(len,axes)),dx,dx,axes[-1],axes[2],a_max=op.a_max)
    T=1. if robot=='burger' else .8;angle=np.deg2rad(37)
    V,sv=finite_reference(terminal(axes),op,T);D,sd=finite_reference(terminal(axes,angle,1.),op,T)
    xy=np.linspace(-1.2,1.2,49);theta=np.linspace(-np.pi,np.pi,24,endpoint=False)
    ca=[xy,xy,theta] if robot=='burger' else [xy,xy,np.array([.125,.5625,1.]),theta]
    states=np.stack(np.meshgrid(*ca,indexing='ij'),axis=-1).reshape(-1,len(ca))
    R=query(table(V,axes,robot,T),states,angle,.5);J=query(table(D,axes,robot,T),states)
    with np.load(OUT/(robot+'_p2_h1_a37.npz')) as z:
        record=dict(robot=robot,half=half,shape=list(op.shape),dx=dx,rotation=37,
                    reuse_change=metrics(R,z['common_reuse'].ravel()),direct_change=metrics(J,z['common_direct'].ravel()),
                    solves=[sv,sd])
    records.append(record);print(record,flush=True)
write_json(OUT/'domain_control.json',dict(cases=records,source_sha256=sha(Path(__file__))))
