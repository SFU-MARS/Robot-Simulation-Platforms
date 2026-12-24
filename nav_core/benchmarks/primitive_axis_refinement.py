"""Separate XY and theta refinement; fixed speed grid and common query states."""
from pathlib import Path
import numpy as np
from benchmarks.a_primitive_validation import terminal, table, query, metrics, meta
from benchmarks.a_theory_validation import write_json, sha
from fast_brt.theory_reference import MonotoneReference
from fast_brt.primitive_audit import finite_reference
OUT = Path('benchmarks/results/experiment_a/primitive_axis_refinement')
CONFIGS = [(0.1,24),(0.1,48),(0.1,96),(0.2,48),(0.05,48),(0.05,96)]

def main():
    OUT.mkdir(parents=True,exist_ok=True); rows=[]
    xy=np.linspace(-1.2,1.2,49);theta=np.linspace(-np.pi,np.pi,24,endpoint=False);angle=np.deg2rad(37.)
    for robot in ('burger','qbot_forward'):
        half,horizon,nv=(3.2,1.,1) if robot=='burger' else (2.4,.8,7)
        speed=np.ones(1) if nv==1 else np.linspace(.125,1,nv)
        common=[xy,xy,theta] if nv==1 else [xy,xy,np.array([.125,.5625,1.]),theta]
        states=np.stack(np.meshgrid(*common,indexing='ij'),axis=-1).reshape(-1,len(common))
        X,Y=np.meshgrid(xy,xy,indexing='ij');sl=[X.ravel(),Y.ravel()]
        if nv>1:sl.append(np.full(X.size,.5625))
        sl.append(np.full(X.size,angle-np.pi/2));slice_states=np.column_stack(sl);records=[]
        for dx,nt in CONFIGS:
            key=f'{robot}_dx{dx}_nt{nt}'
            axes=[np.linspace(-half,half,round(2*half/dx)+1)]*2+[speed,np.linspace(-np.pi,np.pi,nt,endpoint=False)]
            op=MonotoneReference(tuple(map(len,axes)),dx,dx,axes[-1],speed,a_max=1.25 if nv>1 else 0.)
            V,sv=finite_reference(terminal(axes),op,horizon)
            D,sd=finite_reference(terminal(axes,angle,1.),op,horizon)
            tv,td=table(V,axes,robot,horizon),table(D,axes,robot,horizon)
            reuse,direct=query(tv,states,angle,.5),query(td,states)
            D0,_=finite_reference(terminal(axes,0.,1.),op,horizon)
            shift_error=float(np.max(abs(V-.5-D0)));assert shift_error<1e-12
            row=dict(robot=robot,key=key,dx=dx,nt=nt,grid=meta(axes,op,horizon),comparison=metrics(reuse,direct),shift_error=shift_error,canonical_solve=sv,rotated_solve=sd)
            np.savez_compressed(OUT/(key+'.npz'),reuse=reuse,direct=direct,x=xy,y=xy,reuse_slice=query(tv,slice_states,angle,.5).reshape(X.shape),direct_slice=query(td,slice_states).reshape(X.shape))
            records.append(row);print(key,row['comparison'],flush=True)
        fine=np.load(OUT/(records[-1]['key']+'.npz'))
        for row in records:
            data=np.load(OUT/(row['key']+'.npz'))
            row['against_fixed_fine_direct']=metrics(data['reuse'],fine['direct'])
            row['direct_against_fixed_fine_direct']=metrics(data['direct'],fine['direct'])
            row['reuse_against_fixed_fine_reuse']=metrics(data['reuse'],fine['reuse']);rows.append(row)
    write_json(OUT/'summary.json',dict(date='2026-12-23',angle_degrees=37,length=1.,sampling='XY [-1.2,1.2] step .05; 24 theta; QBot v [.125,.5625,1]; all common and no fallback',scope='Finite horizon, float64 reference solver, fixed speed axis; fine direct is a numerical comparison, not continuum truth.',sources={str(p):sha(p) for p in [Path(__file__),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/primitive_audit.py'),Path('../fast-brt/fast_brt/query.py')]},cases=rows))
if __name__=='__main__':main()
