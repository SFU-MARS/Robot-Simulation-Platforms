"""Independent ascending lower iterates for grid-compatibility ordering witnesses."""
import argparse,json
from pathlib import Path
import numpy as np
from benchmarks.primitive_grid_compatibility import OUT,grid,terminal,impose_boundary
from benchmarks.a_theory_validation import write_json,sha


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--robots',nargs='+',default=['burger','qbot_forward']);a=ap.parse_args()
    selected=['nested_h005_to_h01','half_translation','rotation_37','rotated_pair_37']
    rows=[]
    for robot in a.robots:
        for name in selected:
            key=robot+'_'+name;d=json.loads((OUT/(key+'.json')).read_text());cfg=d['config'];axes,op=grid(robot,cfg['target_dx'])
            ell=np.minimum.reduce([terminal(axes,f) for f in cfg['faces']]);low=impose_boundary(np.full(op.shape,ell.min()),ell)
            assert np.min(op.step_numpy(low,ell)-low)>=-1e-13
            L,stats=op.solve(low,ell,tol=1e-10,budget=30000,mode='full_f')
            xy=(abs(axes[0])[:,None]<=1.2+1e-10)&(abs(axes[1])[None,:]<=1.2+1e-10);roi=np.broadcast_to(xy[:,:,None,None],op.shape)
            z=np.load(OUT/(key+'.npz'));J=z['roi_reference'];U=z['roi_initial'];lo=L[roi]
            assert np.max(lo-J)<1e-7
            gap=lo-U;worst=int(np.argmax(gap));rows.append(dict(id=key,solve=stats,
                max_bracket_width_roi=float((J-lo).max()),min_bracket_width_roi=float((J-lo).min()),
                below_lower_iterate_1e6=int((gap>1e-6).sum()),max_U_below_lower_iterate=float(max(0.,gap.max())),
                witness=dict(roi_flat_index=worst,U=float(U[worst]),lower_iterate=float(lo[worst]),upper_iterate=float(J[worst])),
                theorem='Exact arithmetic: ell.min() with joint boundary <= J; monotone F preserves this lower bound at every finite step. Float64 arithmetic is not interval-certified.'))
            print(key,rows[-1],flush=True)
    write_json(OUT/('brackets_'+('_'.join(a.robots))+'.json'),dict(cases=rows,sources={str(p):sha(p) for p in [Path(__file__),Path('benchmarks/primitive_grid_compatibility.py'),Path('../fast-brt/fast_brt/theory_reference.py')]}))
if __name__=='__main__':main()
