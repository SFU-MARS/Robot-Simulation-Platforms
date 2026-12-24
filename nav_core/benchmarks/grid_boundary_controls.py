"""Translate the obstacle AND the entire target grid/boundary together."""
from pathlib import Path
import numpy as np
from benchmarks.primitive_grid_compatibility import OUT,grid,face,terminal,transport,settings
from benchmarks.a_primitive_validation import metrics
from benchmarks.a_theory_validation import write_json,sha
from fast_brt.primitive_audit import finite_reference


def main():
    rows=[]
    for robot in ['burger','qbot_forward']:
        for displacement in [.1,.05]:
            axes,op=grid(robot,.1);axes=[axes[0]+displacement,axes[1]+displacement,axes[2],axes[3]]
            cfg=dict(source_dx=.1,faces=[face((displacement,displacement))],exact_restriction=True)
            ell=terminal(axes,cfg['faces'][0]);U,valid,info=transport(robot,cfg,axes,ell);assert valid.all()
            D,stats=finite_reference(ell,op,settings(robot)[1]);J,sj=op.solve(ell,ell,tol=1e-9,mode='full_f')
            m=metrics(U,D);assert m['max_abs']<1e-12
            rows.append(dict(robot=robot,displacement=displacement,comparison=m,max_lower_violation=float(max(0.,(J-U).max())),max_upper_violation=float(max(0.,(U-ell).max())),source=info,direct=stats,reference=sj))
            print(robot,displacement,m['max_abs'],rows[-1]['max_lower_violation'],flush=True)
    write_json(OUT/'translated_domain_controls.json',dict(cases=rows,sources={str(p):sha(p) for p in [Path(__file__),Path('benchmarks/primitive_grid_compatibility.py'),Path('../fast-brt/fast_brt/theory_reference.py')]}))
if __name__=='__main__':main()
