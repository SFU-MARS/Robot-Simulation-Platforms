"""Offline support diagnostic. The reference is never an online initializer."""
from argparse import ArgumentParser
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt
from benchmarks.a12_seed_study import samples, obs, methods
from benchmarks.a_theory_validation import write_json, sha


def measure(w,j,region):
    a,b=w[1:-1,1:-1],j[1:-1,1:-1]
    mask=region[1:-1,1:-1]
    u,v=a[mask],b[mask]
    error=np.abs(u-v)
    return dict(nodes=u.size,max_abs=float(error.max(initial=0)),
                changed=int((error>1e-8).sum()),miss=int(((u>0)&(v<=0)).sum()),
                extra=int(((u<=0)&(v>0)).sum()))


def study(run):
    rows={}
    for name in obs.SELECTED:
        last=None
        for key,meta,g,c,p,_,ell,j in samples(run,name):
            if last is not None:
                prev,old=last
                assert (ell<=old).all()
                delta=ell[:,:,0,0]!=old[:,:,0,0]
                assert delta.any()
                dist=distance_transform_edt(~delta,sampling=g.dx[:2]*p.units.length)
                x,y=np.meshgrid(*g.axes()[:2],indexing='ij')
                xy=meta['events'][0]['state'][:2]
                radial=np.hypot(x*p.units.length-xy[0],y*p.units.length-xy[1])
                w=methods.clamp(prev,ell)
                regions={'all':dist>=0,'unchanged_terminal':~delta,
                         'beyond_25cm':dist>.25,'beyond_50cm':dist>.50,
                         'robot_beyond_50cm':radial>.5,'robot_beyond_1m':radial>1.}
                item={k:measure(w,j,m) for k,m in regions.items()}
                item['delta_fraction']=float(delta.mean())
                item['added']=meta['events'][0]['geometry']['added_cells']
                rows[key]=item
                print(key,round(item['delta_fraction'],3),
                      [item[k]['changed'] for k in regions],[item[k]['miss'] for k in regions])
            last=j,ell
    assert len(rows)==11
    return rows


if __name__=='__main__':
    ap=ArgumentParser()
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    write_json(args.out,dict(source=sha(__file__),manifest=sha(args.run/'replay/complete.json'),
                             rows=study(args.run)))
