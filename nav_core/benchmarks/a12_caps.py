"""Separate placed terminal interpolation and representation mismatch on all 79 archives."""
from argparse import ArgumentParser
from pathlib import Path
import numpy as np

from benchmarks.a12_native import read,obs
from benchmarks.a12_methods_audit import problem
from benchmarks.a_theory_validation import digest_array,sha,write_json
from fast_brt.corner import rectangles_plane


def interpolated_terminal(g,v,faces):
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),axis=-1)
    result=np.full(xy.shape[:2],np.inf)
    for k,(center,_,_,beta) in enumerate(faces.rectangles()):
        x,y=np.moveaxis(xy-center,-1,0)
        a,b=np.cos(beta),np.sin(beta)
        x,y=a*x+b*y,-b*x+a*y
        x=np.sign(x)*np.maximum(abs(x)-faces.collapse[k],0.)
        inside=(abs(x)<=v.reliable[0])&(abs(y)<=v.reliable[1])
        f=(np.stack((x,y),axis=-1)-v.lo[:2])/v.dx[:2]
        f=np.clip(f,0.,v.n[:2]-1.)
        base=np.minimum(f.astype(int),v.n[:2]-2)
        u,w=np.moveaxis(f-base,-1,0)
        z=np.zeros_like(x)
        for i,j in [(0,0),(0,1),(1,0),(1,1)]:
            xx,yy=np.moveaxis(v.lo[:2]+v.dx[:2]*(base+[i,j]),-1,0)
            z+=(u if i else 1-u)*(w if j else 1-w)*np.maximum(abs(xx),np.sqrt(v.alpha)*abs(yy))
        outside=np.maximum(np.maximum(abs(x)-v.reach,0),np.sqrt(v.alpha)*np.maximum(abs(y)-v.reach,0))
        result=np.minimum(result,np.where(inside,z,outside)-faces.shift[k])
    return result


def main(run,native,out):
    if not __debug__ or out.exists():
        raise ValueError('new path and assertions required')
    data=obs.load()
    cache={}
    rows={}
    for folder in ('frozen','replay'):
        for path in sorted((run/folder).glob('A1*.npz')):
            meta=read(path.with_suffix('.json'))
            old=read(obs.BASE/(meta['case']+'.json'))
            name=old['robot']
            if name not in cache:
                cache[name]=obs.worker_inputs(name,obs.load_profile(name).sensor.range)
            p,_,v0=cache[name]
            g,_,faces=problem(meta,old,p,v0,data,native)
            with np.load(path) as z:
                raw,ell=z['M1'],z['ell']
            assert digest_array(raw)==meta['raw'] and digest_array(ell)==meta['ell']
            placed=obs.grid_min_value(v0,g,faces).reshape(raw.shape)
            assert digest_array(placed)==meta['raw']
            rect=rectangles_plane(g,faces.rectangles(),v0.alpha)[:,:,None,None]
            interp=interpolated_terminal(g,v0,faces)[:,:,None,None]
            err=raw-ell
            k=np.unravel_index(err.argmax(),ell.shape)
            bad=err>1e-8
            xy=k[:2]+(0,0)
            rows[path.stem]=dict(n=err.size,faces=len(faces),bad=int(bad.sum()),
                inside_cap=int(((raw>0)&(ell<=0)).sum()),
                above_rect=int((raw-rect>1e-8).sum()),
                above_interp_max=float((raw-interp).max()),
                large=int((err>1e-3).sum()),maximum=float(err[k]),index=list(map(int,k)),
                U=float(raw[k]),ell=float(ell[k]),rect=float(rect[xy]),interp=float(interp[xy]),
                geometry_only=int((bad&(raw<=rect)).sum()),
                geometry_max=float(abs(rect-ell).max()))
    assert len(rows)==79
    write_json(out,dict(rows=rows,script=sha(Path(__file__))))


if __name__=='__main__':
    parser=ArgumentParser()
    for k in ('run','native','out'):
        parser.add_argument('--'+k,type=Path,required=True)
    main(**vars(parser.parse_args()))
