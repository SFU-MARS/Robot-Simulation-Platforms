"""P3 controlled two-face experiment. Distances are between represented rectangles."""
from argparse import ArgumentParser
from pathlib import Path
import numpy as np

from benchmarks.a12_native import grid,obs
from benchmarks.a12_methods import CudaJacobi
from benchmarks.a12_motion import full
from benchmarks.a_theory_validation import digest_array,sha,write_json
from fast_brt.corner import rectangles_plane

GAPS=(0.,.1,.2,.4,.6,1.,1.6,2.)
ANGLES=(0,45,90)


def pair(v0,angle,gap):
    # Mirror across the X axis. The closest corners have equal x.
    beta=np.deg2rad([angle,-angle])
    tangent=np.column_stack((np.cos(beta),np.sin(beta)))
    normal=np.column_stack((-tangent[:,1],tangent[:,0]))
    half=.8
    assert v0.l_min<=2*half<=v0.l_ref
    width=half/np.sqrt(v0.alpha)
    offset=gap/2+half*abs(tangent[0,1])+width*abs(normal[0,1])
    centers=np.array([[0.,offset],[0.,-offset]])
    middle=centers+normal*width
    return [v0.place([m-half*t],[m+half*t],[n]) for m,t,n in zip(middle,tangent,normal)]


def compare(w,j):
    a=w[1:-1,1:-1]
    b=j[1:-1,1:-1]
    leak=(a>0)&(b<=0)
    worst=np.minimum(a,-b)
    index=np.unravel_index(np.argmax(worst),a.shape)
    return dict(n=a.size,miss=int(leak.sum()),
                extra=int(((a<=0)&(b>0)).sum()),strict=int((worst>1e-8).sum()),
                peak=float(worst[index]),index=[int(i)+(d<2) for d,i in enumerate(index)],
                values=[float(a[index]),float(b[index])],
                by_speed=leak.sum(axis=(0,1,3)).tolist(),max_abs=float(abs(a-b).max()))


def run(library,out):
    if not __debug__:
        raise RuntimeError('enable assertions')
    out.mkdir(exist_ok=False)
    gpu=CudaJacobi(library)
    rows=[]
    for name in ['burger_A15','qbot_forward_A15']:
        g,c,p,_=grid(name)
        _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
        assert np.allclose(g.center,0.,atol=1e-13,rtol=0)
        for angle in ANGLES:
            for gap in GAPS:
                faces=pair(v0,angle,gap)
                planes=[rectangles_plane(g,f.rectangles(),v0.alpha) for f in faces]
                raw=[obs.grid_min_value(v0,g,f).reshape(c.op.shape) for f in faces]
                fields=[]
                checks=[]
                for plane in planes+[np.minimum(*planes)]:
                    ell,j,low=full(gpu,c,plane)
                    width=float(abs(j-low).max())
                    res=float(abs(c.op.step_numpy(j,ell)-j).max())
                    assert width<=1e-8 and res<=1e-10 and (j<=ell).all()
                    fields.append(j)
                    checks.append(dict(ell=digest_array(ell),field=digest_array(j),width=width,res=res))
                union=np.minimum(*fields[:2])
                joint=fields[-1]
                assert (joint-union).max()<=1e-8
                r=dict(robot=p.name,angle=angle,gap=gap,gap_m=gap*p.units.length,
                       speeds=c.op.speeds.tolist(),length_m=p.units.length*1.6,checks=checks,
                       single=[compare(u,j) for u,j in zip(raw,fields)],
                       ideal=compare(union,joint),raw=compare(np.minimum(*raw),joint),
                       residual=float(abs(c.op.step_numpy(union,ell)-union).max()))
                rows.append(r)
                write_json(out/f'{p.name}_{angle}_{gap}.json',r)
                print(name,angle,gap,r['ideal']['miss'],r['ideal']['strict'],r['raw']['miss'],flush=True)
    write_json(out/'gap.json',dict(rows=rows,script=sha(Path(__file__)),gpu=sha(library)))


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ('library','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    run(**vars(ap.parse_args()))
