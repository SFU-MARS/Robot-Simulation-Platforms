"""Extend the mirror 45 degree Burger test and measure sensitivity to grid phase."""
from argparse import ArgumentParser
from pathlib import Path
import numpy as np
from benchmarks.a12_gap import pair, compare, full, grid, obs, CudaJacobi, rectangles_plane, sha, write_json


def main(library,out):
    if not __debug__ or out.exists():
        raise ValueError('new path and assertions required')
    gpu=CudaJacobi(library)
    g,c,p,_=grid('burger_A15')
    _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
    result=[]
    for gap in (1.6,2.,2.2,2.4,2.6,2.8,3.,3.5,4.,4.2,5.,6.):
        for shift in (0.,.5):
            faces=pair(v0,45,gap)
            for f in faces:
                f.center+=shift*g.dx[:2]
            planes=[rectangles_plane(g,f.rectangles(),v0.alpha) for f in faces]
            fields=[]
            for plane in planes+[np.minimum(*planes)]:
                ell,j,low=full(gpu,c,plane)
                assert abs(j-low).max()<=1e-8
                fields.append(j)
            union=np.minimum(*fields[:2])
            item=compare(union,fields[2])
            item.update(gap=gap,gap_m=p.units.length*gap,phase=shift,
                        residual=float(abs(c.op.step_numpy(union,ell)-union).max()))
            result.append(item)
            print(gap,shift,item['miss'],item['strict'],flush=True)
    write_json(out,dict(rows=result,source=sha(Path(__file__))))


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ('library','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    main(**vars(ap.parse_args()))
