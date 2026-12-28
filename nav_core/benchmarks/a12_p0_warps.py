"""Count XY warps that actually execute a stencil, outside timing."""
from argparse import ArgumentParser
from pathlib import Path

import numpy as np
from benchmarks.a12_p0_compare import FullFrontier,cases,obs,sha,read,digest_array,write_json


def study(run,library,main,out):
    if not __debug__ or out.exists():
        raise ValueError('Enable assertions and choose a new output')
    reference=read(main/'frontier.json')
    rows={}
    for name in obs.SELECTED:
        _,c,_,data=cases(run,name)
        with FullFrontier(library,c,data[0]['ell'],policy='spatial') as session:
            for s in data:
                key=s['tag']
                h,w,_=session.update(s['plane'])
                ref=reference['rows'][key]
                assert digest_array(w)==ref['check']['hash']
                with np.load(main/(key+'_spatial.npz')) as z:
                    np.testing.assert_array_equal(h[:,:2],z['history'][:,:2])
                active=h[:,2].astype(np.int64)
                assert np.all(active<=active[0]) and np.all(h[:,0]<=32*active)
                # First sweep is dense, so its count excludes padding and boundary-only warps.
                rows[key]=dict(active_warps=int(active.sum()),dense_warps=int(len(active)*active[0]),
                               lanes_used=float(h[:,0].sum()/(32*active.sum())))
    write_json(out,dict(rows=rows,library=sha(library),source=sha(__file__),
                        main=sha(main/'frontier.json')))


if __name__=='__main__':
    ap=ArgumentParser()
    for key in ['run','library','main','out']:
        ap.add_argument('--'+key,type=Path,required=True)
    study(**vars(ap.parse_args()))
