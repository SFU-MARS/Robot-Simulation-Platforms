"""Measure directional pruning on the fixed spatial layout against dense-verified Previous."""
from argparse import ArgumentParser
from contextlib import ExitStack
from pathlib import Path
from statistics import median
from time import perf_counter
import numpy as np

from benchmarks.a12_p0_compare import cases, obs, FullFrontier, digest_array, read, sha, write_json


def main(run, base, library, out):
    if not __debug__:
        raise RuntimeError('assertions required')
    out.mkdir(exist_ok=False)
    libs={'spatial':base/'gpu3/frontier.so','directional':library}
    source=base/'main/frontier.json'
    reference=read(source)
    assert sha(libs['spatial']) in reference['inputs'].values()
    records={}
    for name in obs.SELECTED:
        _,c,_,data=cases(run,name)
        for rep in range(-1,4):
            with ExitStack() as stack:
                sessions={k:stack.enter_context(FullFrontier(path,c,data[0]['ell'],policy='spatial'))
                          for k,path in libs.items()}
                for idx,item in enumerate(data):
                    tag=item['tag']
                    row=reference['rows'][tag]
                    outputs={}
                    for k in list(libs)[::1 if (rep+idx)%2 else -1]:
                        t=perf_counter()
                        hist,w,stats=sessions[k].update(item['plane'])
                        outputs[k]=((perf_counter()-t)*1000,hist,w,stats)
                    record=records.setdefault(tag,dict(kind=item['kind'],arms={}))
                    orig=outputs['spatial'][1]
                    assert digest_array(orig)==row['history']
                    for k,(wall,h,w,stats) in outputs.items():
                        assert digest_array(w)==row['check']['hash']
                        assert stats['final']['residual_F']==row['check']['full']
                        np.testing.assert_array_equal(h[:,1:],orig[:,1:])
                        assert (h[:,0]<=orig[:,0]).all()
                        entry=record['arms'].setdefault(k,dict(trials=[],eval=int(h[:,0].sum()),
                             changed=int(h[:,1].sum()),hash=digest_array(w),history=digest_array(h)))
                        assert entry['history']==digest_array(h)
                        if rep>=0:
                            entry['trials'].append(wall)
                        else:
                            np.save(out/f'{tag}_{k}.npy',h)
                        if rep==3:
                            entry['ms']=median(entry['trials'])
                    if rep==3:
                        print(tag,[(k,v['eval'],round(v['ms'],2)) for k,v in record['arms'].items()],flush=True)
    files=[*libs.values(), source, Path(__file__),library.with_suffix('.cu'),
           Path('../fast-brt/fast_brt/a12_influence.cuh'),Path('../fast-brt/benchmarks/a12_influence.py')]
    write_json(out/'influence.json',dict(rows=records,inputs={str(f):sha(f) for f in files}))


if __name__=='__main__':
    parser=ArgumentParser()
    for arg in ['run','base','library','out']:
        parser.add_argument('--'+arg,type=Path,required=True)
    main(**vars(parser.parse_args()))
