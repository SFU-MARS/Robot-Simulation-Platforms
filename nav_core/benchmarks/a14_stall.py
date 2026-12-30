"""Check consecutive FP32 terminal iterates at the last full 32-step batch."""
from argparse import ArgumentParser
from contextlib import closing
from pathlib import Path
import numpy as np
from benchmarks.a14_sweep import Dense, inputs, load, digest_array, write_json


def probe(args):
    name='burger_A15'
    _,c,_,_,_=inputs(name)
    planes,_=load(args.locked,name)
    with closing(Dense(args.lib,c.op,32)) as d:
        d.seed(planes[0])
        trace=d.run(29984,2)
        fields=[d.field()]
        for _ in range(4):
            d.run(1,1)
            fields.append(d.field())
    def stats(a,b):
        diff=abs(a-b)
        return dict(changed=int(np.count_nonzero(diff)),maximum=float(diff.max()))
    return dict(case=name,scan=0,first_step=len(trace),min_batch_end=float(trace[31::32].min()),
                hashes=[digest_array(w) for w in fields],
                comparisons=[stats(w,fields[0]) for w in fields[1:]])


if __name__=='__main__':
    ap=ArgumentParser(description=__doc__)
    for k in ['locked','lib','output']:
        ap.add_argument('--'+k,type=Path,required=True)
    args=ap.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    write_json(args.output,probe(args))
