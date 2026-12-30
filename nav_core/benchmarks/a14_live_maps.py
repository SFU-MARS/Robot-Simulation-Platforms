"""Generate a frozen held-out matrix before running the live controller."""
import argparse
import json
from pathlib import Path
from benchmarks.a14_heldout import make
from benchmarks.a14_popup import make as event_for
from benchmarks.a14_query_starts import LIB


def suite(seeds=(2029,2030)):
    for seed in seeds:
        for k,j in [('S',14),('S',13),('C',0),('S',0)]:
            reasons=[]
            for i in range(j,j+1 if j else 12):
                c=make((k,seed,'qbot_forward',i))
                if 'failed' in c:
                    reasons.append(c)
                    continue
                ev=dict(case=c['id'],box=0,scan=0) if j else event_for(c,LIB,8.)
                if ev:
                    yield dict(scene=c,event=ev,skipped=reasons)
                    break
                reasons.append(c['id'])
            else:
                raise ValueError(reasons)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--seeds',type=int,nargs='+',default=[2029,2030])
    args=ap.parse_args()
    data=[]
    for item in suite(args.seeds):
        print(item['event'],flush=True)
        data.append(item)
    with args.out.open('x') as f:
        json.dump(data,f,allow_nan=False,indent=1)
