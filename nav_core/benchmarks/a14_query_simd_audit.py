"""Compare the same FP32 interval experiment compiled with two forms of min/max."""
import argparse
import csv
from pathlib import Path
import numpy as np


def read(path):
    with path.open() as stream:
        rows=list(csv.DictReader(stream))
    data={(r['group'],r['case'],int(r['row'])):r for r in rows}
    assert len(rows)==len(data)==859
    return data


def audit(scalar,vector,out):
    a,b=read(scalar),read(vector)
    assert a.keys()==b.keys()
    timing={'partial_ms','kernel_ms'}
    for k in a:
        assert a[k].keys()==b[k].keys()
        for name in a[k].keys()-timing:
            if a[k][name]!=b[k][name]:
                raise ValueError((k,name,a[k][name],b[k][name]))
        assert b[k]['wrong']=='0'
    stats=[]
    for group in ('sudden','path','all'):
        keys=[k for k in a if group in ('all',k[0])]
        def field(dataset,name):
            return np.array([float(dataset[k][name]) for k in keys])
        for tag,data in [('scalar',a),('simd',b)]:
            t=field(data,'partial_ms')
            assert np.isfinite(t).all() and min(t)>0
            stats.append(dict(group=group,build=tag,n=len(keys),
                              resolved=sum(bool(data[k]['shared']) for k in keys),
                              new=sum(bool(data[k]['shared']) and not data[k]['shift'] for k in keys),
                              lost=sum(bool(data[k]['shift']) and not data[k]['shared'] for k in keys),
                              shift_width_p50=np.median(field(data,'shift_width')),
                              local_width_p50=np.median(field(data,'width')),
                              p50_ms=round(np.median(t),3),p99_ms=round(np.percentile(t,99),3),
                              max_ms=round(max(t),3),over40=sum(t>40)))
    with out.open('x') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(stats[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(stats)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--scalar',type=Path,required=True)
    ap.add_argument('--simd',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    audit(args.scalar,args.simd,args.out)
