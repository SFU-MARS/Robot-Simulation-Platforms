"""Check raw caps and sufficient counterexamples to ordering, independent of M0 accuracy."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
import numpy as np
from benchmarks.a12_native import read
from benchmarks.a12_warm_update import clamp
from benchmarks.a_theory_validation import digest_array, sha, write_json


def main(run,out):
    if not __debug__ or out.exists():
        raise ValueError('use a fresh output path with assertions enabled')
    rows = {}
    for stage in ('frozen','replay'):
        manifest = read(run/stage/'complete.json')['hashes']
        for path in sorted((run/stage).glob('A1*.npz')):
            meta = path.with_suffix('.json')
            assert sha(meta)==manifest[meta.name]
            m = read(meta)
            with np.load(path) as f:
                raw,ell,j = f['M1'],f['ell'],f['M0']
            seed = clamp(raw,ell)
            assert [digest_array(x) for x in (raw,ell,j,seed)]==[
                m['raw'],m['ell'],m['hashes']['M0'],m['seed']]
            diff = seed[1:-1,1:-1]-j[1:-1,1:-1]
            i = np.unravel_index(np.argmin(seed),seed.shape)
            cap = raw-ell
            rows[path.stem] = dict(seed=m['seed'],floor=float(ell.min()),minimum=float(seed[i]),
                index=list(map(int,i)),raw_cap=float(cap.max()),raw_above=int((cap>0).sum()),
                below_floor=int((seed<ell.min()).sum()),below_ref=int((diff<-1e-8).sum()),
                above_ref=int((diff>1e-8).sum()))
    for stage in ('A10','A11','A12'):
        group = [r for k,r in rows.items() if k.startswith(stage)]
        print(stage,len(group),{s:sum(r[s]>0 for r in group)
              for s in ('raw_above','below_floor','below_ref','above_ref')})
    assert Counter(k[:3] for k in rows)==dict(A10=32,A11=32,A12=15)
    write_json(out,dict(rows=rows,source=sha(Path(__file__))))


if __name__=='__main__':
    ap=ArgumentParser()
    for arg in ('run','out'):
        ap.add_argument('--'+arg,type=Path,required=True)
    main(**vars(ap.parse_args()))
