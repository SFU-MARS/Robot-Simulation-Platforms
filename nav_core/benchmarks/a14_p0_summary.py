"""Package the complete 859-row P0 run without overwriting earlier results."""
import argparse
import csv
import json
import platform
import shutil
import subprocess
from pathlib import Path

import numpy as np

from benchmarks.a14_p0_local import BASELINE, FLAGS, K, RESULTS, SOURCE, digest, records


def summarize(rows):
    for group in ('sudden','path','all'):
        subset=[r for r in rows if group in ('all',r['group'])]
        def col(name):
            return np.array([float(r[name]) if r[name] else np.nan for r in subset])
        chosen,other,ref=col('shared'),col('separate'),col('full')
        yes=np.isfinite(chosen)
        known=np.isfinite(col('shift'))
        changed=ref!=col('naive')
        ms=col('partial_ms')
        width=col('width')
        assert np.array_equal(yes & (chosen!=ref),col('wrong')!=0)
        assert np.all(~np.isfinite(other) | (other==chosen))
        assert np.all(np.isfinite(ms)) and np.all(width>=0)
        yield dict(group=group,n=K,samples=len(subset),nominal=sum(ref==0),
                   intervention=sum(ref>0),abstain=sum(ref<0),shared=sum(yes),
                   separate=sum(np.isfinite(other)),nominal_resolved=sum(yes & (ref==0)),
                   intervention_resolved=sum(yes & (ref>0)),unresolved=sum(~yes),
                   wrong=sum(yes & (chosen!=ref)),direct_mismatch=sum(changed),
                   resolved_mismatch=sum(changed & yes),gained=sum(yes & ~known),lost=sum(~yes & known),
                   narrower=sum(width<col('shift_width')),median_width=round(np.median(width),8),
                   median_shift_width=round(np.median(col('shift_width')),8),
                   median_ms=round(np.median(ms),2),p99_ms=round(np.percentile(ms,99),2),
                   max_ms=round(ms.max(),2),over40=sum(ms>40))


def package(src,out):
    data=src/'decisions.csv'
    with data.open() as f:
        rows=list(csv.DictReader(f))
    expected=records(RESULTS/'paired.csv','K')
    assert len(rows)==len(expected)==859
    assert {(r['group'],r['case'],int(r['row'])) for r in rows}==expected.keys()
    for r in rows:
        ref=expected[r['group'],r['case'],int(r['row'])]
        assert int(r['steps'])==K and ref['full']==r['full'] and ref['window']==r['naive']
    stats=list(summarize(rows))
    files=[Path('benchmarks',name) for name in
           ('a14_p0_local.py','a14_p0_summary.py','a14_shift_audit.py','a14_window.py')]
    files.extend([BASELINE,RESULTS/'manifest.json',RESULTS/'paired.csv',SOURCE])
    manifest=dict(target='cold ell FP32 256-step full grid',threads=8,margin=[2,1],
                  compiler=subprocess.check_output(['g++','--version'],text=True).splitlines()[0],
                  flags=FLAGS,python=platform.python_version(),numpy=np.__version__,
                  inputs_sha256={str(p):digest(p) for p in files},
                  run_sha256={p.name:digest(p) for p in sorted(src.iterdir())
                              if p.suffix in ('.cpp','.so','.csv')})
    out.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(data,out/data.name)
    with (out/'summary.csv').open('x') as f:
        writer=csv.DictWriter(f,fieldnames=list(stats[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(stats)
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print((out/'summary.csv').read_text())


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',required=True,type=Path)
    ap.add_argument('--out',required=True,type=Path)
    args=ap.parse_args()
    package(args.src,args.out)
