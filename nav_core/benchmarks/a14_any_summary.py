"""Package the full 297-state paired decision audit with immutable inputs."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import numpy as np

from benchmarks.a14_any import ARMS
from benchmarks.a14_p0_local import RESULTS, digest


def stats(rows):
    byarm={a:{(r['group'],r['case'],r['row']):r for r in rows if r['arm']==a} for a in ARMS}
    assert len(rows)==297*len(ARMS)
    base=byarm['base']
    assert len(base)==297 and all(r.keys()==base.keys() for r in byarm.values())
    assert sum(bool(r['any_pass']) for r in base.values())==98
    for group in ['all','sudden','path']:
        ids=[k for k in base if group in ('all',k[0])]
        for a,data in byarm.items():
            sub=[data[k] for k in ids]
            t=np.array([float(r['partial_ms']) for r in sub])
            yes=[r for r in sub if r['any_pass']]
            exact=[r for r in sub if r['exact']]
            yield dict(group=group,arm=a,n=len(sub),exact=len(exact),exact_unresolved=len(sub)-len(exact),
                       wrong_exact=sum(int(r['wrong_exact']) for r in sub),any_pass=len(yes),
                       missed=len(sub)-len(yes),wrong_any=sum(int(r['wrong_any']) for r in sub),
                       passed_later=sum(int(r['any_pass'])>int(r['full']) for r in yes),
                       passed_by40=sum(float(r['partial_ms'])<=40 for r in yes),
                       new_pass=sum(bool(data[k]['any_pass']) and not base[k]['any_pass'] for k in ids),
                       lost=sum(bool(base[k]['any_pass']) and not data[k]['any_pass'] for k in ids),
                       min_selected_slack=min(float(r['selected_slack']) for r in yes),
                       median_width=np.median([float(r['width']) for r in sub]),
                       median_ms=round(np.median(t),3),p99_ms=round(np.percentile(t,99),3),over40=sum(t>40),
                       median_Mnodes=np.median([float(r['low_Mnodes'])+float(r['high_Mnodes']) for r in sub]))


def pack(src,ref,out):
    with (src/'decisions.csv').open() as f:
        data=list(stats(list(csv.DictReader(f))))
    out.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(src/'decisions.csv',out/'decisions.csv')
    with (out/'summary.csv').open('x') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(data)
    files=[Path('benchmarks',s+'.py') for s in ('a14_any','a14_any_reference','a14_any_summary',
            'a14_query_classes','a14_p0_local','a14_query_simd','a14_refine','a14_shift_audit')]
    files.extend([RESULTS/'manifest.json',RESULTS/'paired.csv',Path('benchmarks/a14_cpu.cpp')])
    manifest=dict(target='cold ell FP32 256 steps, first nonnominal margin choices',arms=ARMS,
                  threads=8,inputs_sha256={str(p):digest(p) for p in files},
                  run_sha256={p.name:digest(p) for p in sorted(src.iterdir()) if p.suffix in ('.cpp','.so','.csv')},
                  references={p.name:digest(p) for p in sorted(ref.glob('*.npz'))})
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print((out/'summary.csv').read_text())


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ('src','ref','out'):
        ap.add_argument('--'+name,required=True,type=Path)
    args=ap.parse_args()
    pack(args.src,args.ref,args.out)
