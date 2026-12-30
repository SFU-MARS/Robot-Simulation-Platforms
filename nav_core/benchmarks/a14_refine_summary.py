"""Aggregate equal-work allocation experiments. Resolved base rows are carried forward."""
import argparse
import csv
import json
from pathlib import Path
import shutil

import numpy as np

from benchmarks.a14_refine import ARMS, OLD, RESULTS, digest


def assemble(rows):
    actions={arm:{} for arm in ARMS}
    for r in rows:
        key=(r['group'],r['case'],r['row'])
        assert key not in actions[r['arm']]
        actions[r['arm']][key]=r
    base=actions['base']
    pending={k for k,r in base.items() if not r['shared']}
    assert len(base)==859 and len(pending)==480
    for arm in ARMS[1:]:
        subset=actions[arm]
        assert set(subset)==pending
        for k in pending:
            row=subset[k]
            assert row['Mnodes']==actions['uniform'][k]['Mnodes']
            assert float(row['width'])<=float(base[k]['width'])+1.e-12
        actions[arm]={**base,**subset}
    return actions


def aggregate(rows):
    actions=assemble(rows)
    for group in ['all','sudden','path']:
        for branch in ['all','nominal','margin','fallback']:
            for arm in ARMS:
                subset=[r for r in actions[arm].values() if group in ('all',r['group'])
                        and branch in ('all',r['branch'])]
                retry=[r for r in subset if r['arm']!='base']
                resolved=[r for r in subset if r['shared']]
                yes=[r for r in subset if r['any_pass']]
                total=np.array([float(r['total_ms']) for r in subset])
                ms=np.array([float(r['partial_ms']) for r in retry])
                yield dict(group=group,branch=branch,arm=arm,n=len(subset),
                           resolved=len(resolved),unresolved=len(subset)-len(resolved),
                           wrong=sum(int(r['wrong']) for r in subset),
                           resolved_changes=sum(int(r['changed']) for r in resolved),
                           any_pass=len(yes),any_only=sum(not r['shared'] for r in yes),
                           later_pass=sum(r['any_pass']!=r['full'] for r in yes),
                           chosen_only=sum(r['blocker']=='chosen' for r in subset),
                           earlier_only=sum(r['blocker']=='earlier' for r in subset),
                           both=sum(r['blocker']=='both' for r in subset),
                           retry=len(retry),retry_median_ms=round(np.median(ms),3) if len(ms) else None,
                           retry_p99_ms=round(np.percentile(ms,99),3) if len(ms) else None,
                           median_ms=round(np.median(total),3),p99_ms=round(np.percentile(total,99),3),
                           over40=sum(total>40),median_width=round(np.median([float(r['width']) for r in subset]),8))


def compare(rows):
    arms=assemble(rows)
    output=[]
    for branch in ['all','nominal','margin','fallback']:
        pairs=[(u,arms['directed'][k]) for k,u in arms['uniform'].items()
               if u['arm']=='uniform' and branch in ('all',u['branch'])]
        item=dict(branch=branch,retries=len(pairs))
        for name in ('shared','any_pass'):
            item[name+'_only_directed']=sum(bool(d[name]) and not u[name] for u,d in pairs)
            item[name+'_only_uniform']=sum(bool(u[name]) and not d[name] for u,d in pairs)
        item['narrower_directed']=sum(float(d['width'])<float(u['width']) for u,d in pairs)
        item['narrower_uniform']=sum(float(u['width'])<float(d['width']) for u,d in pairs)
        item['median_Mnodes']=np.median([float(u['Mnodes']) for u,d in pairs])
        output.append(item)
    return output


def package(src,out):
    path=src/'decisions.csv'
    with path.open() as f:
        rows=list(csv.DictReader(f))
    stats=list(aggregate(rows))
    files=[Path('benchmarks',name+'.py') for name in
           ('a14_refine','a14_refine_summary','a14_p0_local','a14_shift_audit',
            'a14_window','a14_query_simd','a14_query_classes')]
    files.extend([OLD,RESULTS/'manifest.json',RESULTS/'paired.csv',Path('benchmarks/a14_cpu.cpp')])
    manifest=dict(target='cold ell FP32 256-step full grid',threads=8,base=[2,1],uniform=[7,2],
                  added_speed_layers=1,maximum_shift=4,
                  inputs_sha256={str(p):digest(p) for p in files},
                  run_sha256={p.name:digest(p) for p in sorted(src.iterdir())
                              if p.suffix in ('.cpp','.so','.csv')})
    out.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(path,out/path.name)
    with (out/'summary.csv').open('x') as f:
        writer=csv.DictWriter(f,fieldnames=list(stats[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(stats)
    comparison=compare(rows)
    with (out/'comparison.csv').open('x') as f:
        writer=csv.DictWriter(f,fieldnames=list(comparison[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(comparison)
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('\n'.join((out/'summary.csv').read_text().splitlines()[:13]))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',required=True,type=Path)
    ap.add_argument('--out',required=True,type=Path)
    args=ap.parse_args()
    package(args.src,args.out)
