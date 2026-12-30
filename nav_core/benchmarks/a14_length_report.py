"""Summarize sudden-discovery experiments without replacing missing actions with successes."""
from argparse import ArgumentParser
from collections import Counter
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_capsule_bank import GROUPS, ROOT, SCENES, examples
from benchmarks.a14_length_interp import read, sha, write_json

KEYS=('critical','easy','fails','blocked','extra','unsafe','kept')
LABELS={'q4':'QBot 4 cm','q8':'QBot 8 cm','burger':'Burger 1 cm'}


def save(path,rows):
    with path.open('x') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def report(src,out):
    rows=[]
    pooled=[]
    timings=[]
    evidence={}
    lines=(src/'sample.gpu').read_text().splitlines()
    pid=lines[0].split()[1]
    meta=dict(samples=len(lines)-1,others=sorted({p for l in lines[1:] for p in l.split()[1:] if p!=pid}),
              scenes=sha(SCENES),lib=sha(src/'capsule_fixed.so'),sources={},banks={},audit={})
    for name in ('a14_capsule_bank.py','a14_capsule.cu','a14_length_interp.py','a14_length_report.py','a14_starts.cu'):
        meta['sources'][name]=sha(Path('benchmarks')/name)
    for group in GROUPS:
        accum={}
        meta['banks'][group]=read(src/group/'meta.json')
        ix=64 if group=='q4' else 32
        records=[]
        for path,_,_ in examples(group):
            new=src/'paired'/group/path.name
            alternate=ROOT/('cap_xy2' if group=='q4' else 'cap_all')/path.name
            a,b,z=map(read,(path,alternate,new))
            assert a['states']==b['states'] and a['box']==b['box'] and z['source']==sha(path)
            assert a['case']==b['case']==z['case'] and len(a['states'])==300
            records.append(z)
            evidence[group+'/'+path.name]=dict(reference=sha(path),sliding=sha(alternate),interpolated=sha(new))
            for k in [int(t[5:]) for t in a['arms'] if t.startswith('prev_')]:
                for arm,source in [('prev',a),('outer',a),('cap',b),('capsule',z),('ideal',a)]:
                    key=arm+'_'+str(k)
                    s=source['arms'][key]
                    if arm in ('prev','ideal'):
                        assert all(s[t]==z['arms'][key][t]==b['arms'][key][t] for t in KEYS)
                    v={t:s[t] for t in KEYS}
                    assert v['critical']+v['easy']==300
                    accum.setdefault((arm,k),Counter()).update(v)
                    rows.append(dict(group=group,case=path.stem,arm=arm,k=k,**v))
            for arm in ('prev','capsule'):
                t=[r for r in z['timing'] if r['arm']==arm]
                assert len(t)==5
                timings.append(dict(group=group,case=path.stem,arm=arm,k=ix,
                    init_ms=np.median([r['init_ms'] for r in t]),solve_ms=np.median([r['solve_ms'] for r in t]),
                    total_ms=np.median([r['init_ms']+r['solve_ms'] for r in t])))
        assert len(records)==(16 if group=='q4' else 48)
        for (arm,k),v in accum.items():
            pooled.append(dict(group=group,arm=arm,k=k,critical_fail_pct=100*v['fails']/v['critical'],**v))
        meta['audit'][group]=dict(max_interpolation_error=max(r['interpolation_error'] for r in records),
                max_final_change=max(r['delta']['new'] for r in records))
        for arm in ('prev','outer','ideal','cap','capsule'):
            v=accum[arm,ix]
            print(group,arm,ix,round(100*v['fails']/v['critical'],3),*(v[t] for t in ('fails','blocked','extra','unsafe')))
        for arm in ('prev','capsule'):
            times=[r for r in timings if r['group']==group and r['arm']==arm]
            print(group,arm,np.round([np.median([r[t] for r in times]) for t in ('init_ms','solve_ms','total_ms')],3))
    out.mkdir(exist_ok=False,parents=True)
    save(out/'aggregate.csv',pooled)
    save(out/'by_scene.csv',rows)
    save(out/'timing.csv',timings)
    write_json(out/'protocol.json',meta)
    write_json(out/'inputs.json',evidence)
    fig,axes=plt.subplots(1,3,figsize=(13,4.4),layout='constrained')
    for ax,group in zip(axes,('burger','q8','q4')):
        for arm,label,color in [('prev','Previous','#526579'),('outer','Outer','#b56b29'),
                                ('cap','Sliding','#8a50a1'),('capsule','Length interpolation','#067868'),
                                ('ideal','Single box','#306cd0')]:
            series=[r for r in pooled if r['group']==group and r['arm']==arm and r['k']<=256]
            ax.plot([r['k'] for r in series],[r['critical_fail_pct'] for r in series],marker='o',ms=3,
                    lw=2 if arm=='capsule' else 1.25,ls='--' if arm=='outer' else '-',c=color,label=label)
        ax.set(title=LABELS[group],xlabel='Sweeps after insertion',xticks=[0,32,64,128,192,256],ylim=(-1,101))
        ax.grid(axis='y',alpha=.15)
        ax.spines[['top','right']].set_visible(False)
    axes[0].set_ylabel('Failed selections / critical requests (%)')
    axes[0].legend(fontsize=8,frameon=False,loc='upper right')
    fig.suptitle('Sudden discovery   /   no-action counts reported separately')
    fig.savefig(out/'sudden.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    for k in ('src','out'):
        parser.add_argument('--'+k,type=Path,required=True)
    report(**vars(parser.parse_args()))
