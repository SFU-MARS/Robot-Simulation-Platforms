"""Compact benchmark records and plots. Inputs are read-only, outputs always new."""
from argparse import ArgumentParser
from pathlib import Path
from statistics import median
from shutil import copyfile
import numpy as np
import matplotlib.pyplot as plt

from benchmarks.a12_p0_compare import ARMS, obs, read, sha, write_json


def main(work,out):
    file=work/'main/frontier.json'
    log=read(file)
    assert all(sha(path)==h for path,h in log['inputs'].items())
    assert all(sha(file.parent/f)==h for f,h in log['logs'].items())
    timing=read(work/'density.json')
    probe=read(work/'warps.json')
    assert probe['main']==timing['main']==sha(file)
    assert timing['source']==sha('benchmarks/a12_p0_density.py')
    assert probe['source']==sha('benchmarks/a12_p0_warps.py')
    assert probe['library']==sha(work/'probe/probe.so')
    rows=log['rows']
    assert rows.keys()==probe['rows'].keys()==timing['rows'].keys()
    keys=[k for k,r in rows.items() if r['kind']=='addition']
    assert len(keys)==11
    out.mkdir(exist_ok=False)
    for f in [file,work/'density.json',work/'warps.json']:
        copyfile(f,out/f.name)
    groups={}
    for name in [*obs.SELECTED,'all']:
        ids=[k for k in keys if name=='all' or name in k]
        workset=[rows[k] for k in ids]
        warps=[probe['rows'][k] for k in ids]
        counts=[timing['rows'][k] for k in ids]
        times={m:[v['arms'][m]['median']['wall_ms'] for v in workset] for m in ARMS}
        dense=sum(v['check']['dense_evaluations'] for v in workset)
        active=sum(v['evaluated'] for v in workset)
        changed=sum(v['changed'] for v in workset)
        total_warps=sum(w['dense_warps'] for w in warps)
        used_warps=sum(w['active_warps'] for w in warps)
        ratio=[x/y for x,y in zip(times['gather'],times['spatial'])]
        by_density={m:median(v[m]['median_ms'] for v in counts) for m in ['dense','half','one']}
        assert all(x['half']['evaluations']==x['one']['evaluations'] for x in counts)
        assert all(s['sparse']==s['check']['sweeps']-1 for s in workset)
        groups[name]=dict(cases=len(ids),wall_ms={m:median(ts) for m,ts in times.items()},
            wins=sum(v>1 for v in ratio),speedup=median(ratio),dense=dense,active=active,changed=changed,
            active_fraction=active/dense,changed_fraction=changed/dense,nonempty=used_warps/total_warps,
            lanes=active/(32*used_warps),density_ms=by_density,
            dense_speedup=median(x['dense']['median_ms']/x['half']['median_ms'] for x in counts))
        print(name, {k:round(v,4) for k,v in groups[name].items() if isinstance(v,float)})
    write_json(out/'summary.json',dict(source=sha(__file__),groups=groups))
    fig,(ax,bx)=plt.subplots(1,2,figsize=(11.3,4.6),gridspec_kw={'width_ratios':[1.15,1]})
    ink,blue,green,orange='#243d56','#2979ad','#007c70','#c2602e'
    names=['Burger A09','Burger A15','QBot A04','QBot A15']
    y=np.arange(4)
    for x in [ax,bx]:
        x.set_axisbelow(True)
        x.grid(axis='x',color='#e9eef2')
        x.spines[['top','right','left']].set_visible(False)
        x.set_yticks(y,names)
        x.set_ylim(3.55,-.55)
        x.tick_params(axis='y',length=0)
    for i,(key,col,label) in enumerate([('changed_fraction',orange,'Changed nodes'),
                                        ('active_fraction',green,'Evaluated nodes'),
                                        ('nonempty',blue,'Nonempty warps')]):
        v=[groups[n][key]*100 for n in obs.SELECTED]
        ax.barh(y+(i-1)*.22,v,.19,color=col,label=label)
        for j,a in enumerate(v):
            ax.text(a+1.2,j+(i-1)*.22,f'{a:.1f}%',va='center',fontsize=8)
    ax.set(xlabel='Share of dense sweeps (%)',xlim=(0,108))
    ax.set_title('A   Spatial layout · work retained',loc='left',fontweight='bold',color=ink,pad=13)
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.17),frameon=False,ncol=3,fontsize=8)
    bx.axvline(1,color=ink,lw=1,ls='--')
    for i,(key,col,marker) in enumerate(zip(ARMS[1:],[orange,ink,green,blue],['^','s','o','D'])):
        for j,name in enumerate(obs.SELECTED):
            ts=[rows[k]['arms'] for k in keys if name in k]
            rel=[r[key]['median']['wall_ms']/r['gather']['median']['wall_ms'] for r in ts]
            bx.scatter(rel,[j+(i-1.5)*.17]*len(rel),color=col,marker=marker,s=27,
                       alpha=.85,label=key if j==0 else None)
    bx.set_title('B   Per-update wall time',loc='left',fontweight='bold',color=ink,pad=13)
    bx.set(xlabel='Time / gather     (lower is faster)',xlim=(.70,1.33))
    bx.legend(loc='upper center',bbox_to_anchor=(.5,-.17),frameon=False,ncol=4,fontsize=8,
              columnspacing=.7,handletextpad=.1)
    fig.tight_layout()
    fig.savefig(out/'frontier.png',dpi=166,bbox_inches='tight')
    plt.close(fig)


if __name__=='__main__':
    ap=ArgumentParser()
    ap.add_argument('--work',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    main(**vars(ap.parse_args()))
