"""Summarize the archived fixed-K, ell-start window audit. Run from nav_core."""
from argparse import ArgumentParser
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def summarize(src):
    with (src/'paired.csv').open() as f:
        data = list(csv.DictReader(f))
    times = (16, 64, 128, 256)
    assert len(data) == (576+283)*len(times)*2
    assert all(int(r['archive_same']) and float(r['archive_abs']) < 1e-6 for r in data)
    report = []
    for group, count in (('sudden',576), ('path',283)):
        for k in times:
            for m, mt in ((2,1), (8,2)):
                rows = [r for r in data if r['group']==group and int(r['K'])==k and int(r['m'])==m and int(r['mt'])==mt]
                assert len(rows) == len(set((r['case'],r['row']) for r in rows)) == count
                sums = {key:sum(int(r[key]) for r in rows) for key in ('changed','fails_rule','lost_rule','sign_change')}
                delta = np.array([[float(r['min_delta']),float(r['max_delta'])] for r in rows])
                err = np.abs(delta).max(1)
                report.append(dict(group=group,K=k,m=m,mt=mt,N=count,**sums,
                                   max_abs=max(err),p99_abs=np.percentile(err,99),min_signed=delta.min(),
                                   max_slack=max(float(r['max_slack_abs']) for r in rows),
                                   max_node=max(float(r['max_node_abs']) for r in rows)))
    with (src/'summary.csv').open('x') as f:
        writer = csv.DictWriter(f,fieldnames=list(report[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(report)
    return report


def draw(src,report):
    navy,teal,rust = '#102d43','#00776e','#b44927'
    fig,ax = plt.subplots(1,3,figsize=(13.2,4.4),gridspec_kw={'width_ratios':[1.28,1,1]})
    fig.subplots_adjust(left=.055, right=.985, bottom=.22, top=.72, wspace=.26)
    fig.text(.035,.90,'When does a query window change the action?',fontsize=18,weight='bold',color=navy)
    fig.text(.036,.82,'Left: analytical advection example     /     Right: QBot 4 cm, identical terminal and sweep count, two window margins',fontsize=11,color=navy)
    a=ax[0]
    for s in range(3):
        for j in range(s+1):
            for t in (j,j+1):
                a.plot([s,s+1],[j,t],color=rust if t==3 else '#aac3d1',lw=2,zorder=1)
    for s in range(4):
        for j in range(s+1):
            a.scatter(s,j,s=72,c=rust if j==3 else navy,zorder=2)
    a.fill_between([0,3],[0,0],[0,1.5],color='#d6eee9',alpha=.55,zorder=0)
    a.plot([0,3],[0,1.5],color=teal,ls='--',lw=2)
    a.axhline(2.5,color=rust,ls=':',lw=1)
    a.text(.05,2.72,'Omitted node at 3h',color=rust,weight='bold',fontsize=10)
    a.text(1.22,.21,'Physical travel',color=teal,fontsize=10)
    a.set(xticks=range(4),xticklabels=['Query','1','2','3'],yticks=range(4),yticklabels=['0','h','2h','3h'],
          xlabel='Steps back through the stencil',ylim=(-.18,3.3))
    a.set_title('Numerical dependencies',color=navy,weight='bold')
    for a,group,title in zip(ax[1:],('sudden','path'),('Sudden discovery  /  576','Path samples  /  283')):
        for m,x,c in [(2,-.18,navy),(8,.18,teal)]:
            vals = [r['changed'] for r in report if r['m']==m and r['group']==group]
            bars=a.bar(np.arange(4)+x,vals,width=.34,color=c,label='(2, 1)' if m==2 else '(8, 2)')
            a.bar_label(bars,fontsize=9,padding=2,color=c)
        a.set(xticks=range(4),xticklabels=['16','64','128','256'],xlabel='Sweeps K')
        a.set_ylim(0,a.get_ylim()[1]*1.22)
        a.set_title(title,weight='bold',color=navy)
        a.spines['left'].set_visible(False)
        a.set_yticks([])
    ax[2].legend(loc='upper right',frameon=False,fontsize=9,ncol=2)
    for a in ax:
        a.spines[['right','top']].set_visible(False)
        a.tick_params(colors=navy)
    fig.text(.036,.042,'Each bar counts decisions differing from the same-K full-grid action. A different action does not imply a collision.',color=navy,fontsize=10)
    fig.savefig(src/'window.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--src',type=Path,required=True)
    folder=parser.parse_args().src
    draw(folder,summarize(folder))
