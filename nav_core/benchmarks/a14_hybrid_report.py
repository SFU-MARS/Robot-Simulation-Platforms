"""Audit online runs and summarize incremental vs full primitive injection."""
import argparse
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_hybrid import ARMS, BUDGETS
from benchmarks.a14_online_report import audit, read, sha, table, write_json


def summarize(records):
    groups=defaultdict(list)
    events=[]
    for data in records:
        name=data['case']
        by_scan={}
        for j in data['updates']:
            tag=('initial' if not j['scan'] else 'new_obstacle' if 'new' in j['events']
                 else 'new_placement' if j['added'] else 'no_addition')
            by_scan[j['scan']]=tag
            events.append(dict(case=name,kind=tag,**j))
        for r in data['rows']:
            tag=by_scan.get(r['scan'],'reuse')
            for pair in [('all','all'),(name,'all'),('all',tag),(name,tag)]:
                groups[pair].append(r)
    result=[]
    for (name,kind),rows in groups.items():
        for k in BUDGETS:
            for a in ARMS:
                n=a+str(k)
                actions=[r['picks'][n] for r in rows]
                p=[r['picks']['P'+str(k)] for r in rows]
                result.append(dict(case=name,kind=kind,k=k,arm=a,queries=len(rows),
                    different=sum(u!=r['ref'] for r,u in zip(rows,actions)),
                    infeasible=actions.count(-1),
                    nonpositive=sum(u in r['nonpositive'] for r,u in zip(rows,actions)),
                    fails_c=sum(u in r['fails_c'] for r,u in zip(rows,actions)),
                    vs_P=sum(u!=v for u,v in zip(actions,p)),
                    fixes_P=sum(u==r['ref']!=v for r,u,v in zip(rows,actions,p)),
                    loses_P=sum(u!=r['ref']==v for r,u,v in zip(rows,actions,p))))
    return events,result


def plot(out,matched,online):
    fig,(left,right)=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    colors=dict(E='#717680',U='#bd7524',P='#2662a1',H='#147860',HA='#a24b68')
    for a in ARMS:
        points=[r for r in matched if r['case']==r['kind']=='all' and r['arm']==a]
        left.plot(range(len(BUDGETS)),[100*r['different']/r['queries'] for r in points],
                  'o-' if a in ('P','H') else '.--',label=a,color=colors[a],lw=1.9)
    left.set(xticks=range(len(BUDGETS)),xticklabels=BUDGETS,xlabel='Sweeps per changed field',
             ylabel='Actions differing from E 10 s (%)',title='Same observations and robot states')
    left.legend(ncol=5,fontsize=8,frameon=False)
    labels=['QBot A04','QBot S2029','Burger S2029']
    names=['qbot_forward_A04','qbot_forward_S2029_01','burger_S2029_01']
    for a,offset in [('P',-.18),('H',.18)]:
        x=np.arange(6)+offset
        y=[next(r for r in online if r['case']==name and r['k']==k and r['start']==a)
           for name in names for k in (32,128)]
        right.bar(x,[r['ready_p50'] for r in y],width=.35,color=colors[a],label=a)
        right.scatter(x,[r['ready_p95'] for r in y],marker='_',s=90,c='#172c47')
    right.set(xticks=np.arange(6),xticklabels=[f'{k}\n{name}' for name in labels for k in (32,128)],
              ylabel='Changed field readiness (ms)',title='Fixed clock   /   median and P95')
    right.tick_params(axis='x',labelsize=8)
    right.legend(frameon=False)
    for a in (left,right):
        a.spines[['top','right']].set_visible(False)
        a.set_axisbelow(True)
        a.grid(axis='y',alpha=.18)
    fig.savefig(out/'hybrid.png',dpi=155)
    plt.close(fig)


def build(src,archive,out):
    online=[]
    failures={}
    for f in sorted((src/'online').glob('*_MF_*.json')):
        s,lost,jobs=audit(f,'hybrid')
        if lost:
            failures[f.stem]=lost
        if s['start']=='H':
            for j in jobs:
                assert j['faces']==j['added']<=j['total_faces']
            s.update(placed=sum(j['faces'] for j in jobs),available=sum(j['total_faces'] for j in jobs))
        else:
            s.update(placed=0,available=None)
        online.append(s)
    assert len(online)==len({(s['case'],s['start'],s['k']) for s in online})==12
    logs=(src/'online.gpu').read_text().splitlines()
    pid=logs[0].split()[1]
    meta=read(src/'online'/'protocol.json')
    assert meta['library']==sha(src/'hybrid.so') and meta['scenes']==sha(archive/'novel.json')
    meta.update(other_gpu_pids=sorted({p for row in logs[1:] for p in row.split()[1:] if p!=pid}),
                samples=len(logs)-1,matched_sources={})
    records=[]
    for f in sorted((src/'matched').glob('*.json')):
        data=read(f)
        source,=(archive/'rules').glob(data['case']+'_MF_E_*_40_0.json')
        assert sha(source)==data['source']
        meta['matched_sources'][data['case']]=dict(input=data['source'],output=sha(f))
        if data['case'] in ('qbot_forward_A04','qbot_forward_S2029_01'):
            prev=read(archive/'matched'/f.name)
            for a in ('P','U','E'):
                diff=sum(r['picks'][a+'128']!=r['ref'] for r in data['rows'])
                assert diff==prev['arms'][a+'128']['different']
        records.append(data)
    assert len(records)==4
    events,matched=summarize(records)
    out.mkdir(exist_ok=False,parents=True)
    table(out/'events.csv',events)
    table(out/'matched.csv',matched)
    table(out/'online.csv',online)
    write_json(out/'protocol.json',meta)
    write_json(out/'missed.json',failures)
    if (src/'failure.json').is_file():
        from benchmarks.a14_hybrid_view import plot as plot_failure
        failure=read(src/'failure.json')
        for label,r in failure.items():
            assert r['source']==sha(src/'online'/(label+'.json'))
        write_json(out/'failure.json',failure)
        plot_failure(src,archive,out/'failure.png')
    plot(out,matched,online)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for key in ('src','archive','out'):
        ap.add_argument('--'+key,type=Path,required=True)
    args=ap.parse_args()
    build(args.src,args.archive,args.out)
