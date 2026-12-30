"""Check clock, version and action records. Build summaries without running a robot."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_sweep import sha, write_json
from benchmarks.a14_policy import RULES


def read(path):
    return json.loads(path.read_text())


def table(path,rows):
    with path.open('x') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def spread(numbers,tag):
    v=np.percentile(numbers,[50,95,99,100]) if numbers else [None]*4
    return {f'{tag}_{k}':n for k,n in zip(['p50','p95','p99','max'],v)}


def audit(path,group):
    run=read(path)
    s=run['summary']
    jobs=run['jobs']
    accepted=[r for r in run['rows'] if r['status']=='available']
    assert s['controls']==len(accepted)
    assert all(r['ms']==s['phase']+50*k for k,r in enumerate(run['rows']))
    if s['rule']!='N':
        assert run['bootstrap']['scan']==0
        scans={j['scan']:j for j in [run['bootstrap']]+jobs}
        assert sorted(scans)==list(range(len(scans)))
        for i,j in enumerate(jobs,1):
            before=scans[i-1]
            assert j['scan']==i and j['map_version']>=before['map_version']
            assert j['changed']==(j['key']!=before['key'])==(before['buffer']!=j['buffer'])
        for r in accepted:
            j=scans[r['scan']]
            assert j['scan']==r['ms']//100 and j['key']==r['key']
            assert j['scan']==0 or j['ready_ms']<=s['phase']+1e-6
            assert r['age_ms']<=100 and r['response_ms']<=50 and r['index']>=0
            assert r['ms']<=r['apply_ms']<=r['ms']+50
            if s['rule'] in ('S','MFS'):
                assert r['h']>0 and r['next_h']>0
            if s['rule'] in ('C','M','F','MF','MFS') and not r['fallback']:
                assert r['slack']>=0
            if r['fallback']:
                assert s['rule'] in ('F','MF','MFS') and r['next_h']>0
        if s['outcome']=='update_pending':
            assert jobs[-1]['scan']==s['ms']//100
    assert s['fallbacks']==sum(r['fallback'] for r in accepted)
    assert s['failed_C']==sum(r['slack'] is not None and r['slack']<0 for r in accepted)
    changed=[j for j in jobs if j['changed']]
    times=[j['ready_ms'] for j in changed]
    lost=jobs[-1] if s['outcome']=='update_pending' else None
    summary=dict(group=group,**s,bootstrap_ms=(run['bootstrap'] or {}).get('ready_ms'),
                 fallback_fails_C=sum(r['fallback'] and r['slack']<0 for r in accepted),
                 updates=len(times),late_changes=sum(t>s['phase'] for t in times),
                 **spread(times,'ready'),**spread([r['response_ms'] for r in run['rows']],'response'),
                 **spread([r['age_ms'] for r in run['rows'] if r['age_ms'] is not None],'age'),
                 **{k:float(np.median([j[k] for j in changed])) if changed else None
                    for k in ['wake_ms','map_ms','faces_ms','start_ms','owners_ms','sweep_ms']},
                 terminal_ready=lost and lost['ready_ms'],sha=sha(path))
    return summary,lost,changed


def heldout(root):
    data=[]
    for f in sorted(root.glob('*_ell_T10M40.json')):
        r=read(f)
        s=r['summary']
        assert s['clock'] and s['phase']==40 and s['arm']=='ell_T10M40'
        assert all(x['ms']//100==x['scan'] for x in r['rows'])
        data.append({**{k:s[k] for k in ('case','outcome','ms','gap','controls','fallbacks')},'sha':sha(f)})
    assert len(data)==len(set(r['case'] for r in data))==96
    return data


def plot(out,trials):
    names=['qbot_forward_A15','qbot_forward_A04','qbot_forward_S2029_01','burger_S2029_01']
    fig,axs=plt.subplots(1,2,figsize=(13,4.4),layout='constrained',gridspec_kw={'width_ratios':[1.4,1]})
    ax=axs[0]
    styles={'reach':('#d5efe8','Reach'),'infeasible':('#fce5d6','Infeas.'),
            'collision':('#fbcccc','Hit'),'update_pending':('#e0e5f2','Late'),
            'current_nonpositive':('#fff0c5','h ≤ 0'),'timeout':('#ebe9f2','Time')}
    for j,name in enumerate(names):
        for i,rule in enumerate(RULES):
            row=next(r for r in trials if r['case']==name and r['group'] in ('nominal','rules') and r['rule']==rule)
            color,txt=styles.get(row['outcome'],('#e0e5f2',row['outcome']))
            ax.add_patch(plt.Rectangle((i,j),.96,.95,color=color))
            ax.text(i+.48,j+.47,txt,ha='center',va='center',fontsize=9,color='#193650')
    ax.set(xlim=(0,7),ylim=(4,0),xticks=np.arange(7)+.48,yticks=np.arange(4)+.47,
           xticklabels=RULES,yticklabels=['QBot A15','QBot A04','QBot S2029_01','Burger S2029_01'])
    ax.tick_params(length=0)
    ax.spines[:].set_visible(False)
    ax.set_title('Fixed clock   /   filter comparison',pad=12)
    ax=axs[1]
    for k,case in enumerate(names[1:3]):
        labels=['E370','E128','U','US','P','PL']
        series=[next(r for r in trials if r['case']==case and r['group']=='work' and
                     (r['start']+str(r['k']) if r['start']=='E' else r['start'])==l) for l in labels]
        x=np.arange(6)+(-.19 if k==0 else .19)
        ax.bar(x,[r['ready_p50'] or 0 for r in series],.36,color=['#157769','#345dad'][k],
               label=['A04','S2029_01'][k])
        ax.scatter(x,[r['ready_max'] or 0 for r in series],marker='_',s=65,color='#112f44')
    ax.axhline(40,ls='--',color='#bd5026',lw=1,label='40 ms')
    ax.set(xticks=range(6),xticklabels=labels,ylabel='Median and maximum readiness (ms)')
    ax.set_title('QBot   /   MF, shared GPU, late scans included',pad=12)
    ax.spines[['right','top']].set_visible(False)
    ax.legend(ncol=3,loc='upper center',fontsize=8,frameon=False)
    ax.set_ylim(0,ax.get_ylim()[1]*1.15)
    fig.savefig(out/'policy.png',dpi=150)
    plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    src,out=args.src,args.out
    trials=[]
    failures={}
    phases=[]
    protocol={}
    for group,count in [('nominal',4),('rules',24),('phase',9),('work',12)]:
        folder=src/group
        files=sorted(f for f in folder.glob('*.json') if f.stem!='protocol')
        assert len(files)==count,(group,len(files))
        meta=read(folder/'protocol.json')
        assert meta['scenes']==sha(src/'novel.json')
        if group!='nominal':
            log=(src/(group+'.gpu')).read_text().splitlines()
            solver=log[0].split()[1]
            others=sorted({p for row in log[1:] for p in row.split()[1:] if p!=solver})
            meta.update(samples=len(log)-1,other_gpu_pids=others)
        protocol[group]=meta
        for f in files:
            summary,lost,jobs=audit(f,group)
            trials.append(summary)
            if lost:
                failures[f.stem]=lost
            if group=='phase':
                phases.extend(dict(rep=summary['rep'],phase=summary['phase'],**j) for j in jobs)
    comparison={f.stem:read(f) for f in (src/'matched').glob('*.json')}
    assert len(comparison)==2
    cost=read(src/'cost.json')
    initial={p.stem:read(p) for p in (src/'first').glob('*.json')}
    assert set(initial)==set(cost)==set(comparison)
    for name,check in comparison.items():
        trial=src/'rules'/(name+'_MF_E_370_40_0.json')
        assert check['source']==sha(trial)==cost[name]['source']==initial[name]['source']
        assert len(cost[name]['records'])==90
        assert check['queries']==len(initial[name]['rows'])
    archive=Path('outputs/a14-heldout')
    source=heldout(archive/'clock')
    probe=read(src/'probe.json')
    assert {x['case']:x['sha'] for x in source if x['outcome']=='infeasible'}=={
        name:value['source'] for name,value in probe.items()}
    repeats=[]
    for f in sorted(archive.glob('clock_repeat*/*_ell_T10M40.json')):
        r=read(f)['summary']
        assert r['clock'] and r['arm']=='ell_T10M40' and r['phase']==40
        repeats.append(dict(batch=f.parent.name,case=r['case'],outcome=r['outcome'],ms=r['ms'],sha=sha(f)))
    out.mkdir(exist_ok=False,parents=True)
    table(out/'trials.csv',trials)
    table(out/'heldout.csv',source)
    if repeats:
        table(out/'repeats.csv',repeats)
    write_json(out/'probe.json',probe)
    write_json(out/'scenes.json',{r['id']:r for r in read(src/'novel.json')['cases']
                                  if r['id'] in {x['case'] for x in trials}})
    write_json(out/'phase.json',phases)
    write_json(out/'missed.json',failures)
    write_json(out/'matched.json',comparison)
    write_json(out/'cost.json',cost)
    write_json(out/'first.json',initial)
    write_json(out/'protocol.json',protocol)
    plot(out,trials)
    print(Counter((r['group'],r['outcome']) for r in trials))


if __name__=='__main__':
    main()
