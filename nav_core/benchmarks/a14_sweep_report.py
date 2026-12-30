"""Summarize the dense A1.4 audit, CUDA measurements and blocking trajectories."""
from argparse import ArgumentParser
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_sweep import HORIZONS, TOL, NAMES
from benchmarks.a14_feedback import ARMS
from benchmarks.a_theory_validation import sha, write_json


def read(path):
    return json.loads(path.read_text())


def table(out, name, rows):
    with (out/(name+'.csv')).open('x') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def aggregate(src):
    audits={n:read(src/'accuracy'/(n+'.json')) for n in NAMES}
    output=[]
    for n,cases in [(n,[n]) for n in NAMES]+[('all',NAMES)]:
        maps=[r for name in cases for r in audits[name]['maps']]
        keys=maps[0]['metrics'].keys()
        nodes=0
        for case in cases:
            x,y,v,t=audits[case]['shape']
            nodes+=len(audits[case]['maps'])*(x-2)*(y-2)*v*t
        for key in keys:
            rows=[r['metrics'][key] for r in maps]
            ks=[r['k'] for r in rows]
            output.append(dict(case=n,arm=key,maps=len(maps),nodes=nodes,
                queries=sum(m['queries'] for m in maps),
                **{k:sum(r[k] for r in rows) for k in ['miss','extra','different',
                    'failed_ref','rejected_all','changed_interventions']},
                **{k:max(r[k] for r in rows) for k in ['max_error','max_slack_error','delta']},
                min_k=min(ks),median_k=np.median(ks),max_k=max(ks),total_k=sum(ks)))
    return output


def feedback(src):
    out=[]
    for n in NAMES:
        for arm in ARMS:
            record=read(src/'feedback'/(n+'_'+arm+'.json'))
            steps=[z['solve'] for z in record['rows'] if z['solve']]
            if record['incomplete']:
                steps.append(record['incomplete'])
            ms=[r['update_ms'] for r in steps]
            out.append(dict(case=n,arm=arm,**record['summary'],updates=len(ms),unresolved_delta=(record['incomplete'] or {}).get('delta'),
                       median_k=np.median([r['steps'] for r in steps]),
                       p50_ms=np.median(ms),p95_ms=np.percentile(ms,95),max_ms=max(ms),
                       over_50=sum(x>50 for x in ms),over_100=sum(x>100 for x in ms)))
    return out


def figure(out,accuracy,timing):
    fig,axs=plt.subplots(1,3,figsize=(13.2,4.25),layout='constrained')
    ink,teal,red,blue='#193650','#007766','#b64224','#275ead'
    fig.suptitle('A1.4    Cost and decision changes on locked observations',color=ink,
                 fontsize=15,fontweight='bold')
    for a in axs:
        a.spines[['right','top']].set_visible(False)
        a.tick_params(colors=ink)
        a.grid(axis='y',alpha=.2)
        a.set_axisbelow(True)
    for a,keys,labels,title in [
            (axs[0],[f'64_T{t:g}' for t in HORIZONS],list(map(str,HORIZONS)),
             'Finite lookahead (s)'),
            (axs[1],['64_'+str(t) for t in TOL],['−3','−4','−5','−6','−8','−11','−12'],
             'Stopping tolerance (log₁₀)')]:
        for case,tag,color in zip([NAMES[0],NAMES[2],NAMES[3]],['Burger A09','QBot A15','QBot A04'],
                                  [blue,teal,red]):
            info={r['arm']:r['different'] for r in accuracy if r['case']==case}
            a.plot(labels,[info[k] for k in keys],'-o',lw=2,ms=5,color=color,label=tag)
        a.set_ylabel('Changed decisions (count)')
        a.set_xlabel(title)
        a.set_title('FP64  ·  Burger A15 unchanged',fontsize=11,color=ink)
        a.legend(fontsize=8,frameon=False)
    a=axs[2]
    for offset,bits,color in [(-.19,64,teal),(.19,32,blue)]:
        vals=[timing[NAMES[3]][f'{bits}_{m}'] for m in ['sync_paired','batch','graph','fixed']]
        bars=a.bar(np.arange(4)+offset,vals,.38,color=color,label=f'FP{bits}')
        a.bar_label(bars,fmt='%.1f',fontsize=8)
    a.set_xticks(range(4),['Sync','Batch','Graph','Fixed'])
    a.set_ylim(0,a.get_ylim()[1]*1.25)
    a.set_ylabel('128 sweeps (ms, median)')
    a.set_xlabel('GPU submission and stopping checks')
    a.legend(fontsize=9,frameon=False,ncol=2)
    a.set_title('QBot A04  ·  RTX 3080',fontsize=11,color=ink)
    fig.savefig(out/'comparison.png',dpi=165)
    plt.close(fig)


def main():
    ap=ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    src,out=args.src,args.out
    out.mkdir(parents=True,exist_ok=False)
    accuracy=aggregate(src)
    table(out,'accuracy',accuracy)
    pairs=[]
    for name in NAMES:
        planes=read(src/'accuracy'/(name+'.json'))['maps']
        for horizon in HORIZONS:
            changes=0
            for plane in planes:
                a,b=({ms:chosen for ms,_,chosen in
                      plane['metrics'][f'{bits}_T{horizon:g}']['changed_ms']} for bits in (64,32))
                changes+=sum(a.get(ms)!=b.get(ms) for ms in a.keys()|b.keys())
            pairs.append(dict(case=name,horizon=horizon,queries=sum(p['queries'] for p in planes),
                              precision_changes=changes))
    table(out,'precision',pairs)
    table(out,'feedback',feedback(src))
    times={n:read(src/'timing'/(n+'.json')) for n in NAMES}
    medians={n:{k:float(np.median(v)) for k,v in r['ms'].items()} for n,r in times.items()}
    table(out,'timing',[dict(case=n,scan=times[n]['scan'],**medians[n]) for n in NAMES])
    figure(out,accuracy,medians)
    files=[src/'timing/protocol.json',src/'accuracy/protocol.json',src/'feedback/sources.json',
           src/'trace_busy.json',src/'readback.json']
    assert read(files[0])==read(files[1])
    scripts={p.name:sha(p) for p in Path(__file__).parent.glob('a14_*') if
             p.stem in ('a14_profile','a14_sweep','a14_sweep_report','a14_feedback','a14_stall')}
    protocol=read(files[0])
    assert protocol['python']==scripts['a14_sweep.py'] and protocol['cuda']==scripts['a14_sweep.cu']
    assert all(scripts[k]==v for k,v in read(files[2]).items())
    write_json(out/'gpu.json',dict(scripts=scripts,protocol=protocol,runs=times,
        busy=read(files[3]),readback=read(files[4]),stall=read(src/'stall.json')))
    raw=[p for folder in ['accuracy','timing','feedback'] for p in (src/folder).glob('*.json')]
    write_json(out/'manifest.json',{str(p.relative_to(src)):sha(p) for p in sorted(raw)+files[3:]+[src/'stall.json']})


if __name__=='__main__':
    main()
