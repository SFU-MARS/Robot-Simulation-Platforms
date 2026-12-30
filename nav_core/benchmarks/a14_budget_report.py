"""Summarize only fixed-clock trials, plus separately labelled stationary probes."""
from argparse import ArgumentParser
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_sweep import sha, write_json

ROOT = Path('outputs')


def read(path):
    return json.loads(path.read_text())


def save(path, rows):
    with path.open('x') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def summarize(path, group):
    d = read(path)
    s = d['summary']
    rows = d['rows']
    assert s['clock'] and s['phase']==40 and s['controls']==len(rows)
    assert all(r['scan']==r['ms']//100 for r in rows)
    applied = [r for r in rows if r['status']=='available']
    assert all(r['response_ms']<=50 and r['age_ms']<=100 and r['idx']>=0 for r in applied)
    assert s['case']+'_'+s['arm']==path.stem
    jobs = {j['scan']:j for j in d['jobs']}
    assert all(r['scan']==0 or jobs[r['scan']]['key']==r['key'] for r in rows)
    changed = [j for j in jobs.values() if j['changed']]
    times = [j['ready_ms'] for j in changed]
    assert len(times)==s['updates']
    if times:
        np.testing.assert_allclose([median(times),max(times)],s['ready_ms'])
    return dict(group=group,case=s['case'],arm=s['arm'],outcome=s['outcome'],ms=s['ms'],gap=s['gap'],
                grid='x'.join(map(str,s['grid'])),sweeps=s['sweeps'],controls=len(rows),
                accepted=len(applied),fallback=sum(r['idx']>=1000 for r in applied),
                min_h=min((r['h'] for r in applied),default=None),
                max_age_ms=max((r['age_ms'] for r in applied),default=None),
                max_response_ms=max((r['response_ms'] for r in applied),default=None),
                updates=len(times),ready_p50=median(times) if times else None,
                ready_p95=np.percentile(times,95) if times else None,ready_max=max(times,default=None),
                **{part:median(j['ms'][k] for j in changed) if times else None
                   for k,part in enumerate(['map_ms','faces_ms','start_ms','sweep_ms'])},
                sha256=sha(path))


def collect(folder,group,arms):
    paths=sorted(folder.glob('*.json'))
    return [summarize(p,group) for p in paths if any(p.stem.endswith('_'+a) for a in arms)]


def archive():
    data=collect(ROOT/'a14-cases/clock','original',['ell_T10','prim_T5'])
    data+=collect(ROOT/'a14-infeasible/clock','modified',['ell_T10M40','prim_T5M40'])
    keys={(r['case'],r['arm']) for r in data}
    assert len(keys)==len(data)==112
    rows=[]
    for robot in ['burger','qbot_forward']:
        for arm in ['ell_T10','prim_T5','ell_T10M40','prim_T5M40']:
            ss=[r for r in data if r['case'].startswith(robot) and r['arm']==arm]
            if not ss:
                continue
            assert len(ss)==16
            counts=Counter(r['outcome'] for r in ss)
            assert set(counts)<= {'reach','infeasible'}
            rows.append(dict(robot=robot,arm=arm,reach=counts['reach'],infeasible=counts['infeasible'],
                        fallback=sum(r['fallback'] for r in ss),accepted=sum(r['accepted'] for r in ss),
                        min_gap=min(r['gap'] for r in ss),n_timed=sum(r['updates']>0 for r in ss),
                        **{k:median(r[k] for r in ss if r['updates']) for k in
                           ['ready_p50','faces_ms','start_ms','sweep_ms']}))
    return data,rows


def plot(out,rows):
    fig,axs=plt.subplots(1,2,figsize=(11,4.55),layout='constrained')
    navy,green='#193650','#007766'
    for ax,robot,title in zip(axs,['burger','qbot_forward'],['Burger','Forward-only QBot']):
        runs=[r for r in rows if r['robot']==robot]
        labels=[('U / 185' if robot=='qbot_forward' else 'U / 155') if r['arm'].startswith('prim')
                else ('ℓ / 370' if robot=='qbot_forward' else 'ℓ / 310') for r in runs]
        x=np.arange(len(labels))
        heights=[r['reach'] for r in runs]
        ax.bar(x,heights,color=green,width=.62)
        ax.bar(x,16-np.array(heights),bottom=heights,color='#e5eaf0',width=.62)
        for j,r in enumerate(runs):
            ax.text(j,heights[j]-.75,str(r['reach'])+'/16',ha='center',va='center',
                    color='white',fontsize=11,weight='bold')
            ax.text(j,16.65,f"{r['ready_p50']:.1f} ms",color=navy,ha='center',va='center',fontsize=10)
        ax.set_xticks(x,[label+('\nC + M40' if 'M40' in r['arm'] else '\nC')
                         for label,r in zip(labels,runs)])
        ax.set(ylim=(0,17.6),yticks=[0,4,8,12,16],ylabel='Scenes reaching the goal')
        ax.set_title(title,color=navy,weight='bold')
        ax.tick_params(colors=navy)
        ax.spines[['top','right']].set_visible(False)
    fig.suptitle('Fixed clock    ·    10 Hz scans, 20 Hz control\n'
                 'Labels show initializer / sweeps and median field readiness',color=navy,fontsize=14)
    fig.savefig(out/'fixed_clock.png',dpi=160)
    plt.close(fig)


def report(src,out):
    data,rows=archive()
    arms=['ell_T10','prim_T10','prev_T10','ell_T12','ell_T14','prev_T5']
    first=collect(src/'clock','paired',arms)
    retry=collect(src/'a04','repeat',arms)
    live=[r for r in first if r['case']!='qbot_forward_A04']+retry
    assert len(retry)==6 and all(r['case']=='qbot_forward_A04' for r in retry)
    assert len(live)==18
    control=collect(src/'fallback','control',['ell_T10F','ell_T10M40'])
    assert len(control)==2
    log=(src/'devices.log').read_text().splitlines()
    last_kept=max(p.stat().st_mtime for p in (src/'clock').glob('*_T*.json') if 'A04' not in p.name)
    samples=[line.split() for line in log if float(line.split()[0])<=last_kept]
    assert all(len(sample)<=2 for sample in samples)
    assert len({x[1] for x in samples if len(x)==2})==1
    repeat=(src/'a04_devices.log').read_text().splitlines()
    assert len({pid for line in repeat for pid in line.split()[1:]})==1
    pids={pid for line in log+repeat for pid in line.split()[1:]}
    probe={p.stem:read(p) for p in (src/'probe').glob('*_A*.json')}
    assert len(probe)==4
    checks={p.stem:read(p) for p in src.glob('*_decision.json')}
    assert len(checks)==2
    for case,record in probe.items():
        assert record['source']==sha(ROOT/'a14-infeasible/clock'/(case+'_ell_T10M40.json'))
    for record in checks.values():
        assert record['source']==sha(src/'clock'/(record['case']+'_ell_T10.json'))
    out.mkdir(parents=True,exist_ok=False)
    save(out/'archive.csv',data)
    save(out/'summary.csv',rows)
    save(out/'trials.csv',live+control)
    plot(out,rows)
    write_json(out/'probes.json',dict(fields=probe,decisions=checks))
    write_json(out/'protocol.json',dict(
        scripts={f.name:sha(f) for f in [Path(__file__),Path(__file__).with_name('a14_decision_probe.py')]},
        runs={directory:read(src/directory/'protocol.json') for directory in ['probe','clock','a04','fallback']},
        gpu_samples=len(log)+len(repeat),pids=sorted(pids),excluded='clock/qbot_forward_A04 and live',
        log_sha=sha(src/'devices.log'),repeat_sha=sha(src/'a04_devices.log')))


if __name__=='__main__':
    ap=ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    report(args.src,args.out)
