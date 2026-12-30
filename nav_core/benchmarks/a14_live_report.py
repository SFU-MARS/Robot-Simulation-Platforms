"""Package raw simulated records, paired ablations, audit data and trajectories."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np

from benchmarks.a14_query_progress import load, write
from benchmarks.a14_window import obs


def feedback(src,out):
    for sub in ('held','lazyheld'):
        shutil.copytree(src/sub,out/sub,ignore=shutil.ignore_patterns('*.cpp','*.log','*.so'))
        for f in sorted((out/sub).glob('*.json')):
            d=json.loads(f.read_text())
            r=d['rows']
            assert d['steps']==256 and d['span']==112 and d['phase']==14 and d['limit']==.45
            assert all(v['slack']>=0 for v in r if v['kind']=='rule')
            assert all(v['next_lower']>0 for v in r if v['kind']=='positive')
            assert all(v['idx']>=0 and v['delay_ms']<=50 and v['age_ms']<=100 for v in r[:-1])
            k=Counter(v['kind'] for v in r)
            yield dict(case=d['case'],mode=d['mode'],outcome=d['outcome'],stop_ms=d['stop_ms'],
                       gap_after_reveal=d['gap'],queries=len(r),rule=k['rule'],positive=k['positive'],
                       unknown=k['unresolved'],no_action=k['infeasible'],
                       ell_exit=sum(v['early']=='ell' for v in r),extra_exit=sum(v['early']=='point' for v in r),
                       response_p99=np.percentile([v['response_ms'] for v in r],99) if r else None)


def gazebo(src,out):
    for route in ('arena','turn'):
        for mode in ('ell','point','lazy'):
            name=route+'_'+mode
            target=out/name
            target.mkdir()
            for f in ('summary.json','queries.json','truth.csv','nav.csv'):
                shutil.copyfile(src/name/f,target/f)
            summary=json.loads((target/'summary.json').read_text())
            r=json.loads((target/'queries.json').read_text())
            assert summary['bounds']==mode and summary['steps']==256 and summary['limit']==.45
            assert all(v['slack']>=0 for v in r if v['kind']=='rule')
            assert all(v['next_lower']>0 for v in r if v['kind']=='positive')
            pub=summary['publish_ms']
            yield dict(route=route,mode=mode,reason=summary['reason'],accepted=int(summary['state']=='reached'
                       and summary['goal_error']<=.2),goal_error=summary['goal_error'],gap=summary['sampled_gap'],
                       queries=len(r),published=len(pub),rule=sum(v['kind']=='rule' for v in r),
                       positive=sum(v['kind']=='positive' for v in r),extra_exit=sum(v['early']=='point' for v in r),
                       p50_pub=np.median(pub),p99_pub=np.percentile(pub,99),max_pub=max(pub))


def plot(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    fig,axes=plt.subplots(2,4,figsize=(13,6.7),layout='constrained')
    for ax,v in zip(axes.flat,json.loads((out/'maps.json').read_text())):
        c=v['scene']
        d=json.loads((out/'held'/(c['id']+'_point.json')).read_text())
        r=d['rows']
        for j,b in enumerate(obs.scene(c)['w'].boxes):
            co,si=np.cos(b.yaw),np.sin(b.yaw)
            poly=np.array([[-1,-1],[-1,1],[1,1],[1,-1]])*b.half@np.array([[co,si],[-si,co]])+b.center
            pop=v['event']['scan'] and j==v['event']['box']
            ax.add_patch(Polygon(poly,color='#a95941' if pop else '#566679'))
        ax.scatter(*c['goal'],marker='*',s=80,color='#00756c')
        ax.scatter(*c['start'][:2],marker='>',s=36,color='#152440')
        if r:
            xy=np.array([z['state'][:2] for z in r])
            ax.plot(*xy.T,lw=2,color='#316ca2')
            m=[z['early']=='point' for z in r]
            ax.scatter(*xy[m].T,s=12,color='#f2ad26',zorder=4)
            ax.scatter(*xy[-1],marker='x',s=40,color='#981954',zorder=5)
        ax.set(xlim=(-3.12,3.12),ylim=(-3.12,3.12),aspect='equal',xticks=[],yticks=[],
               title=c['id'].split('_')[-2]+' · '+c['world']+' · '+d['outcome'].replace('_',' '))
        ax.set_frame_on(False)
    fig.suptitle('Forward QBot   /   Point primitive + joint local update     •     Gold marks an upper solve skipped by the table',fontsize=13)
    fig.savefig(out/'routes.png',dpi=155)
    plt.close(fig)


def main(src,out):
    out.mkdir(exist_ok=False)
    for f in ('maps.json','audit/audit.csv','diag/diagnosis.csv','check/lazy.csv'):
        shutil.copyfile(src/f,out/Path(f).name)
    records=list(feedback(src,out))
    assert len({(v['case'],v['mode']) for v in records})==24
    write(out/'clock.csv',records)
    write(out/'gazebo.csv',list(gazebo(src,out)))
    point=[v for v in load(out/'audit.csv') if v['mode']=='point']
    lazy=load(out/'lazy.csv')
    assert len(point)==sum(v['queries'] for v in records if v['mode']=='point')
    assert len(lazy)==sum(v['ell_exit']=='0' for v in point)
    assert len(load(out/'diagnosis.csv'))==3*297
    plot(out)
    manifest={str(f.relative_to(out)):hashlib.sha256(f.read_bytes()).hexdigest()
              for f in sorted(out.rglob('*')) if f.is_file()}
    (out/'sha256.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    main(args.src,args.out)
