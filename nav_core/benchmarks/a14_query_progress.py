"""Package and verify the A1.4 paired offline, delayed feedback and Classic probes."""
import argparse
import csv
import json
import shutil
from collections import Counter
from pathlib import Path

import numpy as np

from benchmarks.a14_query_starts import ARMS, digest


def load(f):
    with f.open() as stream:
        return list(csv.DictReader(stream))


def write(f,rows):
    with f.open('x') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def key(r):
    return r['group'],r['case'],int(r['row'])


def bounds(src,out):
    rows=load(src/'matched/bounds.csv')
    finite=load(src/'same64/finite.csv')
    assert len(rows)==859*4 and len(finite)==859
    old={key(r):r['min_gap'] for r in rows if r['arm']=='only'}
    assert all(old[key(r)]==r['old_gap'] for r in finite)
    summary=[]
    for arm in ('prev','only','cap','box64','finite'):
        part=finite if arm=='finite' else [r for r in rows if r['arm']==arm]
        assert len({key(r) for r in part})==859
        gaps=np.array([float(r['min_gap']) for r in part])
        summary.append(dict(arm=arm,negative=sum(gaps<0),negative_over_001=sum(gaps<-.001),
                            min_gap=min(gaps),current_negative=sum(float(r['current_gap'])<0 for r in part)))
    write(out/'bounds_summary.csv',summary)


def starts(src,out):
    rows=load(src/'matched/starts.csv')
    assert len(rows)==len({(key(r),r['steps'],r['arm']) for r in rows})==859*12
    summary=[]
    for group,critical,nom in [('sudden',384,192),('path',103,180)]:
        for n in (64,128,192):
            for arm in ARMS:
                a=[r for r in rows if r['group']==group and r['steps']==str(n) and r['arm']==arm]
                assert len(a)==nom+critical and sum(int(r['ref'])>0 for r in a)==critical
                ms=[float(r['solve_pick_ms']) for r in a]
                summary.append(dict(group=group,steps=n,arm=arm,critical=critical,
                                    failed=sum(int(r['fail']) for r in a if int(r['ref'])>0),
                                    nominal=nom,extra=sum(int(r['extra']) for r in a),
                                    abstain=sum(int(r['action'])<0 for r in a),
                                    median_ms=round(np.median(ms),3),p99_ms=round(np.percentile(ms,99),3)))
    write(out/'starts_summary.csv',summary)


def check_pass(src,out):
    rows=load(src/'scaled_pass.csv')
    assert len(rows)==1819 and len({(key(r),r['arm']) for r in rows})==1819
    assert all(float(r['any_slack'])>=0 for r in rows if r['any_pass'])
    base={key(r):r for r in rows if r['arm']=='base'}
    result=[]
    for arm in ('base','uniform','directed'):
        selected={**base,**{key(r):r for r in rows if r['arm']==arm}}
        assert len(selected)==859
        subset=[r for r in selected.values() if r['branch']=='margin']
        assert len(subset)==297
        yes=[r for r in subset if r['any_pass']]
        result.append(dict(arm=arm,margin=len(subset),any_pass=len(yes),
                           later=sum(int(r['any_pass'])>int(r['full']) for r in yes),
                           min_passing_slack=min(float(r['any_slack']) for r in yes)))
    write(out/'passing.csv',result)


def clock(src,out):
    summary=[]
    for folder in ('clock','phase30','parallel','parallel30'):
        if folder=='clock' and not (src/folder).exists():
            continue
        files=sorted((src/folder).glob('*.json'))
        assert len(files)==18,folder
        for path in files:
            d=json.loads(path.read_text())
            ready=[j['ready_ms'] for j in d['jobs'][1:]]
            if folder!='clock':
                assert all(d['jobs'][r['scan']]['ready_ms']<=r['ms']-100*r['scan']
                           for r in d['rows'] if r['scan']>0)
            summary.append(dict(batch=folder,case=d['case'],arm=path.stem.split('_')[-1],
                                outcome=d['outcome'],phase=d['phase'],controls=len(d['rows']),
                                gap=d['gap'],max_ready_ms=max(ready,default=0),
                                max_response_ms=max((r['response_ms'] for r in d['rows']),default=0),
                                max_age_ms=max((r['age_ms'] for r in d['rows']),default=0)))
    write(out/'clock.csv',summary)
    for k,v in sorted(Counter((r['batch'],r['arm'],r['outcome']) for r in summary).items()):
        print(k,v)


def classic(src,out):
    groups=[]
    for i in range(1,9):
        folder=src/f'gz{i}'
        d=json.loads((folder/'summary.json').read_text())
        q=json.loads((folder/'queries.json').read_text())
        t=np.loadtxt(folder/'truth.csv',delimiter=',')
        assert len(q)==d['queries'] and np.isclose(d['goal_error'],np.linalg.norm(t[-1,1:]-d['goal']))
        assert len(q)==len(load(folder/'nav.csv'))+int(q[-1]['idx']<0 or q[-1]['local_ms']>50)
        cause='infeasible' if q[-1]['idx']<0 else 'late' if q[-1]['local_ms']>50 else d['state']
        pub=d.get('publish_ms',[])
        groups.append(dict(run=i,controller=cause,stop_radius=d.get('stop_radius',.2),
                           queries=d['queries'],interventions=d['interventions'],min_gap=d['sampled_gap'],
                           final_error=d['goal_error'],inside_20cm=int(d['goal_error']<=.2),
                           reached_and_inside=int(cause=='reached' and d['goal_error']<=.2),
                           local_p99_ms=d['local_ms'][1],publish_n=len(pub),
                           publish_max_ms=max(pub,default=None),publish_over50=sum(v>50 for v in pub) if pub else None))
        dest=out/f'gz{i}'
        dest.mkdir()
        for name in ('truth.csv','queries.json','nav.csv','summary.json'):
            shutil.copyfile(folder/name,dest/name)
    write(out/'gazebo.csv',groups)


def plot(out):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle,Circle
    from nav_core.robots import ROBOTS_DIR,load_profile
    from nav_core.sim import World
    fig,(a,b,c)=plt.subplots(1,3,figsize=(13,4.2),layout='constrained')
    navy,teal,orange,plum='#26466c','#00785e','#bd5126','#6d59a0'
    x=np.arange(3)
    for ax in (a,b):
        ax.spines[['top','right']].set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(axis='y',color='#eeeeee')
    for offset,nums,color,name in [(-.18,[0,59,59],navy,'Same action'),(.18,[98,257,257],teal,'Any passing action')]:
        bars=a.bar(x+offset,nums,.36,color=color,label=name)
        a.bar_label(bars,fontsize=9)
    a.set_xticks(x,['Base','Uniform','Directed'])
    a.set(ylabel='Resolved interventions / 297',title='Decision criteria',ylim=(0,355))
    a.legend(frameon=False,fontsize=8,ncol=2,loc='upper center')
    stats=load(out/'starts_summary.csv')
    for arm,color,label in zip(ARMS,[navy,plum,orange,teal],['Terminal','Previous','Slide3','Previous + Slide3']):
        r=[s for s in stats if s['group']=='sudden' and s['arm']==arm]
        b.plot([float(s['median_ms']) for s in r],[int(s['failed']) for s in r],'-o',label=label,c=color)
    b.set(xlabel='Median CPU solve + choice (ms)',ylabel='Reference failures / 384',title='Sudden obstacle, 64 / 128 / 192 steps')
    b.legend(frameon=False,fontsize=8)
    profile=load_profile('qbot_forward')
    world=World.from_sdf(ROBOTS_DIR.parent/profile.world,profile.sensor.height)
    for box in world.boxes:
        assert abs(box.yaw)<1e-8
        c.add_patch(Rectangle(np.array(box.center)-box.half,*np.multiply(2,box.half),color='#64748b'))
    for i in range(3,9):
        t=np.loadtxt(out/f'gz{i}'/'truth.csv',delimiter=',')
        c.plot(t[:,1],t[:,2],c=teal if i<6 else orange,alpha=.8,
               label={3:'20 cm stop',6:'15 cm stop'}.get(i))
        c.scatter(*t[-1,1:],s=15,c=teal if i<6 else orange)
    c.add_patch(Circle((1.2,-1.2),.2,fc='none',ec=navy,ls='--'))
    c.scatter([1.2],[-1.2],c=navy,marker='x')
    c.set(aspect='equal',xlabel='x (m)',ylabel='y (m)',title='Gazebo truth, QBot center')
    c.legend(frameon=False,loc='upper right',fontsize=8)
    fig.savefig(out/'overview.png',dpi=160)
    plt.close(fig)


def package(src,out):
    out.mkdir(exist_ok=False,parents=True)
    for fn in (bounds,starts,check_pass,clock,classic):
        fn(src,out)
    for name in ('matched/inputs.json','matched/bounds.csv','matched/starts.csv','same64/finite.csv','scaled_pass.csv'):
        shutil.copyfile(src/name,out/Path(name).name)
    for name in ('clock','phase30','parallel','parallel30'):
        if name!='clock' or (src/name).exists():
            shutil.copytree(src/name,out/name)
    plot(out)
    files=list(Path('benchmarks').glob('a14_query_*.py'))
    files.extend([src/'same64/finite.npz',src/'matched/slide.npz'])
    (out/'sources.json').write_text(json.dumps({str(f):digest(f) for f in files},indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    package(a.src,a.out)
