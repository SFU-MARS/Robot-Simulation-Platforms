"""Summaries of the 4.14 braking primitive experiments. Preserve all failures."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np
from benchmarks.a14_query_progress import load,write

ARMS=['bare','brake','arc']
ROUTES=['arena','turn','bend']


def summary(out):
    for name in ['initial','select','paired','timed']:
        rows=load(out/(name+'.csv'))
        for arm in dict.fromkeys(v['arm'] for v in rows):
            subset=[v for v in rows if v['arm']==arm]
            if name!='select':
                assert len(subset)==297
            ms=np.array([float(v['ms' if name=='timed' else 'lower_ms']) for v in subset])
            yes=np.array([int(v['any_pass']) for v in subset])
            yield dict(run=name,arm=arm,n=len(subset),passed=int(yes.sum()),
                       exact=sum(int(v['exact']) for v in subset) if name=='timed' else None,
                       passed_by40=int(yes[ms<=40].sum()) if name=='timed' else None,
                       p50=np.median(ms),p99=np.percentile(ms,99),
                       gap=np.median([float(v['gap']) for v in subset]) if name!='timed' else None)


def clock(src,out):
    for sub in ('run','batched'):
        (out/sub).mkdir()
        for f in sorted((src/sub).glob('*.json')):
            shutil.copyfile(f,out/sub/f.name)
            d=json.loads(f.read_text())
            rows=d['rows']
            assert d['steps']==256 and d['phase']==14 and d['span']==64
            assert all(v['kind']=='rule' and v['slack']>=0 or v['kind']=='positive' and v['next_lower']>0
                       for v in rows[:-1])
            assert all(v['delay_ms']<=50 and v['age_ms']<=100 for v in rows[:-1])
            yield dict(run=sub,case=d['case'],mode=d['mode'],outcome=d['outcome'],ms=d['stop_ms'],
                       gap=d['gap'],requests=len(rows),rule=sum(v['kind']=='rule' for v in rows),
                       positive=sum(v['kind']=='positive' for v in rows),
                       redirects=sum(v['redirected'] for v in rows),reties=sum(v['retied'] for v in rows),
                       ell_exit=sum(v['early']=='ell' for v in rows),point_exit=sum(v['early']=='point' for v in rows),
                       p99=np.percentile([v['response_ms'] for v in rows],99) if rows else None)


def gz(src,out):
    for route in ROUTES:
        for arm in ARMS:
            run=route+'_'+arm
            d=out/run
            d.mkdir()
            for f in ('summary.json','queries.json','nav.csv','truth.csv'):
                shutil.copyfile(src/run/f,d/f)
            s=json.loads((d/'summary.json').read_text())
            r=json.loads((d/'queries.json').read_text())
            assert s['bounds']==arm and s['steps']==256
            xy=np.loadtxt(d/'truth.csv',delimiter=',')[:,1:]
            assert abs(np.linalg.norm(xy[-1]-s['goal'])-s['goal_error'])<1.e-8
            pub=s['publish_ms']
            yield dict(route=route,mode=arm,accepted=int(s['state']=='reached' and s['goal_error']<=.2),
                       reason=s['reason'],error=s['goal_error'],gap=s['sampled_gap'],queries=len(r),
                       positive=sum(v['kind']=='positive' for v in r),redirects=sum(v['redirected'] for v in r),
                       point_exit=sum(v['early']=='point' for v in r),interventions=s['interventions'],
                       published=len(pub),p99=np.percentile(pub,99) if pub else None)


def plot(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle,Polygon
    from nav_core.robots import load_profile,ROBOTS_DIR
    from nav_core.sim import World
    fig,axs=plt.subplots(1,3,figsize=(12.6,4.2),layout='constrained')
    p=load_profile('qbot_forward')
    for ax,name,title in zip(axs,ROUTES,['Arena','Occluded  /  turn','Occluded  /  longer approach']):
        path=ROBOTS_DIR.parent/p.world
        if name!='arena':
            path=path.with_name('qbot_occluded.world')
        world=World.from_sdf(path,p.sensor.height)
        for b in world.boxes:
            c,s=np.cos(b.yaw),np.sin(b.yaw)
            poly=np.array([[-1,-1],[-1,1],[1,1],[1,-1]])*b.half@np.array([[c,s],[-s,c]])+b.center
            ax.add_patch(Polygon(poly,color='#526474'))
        for mode,color,ls in zip(ARMS,['#ce7728','#2367b2','#128355'],['--',':','-']):
            d=out/(name+'_'+mode)
            info=json.loads((d/'summary.json').read_text())
            xy=np.loadtxt(d/'truth.csv',delimiter=',')[:,1:]
            assert abs(world.distance(xy).min()-p.footprint_radius-info['sampled_gap'])<1.e-8
            ax.plot(*xy.T,ls,color=color,lw=2,label=mode)
            ax.scatter(*xy[-1],color=color,marker='o' if info['state']=='reached' else 'x')
        ax.add_patch(Circle(info['goal'],.2,ec='#b52143',ls='--',fc='none'))
        ax.scatter(-1.2,0,marker='>',color='black')
        ax.set(title=title,aspect='equal',xlim=(-1.75,2.28),ylim=(-1.9,1.1),xlabel='x (m)')
        ax.spines[['top','right']].set_visible(False)
    axs[0].set_ylabel('y (m)')
    axs[0].legend(loc='upper left',frameon=False,fontsize=9)
    fig.savefig(out/'gazebo.png',dpi=160)
    plt.close(fig)


def pack(src,out):
    out.mkdir(exist_ok=False)
    for run in ['initial','select','paired']:
        shutil.copyfile(src/run/'results.csv',out/(run+'.csv'))
    for name in ['maps.json','audit/endpoints.csv','timed/timed.csv']:
        shutil.copyfile(src/name,out/Path(name).name)
    write(out/'summary.csv',list(summary(out)))
    data=list(clock(src,out))
    assert Counter(v['run'] for v in data)=={'run':36,'batched':4}
    write(out/'clock.csv',data)
    write(out/'gazebo.csv',list(gz(src,out)))
    plot(out)
    hashes={str(f.relative_to(out)):hashlib.sha256(f.read_bytes()).hexdigest()
            for f in sorted(out.rglob('*')) if f.is_file()}
    (out/'sha256.json').write_text(json.dumps(hashes,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    pack(a.src,a.out)
