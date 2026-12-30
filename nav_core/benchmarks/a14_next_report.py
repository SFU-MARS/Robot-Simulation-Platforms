"""Recheck, package and plot A1.4 section 4.12. Requires an unused output path."""
import argparse
import json
import shutil
from pathlib import Path

import numpy as np

from benchmarks.a14_query_progress import load, write, key
from benchmarks.a14_query_starts import digest
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.sim import World


def fixed(src,out):
    for arm,n in [('hold',18),('slow',18),('top',6)]:
        shutil.copytree(src/arm,out/arm)
        paths=sorted((out/arm).glob('*.json'))
        assert len(paths)==n
        for f in paths:
            r=json.loads(f.read_text())
            yield dict(run=arm,arm=f.stem.split('_')[-1],case=r['case'],outcome=r['outcome'],
                       stop_ms=r['stop_ms'],gap=r['gap'],phase=r['phase'],
                       max_placements=max(j['placements'] for j in r['jobs']),
                       fallbacks=sum(j['kind']=='fallback' for j in r['rows']),
                       max_ready=max(j['ready_ms'] or 0 for j in r['jobs']),
                       max_response=max(j['response_ms'] for j in r['rows']),
                       max_age=max(j['age_ms'] for j in r['rows']))


def classic(src,out):
    for group in ['stock','fast','align','occl','hard','turn']:
        for i in [1,2,3]:
            run=group+str(i)
            folder=out/run
            folder.mkdir()
            for f in ('summary.json','queries.json','truth.csv','nav.csv'):
                shutil.copyfile(src/run/f,folder/f)
            s=json.loads((folder/'summary.json').read_text())
            q=json.loads((folder/'queries.json').read_text())
            pub=np.array(s['publish_ms'])
            assert len(pub)==len(q)-int(q[-1]['idx']<0)
            xy=np.loadtxt(folder/'truth.csv',delimiter=',')[:,1:]
            assert np.isclose(s['goal_error'],np.linalg.norm(xy[-1]-s['goal']))
            yield dict(run=run,state=s['state'],reason=s['reason'],last=q[-1]['kind'],
                       accepted=int(s['state']=='reached' and s['goal_error']<=.2),
                       error=s['goal_error'],closest=float(np.linalg.norm(xy-s['goal'],axis=1).min()),gap=s['sampled_gap'],interventions=s['interventions'],
                       samples=len(pub),p50=np.median(pub),p99=np.percentile(pub,99),max=pub.max(),
                       over40=int(sum(pub>40)),over50=int(sum(pub>50)))


def bounds(src,out):
    for name in ['fail.csv','point/point.csv','joint/joint.csv','short/short.csv']:
        shutil.copyfile(src/name,out/Path(name).name)
    failed=load(out/'fail.csv')
    assert len(failed)==56 and all(int(r['idx'])<0 for r in failed if r['field']=='observed')
    point=load(out/'point.csv')
    assert len(set(map(key,point)))==859 and min(float(r['min_gap']) for r in point)>=0
    sets=[]
    for label in ['joint','short','budget1','budget2','budget3']:
        if label.startswith('budget'):
            shutil.copyfile(src/label/'short.csv',out/(label+'.csv'))
        rows=load(out/(label+'.csv'))
        for r in rows:
            r['method']=r.get('arm') or r.get('policy') or r['layers']
        for mode in sorted({r['method'] for r in rows}):
            values=[r for r in rows if r['method']==mode]
            ids={key(r) for r in values}
            assert len(values)==len(ids)==297
            if sets:
                assert ids==sets[0]
            sets.append(ids)
            times=np.array([float(r['partial_ms']) for r in values])
            passed=np.array([bool(r['any_pass']) for r in values])
            yield dict(run=label,method=mode,any_pass=int(passed.sum()),
                       exact=sum(bool(r['exact']) for r in values),
                       any_by40=int(sum(passed & (times<=40))),over40=int(sum(times>40)),
                       p50_ms=np.median(times),p99_ms=np.percentile(times,99))


def figure(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    p=load_profile('qbot_forward')
    fig,axs=plt.subplots(2,2,figsize=(10,7.4),layout='constrained')
    for ax,group,title in zip(axs.flat,('align','occl','hard','turn'),('Arena · aligned','Occluded · clear route','Occluded · turn near goal','Same turn · nominal target 0.45 m/s')):
        scene=ROBOTS_DIR.parent/p.world
        if group!='align':
            scene=scene.with_name('qbot_occluded.world')
        world=World.from_sdf(scene,p.sensor.height)
        for b in world.boxes:
            c,s=np.cos(b.yaw),np.sin(b.yaw)
            poly=(np.array([[-1,-1],[-1,1],[1,1],[1,-1]])*b.half)@np.array([[c,s],[-s,c]])+b.center
            ax.add_patch(Polygon(poly,color='#536476'))
        for i,color in enumerate(('#197C82','#D68A14','#6845A1'),1):
            f=out/(group+str(i))
            xy=np.loadtxt(f/'truth.csv',delimiter=',')[:,1:]
            info=json.loads((f/'summary.json').read_text())
            goal=info['goal']
            assert abs(world.distance(xy).min()-p.footprint_radius-info['sampled_gap'])<1.e-9
            ax.plot(*xy.T,color=color,lw=1.6)
            ax.scatter(*xy[-1],marker='o' if info['state']=='reached' else 'x',color=color,s=35)
        ax.add_patch(Circle(goal,.2,ec='#af2f36',fc='none',ls='--',lw=1.5))
        ax.scatter(-1.2,0,marker='>',color='black')
        ax.set(xlim=(-1.7,2.15),ylim=(-1.85,1.15),xlabel='x (m)',title=title,aspect='equal')
        ax.spines[['right','top']].set_visible(False)
    axs[1,0].set_ylabel('y (m)')
    axs[0,0].set_ylabel('y (m)')
    fig.savefig(out/'trajectories.png',dpi=175)
    plt.close(fig)


def main(src,out):
    out.mkdir(exist_ok=False)
    write(out/'clock.csv',list(fixed(src,out)))
    write(out/'gazebo.csv',list(classic(src,out)))
    write(out/'bounds.csv',list(bounds(src,out)))
    figure(out)
    files=[p for p in out.rglob('*') if p.is_file()]
    hashes={str(p.relative_to(out)):digest(p) for p in sorted(files)}
    (out/'sha256.json').write_text(json.dumps(hashes,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    main(args.src,args.out)
