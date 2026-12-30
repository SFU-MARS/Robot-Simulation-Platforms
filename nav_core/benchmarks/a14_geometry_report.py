"""Generate geometry and decision tables. Only the diagnostic plot reads simulator truth."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_geometry import bevel, place
from benchmarks.a14_online import ParallelMotion, cases, controller, obs, scene_inputs
from benchmarks.a14_online_report import audit, read, sha, table, write_json


def draw(archive,hybrid,dst):
    name='qbot_forward_S2029_01'
    case=cases(archive/'novel.json')[name]
    trace=read(hybrid/'online'/(name+'_MF_H_32_40_0.json'))
    row=trace['rows'][-1]
    g,_,p,_,_=scene_inputs(case)
    sensor=ParallelMotion(g,p,case,'a14_online')
    world=obs.scene(case)['w']
    x,y,t,_=row['state']
    hits=[]
    for i in range(row['scan']+1):
        z=sensor.captures[i]=np.array(trace['captures'][str(i)])
        snap=sensor.observe(i,0.)
        pose=p.sensor_pose(z)
        ang=pose[2]+sensor.angles
        r=sensor.world.raycast(pose[:2],ang,p.sensor.range)
        mask=(r<p.sensor.range)&(r>=p.sensor.range_min)
        hits.append(pose[:2]+r[mask,None]*np.stack([np.cos(ang[mask]),np.sin(ang[mask])],axis=1))
    assert snap.key==row['key']
    hits=np.concatenate(hits)
    fig,axs=plt.subplots(1,2,figsize=(11,4.8),layout='constrained')
    xx,yy=np.meshgrid(np.linspace(-1.92,.5,360),np.linspace(-1.,1.,310))
    d=world.distance(np.c_[xx.ravel(),yy.ravel()]).reshape(xx.shape)
    with controller(p) as gate:
        gate.scene(z,sensor.occ)
        for axis,segments,color,title in zip(axs,[gate.obstacles.faces,bevel(gate.obstacles,sensor.occ,p.footprint_radius)],
                                           ['#b64e2a','#167562'],['Original intersections','With support bevel']):
            axis.contourf(xx,yy,d,levels=[-20,0,p.footprint_radius],colors=['#283954','#e5e9ed'])
            axis.contour(xx,yy,d,levels=[p.footprint_radius],colors='#72849b',linewidths=.8)
            axis.scatter(*hits.T,s=.8,c='#23a2ce',zorder=3)
            for c,a,b,u in place(gate,segments).rectangles():
                cs,sn=np.cos(u),np.sin(u)
                rect=(np.array([[-a,-b],[-a,b],[a,b],[a,-b],[-a,-b]])@np.array([[cs,sn],[-sn,cs]])+c)*p.units.length
                axis.fill(*rect.T,color=color,alpha=.09)
                axis.plot(*rect.T,lw=.85,color=color)
                axis.plot(*rect[1:3].T,lw=2.2,color=color)
            axis.scatter([x],[y],s=45,color='#15161e',zorder=6)
            axis.arrow(x,y,.24*np.cos(t),.24*np.sin(t),width=.01,color='#15161e',zorder=5)
            axis.set(xlim=(-1.92,.5),ylim=(-1,1),aspect='equal',title=title,xlabel='x (m)',ylabel='y (m)')
    fig.savefig(dst,dpi=155)
    plt.close(fig)


def report(src,archive,hybrid,out):
    paths=sorted((src/'online').glob('*_MF*.json'))
    results=[]
    for f in paths:
        s,lost,jobs=audit(f,'geometry')
        s['injections']=sum(bool(j.get('faces')) for j in jobs)
        s['placed']=sum(j.get('faces') or 0 for j in jobs)
        if s['start']=='HN':
            seen=set()
            for j in [read(f)['bootstrap']]+jobs:
                ids=set(j['injected_ids'])
                assert seen.isdisjoint(ids)
                assert not ids or j['scan']==0 or 'new' in j['events']
                seen.update(ids)
        results.append(s)
    assert len({(r['case'],r['start'],r['rule']) for r in results})==len(results)==14
    info=read(src/'online/protocol.json')
    gpu=(src/'online.gpu').read_text().splitlines()
    pid=gpu[0].split()[1]
    info.update(samples=len(gpu)-1,others=sorted({v for l in gpu[1:] for v in l.split()[1:] if v!=pid}))
    assert info['library']==sha(src/'hybrid.so')
    info['archives']=read(src/'coverage/inputs.json')
    observations=[]
    metrics=[]
    grouped=[]
    per_case=[]
    for f in sorted((src/'coverage').glob('*.csv')):
        run=read(src/'decisions'/(f.stem+'.json'))
        assert run['source']==info['archives'][f.stem+'.json']
        with f.open() as stream:
            rows=[dict(trace=f.stem,**x) for x in csv.DictReader(stream)]
        observations.extend(rows)
        if '_MF_H_' in f.stem:
            failure=run['last_change_only']
            assert failure
            continue
        grouped.extend(run['rows'])
        for arm in ('P','H','HB','HN'):
            samples=run['rows']
            per_case.append(dict(case=run['case'],arm=arm,n=len(samples),
                vs_P=sum(r['arms'][arm]['index']!=r['arms']['P']['index'] for r in samples),
                vs_ref=sum(r['arms'][arm]['index']!=r['ref'] for r in samples),
                no_action=sum(r['arms'][arm]['index']<0 for r in samples),
                max_abs_h_vs_P=max(abs(r['arms'][arm]['h']-r['arms']['P']['h']) for r in samples)))
    for variant in ('raw','bevel'):
        rows=[r for r in observations if '_MF_E_' in r['trace'] and r['variant']==variant]
        def col(k):
            return np.asarray([float(r[k]) for r in rows])
        def ratio(k,d):
            return 100*col(k).sum()/d.sum()
        free=col('sites')-col('actual')
        metrics.append(dict(variant=variant,frames=len(rows),inside=int((col('gap')<=0).sum()),
            unsupported_p95=np.percentile(col('unsupported'),95),jump_p95=np.percentile(col('jump')[col('scan')>0],95),
            over=ratio('over',free),under=ratio('under',col('actual')),missing_observed=ratio('missing_observed',col('observed')),
            miss_band=ratio('miss_band',col('band')),union_over=ratio('union_over',free),
            union_under=ratio('union_under',col('actual')),grid_over=ratio('grid_over',free),
            grid_under=ratio('grid_under',col('actual'))))
    decisions=[]
    for a in ('P','H','HB','HN'):
        entries=[r['arms'][a] for r in grouped]
        for rule,key in [('MF','index'),('MFS','guarded')]:
            decisions.append(dict(arm=a,rule=rule,n=len(grouped),
                different=sum(v[key]!=r['ref'] for v,r in zip(entries,grouped)),
                no_action=sum(v[key]<0 for v in entries),current_nonpositive=sum(v['h']<=0 for v in entries),
                accepted_nonpositive=sum(v[key]>=0 and v['next_h']<=0 for v in entries)))
    assert len(grouped)==1311 and decisions[0]['different']==62 and decisions[2]['different']==307
    out.mkdir(exist_ok=False,parents=True)
    for name,data in [('coverage',metrics),('frames',observations),('decisions',decisions),('by_case',per_case),('online',results)]:
        table(out/(name+'.csv'),data)
    write_json(out/'last_change.json',failure)
    write_json(out/'protocol.json',info)
    draw(archive,hybrid,out/'geometry.png')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ('src','archive','hybrid','out'):
        ap.add_argument('--'+k,type=Path,required=True)
    report(**vars(ap.parse_args()))
