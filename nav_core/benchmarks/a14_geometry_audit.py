"""Offline paired detection audit on complete and failed simulated real-time traces."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from benchmarks.a14_geometry import bevel, endpoints, jump, place
from benchmarks.a14_online import ParallelMotion, cases, controller, obs, scene_inputs, sha, write_json
from benchmarks.a14_online_report import table


def rect_gap(xy,faces,scale):
    result=np.full(len(xy),np.inf)
    for center,a,b,t in faces.rectangles():
        cs,sn=np.cos(t),np.sin(t)
        q=abs((xy-scale*center)@np.array([[cs,-sn],[sn,cs]]))-scale*np.array([a,b])
        d=np.linalg.norm(np.maximum(q,0),axis=1)+np.minimum(q.max(axis=1),0)
        result=np.minimum(result,d)
    return result


def geometry(case,log):
    run=json.loads(log.read_text())
    g,op,p,_,_=scene_inputs(case)
    radius=p.footprint_radius
    sensor=ParallelMotion(g,p,case,'a14_online')
    world=obs.scene(case)['w']
    xy=sensor.xy.reshape(-1,2)
    truth=world.distance(xy)-radius
    outputs=[]
    history={'raw':{},'bevel':{}}
    hits=[]
    end=run['rows'][-1]['scan']
    with controller(p) as gate:
        for i in range(end+1):
            state=sensor.captures[i]=np.asarray(run['captures'][str(i)])
            snap=sensor.observe(i,0.)
            record=run['jobs'][i-1] if i else run['bootstrap']
            assert snap.key==record['key']
            pose=p.sensor_pose(state)
            ang=pose[2]+sensor.angles
            r=sensor.world.raycast(pose[:2],ang,p.sensor.range)
            valid=(r<p.sensor.range)&(r>=p.sensor.range_min)
            hits.append(pose[:2]+r[valid,None]*np.column_stack([np.cos(ang[valid]),np.sin(ang[valid])]))
            if not record['changed']:
                continue
            scene=gate.scene(state,sensor.occ)
            tracked=gate.obstacles
            revised=bevel(tracked,sensor.occ,radius)
            use=np.sum((xy-pose[:2])**2,axis=1)<=p.sensor.range**2
            actual=truth[use]<=0
            observed=snap.plane.ravel()[use]<=0
            band=actual&(truth[use]>=-sensor.occ.res)
            tree=cKDTree(np.concatenate(hits))
            for variant,segments in [('raw',tracked.faces),('bevel',revised)]:
                faces=place(gate,segments)
                if variant=='raw':
                    np.testing.assert_array_equal(faces.center,scene.faces.center)
                gap=rect_gap(np.vstack([xy[use],state[:2]]),faces,p.units.length)
                cover=gap[:-1]<=0
                ends=endpoints(segments)
                far=max((tree.query(z)[0].max() for z in ends.values()),default=0.)
                outputs.append(dict(case=case['id'],scan=i,variant=variant,segments=len(segments),
                    changed=len(revised)-len(tracked.faces),sites=len(actual),actual=int(actual.sum()),
                    observed=int(observed.sum()),over=int((cover&~actual).sum()),
                    under=int((~cover&actual).sum()),missing_observed=int((~cover&observed).sum()),
                    band=int(band.sum()),miss_band=int((~cover&band).sum()),
                    union_over=int(((cover|observed)&~actual).sum()),
                    union_under=int((~(cover|observed)&actual).sum()),
                    grid_over=int((observed&~actual).sum()),grid_under=int((~observed&actual).sum()),
                    jump=jump(history[variant],ends),unsupported=max(0.,float(far-radius)),
                    gap=float(gap[-1]),true_gap=float(world.distance(state[None,:2])[0]-radius)))
                history[variant]=ends
    return outputs


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for k in ('src','archive','hybrid'):
        parser.add_argument('--'+k,type=Path,required=True)
    args=parser.parse_args()
    scenes=cases(args.archive/'novel.json')
    dst=args.src/'coverage'
    dst.mkdir(exist_ok=False)
    logs=list(sorted((args.archive/'rules').glob('*_MF_E_*.json')))
    logs.append(args.hybrid/'online/qbot_forward_S2029_01_MF_H_32_40_0.json')
    for log in logs:
        rows=geometry(scenes[log.name.split('_MF_')[0]],log)
        table(dst/(log.stem+'.csv'),rows)
        print(log.stem,len(rows)//2,[round(r['gap'],4) for r in rows[-2:]],flush=True)
    write_json(dst/'inputs.json',{p.name:sha(p) for p in logs})
