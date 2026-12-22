"""Audit the geometry of the first ground-truth joint obstruction on M4."""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.forward_leak import (ROBOT, OccupancyGrid, boxes_from, inputs, make_filter,
                                     options, witness, worker_inputs)


def safe_arcs(x,boxes,rad,p):
    """Sufficient escape test for a frozen scene. Max braking, 41 constant yaw rates."""
    dt=.005
    u = np.stack([np.full(41,-p.phys['a_max']),np.linspace(-.5,.5,41)],axis=1)
    t = np.arange(641)*dt
    # step_batch takes a scalar time, so evaluate exact held controls on all time samples
    # via the same exact arc integrals, including saturation.
    from nav_core.robots.dynamics import arc_integral
    a = u[:,0,None]+np.zeros_like(t)
    w = u[:,1,None]+np.zeros_like(t)
    b = np.minimum(t,(x[3]-p.phys['v_min'])/p.phys['a_max'])+np.zeros_like(w)
    th,v = np.full_like(w,x[2]),np.full_like(w,x[3])
    dx,dy = arc_integral(th,v,a,w,b)
    dx2,dy2 = arc_integral(th+w*b,v+a*b,np.zeros_like(w),w,t-b)
    xy = np.stack([x[0]+dx+dx2,x[1]+dy+dy2],axis=-1)
    paths = np.array([box.distance(xy.reshape(-1,2)).reshape(w.shape).min(axis=1)-rad for box in boxes])
    safe = paths > x[3]*dt/2+1e-9
    return dict(individual=bool(safe.any(axis=1).all()),common=bool(safe.all(axis=0).any()),
                best_lower_mm=float((paths.min(axis=0).max()-x[3]*dt/2)*1000))


def evidence(root,case,cfg,p,worlds,v0):
    spec = worlds[case['world']]
    world = spec['w']
    result = json.loads((root/'leak'/(case['id']+'.json')).read_text())
    trace = json.loads((root/'M4_shifted'/'trajectories'/(case['id']+'_M4.json')).read_text())
    s = p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None else
            OccupancyGrid(*spec['grid'],p.map.resolution))
    kind,kw = options(cfg,ROBOT,'M4')
    gate = make_filter(p,kind,v0,**kw)
    result['fit_joint_positive_ticks'] = []
    first = result['joint_ticks'][0]
    for k,d in enumerate(trace['decisions']):
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        grid.integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],s.range),s.range,s.range_min)
        model = gate.scene(x,grid)
        boxes = boxes_from(model.faces.rectangles()[:gate._n_obstacle_faces],gate.units.length)
        label = witness(x,boxes,0,p.phys)
        if label in ('joint','joined') and d['risk']['h_mm']>=0:
            result['fit_joint_positive_ticks'].append(k)
        for row in result['rows']:
            if round(d['t'],6)==row['t']:
                row['fit']=label
        if k==first:
            # Retain only nearby boxes for the wall/interior distinction, never for the proof.
            near = [b for b in world.boxes if b.distance(x[:2])[0]-p.footprint_radius <= .26]
            result['near_gt']=[dict(center=list(map(float,b.center)),half=list(map(float,b.half))) for b in near]
            result['fit_arcs']=safe_arcs(x,boxes,0,p)
            result['gt_arcs']=safe_arcs(x,world.boxes,p.footprint_radius,p)
            if not result['gt_arcs']['individual'] or result['gt_arcs']['common']:
                raise ValueError('cross-check failed')
            result['state']=x.tolist()
            result['goal_distance_m']=float(np.linalg.norm(x[:2]-case['goal']))
            result['fit_near']=[dict(center=b.center,half=b.half,yaw=b.yaw) for b in boxes if b.distance(x[:2])[0]<.26]
    return result


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    args=ap.parse_args()
    cfg,cases,pilot=inputs(args.root)
    p,ws,v0=worker_inputs(ROBOT,cfg['effective_sensing_range'])
    rows=[evidence(args.root,cases[i],cfg,p,ws,v0) for i in pilot if i!=3]
    print(json.dumps(rows,indent=2,allow_nan=False))
