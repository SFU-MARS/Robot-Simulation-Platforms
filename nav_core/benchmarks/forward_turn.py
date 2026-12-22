"""Replay both 50 ms decisions of sync 027 at the loss of a physical escape."""
import json
import argparse
from pathlib import Path

import numpy as np

from benchmarks.forward_leak import ROBOT, inputs, worker_inputs, options, make_filter, OccupancyGrid, witness


def audit(root):
    cfg,cases,_=inputs(root)
    case=cases[27]
    p,ws,v0=worker_inputs(ROBOT,cfg['effective_sensing_range'])
    world=ws[case['world']]['w']
    d=json.loads((root/'M5_sync/trajectories'/(case['id']+'_M5.json')).read_text())['decisions']
    kind,kw=options(cfg,ROBOT,'M5')
    gate=make_filter(p,kind,v0,**kw)
    grid=OccupancyGrid.from_profile(p)
    s=p.sensor
    angles=np.arange(s.n_rays)*s.fov/s.n_rays
    for r in d[:22]:
        x=np.asarray(r['state'])
        pose=p.sensor_pose(x)
        grid.integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],s.range),s.range,s.range_min)
        scene=gate.scene(x,grid)
        us=gate.apply_scene(x,np.array(r['nominal']),scene)
        np.testing.assert_allclose(us,r['commands'],rtol=0,atol=1e-10)
        np.testing.assert_allclose(gate.risk['h_mm'],r['risk']['h_mm'],rtol=0,atol=1e-7)
    z=p.model.step(x,us[0],.05)
    out=dict(t=2.15,logged=us[1].tolist(),candidates=[])
    def h(y):
        return float(gate.model.hj_margin(gate.to_model(y)[None])[0]*gate.units.length*1000)
    out['h_mm']=h(z)
    for w in [0.,.5]:
        y=p.model.step(z,[us[1,0],w],.05)
        path=np.stack([p.model.step(y,[-.5,.5],t) for t in np.arange(321)*.01])
        cl=(world.distance(path[:,:2])-p.footprint_radius)*1000
        out['candidates'].append(dict(w=w,hn_mm=h(y),slack_mm=h(y)-(1-gate.gamma)*h(z),
                                      obstruction=witness(y,world.boxes,p.footprint_radius,p.phys),
                                      left_clearance_mm=float(cl.min()),
                                      lower_bound_mm=float(cl.min()-y[3]*.005*1000)))
    np.testing.assert_allclose(d[22]['state'],p.model.step(z,us[1],.05),atol=1e-10,rtol=0)
    return out


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    print(json.dumps(audit(ap.parse_args().root),indent=2,allow_nan=False))
