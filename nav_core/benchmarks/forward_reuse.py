"""Check the last submitted geometry versus a cache-free solve in sync case 068."""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.forward_leak import (ROBOT, OccupancyGrid, boxes_from, inputs, make_filter,
                                     options, reference, witness, worker_inputs)


def check(root):
    cfg,cases,_=inputs(root)
    p,ws,v0=worker_inputs(ROBOT,cfg['effective_sensing_range'])
    case=cases[68]
    spec=ws[case['world']]
    world=spec['w']
    log=json.loads((root/'M5_sync/trajectories'/(case['id']+'_M5.json')).read_text())['decisions']
    first=next(i for i,d in enumerate(log) if witness(d['state'],world.boxes,p.footprint_radius,p.phys) in ('single','joint'))
    last=max(k for k,d in enumerate(log[:first+1]) if d['corner_solves'])
    s=p.sensor
    angles=np.arange(s.n_rays)*s.fov/s.n_rays
    grid=(OccupancyGrid.from_profile(p) if spec['grid'] is None else
          OccupancyGrid(*spec['grid'],p.map.resolution))
    kind,kw=options(cfg,ROBOT,'M5')
    out=dict(first_tick=first,last_solve_tick=last,rows=[])
    gate=make_filter(p,kind,v0,**kw)
    for k,d in enumerate(log[:first+1]):
        x=np.asarray(d['state'])
        pose=p.sensor_pose(x)
        grid.integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],s.range),s.range,s.range_min)
        if k<last:
            continue
        scene=gate.scene(x,grid)
        if gate.corner_solves!=log[last]['corner_solves'] or gate.corner_unconverged:
            raise ValueError('cannot reproduce slots from the last submission')
        u=gate.apply_scene(x,np.array(d['nominal']),scene)
        np.testing.assert_allclose(u,d['commands'],rtol=0,atol=1e-9)
        np.testing.assert_allclose(gate.risk['h_mm'],d['risk']['h_mm'],rtol=0,atol=1e-7)
        if k not in [first-1,first]:
            continue
        fresh=make_filter(p,kind,v0,**kw)
        model=fresh.scene(x,grid)
        uf=fresh.apply_scene(x,np.array(d['nominal']),model)
        if fresh.corner_unconverged:
            raise ValueError('unconverged solve')
        rects=model.faces.rectangles()[:fresh._n_obstacle_faces]
        q=model._v0_states(gate.to_model(x))[0]
        row=dict(t=round(d['t'],6),cached=gate.risk,fresh=fresh.risk,
                 cached_commands=u.tolist(),fresh_commands=uf.tolist(),
                 fit=witness(x,boxes_from(rects,gate.units.length),0,p.phys),
                 gt=witness(x,world.boxes,p.footprint_radius,p.phys))
        if k==first:
            row['full_grid']=reference(v0,q,rects,world,gate.units,p.footprint_radius)
        out['rows'].append(row)
    return out


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    print(json.dumps(check(ap.parse_args().root),indent=2,allow_nan=False))
