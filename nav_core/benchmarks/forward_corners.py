"""Four fixed, already-inflated geometries. Compare signs without closed-loop selection."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json

import numpy as np

from benchmarks.forward_leak import ROBOT, boxes_from, corner, full_grid, witness
from benchmarks.run import common_study, options, worker_inputs
from benchmarks.scenarios import forward_config
from nav_core.safety import make_filter
from nav_core.safety.scene import Scene


def geometry(name):
    # Ends and free-side normals in metres, after footprint inflation.
    e = .04 if name=='offset' else -.4
    lower = ((e,0),(2.,0),(0,1))
    side = ((0,e),(0,2.),(1,0))
    if name=='corridor':
        return [lower, ((-.4,.36),(2.,.36),(0,-1))]
    if name=='U':
        return [lower,side,((.70,-.4),(.70,2.),(-1,0))]
    if name not in ('L','offset'):
        raise ValueError(name)
    return [lower,side]


def sample(name):
    p,_,v0 = worker_inputs(ROBOT,2.)
    cfg = forward_config(common_study(feedback='shifted'))
    kind,kw = options(cfg,ROBOT,'M5')
    gate = make_filter(p,kind,v0,**dict(kw,corner_mode='sync',corner_delay='measured'))
    scale = gate.units.length
    a,b,n = map(np.asarray,zip(*geometry(name)))
    f = v0.place(a/scale,b/scale,n)
    boxes = boxes_from(f.rectangles(),scale)
    states = np.array([[d,.18,0,v] if name=='corridor' else [d,d,-3*np.pi/4,v]
                       for v in [.1,.2,.4,.6] for d in np.arange(65,506,10)/1000])
    z = np.array([gate.to_model(x) for x in states])
    label = [witness(x,boxes,0,p.phys) for x in states]
    scene = Scene(v0,f,None,gate.clearance,gate.horizon)
    scene.primitive_extension = scene.window_extension = True
    q = scene._v0_states(z)
    h4 = scene.hj_margin(z)
    scene.corners = gate.corner_windows(f)
    h5 = scene.hj_margin(z)
    if gate.corner_unconverged or np.any(h5>h4+1e-12):
        raise ValueError(name)
    g = corner.WindowGrid4D.around((.15,.15),2.,.05,30,11,.125,1.)
    term = corner.rectangles_terminal(g,f.rectangles(),v0.alpha)
    joint = g.interpolate(full_grid(g,term,v0.dynamics_params,v0.horizon),q)
    rows = [dict(x=x.tolist(),witness=w,h4_mm=float(u*scale*1000),h5_mm=float(h*scale*1000),direct=float(j))
            for x,w,u,h,j in zip(states,label,h4,h5,joint)]
    summary = {}
    for k in sorted(set(label)):
        mask = np.array(label)==k
        summary[k] = dict(n=int(mask.sum()),m4_negative=int(sum(mask&(h4<0))),m5_negative=int(sum(mask&(h5<0))),
                          direct_negative=int(sum(mask&(joint<0))))
    return dict(name=name,pairs=len(corner.find_corners(f)),windows=len(scene.corners),summary=summary,rows=rows)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--workers',type=int,default=2)
    args = ap.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        print(json.dumps(list(pool.map(sample,['L','offset','U','corridor'])),indent=2,allow_nan=False))
