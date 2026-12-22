"""Forward-only collision audit. Geometry witnesses and finite-horizon HJ probes."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

import numpy as np
from numba import njit

from benchmarks.forward_sync import inputs, ROBOT
from benchmarks.run import options, worker_inputs
from nav_core.mapping import OccupancyGrid
from nav_core.safety import make_filter
from nav_core.sim.world import Box
from fast_brt import corner
from fast_brt.corner_numba import _new_4d


def envelope(x, vmin, a, w, dt=.01):
    """Continuous, maximum-braking +/- maximum-turn extreme paths in physical units.

    Up to pi/(2w), forward projection s along the initial heading is increasing.
    Every trajectory reaches s_ext(t) by t since its speed >= v_brake and
    cos(delta heading) >= cos(wt). Thus at each such s the absolute slope
    |dy/ds| <= tan(w*t_ext(s)). Integrating bounds y by the two extreme paths.
    """
    if not (x[3] >= vmin > 0 and a > 0 and w > 0):
        raise ValueError('requires forward-only dynamics')
    t = np.arange(int(np.floor(np.pi/(2*w*dt)))+1)*dt
    b = np.minimum(t, (x[3]-vmin)/a)
    # Exact integral of max(vmin,v-a*t)*exp(i*w*t) including the speed floor.
    iw = 1j*w
    z = ((x[3]-a*b)*np.exp(iw*b)-x[3]+vmin*(np.exp(iw*t)-np.exp(iw*b)))/iw + a*(np.exp(iw*b)-1)/iw**2
    paths = (x[0]+1j*x[1])+np.exp(1j*x[2])*np.stack((z,z.conj()))
    return np.stack((paths.real,paths.imag),axis=-1)


def joined_section(x, boxes, paths, tol=1e-12):
    """Sufficient test at a shared front vertex of two closed, inward rectangles.

    Interpret endpoints coincident to 1 pm as the same polyline vertex. Split the
    section there. Each half lies inside one convex rectangle if its outer end
    does. The next time sample gives an OUTER bound on the lateral displacement.
    """
    origin = np.asarray(x[:2])
    forward = np.array([np.cos(x[2]),np.sin(x[2])])
    lateral = np.array([-forward[1],forward[0]])
    s = (paths[0]-origin)@forward
    y = (paths[0]-origin)@lateral
    ends = []
    for i,box in enumerate(boxes):
        c,sn = np.cos(box.yaw),np.sin(box.yaw)
        hl,hw = box.half
        for sign in (-1,1):
            vertex = np.array(box.center)+sign*hl*np.array([c,sn])+hw*np.array([-sn,c])
            for j,other in ends:
                if j==i or np.linalg.norm(vertex-other)>tol:
                    continue
                mid = (vertex+other)/2-origin
                proj,off = mid@forward,mid@lateral
                k = np.searchsorted(s,proj)
                if k==0 or k==len(s) or abs(off)>=y[k]:
                    continue
                line = origin+proj*forward+np.array([-1.,1.])[:,None]*y[k]*lateral
                a,b = box.distance(line),boxes[j].distance(line)
                if min(max(a[0],b[1]),max(a[1],b[0])) < -1e-9:
                    return True
            ends.append((i,vertex))
    return False


def witness(x, boxes, radius, phys, dt=.01):
    """Sufficient continuous-time tests. Unresolved is never counted as safe."""
    paths = envelope(x,phys['v_min'],phys['a_max'],phys['w_max'],dt)
    dist = np.array([b.distance(paths.reshape(-1,2)).reshape(paths.shape[:2])-radius for b in boxes])
    if not len(dist):
        return 'empty'
    # A single convex inflated obstacle blocks an entire section.
    if np.any(dist.max(axis=1)<-1e-9):
        return 'single'
    # Each obstacle has a feasible path around it over this horizon. Check
    # inter-sample travel too. If one path works for every box, stop here.
    margin = x[3]*dt/2+1e-9
    safe = dist.min(axis=2)>margin
    if safe.all(axis=0).any():
        return 'escape'
    t = np.arange(paths.shape[1])*dt
    b = np.minimum(t,(x[3]-phys['v_min'])/phys['a_max'])
    reach = x[3]*b-.5*phys['a_max']*b*b+phys['v_min']*(t-b)
    straight = x[:2]+reach[:,None]*np.array([np.cos(x[2]),np.sin(x[2])])
    if all(box.distance(straight).min()>radius+margin for box in boxes):
        return 'escape'
    if not safe.any(axis=1).all():
        return 'unresolved'
    if radius==0 and joined_section(x,boxes,paths):
        return 'joined'
    # Certify an entire section blocked by the union via 1-Lipschitz distance.
    for j in np.flatnonzero(dist.min(axis=0).max(axis=0)<-1e-9):
        line = np.linspace(*paths[:,j],129)
        if np.min([b.distance(line)-radius for b in boxes],axis=0).max() < -np.linalg.norm(line[1]-line[0])/2-1e-9:
            return 'joint'
    return 'unresolved'


@njit(cache=True)
def _sweep(src, dst, terminal, n, dx, dt, c, s, v, a, w, lo, hi):
    for i in range(src.size):
        dst[i] = _new_4d(src,terminal,i,n[0],n[1],n[2],n[3],dx,dt,c,s,v,a,w,v[0],v[-1],lo,hi,True)


def full_grid(grid, terminal, params, horizon):
    """Unseeded BRT. Visit all sites including edges, recomputing dv bounds every step."""
    a,w = np.float32(params['aMax']),np.float32(params['wMax'])
    step = corner.Stepper4D(grid,corner.cfl_dt_4d(grid,a,w),a,w)
    src = np.array(terminal,dtype=np.float32,order='C',copy=True)
    dst = np.empty_like(src)
    term = src.ravel().copy()
    n, dx = np.array(grid.shape), np.array(step.dxs)
    for _ in range(int(np.ceil(horizon/float(step.dt)-1e-9))):
        lo,hi = step.deriv_bounds_v(src)
        _sweep(src.ravel(),dst.ravel(),term,n,dx,step.dt,step.cos,step.sin,step.v,a,w,lo,hi)
        src,dst = dst,src
    return src


def reference(v0, q, rects, world, units, radius, dx=.05, half=1.8):
    params = v0.dynamics_params
    g = corner.WindowGrid4D.around(q[:2],half,dx,30,11,params['vMin'],params['vMax'])
    def solve(field):
        terminal = np.broadcast_to(field[:,:,None,None],g.shape)
        V = full_grid(g,terminal,params,v0.horizon)
        return float(g.interpolate(V,q[None])[0])
    pts = np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),axis=-1)
    gt = (world.distance(pts.reshape(-1,2)*units.length)-radius).reshape(pts.shape[:2])/units.length
    return dict(gt=solve(gt), fitted=solve(corner.rectangles_plane(g,rects,v0.alpha)) if rects else None)


def boxes_from(rects, scale):
    return [Box(tuple(np.asarray(c)*scale),(hl*scale,hw*scale),beta) for c,hl,hw,beta in rects]


def probe(task):
    root,case,cfg = task
    p, worlds, v0 = worker_inputs(ROBOT,cfg['effective_sensing_range'])
    spec = worlds[case['world']]
    world = spec['w']
    trace = json.loads((root/'M4_shifted'/'trajectories'/(case['id']+'_M4.json')).read_text())
    decisions = trace['decisions']
    gt = [witness(d['state'],world.boxes,p.footprint_radius,p.phys) for d in decisions]
    first = next((k for k,g in enumerate(gt) if g in ('single','joint')),None)
    # Anchor immediately before the first certified trap. If no proof, use ~1s before contact.
    anchor = max(0, first-1 if first is not None else len(gt)-11)
    sel = sorted({anchor,len(gt)-1,first if first is not None else anchor})
    s = p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None else
            OccupancyGrid(*spec['grid'], p.map.resolution))
    kind, kw = options(cfg,ROBOT,'M4')
    gate = make_filter(p,kind,v0,**kw)
    kind, kw = options(cfg,ROBOT,'M5')
    rows = []
    for k,d in enumerate(decisions):
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        grid.integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],s.range),s.range,s.range_min)
        if k not in sel:
            continue
        model = gate.scene(x,grid)
        nominal = np.array(d['nominal'])
        np.testing.assert_allclose(gate.apply_scene(x,nominal,model),d['commands'],rtol=0,atol=1e-9)
        np.testing.assert_allclose(gate.risk['h_mm'],d['risk']['h_mm'],atol=1e-7,rtol=0)
        n = gate._n_obstacle_faces
        rects = model.faces.rectangles()[:n]
        boxes = boxes_from(rects,gate.units.length)
        pairs = [pair for pair in corner.find_corners(model.faces) if max(pair[1:])<n]
        row = dict(t=round(d['t'],6),gt=gt[k],fit=witness(x,boxes,0,p.phys),h4_mm=d['risk']['h_mm'],
                   slack_mm=d['risk']['best_slack_mm'],pairs=len(pairs),n_faces=n,
                   clearance_mm=float((world.distance(x[:2])[0]-p.footprint_radius)*1000),
                   fitted_clearance_mm=min((float(b.distance(x[:2])[0]*1000) for b in boxes),default=None))
        if k==anchor:
            instant = make_filter(p,kind,v0,**kw)
            instant._n_obstacle_faces = n
            model.corners = instant.corner_windows(model.faces,instant.units.pos_to_model(x[:2]))
            u = instant.apply_scene(x,nominal,model)
            if instant.corner_unconverged:
                raise ValueError('unconverged fresh window')
            q = model._v0_states(gate.to_model(x))[0]
            row.update(fresh_mm=instant.risk['h_mm'],changed=not np.allclose(u,d['commands'],atol=1e-9,rtol=0),
                       full_grid=reference(v0,q,rects,world,gate.units,p.footprint_radius),
                       windows=len(model.corners),q=q.tolist())
        rows.append(row)
    return dict(id=case['id'],first_block_s=None if first is None else round(first*p.ctrl_dt,6),
                joint_ticks=[i for i,v in enumerate(gt) if v=='joint'],rows=rows)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    ap.add_argument('--workers',type=int,default=3)
    args = ap.parse_args()
    cfg,cases,pilot = inputs(args.root)
    out = args.root/'leak'
    out.mkdir(exist_ok=True)
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = [pool.submit(probe,(args.root,cases[i],cfg)) for i in pilot if i!=3]
        for job in as_completed(jobs):
            row = job.result()
            (out/(row['id']+'.json')).write_text(json.dumps(row,indent=2,allow_nan=False))
            print(row['id'],row['first_block_s'],row['joint_ticks'],flush=True)
