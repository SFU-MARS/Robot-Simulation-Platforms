"""M6 offline feedback control with a single known, static detected segment."""
from argparse import ArgumentParser
from copy import deepcopy
from itertools import product
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a12_native import grid, obs
from benchmarks.a_theory_validation import write_json, sha
from nav_core.nominal import make_nominal
from nav_core.safety.cbf_filter import cbf_controls


class Direct:
    """The detected segment already includes footprint offset. No grid or HJ solve."""
    def __init__(self, v0, faces):
        if len(faces) != 1:
            raise ValueError('M6 requires exactly one detected face')
        self.v0, self.faces = v0, faces
        self.outside = 0

    def hj_margin(self, z):
        pts = z[:, [0, 1, 3, 2]] if z.shape[1] == 4 else z
        local, inside = self.v0.local(pts, self.faces)
        self.outside += int((~inside).sum())
        return self.v0._face_values(local, inside, self.faces)[0][0]


def trial(gate, p, v0, length, yaw, distance, law, heading=-.22, speed=.35):
    # Physical scene: static horizontal segment with endpoints +/- length/2
    # in model units. It is the front of a wall offset by the disk radius.
    scale = p.units.length
    rot = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    transform = lambda z: rot @ np.array(z, float)
    span = length
    if law in ('extended','cover'):
        span += 2*p.footprint_radius/scale
    if law == 'cover':
        thickness_span = 2*p.footprint_radius*np.sqrt(v0.alpha)/scale
        if thickness_span > v0.l_ref:
            raise ValueError('no single rectangle covers both sides of this segment')
        span = max(span, thickness_span)
    endpoints = [transform([u*span, 0]) for u in (-.5, .5)]
    faces = v0.place(*endpoints, transform([0, 1]))
    model = Direct(v0, faces)
    planner = make_nominal(p, 'pursuit')
    x = np.array([*(scale*transform([-1.35, distance])), yaw+heading])
    if p.name != 'burger':
        x = np.r_[x, speed]
    goal = scale*transform([1.35, distance])
    gap = np.inf
    closest = None
    status = 'timeout'
    rows = []
    vmax = p.model.v if len(x)==3 else p.model.v_max
    for k in range(600):
        if np.linalg.norm(x[:2]-goal) <= .12*scale:
            status = 'reach'
            break
        u = np.atleast_1d(planner.control(x, goal))
        row = dict(state=x.tolist(), nominal=u.tolist())
        if law != 'nominal':
            before = perf_counter()
            seen = []
            cmds, modified, failed = cbf_controls(
                model, gate.to_model(x), gate.control_to_model(u), 1, .05/p.units.time,
                .2, plant=gate.plant_model, n_w=9, n_a=5,
                on_margin=lambda h, s: seen.append((h, s)))
            row.update(ms=1000*(perf_counter()-before), h=seen[0][0], slack=seen[0][1],
                       modified=bool(modified), infeasible=bool(failed))
            if failed:
                rows.append(row)
                status = 'infeasible'
                break
            u = np.atleast_1d(gate.controls_to_phys(cmds)[0])
        path = np.array([p.model.step(x,u,i*.001) for i in range(51)])
        # Physical point-to-segment clearance sampled every ms, independent of V0.
        local = path[:,:2] @ rot
        d = np.hypot(np.maximum(abs(local[:,0])-length*scale/2,0.),
                     local[:,1]+p.footprint_radius)-p.footprint_radius
        if d.min() < gap:
            gap = float(d.min())
            closest = dict(xy=local[d.argmin()].tolist(), time=k*.05+int(d.argmin())*.001,
                           beyond_end=float(abs(local[d.argmin(),0])-length*scale/2))
        rows.append(dict(**row, command=u.tolist(), clearance=float(d.min())))
        x = path[-1]
        if gap<=vmax*.0005:
            status = 'collision' if gap<=0 else 'uncertain'
            break
    latencies = [r['ms'] for r in rows if 'ms' in r]
    return dict(robot=p.name, length=length, yaw=yaw, heading=heading, initial_speed=float(rows[0]["state"][3]) if p.name!="burger" else .1, distance=distance, law=law, span=span, closest=closest,
        status=status, clearance=gap if np.isfinite(gap) else None, outside=model.outside,
        controls=sum('command' in r for r in rows), modified=sum(r.get('modified',False) for r in rows),
        median_ms=float(np.median(latencies)) if latencies else None, rows=rows)


def main(out, stress=False):
    out.mkdir(exist_ok=False)
    summary = []
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    for name in (('qbot_forward_A04',) if stress else ('burger_A09','qbot_forward_A04')):
        _, _, p, _ = grid(name)
        _, _, v0 = obs.worker_inputs(p.name,p.sensor.range)
        kind, kw = obs.options(cfg,p.name,'M4')
        gate = obs.make_filter(p,kind,v0,**kw)
        try:
            if stress:
                cases = product((1.,2.4),(0.,),(.10,.25,.45),(-.55,-.85),(.35,.65))
            else:
                cases = product((1.,2.4),(0.,.65),(.045,.25),(-.22,),(.35,))
            for length,yaw,distance,heading,speed in cases:
                for law in (('nominal','M6','extended','cover') if stress else ('nominal','M6','extended')):
                    data = trial(gate,p,v0,length,yaw,distance,law,heading,speed)
                    tag = str(len(summary))
                    write_json(out/(tag+'.json'),data)
                    data.pop('rows')
                    summary.append(dict(tag=tag,**data))
                    print(p.name,length,yaw,distance,law,data['status'],data['modified'],flush=True)
        finally:
            gate.close()
    write_json(out/'m6.json',dict(rows=summary,source=sha(Path(__file__))))


if __name__ == '__main__':
    ap = ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--stress',action='store_true')
    args=ap.parse_args()
    main(args.out,args.stress)
