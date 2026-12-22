"""Experiment A. Freeze world geometry, starts, seeds and independently feasible references."""
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import common_study
from benchmarks.scenarios import ROOT, Reference, digest, forward_config
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.sim.world import Box, World

CONFIG = ROOT/'experiment_a.yaml'
MANIFEST = ROOT/'scenarios/experiment_a.json'


def settings():
    return yaml.safe_load(CONFIG.read_text())


def study():
    return dict(forward_config(common_study(feedback='shifted')), seed=settings()['seed'])


def axis(theta):
    return np.array([np.cos(theta), np.sin(theta)])


def layout(kind, angle, arm, scale, rot, radius, cfg):
    """Physical boxes and their ideal, footprint-offset approach faces for A1."""
    t = scale*cfg['thickness_m']
    gap = scale*cfg['opening_m']
    boxes, faces = [], []
    def wall(a, b, n, clip=None):
        # a,b bound the free-facing side before inflation, n points into free space.
        a, b, n = map(lambda q: np.array(q, float), (a,b,n))
        center = (a+b-t*n)/2
        boxes.append(Box(center.tolist(), [np.linalg.norm(b-a)/2,t/2], float(np.arctan2(*(b-a)[::-1]))))
        start = a+radius*n if clip is None else clip
        faces.append([start.tolist(), (b+radius*n).tolist(), n.tolist()])

    focus = np.zeros(2)
    if kind == 'L':
        half = np.deg2rad(angle/2)
        focus = axis(rot)*radius/np.sin(half)
        for sign in (-1,1):
            theta = rot + sign*half
            wall([0,0], arm*axis(theta), axis(theta-sign*np.pi/2), focus)
    elif kind == 'convex':
        # A diamond. The two visible faces meet at the rightmost vertex.
        h = arm*.42
        boxes.append(Box([0.,0.], [h,h], rot+np.pi/4))
        focus = axis(rot)*(np.sqrt(2)*h+radius)
        for sign in (-1,1):
            n = axis(rot+sign*np.pi/4)
            faces.append([(axis(rot)*np.sqrt(2)*h+radius*n).tolist(),
                          (axis(rot+sign*np.pi/2)*np.sqrt(2)*h+radius*n).tolist(),n.tolist()])
    elif kind == 'corridor':
        for sign in (-1,1):
            side = sign*axis(rot+np.pi/2)
            wall(-arm*axis(rot)+side*gap/2,arm*axis(rot)+side*gap/2,-side)
    elif kind == 'separated':
        for sign in (-1,1):
            side = sign*axis(rot+np.pi/2)
            wall(side*gap/2,side*(gap/2+arm),axis(rot))
    elif kind == 'wall':
        side = axis(rot+np.pi/2)
        wall(-arm*.55*side,arm*.55*side,axis(rot))
        focus = radius*axis(rot)
    else:
        raise ValueError(kind)
    return [asdict(b) for b in boxes], faces, focus.tolist()


def scene(case):
    h = case['room_half']
    boundary = [Box([s*(h+.05),0],[.05,h+.1]) for s in (-1,1)]
    boundary += [Box([0,s*(h+.05)],[h+.1,.05]) for s in (-1,1)]
    world = World([Box(**b) for b in case['boxes']] + boundary)
    return dict(w=world, grid=world.bounds())


def reference(profile, case, cfg):
    # Keep the archived fixed-speed validation contract for every individual reference.
    name = profile.name
    if profile.model.n_state == 4:
        speed = case['start'][3]
        if not profile.model.v_min <= speed <= profile.model.v_max:
            raise ValueError('out-of-range initial velocity')
        cfg = dict(cfg, robots=dict(cfg['robots'], **{name:dict(cfg['robots'][name], initial_speed=speed)}))
    return Reference(profile, scene(case)['w'], cfg)


def generate(name, index, cfg, design):
    p = load_profile(name)
    scale = design['scale'][name]
    group, col = divmod(index,4)
    kind = 'L' if group < 3 else design['controls'][col]
    seed, mppi, lidar = map(int,np.random.SeedSequence([design['seed'],p.model.n_state,index]).generate_state(3))
    rng = np.random.default_rng(seed)
    lo, hi = design['velocity_edges'][col:col+2]
    speed = float(rng.uniform(lo,hi)) if p.model.n_state == 4 else p.model.v
    distance = (design['qbot_distance_m'] if p.model.n_state == 4
                else design['burger_distance_edges_m'][col:col+2])
    approach = 'oblique' if (group+col)%2 and kind=='L' else 'direct'
    sign = 1 if (group+col//2)%2 else -1
    angle = None
    if kind=='L':
        # Cover each five-degree subinterval once without tying angle to speed.
        edges = np.linspace(*design['angle_bins_deg'][group],5)
        order = np.random.default_rng([design['seed'],group,900]).permutation(4)
        j = order[col]
        angle = rng.uniform(edges[j],edges[j+1])
    arm = rng.uniform(*design['arm_m'])*scale
    for attempt in range(1,cfg['sampling']['max_attempts']+1):
        rot = rng.uniform(-np.pi,np.pi)
        boxes, faces, focus = layout(kind,angle,arm,scale,rot,p.footprint_radius,design)
        dist = rng.uniform(*distance)
        bearing = rot + np.deg2rad(rng.uniform(-4,4))
        offset = sign*rng.uniform(*design[approach+'_deg'])
        heading = (bearing + np.deg2rad(offset)) % (2*np.pi)-np.pi
        start = [*(dist*axis(bearing)),heading]
        if p.model.n_state == 4:
            start.append(speed)
        goal = -scale*rng.uniform(1.45,2.25)*axis(rot+np.deg2rad(rng.uniform(-5,5)))
        case = dict(id=f'{name}_A{index+1:02}',robot=name,world=kind,room_half=scale*design['room_half_m'],
                    boxes=boxes, faces=faces, focus=focus, angle_deg=angle, arm_m=arm, rotation=rot,
                    approach=approach, offset_deg=offset, start=start, goal=goal.tolist(),
                    scenario_seed=seed, mppi_seed=mppi, lidar_seed=lidar, attempt=attempt)
        ref = reference(p,case,cfg)
        clearance = ref.world.distance([start[:2],goal])-ref.radius
        if clearance[0]<=cfg['sampling']['start_clearance'] or clearance[1]<=ref.robot['goal_radius']:
            continue
        if np.linalg.norm(start[:2]-goal) < cfg['sampling']['min_distance']:
            continue
        chord = ref.world.distance(np.linspace(start[:2],goal,301)).min()-ref.radius
        if (kind in ('corridor','separated')) != (chord>0):
            continue
        grid = ref.heuristic(start,goal)
        if grid is None:
            continue
        plan = ref.search(np.array(start),goal,grid)
        if plan is None:
            continue
        case.update(reference=plan,chord_clearance_m=float(chord))
        case['reference_m'] = ref.validate(case)
        return case
    raise RuntimeError(f'unresolved slot {name} A{index+1:02}')


def build():
    cfg, design = study(), settings()
    profiles = {n:digest(ROBOTS_DIR/(n+'.yaml')) for n in design['scale']}
    rows = []
    for name in profiles:
        for index in range(16):
            c = generate(name,index,cfg,design)
            print(c['id'],c['attempt'],len(c['reference']),flush=True)
            rows.append(c)
    return dict(design=design,study=cfg,profiles=profiles,cases=rows)


def load():
    data = json.loads(MANIFEST.read_text())
    if data['design']!=settings() or data['study']!=study():
        raise ValueError('configuration changed since scenario generation')
    for name in settings()['scale']:
        if data['profiles'][name]!=digest(ROBOTS_DIR/(name+'.yaml')):
            raise ValueError('robot profile changed')
    if [c['id'] for c in data['cases']] != [f'{n}_A{i:02}' for n in settings()['scale'] for i in range(1,17)]:
        raise ValueError('missing or duplicate scenario')
    return data


if __name__=='__main__':
    import argparse
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=MANIFEST)
    path=ap.parse_args().out
    path.write_text(json.dumps(build(),indent=2,allow_nan=False)+'\n')
