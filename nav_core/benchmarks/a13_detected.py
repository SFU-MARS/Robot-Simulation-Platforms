"""Paired M6 diagnostic with simulated LiDAR and the navigation detector.

Truth enters scan synthesis and post-action evaluation only. No PDE solve.
"""
from argparse import ArgumentParser
from collections import Counter
from copy import deepcopy
from pathlib import Path

import numpy as np

from benchmarks.a12_m6 import Direct
from benchmarks.a12_native import obs, read
from benchmarks.a_theory_validation import digest_array, sha, write_json
from nav_core.mapping.collision import occupied_cell_level
from nav_core.nominal import make_nominal
from nav_core.safety.cbf_filter import cbf_controls
from nav_core.sim.world import Box, World

DATA = Path(__file__).parent / 'results/experiment_a/a12_m69'


def scenario(p, case):
    angle = case['yaw']
    c, s = np.cos(angle), np.sin(angle)
    rot = np.array([[c, -s], [s, c]])
    unit = p.units.length
    x = np.r_[unit * (rot @ [-1.35, case['distance']]), angle + case['heading']]
    if p.name != 'burger':
        x = np.r_[x, case['initial_speed']]
    goal = unit * (rot @ [1.35, case['distance']])
    # A zero-width box is exactly the segment used by the M6 contact evaluator.
    segment = Box(tuple(rot @ [0, -p.footprint_radius]), (unit*case['length']/2, 0.), angle)
    return World([segment]), x, goal


class Union:
    """Uncorrected union control for scans with more than one face."""
    def __init__(self, v0, faces):
        self.v0, self.faces = v0, faces
        self.outside = 0

    def hj_margin(self, z):
        pts = z[:, [0, 1, 3, 2]] if z.shape[1] == 4 else z
        local, inside = self.v0.local(pts, self.faces)
        self.outside += int((~inside).sum())
        return self.v0._face_values(local, inside, self.faces)[0].min(axis=0)


def single_deficits(grid, radius, frame):
    """Measure the support of all observed inflated cells outside each side."""
    cx, cy, hl, hw, angle = frame
    cells = np.argwhere(grid.state() == obs.OCCUPIED)[:, ::-1]
    centers = grid.origin + (cells+.5)*grid.res
    c, s = np.cos(angle), np.sin(angle)
    axes = np.array([[c,s],[-s,c]])
    projections = (centers - [cx,cy]) @ axes.T
    extent = .5*grid.res*(abs(c)+abs(s)) + radius
    return dict(end=max(0.,float(np.abs(projections[:,0]).max()+extent-hl)),
                front=max(0.,float(projections[:,1].max()+extent-hw)),
                rear=max(0.,float(-projections[:,1].min()+extent-hw)))


class Observer:
    def __init__(self, p, gate, v0):
        self.p, self.gate, self.v0 = p, gate, v0
        # Fixed across segment lengths, rotations and trajectories for each robot.
        half = 1.2 if p.name == 'burger' else 6.
        self.grid = obs.OccupancyGrid((-half, -half), (2*half, 2*half), p.map.resolution)
        self.angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
        self.model = None

    def update(self, x, pose, ranges, tick):
        sensor = self.p.sensor
        self.grid.integrate_scan(pose, self.angles, ranges, sensor.range, sensor.range_min)
        state = self.grid.state()
        faces = self.gate.scene(x, self.grid).faces
        self.model = None
        if len(faces):
            self.model = (Direct if len(faces) == 1 else Union)(self.v0, faces)
        scale = self.p.units.length
        frames = [np.r_[center*scale, hl*scale, hw*scale, beta].tolist()
                  for center, hl, hw, beta in faces.rectangles()]
        return dict(ms=50*tick, state=x.tolist(), map_hash=digest_array(state),
                    deficits=single_deficits(self.grid, self.p.footprint_radius, frames[0]) if len(frames)==1 else None,
                    hits=int(np.sum((ranges >= sensor.range_min) & (ranges < sensor.range))),
                    cells=int(np.sum(state == obs.OCCUPIED)), frames=frames,
                    faces=[np.r_[f.a, f.b, f.normal].tolist() for f in self.gate.obstacles.faces])

    def select(self, x, nominal):
        if self.model is None:
            return nominal, dict(modified=False, failed=False, outside=0)
        g, model = self.gate, self.model
        seen = []
        before = model.outside
        cmds, modified, failed = cbf_controls(
            model, g.to_model(x), g.control_to_model(nominal), 1, .05/self.p.units.time,
            .2, plant=g.plant_model, n_w=9, n_a=5, on_margin=lambda h, s: seen.append((h,s)))
        result = dict(h=seen[0][0], slack=seen[0][1], modified=bool(modified),
                      failed=bool(failed), outside=model.outside-before)
        return (None if failed else np.atleast_1d(g.controls_to_phys(cmds)[0])), result


def scan(observer, world, x, tick):
    pose = observer.p.sensor_pose(x)
    ranges = world.raycast(pose[:2], observer.angles+pose[2], observer.p.sensor.range)
    return observer.update(x, pose, ranges, tick)


def witness(observer, point, snapshot):
    """Signed distances in meters at a known physical contact, after control."""
    p, grid = observer.p, observer.grid
    cells = np.argwhere(grid.state() == obs.OCCUPIED)[:, ::-1]
    centers = grid.origin + (cells+.5)*grid.res
    level = occupied_cell_level(grid, point, p.footprint_radius)
    rect = [Box(tuple(f[:2]),tuple(f[2:4]),f[4]).distance(point)[0] for f in snapshot['frames']]
    return dict(point=point.tolist(), map_gap=float(level) if len(cells) else None,
                rect_gap=float(min(rect)) if rect else None, scan_ms=snapshot['ms'],
                faces=len(rect), frames=snapshot['frames'], centers=centers.tolist(),
                resolution=grid.res, radius=p.footprint_radius)


def replay_contact(p, case, source, observer):
    """Replay old states, freezing the trajectory. Use only scans before each command."""
    world, x, _ = scenario(p, case)
    assert source['status'] == 'collision'
    np.testing.assert_array_equal(source['rows'][0]['state'], x)
    for tick, row in enumerate(source['rows']):
        x = np.array(row['state'])
        if tick % 2 == 0:
            snapshot = scan(observer, world, x, tick)
    u = np.array(row['command'])
    path = np.array([p.model.step(x,u,i*.001) for i in range(51)])
    d = world.distance(path[:, :2])-p.footprint_radius
    np.testing.assert_allclose(d.min(), source['clearance'], rtol=0, atol=1e-14)
    return witness(observer, path[d.argmin(), :2], snapshot)


def feedback(p, case, observer):
    world, x, goal = scenario(p, case)
    planner = make_nominal(p, 'pursuit')
    vmax = p.model.v if len(x) == 3 else p.model.v_max
    rows, scans = [], []
    status, contact = 'timeout', None
    for tick in range(600):
        if np.linalg.norm(x[:2]-goal) <= .12*p.units.length:
            status = 'reach'
            break
        if tick % 2 == 0:
            scans.append(scan(observer, world, x, tick))
        nominal = np.atleast_1d(planner.control(x, goal))
        u, info = observer.select(x, nominal)
        row = dict(ms=tick*50, state=x.tolist(), n=len(scans[-1]['frames']),
                   nominal=nominal.tolist(), **info)
        if u is None:
            point = witness(observer, x[:2], scans[-1])
            row.update(map_gap=point['map_gap'], rect_gap=point['rect_gap'],
                       physical_gap=float(world.distance(x[:2])[0]-p.footprint_radius))
        rows.append(row)
        if u is None:
            status = 'infeasible'
            break
        path = np.array([p.model.step(x,u,i*.001) for i in range(51)])
        d = world.distance(path[:,:2])-p.footprint_radius
        row.update(command=u.tolist(), clearance=float(d.min()))
        x = path[-1]
        if d.min() <= vmax*.0005:
            status = 'collision' if d.min() <= 0 else 'uncertain'
            contact = witness(observer, path[d.argmin(),:2], scans[-1])
            break
    hist = Counter(len(s['frames']) for s in scans)
    summary = dict(status=status, stop_ms=50*sum('command' in r for r in rows),
                   scan_counts=dict(sorted(hist.items())), last_faces=rows[-1]['n'],
                   modified=sum(r['modified'] and not r['failed'] for r in rows), outside=sum(r['outside'] for r in rows),
                   clearance=min((r['clearance'] for r in rows if 'clearance' in r), default=None))
    return dict(summary=summary, rows=rows, scans=scans, contact=contact)


def main(out, archive):
    if not __debug__:
        raise ValueError('Assertions required')
    out.mkdir(exist_ok=False, parents=True)
    cfg = deepcopy(obs.load()['study'])
    cfg['safety']['unknown'] = 'free'
    sources = [Path(__file__), Path(__file__).with_name('a12_m6.py'),
               DATA/'complete.json', DATA/'cover.json',
               Path('nav_core/mapping/obstacles.py'), Path('nav_core/mapping/occupancy.py'),
               Path('nav_core/sim/world.py'), Path('nav_core/safety/scene.py'),
               Path('nav_core/safety/cbf_filter.py'), Path('../fast-brt/fast_brt/query.py')]
    data = dict(rows={}, sources={f.name:sha(f) for f in sources}, logs={})
    for suite in ['complete','cover']:
        cases = read(DATA/(suite+'.json'))['rows']
        assert sha(archive/suite/'m6.json') == sha(DATA/(suite+'.json'))
        for robot in sorted({v['robot'] for v in cases}):
            p, _, v0 = obs.worker_inputs(robot, obs.load_profile(robot).sensor.range)
            kind, kw = obs.options(cfg, robot, 'M4')
            for case in cases:
                if case['robot'] != robot or case['law'] != 'M6':
                    continue
                key = suite + case['tag']
                gate = obs.make_filter(p, kind, v0, **kw)
                try:
                    result = feedback(p, case, Observer(p, gate, v0))
                finally:
                    gate.close()
                old = []
                stride = 4 if suite == 'cover' else 3
                for other in cases:
                    if int(other['tag'])//stride != int(case['tag'])//stride:
                        continue
                    if other['law'] not in ('M6','extended') or other['status'] != 'collision':
                        continue
                    src = archive/suite/(other['tag']+'.json')
                    record = read(src)
                    assert all(record[k]==v for k,v in other.items() if k!='tag')
                    gate = obs.make_filter(p, kind, v0, **kw)
                    try:
                        point = replay_contact(p, case, record, Observer(p,gate,v0))
                    finally:
                        gate.close()
                    old.append(dict(law=other['law'], sha=sha(src), **point))
                result.update(case=case, replay=old)
                file = out/(key+'.json')
                write_json(file, result)
                data['logs'][file.name] = sha(file)
                data['rows'][key] = dict(robot=robot, old=case['status'], **result['summary'],
                    replay=[{k:v for k,v in w.items() if k not in ('frames','centers')} for w in old],
                    last=result['rows'][-1])
                print(key, case['status'], result['summary'], flush=True)
    write_json(out/'summary.json',data)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--archive', type=Path, required=True)
    args = parser.parse_args()
    main(args.out, args.archive)
