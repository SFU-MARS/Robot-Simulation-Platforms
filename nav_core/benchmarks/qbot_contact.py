"""Retrospective QBot 058. Was the eventual contact already in the fitted geometry?"""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.fit_probe import FITS, occupied_clearance
from benchmarks.qbot_geometry import primitive_scene
from benchmarks.run import options, worker_inputs
from benchmarks.scenarios import ROOT
from nav_core.mapping import OccupancyGrid
from nav_core.robots import load_profile
from nav_core.safety import make_filter


def inspect(file, fit):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['safety'].update(FITS[fit])
    case = json.loads((ROOT/'scenarios/qbot_test.json').read_text())['cases'][58]
    p, maps, v0 = worker_inputs('qbot', load_profile('qbot').sensor.range)
    spec = maps[case['world']]
    sensor, world = p.sensor, spec['w']
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    grid = OccupancyGrid(*spec['grid'], p.map.resolution) if spec['grid'] else OccupancyGrid.from_profile(p)
    kind, kw = options(cfg, 'qbot', 'M4')
    gate = make_filter(p, kind, v0, **kw)
    plain = {k:v for k,v in kw.items() if k not in ('face_tol_cells', 'short_face_support')}
    shadows = {name:make_filter(p, kind, v0, **plain, **fit_kw) for name,fit_kw in FITS.items()}
    trace = json.loads(file.read_text())
    end = np.array(trace['trajectory'][-1])
    end_gap = world.distance(end[None,:2])[0]-p.footprint_radius
    if end_gap > 0:
        raise ValueError('expected a collision')
    duration = (len(trace['trajectory'])-1)*p.ctrl_dt/10
    scale = 1000*p.units.length
    rows = []
    previous = None
    prior_maps = {}
    def limiting(scene, n_obstacle, z):
        q = scene._v0_states(z)
        margins = v0.margins(q, scene.faces)[:,0]*scale
        j = int(margins.argmin())
        _, inside = v0.local(q,scene.faces)
        return dict(h_mm=margins[j], source='obstacle' if j<n_obstacle else 'frontier',
                    inside=bool(inside[j,0]), length_m=scene.faces.length[j]*p.units.length,
                    angle_deg=float(np.rad2deg(scene.faces.beta[j])%180))
    for d in trace['decisions']:
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        ranges = world.raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        model = gate.scene(x, grid)
        if d['t'] >= duration - 3 - p.ctrl_dt:
            current = {k:(g.scene(x, grid),g._n_obstacle_faces) for k,g in shadows.items()}
        if d['t'] < duration - 3:
            previous = model
            if d['t'] >= duration - 3 - p.ctrl_dt:
                prior_maps = current
            continue
        obs = primitive_scene(gate, [(f.a, f.b, f.normal) for f in gate.obstacles.faces])
        z = gate.to_model(x)[None]
        h = model.hj_margin(z)[0]*scale
        cross = {k:dict(before=limiting(*prior_maps[k],z), after=limiting(*current[k],z)) for k in FITS}
        np.testing.assert_allclose(cross[fit]['after']['h_mm'],h,atol=1e-6,rtol=0)
        if h+1e-6 < d['risk']['h_mm']:
            raise ValueError('raw margin below logged M5')
        rows.append(dict(t=round(d['t'], 3), v=x[3], strict_failures=d['infeasible'], fits=cross,
                         gap_mm=1000*(world.distance(x[None,:2])[0]-p.footprint_radius),
                         h_mm=d['risk']['h_mm'], raw_mm=h, previous_raw_mm=previous.hj_margin(z)[0]*scale,
                         end_cell_mm=occupied_clearance(grid, end[None,:2],p.footprint_radius)[0]*1000,
                         end_rect_mm=obs.margin(gate.to_model(end)[None])[0]*scale))
        previous = model
        prior_maps = current
    def lead(key):
        last_outside = max((j for j,r in enumerate(rows) if r[key]>0), default=-1)
        return None if last_outside == len(rows)-1 else round(duration-rows[last_outside+1]['t'], 3)
    return dict(end_t=round(duration,3), end_gap_mm=end_gap*1000, tail_s=round(duration-rows[0]['t'],3),
                sustained_cell_lead_s=lead('end_cell_mm'), sustained_rectangle_lead_s=lead('end_rect_mm'),
                first_failure_in_tail=next((r for r in rows if r['strict_failures']),None),
                raw_losses=[r['t'] for r in rows if r['previous_raw_mm'] >= 0 > r['raw_mm']], rows=rows)


if __name__ == '__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('tight',type=Path)
    ap.add_argument('support',type=Path)
    a=ap.parse_args()
    print(json.dumps({f:inspect(root/'trajectories/qbot_test_058_M5.json',f)
                      for f,root in [('tight',a.tight),('support',a.support)]}, allow_nan=False, indent=2))
