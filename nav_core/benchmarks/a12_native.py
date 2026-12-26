"""A1.2 native baseline. Run from nav_core in a new, private output directory.

Read only the historical observation geometry, grid and provenance. Never import
a Mac field as a native initializer or rewrite a historical experiment.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import deepcopy
import json
from pathlib import Path
import platform
import sys
from time import perf_counter

import llvmlite
import numba
import numpy as np

from benchmarks import a12_observation as obs
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.corner import rectangles_plane
from nav_core.mapping.reuse import OccupiedLevelCache


def read(path):
    return json.loads(path.read_text())


def environment():
    return dict(system=platform.platform(), cpu=platform.processor(), python=sys.version,
                numpy=np.__version__, numba=numba.__version__, llvm=llvmlite.__version__)


def grid(name):
    """Recover the archived domain without requiring native ideal-face placement."""
    old = read(obs.BASE / (name + '.json'))
    m = old['grid']
    trace = read(obs.OUT / (name + '_trace.json'))
    meta = trace['grid']
    center = tuple(np.array(old['case']['focus']) / m['physical_length_per_model'])
    args = (center, m['half'], m['shape'][0], m['shape'][-1], m['lo'][-1])
    if m['shape'][2] == 1:
        original = obs.WindowGrid(*args)
    else:
        original = obs.WindowGrid4D(*args, n_v=m['shape'][2], v_min=m['speeds'][0],
                                    v_max=m['speeds'][-1])
    np.testing.assert_array_equal(original.lo, m['lo'])
    np.testing.assert_array_equal(original.dx, m['dx'])
    p = obs.load_profile(meta['robot'])
    states = [p.model.step(np.array(old['case']['start']), np.zeros(p.model.n_control),
                           e['time_s']) for e in obs.schedule(meta['robot'])]
    np.testing.assert_array_equal(states, meta['states'])
    assert obs.schedule(meta['robot']) == meta['events']
    g, pad = obs.covering_grid(original, np.array(states)[:, :2]/p.units.length,
                               obs.SETTINGS['query_margin_cells'])
    assert pad == meta['pad_cells_each_side']
    f = meta['fixed_contract']
    op = obs.MonotoneReference(tuple(f['shape']), *g.dx[:2], g.axes()[-1],
                               np.array(m['speeds']), f['w_max'], f['a_max'], m['cfl'])
    assert obs.contract(g, op, p.units.length) == f
    lower = -max(1., 2*(p.map.resolution+p.footprint_radius)/p.units.length)
    return g, CertificateOperator(op, lower), p, original


def coefficients(c):
    op = c.op
    return dict(cx=op.cx, cy=op.cy, bt=np.asarray(op.bt), bv=np.asarray(op.bv),
                center_upper=c.center_upper, lower=np.asarray(c.lower),
                theta=op.theta, speeds=op.speeds, dt=np.asarray(op.dt))


def acquire(name, root):
    g, c, p, original = grid(name)
    trace = read(obs.OUT / (name + '_trace.json'))
    old = read(obs.BASE / (name + '.json'))
    data = obs.load()
    case = next(x for x in data['cases'] if x['id'] == name)
    assert case == trace['case']
    _, _, v0 = obs.worker_inputs(p.name, p.sensor.range)
    assert v0.dynamics_params['wMax'] == c.op.w_max
    assert v0.dynamics_params.get('aMax', 0.) == c.op.a_max
    # Historical ideal rectangles are a provenance check only.
    rect = [(np.array(r['center']), r['half_length'], r['half_width'], r['beta'])
            for r in old['rectangles']]
    def ideal(frames):
        plane = rectangles_plane(original, frames, v0.alpha)
        return digest_array(np.broadcast_to(plane[:, :, None, None], old['grid']['shape']))
    assert ideal(rect) == old['initializer']['ell_sha256']
    a, b, n = np.array(old['case']['faces']).transpose(1, 0, 2)
    local = v0.place(a/p.units.length, b/p.units.length, n).rectangles()
    folder = root / name
    folder.mkdir()
    coeff = coefficients(c)
    np.savez(folder/'coefficients.npz', **coeff)
    contract = dict(grid=trace['grid']['fixed_contract'],
                    coefficients={k:digest_array(v) for k,v in coeff.items()},
                    precision='binary64', rounding='ordered nextafter toward +inf')
    spec = obs.scene(case)
    occ = obs.OccupancyGrid(*spec['grid'], p.map.resolution)
    cfg = deepcopy(data['study'])
    cfg['safety']['unknown'] = 'free'
    kind, kw = obs.options(cfg, p.name, 'M4')
    gate = obs.make_filter(p, kind, v0, **kw)
    xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1)*p.units.length
    angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    cache = OccupiedLevelCache()
    rows, seen = [], {}
    try:
        for r in trace['events']:
            i = r['event']
            state = np.array(r['state_physical'])
            np.testing.assert_array_equal(state, trace['grid']['states'][i])
            assert g.contains(state[:2]/p.units.length, 2*g.dx[0]-1e-12)[0]
            start = perf_counter()
            if r['action'] == 'scan':
                pose = p.sensor_pose(state)
                ranges = spec['w'].raycast(pose[:2], angles+pose[2], p.sensor.range)
                occ.integrate_scan(pose, angles, ranges, p.sensor.range, p.sensor.range_min)
            assert digest_array(occ.state()) == r['map_sha256']
            plane, geometry = cache.update(occ, xy, p.footprint_radius)
            np.testing.assert_array_equal(plane, obs.occupied_cell_level(occ, xy, p.footprint_radius))
            ell = np.broadcast_to(plane[:, :, None, None]/p.units.length, c.op.shape).copy()
            assert digest_array(ell) == r['ell_sha256']
            faces = gate.scene(state, occ).faces
            frames = np.array([np.r_[x,h,w,beta] for x,h,w,beta in faces.rectangles()])
            raw = obs.grid_min_value(v0, g, faces).reshape(c.op.shape)
            assert np.isfinite(raw).all() and len(faces)
            elapsed = perf_counter()-start
            key = obs.signature(dict(contract=contract, ell=r['ell_sha256']))
            assert (key in seen) == r['reused']
            tag = 'e%02d' % i
            if key not in seen:
                seen[key] = tag
                np.savez(folder/(tag+'_input.npz'), raw=raw, ell=ell, frames=frames,
                         occupied=occ.state()==obs.OCCUPIED)
            rows.append(dict(tag=tag, source=seen[key], key=key, action=r['action'],
                             time_s=r['time_s'], state=state.tolist(), geometry=geometry,
                             map_version=r['map_version'], ell_version=r['ell_version'],
                             map_sha=r['map_sha256'], ell_sha=r['ell_sha256'],
                             raw_sha=digest_array(raw), faces_sha=digest_array(frames),
                             mac_raw_match=digest_array(raw)==r['raw_initializer_sha256'],
                             mac_faces_match=digest_array(frames)==r['faces_sha256'],
                             acquisition_seconds=elapsed))
    finally:
        gate.close()
    def pack(frames):
        return [np.r_[x,h,w,beta].tolist() for x,h,w,beta in frames]
    meta = dict(case=name, contract=contract, events=rows, ideal_archived=pack(rect),
                ideal_native=pack(local), ideal_native_ell=ideal(local),
                ideal_archived_ell=old['initializer']['ell_sha256'],
                inputs={f.name:sha(f) for f in folder.glob('*.npz')})
    write_json(folder/'inputs.json', meta)
    return [(folder, tag) for tag in seen.values()]


def inputs(folder):
    meta = read(folder/'inputs.json')
    g, c, p, _ = grid(meta['case'])
    assert meta['contract']['coefficients'] == {k:digest_array(v) for k,v in coefficients(c).items()}
    assert all(sha(folder/f)==s for f,s in meta['inputs'].items())
    return meta, g, c, p


def solve(task):
    folder, tag = task
    meta, g, c, p = inputs(folder)
    with np.load(folder/(tag+'_input.npz')) as z:
        raw, ell = z['raw'], z['ell']
    rows = [r for r in meta['events'] if r['source']==tag]
    assert digest_array(raw)==rows[0]['raw_sha'] and digest_array(ell)==rows[0]['ell_sha']
    fields, info = obs.solve(raw, ell, c.op, folder.name, tag)
    assert info['passed'], info
    W, J, low = fields
    queries = []
    for r in rows:
        q = obs.model_query(p, np.array(r['state']))
        w, j, l = [obs.checked_query(g, f, q) for f in fields]
        assert abs(w-j)<=obs.SETTINGS['max_abs'] and (w<0)==(j<0)
        assert abs(l-j)<=obs.SETTINGS['bracket']
        queries.append(dict(tag=r['tag'], value=w, reference=j, lower=l))
    path = folder/(tag+'_fields.npz')
    with path.open('xb') as f:
        np.savez(f, W=W, J=J, lower=low)
    write_json(folder/(tag+'_fields.json'), dict(info=info, queries=queries,
               key=rows[0]['key'], arrays_sha256=sha(path)))
    return folder.name, tag, len(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--cases', nargs='+', choices=obs.SELECTED, default=obs.SELECTED)
    args = ap.parse_args()
    if not __debug__:
        raise RuntimeError('Assertions required')
    args.out.mkdir(parents=True, exist_ok=False)
    old = read(obs.OUT/'protocol.json')
    assert obs.signature({k:v for k,v in old.items() if k!='signature'}) == old['signature']
    assert old['settings']==obs.SETTINGS
    files = [Path(__file__), obs.OUT/'protocol.json', Path('nav_core/mapping/reuse.py'),
             Path('../fast-brt/fast_brt/certificate_reuse.py')]
    for key in old['source_sha256']:
        path = Path(key)
        if path.is_absolute():
            path = path.relative_to('/Users/hanyang/projects/Robot-Simulation-Platforms/nav_core')
        files.append(path)
    for robot, h in old['assets'].items():
        assert sha(Path('..')/obs.load_profile(robot).base_value)==h
    for name in args.cases:
        assert sha(obs.BASE/(name+'.json')) == old['baseline_sha256'][name]
        files.extend([obs.BASE/(name+'.json'), obs.OUT/(name+'_trace.json')])
    protocol = dict(environment=environment(), workers=args.workers, cases=args.cases,
                    source={str(f):sha(f) for f in files}, assets=old['assets'],
                    settings=obs.SETTINGS, method='native CPU actual V0; full max/min and upper/lower')
    protocol['signature'] = obs.signature(protocol)
    write_json(args.out/'protocol.json', protocol)
    results = []
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = []
        for name in args.cases:
            tasks = acquire(name, args.out)
            print(name, 'verified observations', len(tasks), 'unique problems', flush=True)
            jobs.extend(pool.submit(solve, t) for t in tasks)
        for job in as_completed(jobs):
            results.append(job.result())
            print('PASS', results[-1], flush=True)
    write_json(args.out/'acceptance.json', dict(results=results, passed=True,
               protocol=protocol['signature'], hashes={str(f.relative_to(args.out)):sha(f)
               for f in args.out.glob('*/*.json')}))


if __name__ == '__main__':
    main()
