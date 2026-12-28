"""Linux-native reconstruction of A1.0 and A1.1 for the M0--M4 study.

Keep archived inputs immutable. Record native/history equality separately,
including geometric roundoff. All arms use the same native fields.
"""
from copy import deepcopy
import numpy as np

from benchmarks import a12_native as native, a12_observation as obs
from benchmarks.a_theory_validation import sha, digest_array
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.corner import rectangles_plane


def domain(old):
    m = old['grid']
    shape = tuple(m['shape'])
    center = tuple(np.asarray(old['case']['focus']) / m['physical_length_per_model'])
    args = (center, m['half'], shape[0], shape[-1], m['lo'][-1])
    if shape[2] == 1:
        g = obs.WindowGrid(*args)
    else:
        g = obs.WindowGrid4D(*args,n_v=shape[2],v_min=m['speeds'][0],v_max=m['speeds'][-1])
    np.testing.assert_array_equal(g.lo,m['lo'])
    np.testing.assert_array_equal(g.dx,m['dx'])
    return g


def scan(case,p,v0,data,g):
    spec = obs.scene(case)
    grid = obs.OccupancyGrid(*spec['grid'],p.map.resolution)
    start = np.asarray(case['start'])
    pose = p.sensor_pose(start)
    angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    ranges = spec['w'].raycast(pose[:2],angles+pose[2],p.sensor.range)
    grid.integrate_scan(pose,angles,ranges,p.sensor.range,p.sensor.range_min)
    cfg = deepcopy(data['study'])
    cfg['safety']['unknown'] = 'free'
    kind,kw = obs.options(cfg,p.name,'M4')
    gate = obs.make_filter(p,kind,v0,**kw)
    try:
        model = gate.scene(start,grid)
        faces = model.faces
        assert not model.corners and len(faces)==gate._n_obstacle_faces>0
    finally:
        gate.close()
    xy = np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),axis=-1)*p.units.length
    plane = obs.occupied_cell_level(grid,xy,p.footprint_radius)/p.units.length
    return plane,faces,digest_array(grid.state())


def frozen():
    data = obs.load()
    for case in sorted(data['cases'],key=lambda x:x['id']):
        name = case['id']
        old = native.read(obs.BASE/(name+'.json'))
        assert case==old['case']
        g = domain(old)
        p,_,v0 = obs.worker_inputs(old['robot'],obs.load_profile(old['robot']).sensor.range)
        m = old['grid']
        assert p.units.length==m['physical_length_per_model']
        par = v0.dynamics_params
        op = obs.MonotoneReference(tuple(m['shape']),*g.dx[:2],g.axes()[-1],np.asarray(m['speeds']),
                                   par['wMax'],par.get('aMax',0.),m['cfl'])
        assert op.dt==m['dt']
        for stage,folder in [('A10','a1_initializer_certificate'),('A11','a11_observed_cells_full')]:
            path = obs.BASE.parent/folder/(name+'.json')
            history = native.read(path)
            assert history['passed'] and history['grid']==m
            checks = {}
            if stage=='A10':
                a,b,normal = np.asarray(case['faces']).transpose(1,0,2)
                faces = v0.place(a/p.units.length,b/p.units.length,normal)
                plane = rectangles_plane(g,faces.rectangles(),v0.alpha)
            else:
                plane,faces,map_sha = scan(case,p,v0,data,g)
                checks['map'] = map_sha==history['snapshot']['map_state_sha256']
                assert checks['map']
            ell = np.broadcast_to(plane[:,:,None,None],op.shape).copy()
            raw = obs.grid_min_value(v0,g,faces).reshape(op.shape)
            init = history['initializer']
            seed = np.minimum(ell,raw)
            seed[[0,-1]]=ell[[0,-1]]
            seed[:,[0,-1]]=ell[:,[0,-1]]
            checks.update(ell=digest_array(ell)==init['ell_sha256'], seed=digest_array(seed)==init['U_sha256'])
            if 'raw_sha256' in init:
                checks['raw'] = digest_array(raw)==init['raw_sha256']
            c = CertificateOperator(op,min(-1.,float(ell.min()),float(raw.min()))-1.)
            yield stage+'_'+name,c,raw,ell,dict(stage=stage,case=name,history=checks,source=str(path),
                source_sha=sha(path),events=[dict(tag='start',state=case['start'],action='scan')])
