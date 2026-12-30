from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.a13_detected import scenario, single_deficits, scan
from benchmarks.a12_native import obs


@pytest.mark.parametrize('name', ['burger','qbot_forward'])
@pytest.mark.parametrize('yaw', [0.,.65])
def test_scan_agrees_with_segment_intersection(name, yaw):
    p = obs.load_profile(name)
    world, x, _ = scenario(p, dict(length=1., yaw=yaw, distance=.25, heading=-.22, initial_speed=.35))
    angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    stub = SimpleNamespace(p=p, angles=angles, update=lambda x,pose,ranges,tick: (pose,ranges))
    pose, ranges = scan(stub, world, x, 0)
    c,s = np.cos(yaw), np.sin(yaw)
    ox,oy = pose[:2] @ np.array([[c,-s],[s,c]])
    phi = angles+pose[2]-yaw
    t = (-p.footprint_radius-oy)/np.sin(phi)
    valid = (t>0) & (t<p.sensor.range) & (abs(ox+t*np.cos(phi)) <= p.units.length/2)
    assert valid.any()
    np.testing.assert_allclose(ranges, np.where(valid,t,np.inf), atol=1e-14, rtol=0)


def test_support_deficits_against_cell_corners():
    centers = np.array([[.5,.5],[2.5,1.5]])
    cells = np.array([[obs.OCCUPIED,0,0],[0,0,obs.OCCUPIED]])
    grid = SimpleNamespace(origin=np.zeros(2),res=1.,state=lambda: cells)
    frame = [1.,1.,1.2,.9,.65]
    measured = single_deficits(grid,.3,frame)
    corners = (centers[:,None,:]+np.array([[.5,.5],[-.5,.5],[.5,-.5],[-.5,-.5]])).reshape(-1,2)
    c,s = np.cos(.65),np.sin(.65)
    x,y = ((corners-1.) @ np.array([[c,-s],[s,c]])).T
    np.testing.assert_allclose([measured[k] for k in ('end','front','rear')],
        np.maximum([abs(x).max()+.3-1.2,y.max()+.3-.9,-y.min()+.3-.9],0),rtol=0,atol=1e-15)
