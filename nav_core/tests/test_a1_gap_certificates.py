"""Independent sanity checks for diagnostic sufficient certificates."""
from types import SimpleNamespace
import numpy as np
from scipy.integrate import quad
from benchmarks.a1_gap_certificates import segment, trig_range, unavoidable
from nav_core.sim.world import Box, World
from benchmarks.a1_boundary_coverage import rounded_boundary, face_coordinates, sensing_scope


def test_trig_enclosure_crosses_periodic_extrema():
    rng=np.random.default_rng(20261224)
    for _ in range(100):
        center=rng.uniform(-12,12);half=rng.uniform(0,7)
        lo,hi=trig_range(center,half);values=np.cos(np.linspace(center-half,center+half,1001))
        assert values.min()>=lo-1e-14 and values.max()<=hi+1e-14


def test_accelerated_arc_matches_independent_quadrature():
    for omega in [-.5,0,.5]:
        theta=.7;v=.6;a=-.5;T=1.
        offsets,heading,speed,error=segment(theta,v,omega,a,T)
        expected=[quad(lambda t:(v+a*t)*f(theta+omega*t),0,T)[0] for f in [np.cos,np.sin]]
        np.testing.assert_allclose(offsets[-1],expected,atol=1e-12,rtol=0)
        assert abs(speed-.1)<1e-12 and heading==theta+omega*T and error>0


def test_head_on_collision_and_away_motion_negative_control():
    world=World([Box((0.,0.),(.01,1.))]);p=SimpleNamespace(phys={'v':.1,'w_max':1.},footprint_radius=.1)
    points=np.array([[-.14,0.]])
    times,w=unavoidable(points,0.,.1,p,world)
    assert np.isfinite(times[0]) and w[0]['clearance_upper_m']<0
    # Heading away has a collision-free straight trajectory for all time.
    times,_=unavoidable(points,np.pi,.1,p,world)
    assert np.isnan(times[0])


def test_forward_speed_control_samples_inside_certificate_enclosure():
    world=World([Box((0.,0.),(.01,1.))]);p=SimpleNamespace(phys={'v_min':.1,'v_max':.8,'a_max':.5,'w_max':.5},footprint_radius=.1)
    point=np.array([[-.14,0.]])
    times,w=unavoidable(point,0.,.5,p,world)
    assert np.isfinite(times[0])
    rng=np.random.default_rng(20261224);T=times[0];dt=T/100
    lower=np.array(w[0]['reachable_position_lower_local_m']);upper=np.array(w[0]['reachable_position_upper_local_m'])
    for _ in range(64):
        xy=point[0].copy();heading=0.;speed=.5
        for __ in range(100):
            omega=rng.uniform(-.5,.5);a=rng.uniform(-.5,.5)
            a=(np.clip(speed+a*dt,.1,.8)-speed)/dt
            offsets,heading,speed,_=segment(heading,speed,omega,a,dt)
            xy+=offsets[-1]
        assert np.all(xy>=lower-1e-10) and np.all(xy<=upper+1e-10)
        assert world.distance(xy)[0]-.1<0


def test_analytic_offset_samples_lie_on_rotated_box_boundary():
    for yaw in [0., .37, -2.1]:
        box = Box((.23, -.17), (.31, .09), yaw)
        points = rounded_boundary(box, .124)
        np.testing.assert_allclose(box.distance(points), .124, atol=3e-16, rtol=0)


def test_connected_inward_faces_do_not_imply_boundary_containment():
    # Two front edges meet, yet a point behind both supporting lines is beyond
    # both endcaps. Arbitrary inward thickening leaves that point uncovered.
    faces = [dict(a=[0.,0.], b=[1.,0.], normal=[0.,1.]),
             dict(a=[0.,1.], b=[0.,0.], normal=[1.,0.])]
    point = np.array([-.01, -.02])
    for f in faces:
        coordinates = face_coordinates(point, f)
        assert coordinates['outward_normal_m'] < 0
        assert coordinates['endpoint_overshoot_m'] > 0
    for depth in [.1, 1., 100.]:
        rects = World([Box((.5,-depth/2),(.5,depth/2)),
                       Box((-depth/2,.5),(depth/2,.5))])
        np.testing.assert_allclose(rects.distance(point), .01, atol=1e-14)


def test_full_range_gate_uses_farthest_vertex_not_obstacle_center():
    r = dict(robot='burger', snapshot=dict(sensor_pose=[0.,0.,0.], sensor_range_m=1., beam_count=360),
             case=dict(room_half=3., boxes=[dict(center=[.9,0.], half=[.2,.1], yaw=0.)]))
    result = sensing_scope(r)
    assert not result['full_physical_obstacle_in_range']
    np.testing.assert_allclose(result['max_physical_vertex_distance_m'], np.hypot(1.1,.1))
    r['snapshot']['sensor_range_m'] = 1.2
    assert sensing_scope(r)['full_physical_obstacle_in_range']


def test_obstacles_in_range_can_still_be_occluded():
    r = dict(robot='burger', snapshot=dict(sensor_pose=[0.,0.,0.], sensor_range_m=2., beam_count=360),
             case=dict(room_half=3., boxes=[dict(center=[.5,0.], half=[.05,.2], yaw=0.),
                                          dict(center=[1.,0.], half=[.1,.1], yaw=0.)]))
    result = sensing_scope(r)
    assert result['full_physical_obstacle_in_range']
    back = [e for e in result['front_facing_edge_samples'] if e['box_index']==1]
    assert len(back)==1 and back[0]['unoccluded_samples']==0 and back[0]['actual_beam_hits']==0
