"""Physical geometry constraints for the Gazebo Classic QBot ray model."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from nav_core.robots import ROBOTS_DIR, load_profile


def test_qbot_scan_clears_collision_geometry():
    p = load_profile("qbot")
    link = ET.parse(ROBOTS_DIR.parent / "turtlebot3/turtlebot3_controls/models/qbot/model.sdf").find(
        "model/link[@name='base_link']")
    sensor = link.find("sensor[@name='qbot_lidar']")
    origin = np.fromstring(sensor.findtext("pose"), sep=" ")
    np.testing.assert_allclose(origin, [*p.sensor.offset, p.sensor.height, 0, 0, 0])
    assert float(sensor.findtext("ray/range/min")) == p.sensor.range_min
    assert float(sensor.findtext("ray/range/max")) == 12.
    assert float(sensor.findtext("ray/noise/stddev")) == .01
    for name in ("chassis", "lidar"):
        shape = link.find(f"collision[@name='{name}_collision']")
        pose = np.fromstring(shape.findtext("pose"), sep=" ")
        r = float(shape.findtext("geometry/cylinder/radius"))
        half = float(shape.findtext("geometry/cylinder/length")) / 2
        if name == "chassis":
            assert r == p.footprint_radius
            assert pose[2] - half == pytest.approx(.03)
            assert pose[2] + half < origin[2]
        else:
            np.testing.assert_allclose(pose, origin)
            assert r < p.sensor.range_min
            assert np.linalg.norm(pose[:2]) + r <= p.footprint_radius


def test_burger_classic_copy_uses_encoder_and_physical_inertia(tmp_path, monkeypatch):
    import runpy
    import tempfile
    from pathlib import Path

    pytest.importorskip("launch_ros")
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    try:
        tb = Path(get_package_share_directory("turtlebot3_gazebo"))
    except PackageNotFoundError:
        pytest.skip("needs the Classic Burger model")
    launch = runpy.run_path(str(ROBOTS_DIR.parent / "turtlebot3/turtlebot3_controls/launch/hj_launch_world_classic.launch.py"))
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    model = tb / "models/turtlebot3_burger/model.sdf"
    urdf = tb / "urdf/turtlebot3_burger.urdf"
    output = launch["encoder_odometry_model"](model, urdf)
    new = ET.parse(output)
    description = ET.parse(urdf)
    assert new.findtext(".//odometry_source") == "0"
    for name in ("base_link", "wheel_left_link", "wheel_right_link"):
        path = f"link[@name='{name}']/inertial/inertia"
        ref = description.find(path)
        for key, value in ref.attrib.items():
            assert new.findtext(f".//{path}/{key}") == value
    for name in ("imu_link", "base_footprint", "caster_back_link"):
        assert 0 < float(new.findtext(f".//link[@name='{name}']/inertial/inertia/izz")) < .001
    assert new.find(".//joint[@name='caster_back_joint']").get("type") == "fixed"
    caster = new.find(".//link[@name='caster_back_link']/collision")
    assert float(caster.findtext("surface/friction/ode/mu")) == 0
    assert float(caster.findtext("surface/friction/ode/mu2")) == 0
    for selector in (".//collision/geometry", ".//collision/pose", ".//collision/surface/contact",
                     ".//sensor", ".//wheel_separation", ".//wheel_diameter"):
        assert [ET.tostring(e) for e in new.findall(selector)] == [
            ET.tostring(e) for e in ET.parse(model).findall(selector)]


def test_qbot_world_has_external_returns_across_rear_sector():
    from nav_core.sim import World

    p = load_profile("qbot")
    world = World.from_sdf(ROBOTS_DIR.parent / p.world, p.sensor.height)
    pose = p.sensor_pose(np.array([-1.2, 0., 0.]))
    rays = world.raycast(pose[:2], np.arange(360) * np.pi / 180, p.sensor.range)
    assert rays[180] == pytest.approx(.821)
    assert rays.min() == pytest.approx(.75)


def test_qbot_drive_wheels_below_casters():
    model = ET.parse(ROBOTS_DIR.parent / "turtlebot3/turtlebot3_controls/models/qbot/model.sdf")
    for end in ("front", "back"):
        shape = model.find(f".//collision[@name='{end}_caster_collision']")
        z = float(shape.findtext("pose").split()[2])
        assert z - float(shape.findtext("geometry/sphere/radius")) == pytest.approx(.002)


def test_stationary_beam_fusion_retains_single_returns():
    from nav_core.mapping.occupancy import stationary_ranges

    obs = [[.31, np.nan, .31, .14, np.inf, np.nan],
           [.33, .14, .31, .32, np.inf, np.inf],
           [.32, np.inf, .13, .33, np.inf, np.nan]]
    np.testing.assert_allclose(stationary_ranges(obs), [.32, .14, .13, .14, np.inf, np.nan])


def test_continuous_guard_includes_corners_and_detects_gaps():
    import runpy
    from types import SimpleNamespace
    from nav_core.mapping import OCCUPIED
    from nav_core.safety.scene import Scene

    covered = runpy.run_path(str(ROBOTS_DIR.parent / "nav_core/scripts/audit_classic_start.py"))["covered_segments"]
    p = load_profile("burger")
    grid = SimpleNamespace(origin=np.array([-.01, -.01]), res=.02,
                           state=lambda: np.array([[OCCUPIED] + [0] * 19 + [OCCUPIED]]))
    model = Scene.__new__(Scene)
    model.rings, model.faces = None, []
    model.protect_cells(grid, p.units, p.footprint_radius, .01)
    point = np.full((1, 2), .01 + p.footprint_radius / np.sqrt(2))
    assert model.margin(p.units.pos_to_model(point))[0] == pytest.approx(-.01 / p.units.length)
    starts = np.zeros((2, 2))
    assert covered(model, p.units, starts, np.vstack((point, [.4, 0.]))).tolist() == [True, False]


def test_qbot_rechecks_braking_from_measurement(v0_4d, monkeypatch):
    from types import SimpleNamespace
    from nav_core.safety import make_filter

    gate = make_filter(load_profile("qbot"), "hj_backup", v0=v0_4d)
    gate.recheck_braking = True
    xm = np.array([0., 0., 0., .5])
    ws = np.zeros((gate.n_sub, 2))
    gate._commit((ws.copy(), 0.))
    scene = SimpleNamespace(margin=lambda xy: np.ones(len(xy)), clearance=.04)
    brake = np.tile([-1.25, .1], (gate.n_sub, 1))
    calls = []

    def find(z, model):
        calls.append(z.copy())
        return [(ws, 0.), None, (brake, 0.)][len(calls) - 1]

    monkeypatch.setattr(gate, "_find", find)
    controls, accepted = gate._gate(scene, xm, ws)
    assert not accepted and gate.braking_checks == 1
    assert calls[1][0] > calls[0][0] > 0
    np.testing.assert_array_equal(calls[2], xm)
    np.testing.assert_array_equal(controls, brake)
    monkeypatch.setattr(gate, "_find", lambda *args: None)
    with pytest.raises(RuntimeError, match="no valid braking witness"):
        gate._gate(scene, xm, ws)
