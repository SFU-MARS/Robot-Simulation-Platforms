"""
The node end to end without ROS: rclpy and the message types are replaced by stubs, nav_core's simulated world plays
Gazebo (a LiDAR scan by ray casting, odometry from the true pose in the odom frame), and the published cmd_vel is
executed with exact arcs. Checks the parameters, the control callback, the CSV log and the markers before the first
run in Gazebo. Needs nav_core on PYTHONPATH and the profile's V0 (nav_core/scripts/fetch_v0.py); skipped otherwise.

    cd ros2/fastbrt_nav && PYTHONPATH=.:../../nav_core python -m pytest -q test/test_node_without_ros.py -s
"""

import csv
import math
import sys
import types

import numpy as np
import pytest

nav_core = pytest.importorskip("nav_core")


class Msg:
    """Any message: fields appear on first use (nested), like the fields of a ROS message."""

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        child = Msg()
        setattr(self, name, child)
        return child


class Pub:
    def __init__(self, topic, sink):
        self.topic, self.sink = topic, sink

    def publish(self, msg):
        self.sink.setdefault(self.topic, []).append(msg)


class StubNode:
    """The parts of rclpy.node.Node the node uses; parameters can be preset in ``preset``."""
    preset = {}

    def __init__(self, name):
        self._params = {"use_sim_time": self.preset.get("use_sim_time", False)}
        self.published = {}
        self.sim_t = 0.0

    def declare_parameter(self, key, default):
        self._params[key] = self.preset.get(key, default)

    def get_parameter(self, key):
        return Msg(value=self._params[key])

    def create_subscription(self, *a, **k):
        pass

    def create_publisher(self, typ, topic, depth):
        return Pub(topic, self.published)

    def create_timer(self, *a):
        pass

    def get_logger(self):
        return Msg(info=lambda s: None, error=lambda s: print("[error]", s))

    def get_clock(self):
        return Msg(now=lambda: Msg(nanoseconds=int(self.sim_t * 1e9), to_msg=lambda: Msg()))

    def destroy_node(self):
        pass


def install_stubs():
    def msg_module(name, classes):
        module = types.ModuleType(name)
        for c in classes:
            setattr(module, c, type(c, (Msg,), {"ADD": 0, "LINE_LIST": 5, "SPHERE_LIST": 7}))
        return module
    rclpy = types.ModuleType("rclpy")
    rclpy.init = rclpy.shutdown = lambda *a: None
    rclpy.ok = lambda: True
    node = types.ModuleType("rclpy.node")
    node.Node = StubNode
    qos = types.ModuleType("rclpy.qos")
    qos.qos_profile_sensor_data = None
    modules = {"rclpy": rclpy, "rclpy.node": node, "rclpy.qos": qos}
    for package, classes in (("geometry_msgs", ["Point", "Twist"]), ("nav_msgs", ["OccupancyGrid", "Odometry"]),
                             ("sensor_msgs", ["LaserScan"]), ("std_msgs", ["String"]),
                             ("visualization_msgs", ["Marker", "MarkerArray"])):
        modules[package] = types.ModuleType(package)
        modules[package + ".msg"] = msg_module(package + ".msg", classes)
    markers = modules["visualization_msgs.msg"]
    markers.MarkerArray.__init__ = lambda self, **kw: self.__dict__.update(kw, markers=[])
    markers.Marker.__init__ = lambda self, **kw: self.__dict__.update(kw, points=[])
    return modules


@pytest.fixture
def node_class(monkeypatch):
    for name, module in install_stubs().items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delitem(sys.modules, "fastbrt_nav.nav_node", raising=False)
    from fastbrt_nav.nav_node import FastBrtNav
    from nav_core.robots import load_profile
    from nav_core.safety.scene import REPO_ROOT
    if not (REPO_ROOT / load_profile("burger").base_value).is_file():
        pytest.skip("no V0 file (python scripts/fetch_v0.py in nav_core)")
    return FastBrtNav


def stamp(t):
    return Msg(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


def drive(FastBrtNav, params, x0=(-0.8, -0.8, 0.2), goal=(0.7, 0.2), t_max=40.0, scan_phase=1):
    """Run the node in the simulated world, like Gazebo: odometry every 0.05 s (one sub-step), a scan once per
    control period at sub-step ``scan_phase`` from the LiDAR's pose then (so it is used later, at the next control
    period, while the robot has turned on); both time-stamped. Returns (node, min clearance in m, scan error in m:
    the largest misplacement of a return at the sensing range, from the pose the node integrated each scan at)."""
    from nav_core.robots import ROBOTS_DIR
    from nav_core.sim import World
    from nav_core.sim.loop import unicycle_step
    StubNode.preset = dict(params, spawn=list(x0[:3]), goal=list(goal))
    node = FastBrtNav()
    p = node.profile
    world = World.from_sdf(ROBOTS_DIR.parent / p.world, plane_z=p.sensor.height)
    s = p.sensor
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    x, worst = np.array(x0[:3], float), np.inf
    vel = 0.0                                                      # forward speed (the odometry twist)
    c, sn = math.cos(x0[2]), math.sin(x0[2])
    n_sub = 4
    h = p.ctrl_dt / n_sub

    def publish(t):
        d = x[:2] - np.array(x0[:2])
        yaw = x[2] - x0[2]                                         # odometry starts at the spawn pose
        node.on_odom(Msg(header=Msg(stamp=stamp(t)),
                         pose=Msg(pose=Msg(position=Msg(x=c * d[0] + sn * d[1], y=-sn * d[0] + c * d[1]),
                                           orientation=Msg(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))),
                         twist=Msg(twist=Msg(linear=Msg(x=vel)))))

    def scan(t):
        xs = p.sensor_pose(x)
        ranges = world.raycast(xs[:2], xs[2] + angles, s.range)
        node.on_scan(Msg(header=Msg(stamp=stamp(t)), angle_min=0.0, angle_increment=s.fov / s.n_rays,
                         ranges=list(ranges), range_min=s.range_min, range_max=s.range))

    used = []                                                      # (pose the node used, true LiDAR pose)
    truth = {}
    integrate = node.grid.integrate_scan

    def record(pose, *args, **kw):
        used.append((np.asarray(pose, float).copy(), truth[round(node.scan_time_next, 6)]))
        return integrate(pose, *args, **kw)

    node.grid.integrate_scan = record
    pending = []

    def scan_now(t):
        truth[round(t, 6)] = p.sensor_pose(x)
        pending.append(t)
        scan(t)

    publish(0.0)
    scan_now(0.0)
    while node.sim_t < t_max and node.state not in ("reached", "stopped"):
        stamps = list(pending)
        pending.clear()
        node.scan_time_next = stamps[0] if stamps else None
        if stamps:                                                 # the node integrates pending scans in order
            original = record

            def ordered(pose, *a, _it=iter(stamps), **k):
                node.scan_time_next = next(_it)
                return original(pose, *a, **k)
            node.grid.integrate_scan = ordered
        node.on_control()                                          # publishes the first rate of the period
        node.grid.integrate_scan = record
        for k in range(n_sub):
            if k:
                node.on_sub_step()
            cmd = node.published["cmd_vel"][-1]
            v = cmd.linear.__dict__.get("x", 0.0)
            w = cmd.angular.__dict__.get("z", 0.0)
            vel = v if isinstance(v, float) else 0.0               # the plant follows the commanded speed
            x = unicycle_step(x, vel, w if isinstance(w, float) else 0.0, h)
            worst = min(worst, world.distance(x[None, :2])[0] - p.footprint_radius)
            node.sim_t += h
            publish(node.sim_t)
            if k == scan_phase:
                scan_now(node.sim_t)
    node.write_log()
    # how far a return at the sensing range lands from where it should: position error + range x heading error
    error = max((float(np.hypot(*(u[:2] - t[:2]))) + s.range * abs((u[2] - t[2] + np.pi) % (2 * np.pi) - np.pi)
                 for u, t in used), default=0.0)
    return node, worst, error


@pytest.mark.parametrize("params", [dict(filter="backup"), dict(filter="hj", nominal="pursuit"),
                                    dict(filter="hj_backup", margin=0.03), dict(filter="none")])
def test_node_reaches_the_goal(node_class, params, tmp_path):
    log = tmp_path / "log.csv"
    node, worst, error = drive(node_class, dict(params, log_path=str(log)))
    assert node.state == "reached", node.state
    assert worst > 0.0                                             # no collision on the way
    assert node.published["cmd_vel"] and node.published["map"]
    namespaces = {m.ns for arr in node.published["fastbrt_markers"] for m in arr.markers}
    assert {"faces", "region", "corner_windows"} <= namespaces
    rows = list(csv.DictReader(open(log)))
    assert rows and {"decide_s", "scan_age", "intervened", "interventions", "corner_windows",
                     "corner_solves"} <= set(rows[0])
    assert error < 0.005                                           # every scan integrated at its true LiDAR pose
    if params["filter"] == "hj":                                   # hj corrects the corners by default
        assert node.safety.corners and node.safety.corner_mode == "thread"
        assert int(rows[-1]["interventions"]) > 0


def test_default_methods_are_mppi_and_hj_backup(node_class):
    StubNode.preset = {}
    node = node_class()
    assert type(node.nominal).__name__ == "MPPI"
    assert type(node.safety).__name__ == "HJBackupFilter"


def test_corner_and_margin_parameters(node_class):
    StubNode.preset = dict(filter="hj_backup", corners="true", corner_mode="sync", margin=0.05)
    node = node_class()
    assert node.safety.corners and node.safety.corner_mode == "sync"
    assert node.safety.margin == pytest.approx(0.05)
    StubNode.preset = dict(filter="hj", corners="false")
    assert not node_class().safety.corners
    StubNode.preset = dict(filter="hj", corners="maybe")
    with pytest.raises(ValueError, match="corners"):
        node_class()


def test_scans_are_integrated_at_their_own_time(node_class, monkeypatch):
    """A scan is used up to a control period after it was taken, while the robot turns at up to 1 rad/s: integrated
    at the newest pose instead of the pose at its time stamp, the obstacles are mapped several cm off"""
    from fastbrt_nav import conversions
    params = dict(filter="none", nominal="pursuit")
    node, _, aligned = drive(node_class, params, t_max=8.0, scan_phase=0)
    monkeypatch.setattr(conversions.PoseHistory, "at", lambda self, t: self.poses[-1].copy())
    _, _, newest = drive(node_class, params, t_max=8.0, scan_phase=0)
    assert aligned < 0.005 and newest > 0.03                       # several cm at 0.8 m when not aligned


def test_node_stops_while_a_sensor_is_silent(node_class):
    """No scan or no odometry for sensor_timeout: zero speed, no rates, until both come again; then the backup filter
    commits a new witness from where the robot stopped"""
    class Recording(node_class):
        def on_odom(self, msg):
            self.last_odom = msg
            super().on_odom(msg)

        def on_scan(self, msg):
            self.last_scan = msg
            super().on_scan(msg)

    speed = lambda: node.published["cmd_vel"][-1].linear.__dict__.get("x", 0.0)
    node, _, _ = drive(Recording, dict(filter="backup"), t_max=2.0)
    assert node.state == "driving" and speed() > 0
    node.sim_t += 1.0                                              # nothing arrives for 1 s (timeout 0.5 s)
    node.on_control()
    assert node.state == "silent" and speed() == 0.0 and not node.queue
    node.on_sub_step()
    assert speed() == 0.0
    node.on_odom(node.last_odom)                                   # odometry only: still silent
    node.on_control()
    assert node.state == "silent"
    node.on_scan(node.last_scan)
    restarts, restart = [], node.safety.restart
    node.safety.restart = lambda: (restarts.append(1), restart())
    node.on_control()
    assert node.state == "driving" and speed() == pytest.approx(node.profile.phys["v"])
    assert restarts == [1] and node.safety.started                 # a new witness from where it stopped


def test_node_rejects_a_robot_it_cannot_drive(node_class):
    StubNode.preset = dict(robot="crazyflie")                  # a placeholder profile (6D, no dynamics yet)
    with pytest.raises(RuntimeError, match="placeholder"):
        node_class()


@pytest.mark.parametrize("filt", ["backup", "hj_backup"])
def test_qbot_node_reaches_the_goal(node_class, filt, tmp_path):
    """Dubins 4D through the node: speed from the odometry twist, (a, w) from the filter turned into speeds; the
    QBot crosses its arena without collision, within its speed limits"""
    from nav_core.robots import load_profile
    from nav_core.safety.scene import REPO_ROOT
    if not (REPO_ROOT / load_profile("qbot").base_value).is_file():
        pytest.skip("no QBot V0 file (python scripts/fetch_v0.py --all in nav_core)")
    log = tmp_path / "qbot.csv"
    node, worst, _ = drive(node_class, dict(robot="qbot", filter=filt, goal_radius=0.2, log_path=str(log)),
                           x0=(-1.2, 0.0, 0.0), goal=(1.2, -1.2), t_max=30.0)
    assert node.state == "reached", node.state
    assert worst > 0.0
    speeds = [c.linear.__dict__.get("x", 0.0) for c in node.published["cmd_vel"]]
    assert -0.2 - 1e-9 <= min(speeds) and max(speeds) <= 0.8 + 1e-9 and max(speeds) > 0.3
    rows = list(csv.DictReader(open(log)))
    assert rows and {"v", "a_nom", "a", "v_cmd"} <= set(rows[0])


def test_qbot_commands_follow_the_speed_limits(node_class):
    """(a, w) per sub-step -> mean speed per sub-step: the speed follows a and stops at v_max / v_min; the model's end
    speed rides along (the next period's speed is the odometry's mean speed plus end - mean)"""
    StubNode.preset = dict(robot="qbot", filter="none")
    node = node_class()
    h = node.profile.ctrl_dt / 2
    cmds = node.commands(np.array([[0.5, 0.1], [0.5, -0.2]]), np.array([0.0, 0.0, 0.0, 0.78]))
    t1 = (0.8 - 0.78) / 0.5                                        # v_max reached after 0.04 s of the 0.05 s
    assert cmds[0] == (pytest.approx((0.5 * (0.78 + 0.8) * t1 + 0.8 * (h - t1)) / h), 0.1, pytest.approx(0.8))
    slow = node.commands(np.array([[0.5, 0.0]]), np.array([0.0, 0.0, 0.0, 0.5]))
    assert slow[0][0] == pytest.approx(0.5 + 0.5 * 0.5 * node.profile.ctrl_dt)   # below the limit: mean speed
    assert slow[0][2] == pytest.approx(0.5 + 0.5 * node.profile.ctrl_dt)         # ... and the model's end speed
    assert cmds[1] == (pytest.approx(0.8), -0.2, pytest.approx(0.8))   # saturated: holds v_max
    back = node.commands(np.array([[-0.5, 0.0]] * 2), np.array([0.0, 0.0, 0.0, -0.19]))
    assert back[-1][0] == pytest.approx(-0.2) and all(c[0] >= -0.2 - 1e-12 for c in back)   # holds v_min



def test_qbot_fit_audit(node_class, tmp_path):
    path = tmp_path / "qbot_fit.csv"
    node, _, _ = drive(node_class, dict(robot="qbot", filter="hj_cbf", face_tol_cells=1.5,
                                       short_face_support=True, cbf_monitor=True, corners="false",
                                       log_path=str(path)), x0=(-1.2, 0, 0), goal=(1.2, -1.2), t_max=.5)
    assert node.safety.short_face_support and node.safety.face_tol_cells == 1.5
    with path.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) >= 2 and rows[0]["prior_raw_mm"] == ""
    assert all(row["raw_mm"] == row["h_mm"] for row in rows)
    assert all(row["prior_raw_mm"] and row["prior_raw_mm"] == row["prior_full_mm"] for row in rows[1:])
    assert sum(int(r["cbf_infeasible"]) for r in rows) == node.safety.infeasible



def test_initial_witness_waits_for_fresh_evidence(node_class, monkeypatch):
    from nav_core.safety.backup_filter import NoInitialWitness
    from nav_core.sim import World
    from nav_core.robots import ROBOTS_DIR

    monkeypatch.setattr(StubNode, "preset", dict(initial_witness_retries=7))
    node = node_class()
    node.pose = np.array([-.8000000056027116, -.8000000011357259, .20000001309756854])  # recorded odometry
    sensor = node.profile.sensor
    world = World.from_sdf(ROBOTS_DIR.parent / node.profile.world, sensor.height)
    pos = node.profile.sensor_pose(node.pose)
    angles = np.arange(360) * 0.01749303564429283
    clean = world.raycast(pos[:2], angles + pos[2], sensor.range)

    def step(i, short):
        node.sim_t = node.scan_rx = node.odom_rx = i * .2
        ranges = clean.copy()
        if short:
            ranges[178] = .1324663  # recorded short return in the Classic start corner
        node.scans.append((node.sim_t, angles, ranges))
        node.on_control()

    step(0, True)
    assert node.state == "waiting" and not node.queue and not node.log
    assert node.initial_retries == 6
    remaining = node.initial_retries
    hits = node.grid.hits.copy()
    step(0, True)
    assert node.initial_retries == remaining
    np.testing.assert_array_equal(node.grid.hits, hits)
    for i in range(1, 8):
        step(i, False)
        if node.state == "driving":
            break
    assert node.state == "driving" and node.safety.started
    assert np.all(node.grid.hits >= hits)

    # No return to the startup policy once a command was issued.
    def reject(*args):
        raise NoInitialWitness("no witness at the start")

    monkeypatch.setattr(node.safety, "_start", reject)
    step(i + 1, False)
    assert node.state == "stopped" and not node.queue


@pytest.mark.parametrize("retries", [0, 2])
def test_persistent_close_obstacle_exhausts_startup_budget(node_class, monkeypatch, retries):
    monkeypatch.setattr(StubNode, "preset", dict(initial_witness_retries=retries))
    node = node_class()
    node.pose = node.spawn.copy()
    # A single close return in every scan must survive the waiting period.
    for i in range(retries + 1):
        node.sim_t = node.scan_rx = node.odom_rx = i * .2
        node.scans.append((node.sim_t, np.array([np.pi - .2]), np.array([.128])))
        node.on_control()
        assert not node.queue and not node.log
        assert node.state == ("stopped" if i == retries else "waiting")
    assert node.grid.hits.max() == retries + 1


def test_classic_alignment_reduces_encoder_error():
    from fastbrt_nav.alignment import ScanAlignment
    from nav_core.robots import load_profile

    sensor = load_profile("burger").sensor
    angles = np.linspace(-np.pi, np.pi, 360, endpoint=False)
    # Static square room with straight, orthogonal surfaces.
    ranges = .47 / np.maximum(abs(np.cos(angles)), abs(np.sin(angles)))
    align = ScanAlignment()
    pose = np.array([.3, -.1, .2])
    align.update(pose, sensor, angles, ranges)
    biased = pose + [.02, -.01, .02]
    corrected = align.update(biased, sensor, angles, ranges)
    assert np.linalg.norm(corrected - pose) < .005
    np.testing.assert_allclose(align.inverse_xy(corrected[:2]), biased[:2])
    np.testing.assert_allclose(align.update(biased, sensor, angles, ranges * np.inf), corrected)


def test_classic_qbot_braking_and_stale_state(node_class, monkeypatch):
    monkeypatch.setattr(StubNode, "preset", dict(robot="qbot", filter="hj_backup", classic_feedback=True))
    node = node_class()
    assert node.safety.recheck_braking
    expected = (node.profile.footprint_radius + node.grid.res / np.sqrt(2) + .01
                + node.safety.clearance * node.profile.units.length)
    assert node.nominal.r == pytest.approx(expected)
    node.pose = node.spawn.copy()
    node.queue = node.commands(np.array([[-.5, .1], [-.5, -.1]]), np.array([0., 0., 0., .4]))
    np.testing.assert_allclose(node.queue, [[.35, .1, .35], [.35, -.1, .35]])
    node.state = "driving"
    node.sim_t = node.odom_rx = node.scan_rx = node.scan_time = .3
    node.odom_stamp = 0.
    node.on_control()
    assert node.state == "stopped" and not node.queue


def test_forward_classic_profile(node_class, monkeypatch):
    # Only test command conversion. No simulated navigation is run here.
    preset = dict(robot="qbot_forward", filter="none", nominal="pursuit", use_sim_time=True)
    monkeypatch.setattr(StubNode, "preset", preset)
    node = node_class()
    assert node.profile.ctrl_dt == .05
    assert "4d_forward" in str(node.profile.base_value)
    for speed,accel,limit in [(0.1,-0.5,0.1),(.8,.5,.8)]:
        cmd,turn,end = node.commands(np.array([[accel,1.]]),np.array([0.,0.,0.,speed]))[0]
        assert (cmd,turn,end)==pytest.approx((limit,.5,limit))
    for kind in ("backup","hj_backup"):
        preset["filter"] = kind
        with pytest.raises(ValueError,match="braking"):
            node_class()
    preset.update(filter="none",use_sim_time=False)
    with pytest.raises(ValueError,match="simulation time"):
        node_class()
