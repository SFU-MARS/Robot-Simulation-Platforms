"""
fastbrt_nav: LiDAR navigation in an unknown map with the FaST-BRT safety filter.

The same loop as ``nav_core.sim.run_episode``, wired to ROS 2 (Humble or Jazzy):

  /scan, /odom --> accumulated occupancy grid --> nominal (pursuit | MPPI)
               --> safety filter (optional: backup | hj | hj_backup | hj_cbf) --> /cmd_vel

Every control period (the profile's ctrl_dt) the node integrates every scan
received since the last period, each at the LiDAR's pose at the scan's time
stamp (the odometry history interpolated at that time, moved by the profile's
``sensor.offset``: the Burger's LiDAR is 3.2 cm behind the wheel axle), decides
the turn rates for the period from the newest pose, and publishes
them on a sub-period timer (the filters return zero-order-hold rates for their
sub-steps; the timer picks the rate by the time since the period started, so
the order in which the two timers fire does not matter).  Dubins 3D (the Burger): linear speed is the profile's
constant v while driving.  Dubins 4D (the QBot): the state includes the speed v, read from the odometry's twist; the
filter returns an (a, w) per sub-step, and the node turns them into speeds from the measured v as the model does
(the speed follows a until v_min or v_max), publishing each sub-step's mean speed (the distance of the model's
sub-step) with its turn rate.  Speed 0 before the start, at the goal, after a filter failure, and while a sensor is
silent: when no scan or no odometry has arrived for ``sensor_timeout`` seconds
(node clock, time of receipt) the robot stops and the rates are dropped until
both come again; then the backup filter commits a new witness from where the
robot stopped.

Needs ``nav_core`` on PYTHONPATH; the filters also need fast-brt's
``fast_brt.query`` and ``fast_brt.corner`` (numpy only; on PYTHONPATH, or the
fast-brt submodule of the repo) and the profile's V0 file (``base_value``, or
the ``v0`` parameter; ``nav_core/scripts/fetch_v0.py`` downloads it).

Leaking corners (docs/13): ``corners`` "auto" uses the filter's default (on
for hj, off for backup and hj_backup), "true" / "false" override it. Online the
corner windows are solved on a background thread (``corner_mode`` "thread"):
until a window is ready the filter uses the previous one, or the union only.
Odometry starts at the spawn pose: pass the spawn pose as parameters.

Published for RViz (frame ``world_frame``): ``map`` (nav_msgs/OccupancyGrid)
and ``fastbrt_markers`` (obstacle faces, convex / concave corners, filter
region).  ``obstacle_events`` (std_msgs/String, one JSON object per event):
obstacle detection events with stable ids (new / updated / merged / split /
removed), faces with lengths, and corners, in world coordinates.
``log_path``: CSV per period: t, x, y, theta (and v for 4D), w_nom, w (and a_nom, a, v_cmd for 4D: the first
sub-step), decide_s (seconds to decide), scan_age (seconds since the newest integrated scan), intervened,
interventions, corner_windows (in use), corner_solves, corner_seconds (cumulative solve time). ``fastbrt_markers`` also shows the
usable part of every corrected corner window (green squares).
"""

from __future__ import annotations

import csv
from dataclasses import replace
import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from nav_core.mapping import FREE, OCCUPIED, UNKNOWN, ObstacleTracker, OccupancyGrid, extract_obstacles, free_region
from nav_core.mapping.occupancy import stationary_ranges
from nav_core.nominal import make_nominal
from nav_core.robots import load_profile
from nav_core.safety.backup_filter import NoInitialWitness

from .alignment import ScanAlignment
from .conversions import (PoseHistory, odom_to_world, occupancy_data, scan_arrays, segments_points, stamp_seconds,
                          yaw_from_quaternion)


class FastBrtNav(Node):
    def __init__(self):
        super().__init__("fastbrt_nav")
        P = self.declare_parameter
        P("robot", "burger")                      # profile name (robots/<name>.yaml) or path
        P("goal", [0.7, 0.2])                     # world frame, m
        P("goal_radius", 0.1)
        P("spawn", [-0.8, -0.8, 0.2])             # spawn pose (x, y, yaw) = odom origin in the world
        P("nominal", "mppi")                      # pursuit | mppi
        P("filter", "hj_backup")                  # none | backup | hj | hj_backup | hj_cbf
        P("unknown", "free")                  # backup filter mode: occupied | free
        P("primitives", "faces")                  # backup filter primitives: faces | rings
        P("face_tol_cells", 0.0)                 # 0 selects the mapping default
        P("short_face_support", False)           # experimental orientation from local contour support
        P("v0", "")                               # filter V0 file; "": the profile's base_value
        P("corners", "auto")                      # leaking-corner correction: auto (filter default) | true | false
        P("cbf_monitor", False)                   # optional extra hj_cbf CSV diagnostics
        P("corner_queue", "fifo")                 # fifo | priority | deadline
        P("corner_grouping", "cover")             # cover | cost
        P("corner_mode", "thread")                # thread (online) | sync | delayed
        P("margin", -1.0)                         # hj / hj_backup distance margin (m); < 0: the filter's default
        P("map_origin", [0.0, 0.0])               # with map_size: override the profile's map
        P("map_size", [0.0, 0.0])
        P("world_frame", "odom")                  # frame of the published map / markers (the odom frame)
        P("log_path", "")
        P("classic_feedback", False)
        P("initial_witness_retries", 0)           # opt-in for stationary simulation startup only
        P("sensor_timeout", 0.5)                  # s without a scan or odometry before the robot stops
        g = lambda name: self.get_parameter(name).value

        self.profile = load_profile(g("robot")).require_ready()
        if self.profile.dynamics not in ("dubins3d", "dubins4d"):
            raise ValueError(f"fastbrt_nav drives Dubins 3D and 4D robots; {self.profile.name} is "
                             f"{self.profile.dynamics}")
        if self.profile.name == "qbot_forward":
            if g("filter") in ("hj_backup", "backup"):
                raise ValueError("qbot_forward cannot certify braking to zero. Select hj_cbf for simulation.")
            if not g("use_sim_time"):
                raise ValueError("qbot_forward is restricted to simulation time")
            # Match the A1.4 command period without changing the historical profile.
            self.profile = replace(self.profile, ctrl_dt=.05)
        self.four = self.profile.dynamics == "dubins4d"
        self.feedback = bool(g("classic_feedback"))
        self.startup_scans = []
        self.collect_start = self.feedback and not self.four
        self.alignment = ScanAlignment() if self.feedback else None
        self.sensor_timeout = float(g("sensor_timeout"))
        self.initial_retries = int(g("initial_witness_retries"))
        if self.initial_retries < 0:
            raise ValueError("initial_witness_retries must be nonnegative")
        self.goal = np.array(g("goal"), float)
        self.goal_radius = float(g("goal_radius"))
        self.spawn = np.array(g("spawn"), float)
        self.frame = g("world_frame")
        if any(v > 0 for v in g("map_size")):
            self.grid = OccupancyGrid(g("map_origin"), g("map_size"), self.profile.map.resolution)
        else:
            self.grid = OccupancyGrid.from_profile(self.profile)
        self.nominal = make_nominal(self.profile, g("nominal"))
        self.safety = None
        self._last_cbf_scene = None
        self._last_failures = 0
        self.cbf_monitor = g("filter") == "hj_cbf" and g("cbf_monitor")
        if g("filter") != "none":
            from nav_core.safety import make_filter
            kw = dict(unknown=g("unknown"), primitives=g("primitives"), corner_mode=g("corner_mode"),
                      corner_queue=g("corner_queue"), corner_grouping=g("corner_grouping"))
            if g("face_tol_cells") != 0:
                kw["face_tol_cells"] = float(g("face_tol_cells"))
            if g("short_face_support"):
                kw["short_face_support"] = True
            if self.cbf_monitor:
                kw["monitor"] = True
            corners = str(g("corners")).lower()
            if corners in ("true", "false"):
                kw["corners"] = corners == "true"
            elif corners != "auto":
                raise ValueError(f"corners must be auto, true or false, got {g('corners')!r}")
            if g("filter") in ("hj", "hj_backup", "hj_cbf") and float(g("margin")) >= 0:
                kw["margin"] = float(g("margin"))
            self.safety = make_filter(self.profile, g("filter"), g("v0") or None, **kw)

        if self.feedback:
            if g("filter") != "hj_backup":
                raise ValueError("classic_feedback requires hj_backup")
            self.safety.cell_padding = .01  # 1 cm range noise allowance in the Classic models
            self.safety.recheck_braking = self.four
            if self.four and g("nominal") == "mppi":
                # Price the same disk and clearance in the nominal cost map.
                # A path hugging the smaller encoder footprint can repeatedly
                # trigger opposite HJ controls near zero speed.
                self.nominal.r += (self.grid.res / np.sqrt(2) + self.safety.cell_padding
                                   + self.safety.clearance * self.profile.units.length)
        self.pose = None                          # world frame (x, y, theta), newest
        self.speed = 0.0                          # forward speed from the odometry's twist (Dubins 4D state)
        self.history = PoseHistory()              # recent poses with their time stamps
        self.scans = []                           # scans not integrated yet: (time stamp, angles, ranges)
        self.scan_time = None                     # time stamp of the newest integrated scan
        self.state = "waiting"                    # waiting | driving | silent (a sensor timed out) | reached | stopped
        self.scan_rx = self.odom_rx = None        # node clock (s) when the last scan / odometry arrived
        self.queue = []                           # (speed, turn rate, model end speed) per sub-step of this period
        self.speed_offset = 0.0                   # model end speed - commanded speed of the sub-step being driven
        self.period_start = 0.0                   # time (s) the rates of this period start
        self.log = []
        self.log_path = g("log_path")
        self.t0 = None
        self.tracker = ObstacleTracker()          # physical obstacle layer (no footprint offset)
        self.obstacles = None                     # its ObstacleMap of the last period (stable ids)

        self.create_subscription(Odometry, "odom", self.on_odom, 1 if self.feedback else 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.map_pub = self.create_publisher(OccupancyGridMsg, "map", 1)
        self.marker_pub = self.create_publisher(MarkerArray, "fastbrt_markers", 1)
        self.event_pub = self.create_publisher(String, "obstacle_events", 10)
        dt = self.profile.ctrl_dt
        n_sub = self.safety.n_sub if self.safety is not None else 1
        self.sub_dt = dt / n_sub
        self.create_timer(dt, self.on_control)
        self.create_timer(.01 if self.feedback else self.sub_dt, self.on_sub_step)
        ph = self.profile.phys
        speed = (f"v [{ph['v_min']}, {ph['v_max']}] m/s, a_max {ph['a_max']} m/s^2" if self.four else f"v {ph['v']} m/s")
        self.get_logger().info(
            f"robot {self.profile.name}: {speed}, w_max {ph['w_max']} rad/s, "
            f"sensing {self.profile.sensor.range} m, ctrl {dt} s; nominal {g('nominal')}, filter {g('filter')} "
            f"({g('unknown')}, {g('primitives')}, corners "
            f"{getattr(self.safety, 'corners', False)} {g('corner_mode')}); goal {self.goal.tolist()}")

    # -- inputs
    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        self.pose = odom_to_world((p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)), self.spawn)
        if self.four:                             # the twist is in the robot frame: forward speed
            self.speed = float(msg.twist.twist.linear.x)
        self.odom_rx = self.now()
        self.odom_stamp = stamp_seconds(msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.history.add(stamp_seconds(msg.header.stamp.sec, msg.header.stamp.nanosec), self.pose)

    def on_scan(self, msg: LaserScan):
        angles, ranges = scan_arrays(msg.angle_min, msg.angle_increment, msg.ranges, msg.range_min, msg.range_max,
                                     self.profile.sensor.range)
        self.scans.append((stamp_seconds(msg.header.stamp.sec, msg.header.stamp.nanosec), angles, ranges))
        self.scan_rx = self.now()
        del self.scans[:-10]                      # at most 10 pending (2 s at 5 Hz)

    # -- control
    def on_control(self):
        if self.state in ("reached", "stopped"):
            return
        if self.pose is None or (self.scan_time is None and not self.scans):
            return
        started = time.perf_counter()
        now = self.now()
        silent = [name for name, t in (("scan", self.scan_rx), ("odometry", self.odom_rx))
                  if t is not None and now - t > self.sensor_timeout]
        if silent:
            if self.state != "silent":
                self.state, self.queue = "silent", []
                self.cmd_pub.publish(Twist())
                self.get_logger().error(f"no {' or '.join(silent)} for more than {self.sensor_timeout} s: stopped "
                                        "until it comes again")
            return
        if self.feedback and self.state == "waiting":
            self.scans = [row for row in self.scans if now - row[0] <= self.profile.ctrl_dt]
            if not self.scans:
                return
        if self.state == "waiting" and self.scan_time is not None:
            # A rejected first witness must never be retried on stale or duplicate data.
            self.scans = [scan for scan in self.scans if scan[0] > self.scan_time]
            if not self.scans:
                return
        if self.state == "silent":
            self.get_logger().info("scan and odometry again: driving on")
            if hasattr(self.safety, "restart"):   # the robot left the backup plan: a new witness from here
                self.safety.restart()
            self.state = "driving"
        if self.feedback and (now - self.odom_stamp > self.profile.ctrl_dt or
                              now - self.scan_rx > 2 * self.profile.ctrl_dt):
            self.queue = []
            self.cmd_pub.publish(Twist())
            if self.state == "driving":
                self.finish("stopped", "stale state during motion")
            return
        if self.collect_start:
            self.cmd_pub.publish(Twist())
            for row in self.scans:
                if self.startup_scans and row[0] <= self.startup_scans[-1][0]:
                    continue
                if self.startup_scans and (not np.array_equal(row[1], self.startup_scans[0][1])
                                           or row[0] - self.startup_scans[-1][0] > self.sensor_timeout):
                    self.startup_scans.clear()
                self.startup_scans.append(row)
            self.scans = []
            if len(self.startup_scans) < 7:
                return
            stamp, angles, _ = self.startup_scans[-1]
            poses = np.array([self.history.at(t) for t, _, _ in self.startup_scans])
            if np.ptp(poses[:, :2], axis=0).max() > .002 or np.ptp(np.unwrap(poses[:, 2])) > .005:
                self.finish("stopped", "motion during stationary scan collection")
                return
            self.scans = [(stamp, angles, stationary_ranges([row[2] for row in self.startup_scans]))]
            self.startup_scans.clear()
            self.collect_start = False
        x = self.pose.copy()
        if self.four:                             # the model's speed: odometry follows the commanded mean speed
            ph = self.profile.phys
            x = np.r_[x, np.clip(self.speed + self.speed_offset, ph["v_min"], ph["v_max"])]
        s = self.profile.sensor
        for stamp, angles, ranges in self.scans:  # each scan at the LiDAR pose at its own time
            pose = self.history.at(stamp) if len(self.history) else x
            if self.alignment is not None:
                pose = self.alignment.update(pose, s, angles, ranges)
            self.grid.integrate_scan(self.profile.sensor_pose(pose), angles, ranges, s.range, s.range_min)
            self.scan_time = stamp
        self.scans = []
        if self.alignment is not None:
            x[:3] = self.alignment.apply(x[:3])
        self.obstacles, events = self.tracker.update(extract_obstacles(self.grid), self.elapsed(), self.grid.res)
        for e in events:
            self.event_pub.publish(String(data=json.dumps(e.to_dict())))
            self.get_logger().info(e.summary())
        distance = np.linalg.norm(x[:2] - self.goal)
        goal_buffer = .025 if self.feedback else 0.
        if distance <= self.goal_radius - min(self.goal_radius / 3, goal_buffer):
            self.finish("reached", f"goal reached at {x[:2].round(3).tolist()}")
            return
        t = time.perf_counter()
        u_nom = self.nominal.control(x, self.goal, self.grid)
        before = getattr(self.safety, "interventions", 0)
        try:
            us = u_nom if self.safety is None else self.safety(x, u_nom, self.grid)
        except RuntimeError as e:                 # no certificate at the start, unsupported case, filter failure
            if isinstance(e, NoInitialWitness) and self.state == "waiting" and self.initial_retries:
                # Keep the accumulated grid. Only a fresh scan and a successful
                # normal witness check can release the stationary robot.
                self.initial_retries -= 1
                self.cmd_pub.publish(Twist())
                self.get_logger().info(f"{e}, holding for a new scan ({self.initial_retries} retries left after it)")
                return
            self.finish("stopped", f"filter stopped the robot: {e}")
            return
        if self.feedback and time.perf_counter() - started > self.profile.ctrl_dt:
            # Never drive on the first (cold) JIT result, or replay a late decision.
            self.queue = []
            self.cmd_pub.publish(Twist())
            if self.state == "waiting":
                self.safety.restart()
                self.get_logger().info("startup overrun, holding for a fresh scan")
            else:
                self.finish("stopped", "control deadline exceeded")
            return
        self.queue = self.commands(np.asarray(us, float), x)
        self.period_start = self.get_clock().now().nanoseconds * 1e-9
        if self.state == "waiting":
            self.state = "driving"
        self.publish_rate()                       # the first rate at once
        f = self.safety
        model = getattr(f, "model", None)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.four:
            u0 = np.asarray(us, float).reshape(-1, 2)[0]
            cmd = (float(u_nom[1]), self.queue[0][1], float(u_nom[0]), float(u0[0]), self.queue[0][0])
        else:
            cmd = (float(np.ravel(u_nom)[0]), self.queue[0][1])
        self.log.append((self.elapsed(), *x.tolist(), *cmd, time.perf_counter() - t,
                         round(now - self.scan_time, 3),
                         int(getattr(f, "interventions", 0) > before), getattr(f, "interventions", 0),
                         len(getattr(model, "corners", []) or []), getattr(f, "corner_solves", 0),
                         round(getattr(f, "corner_seconds", 0.0), 3)))
        if self.cbf_monitor:
            risk = f.risk
            audit = f.geometry_audit(x, self._last_cbf_scene)
            self._last_cbf_scene = model
            self.log[-1] += (risk["h_mm"], risk["best_slack_mm"], risk["eta_s"], risk["warning"],
                             risk["stale_warning"], risk["forced_drop"], f.corner_stale_here,
                             audit["faces"], audit["raw_mm"], audit["prior_raw_mm"], audit["prior_full_mm"],
                             f.infeasible - self._last_failures)
            self._last_failures = f.infeasible
        if self.feedback:
            self.log[-1] += (time.perf_counter() - started,
                             getattr(f, "backup_interventions", 0),
                             getattr(f, "braking_checks", 0))
        self.publish_viz()

    def commands(self, us: np.ndarray, x: np.ndarray) -> list:
        """(speed, turn rate, model end speed) per sub-step. Dubins 3D: the profile's constant speed and the filter's
        turn rates. Dubins 4D: from the speed x[3], each (a, w) held over a sub-step moves the speed as the model does
        (Dubins4D.step_batch: it follows a until v_min or v_max); the command is the sub-step's mean speed, so the
        robot covers the model's distance, and the odometry then reports that mean speed, not the model's speed at
        the end of the sub-step: the next period adds the difference (``speed_offset``, a_max·h/2 = 1.25 cm/s at
        most), otherwise while speeding up the filter would take the robot to be slower than the model and
        underestimate its braking distance (by about v·h/2 = 2 cm at 0.8 m/s)."""
        ph = self.profile.phys
        if not self.four:
            return [(float(ph["v"]), float(np.clip(w, -ph["w_max"], ph["w_max"])), float(ph["v"]))
                    for w in np.ravel(us)]
        us = np.clip(us.reshape(-1, 2), [-ph["a_max"], -ph["w_max"]], [ph["a_max"], ph["w_max"]])
        h = self.profile.ctrl_dt / len(us)
        v = float(np.clip(x[3], ph["v_min"], ph["v_max"]))
        out = []
        for a, w in us:
            limit = ph["v_max"] if a > 0 else ph["v_min"]
            t1 = min(max((limit - v) / a, 0.0), h) if a != 0 else h
            v1 = v + a * t1 if a != 0 else v
            out.append(((0.5 * (v + v1) * t1 + v1 * (h - t1)) / h, float(w), v1))
            v = v1
        if self.feedback and abs(v) < abs(x[3]) and v * x[3] >= 0:
            # A velocity servo needs the braking target early. Waiting for the
            # second timer tick can halve deceleration when the servo lags.
            out = [(v, turn, v) for _, turn, _ in out]
        return out

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self) -> float:
        """Seconds since the first control period with odometry and a scan."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        return now - self.t0

    def on_sub_step(self):
        self.publish_rate()

    def publish_rate(self):
        """The rate of the current sub-step, chosen by the time since the period started (not popped from a queue:
        the two timers can fire in either order at a period boundary); after the last sub-step the last rate is
        held until the next period."""
        cmd = Twist()
        self.speed_offset = 0.0
        if self.state == "driving" and self.queue:
            now = self.get_clock().now().nanoseconds * 1e-9
            k = int((now - self.period_start) / self.sub_dt + 1e-6)
            speed, rate, end = self.queue[min(max(k, 0), len(self.queue) - 1)]
            cmd.linear.x, cmd.angular.z = float(speed), float(rate)
            self.speed_offset = float(end - speed)
        self.cmd_pub.publish(cmd)

    def finish(self, state: str, message: str):
        self.state = state
        self.queue = []
        self.cmd_pub.publish(Twist())
        (self.get_logger().info if state == "reached" else self.get_logger().error)(message)
        self.write_log()

    def write_log(self):
        if not self.log_path or not self.log:
            return
        with open(self.log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "theta"] + (["v"] if self.four else []) + ["w_nom", "w"]
                       + (["a_nom", "a", "v_cmd"] if self.four else [])
                       + ["decide_s", "scan_age", "intervened", "interventions", "corner_windows", "corner_solves",
                          "corner_seconds"]
                       + (["h_mm", "best_slack_mm", "eta_s", "warning", "stale_warning", "forced_drop",
                           "corner_stale_here", "obstacle_faces", "raw_mm", "prior_raw_mm", "prior_full_mm",
                           "cbf_infeasible"] if self.cbf_monitor else [])
                       + (["control_s", "backup_interventions", "braking_checks"] if self.feedback else []))
            w.writerows(self.log)
        self.get_logger().info(f"wrote {self.log_path}")

    # -- visualization
    def publish_viz(self):
        stamp = self.get_clock().now().to_msg()
        g = self.grid
        m = OccupancyGridMsg()
        m.header.frame_id, m.header.stamp = self.frame, stamp
        m.info.resolution = float(g.res)
        m.info.width, m.info.height = g.nx, g.ny
        o = self.world_to_frame(g.origin)
        m.info.origin.position.x, m.info.origin.position.y = float(o[0]), float(o[1])
        yaw = -self.spawn[2] - (self.alignment.angle if self.alignment is not None else 0.)
        m.info.origin.orientation.z, m.info.origin.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        m.data = occupancy_data(g.state(), UNKNOWN, FREE, OCCUPIED)
        self.map_pub.publish(m)

        r = self.profile.footprint_radius
        om = self.obstacles                       # physical obstacle layer, stable ids
        current = self.alignment.apply(self.pose) if self.alignment is not None else self.pose
        outer, holes = free_region(g, current[:2], footprint_radius=r)
        rings = [] if outer is None else [outer] + holes
        arr = MarkerArray()
        arr.markers.append(self.lines(0, "faces", [(f.a, f.b) for f in om.faces], (0.1, 0.4, 0.9), stamp))
        arr.markers.append(self.lines(1, "region", [(a, b) for ring in rings
                                                     for a, b in zip(ring, np.roll(ring, -1, axis=0))],
                                      (0.6, 0.2, 0.8), stamp))
        arr.markers.append(self.points(2, "convex_corners", [c.point for c in om.corners if c.convex],
                                       (0.9, 0.1, 0.1), stamp))
        arr.markers.append(self.points(3, "concave_corners", [c.point for c in om.corners if not c.convex],
                                       (0.9, 0.6, 0.1), stamp))
        boxes = []                                # usable part of the corrected corner windows (model -> world)
        model = getattr(self.safety, "model", None)
        for w in getattr(model, "corners", []) or []:
            c = self.profile.units.pos_to_phys(np.asarray(w.grid.center))
            h = float(self.profile.units.pos_to_phys(w.grid.half - w.edge))
            pts = [c + np.array(d) * h for d in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            boxes += [(pts[k], pts[(k + 1) % 4]) for k in range(4)]
        arr.markers.append(self.lines(4, "corner_windows", boxes, (0.1, 0.7, 0.3), stamp))
        self.marker_pub.publish(arr)

    def world_to_frame(self, xy):
        """World point -> odom frame (inverse of odom_to_world)."""
        c, s = np.cos(self.spawn[2]), np.sin(self.spawn[2])
        point = np.asarray(xy, float)
        if self.alignment is not None:
            point = self.alignment.inverse_xy(point)
        d = point - self.spawn[:2]
        return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])

    def _marker(self, mid, ns, mtype, color, stamp, scale):
        mk = Marker()
        mk.header.frame_id, mk.header.stamp = self.frame, stamp
        mk.ns, mk.id, mk.type, mk.action = ns, mid, mtype, Marker.ADD
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = scale
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = (*color, 1.0)
        return mk

    def lines(self, mid, ns, segments, color, stamp):
        mk = self._marker(mid, ns, Marker.LINE_LIST, color, stamp, 0.01)
        for px, py in segments_points(segments):
            q = self.world_to_frame((px, py))
            mk.points.append(Point(x=float(q[0]), y=float(q[1]), z=0.02))
        return mk

    def points(self, mid, ns, pts, color, stamp):
        mk = self._marker(mid, ns, Marker.SPHERE_LIST, color, stamp, 0.04)
        for p in pts:
            q = self.world_to_frame(p)
            mk.points.append(Point(x=float(q[0]), y=float(q[1]), z=0.03))
        return mk


def main():
    rclpy.init()
    node = FastBrtNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():  # Humble may invalidate the publisher before spin returns on SIGINT
            node.cmd_pub.publish(Twist())
        node.write_log()
        if node.safety is not None:
            node.safety.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
