"""Run one isolated headless Classic episode with an independent pose observer.

Use a dedicated, unused local ROS domain. Run from a sourced personal overlay.
Gazebo poses are recorded here only. The controller receives scan and odometry.
"""
import argparse
import json
import os
from pathlib import Path
import runpy
import signal
import socket
import subprocess
import tempfile
import time

import numpy as np

from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.sim import World


def run(robot, domain, folder):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1",
                      GAZEBO_MASTER_URI=f"http://127.0.0.1:{port}", GAZEBO_IP="127.0.0.1",
                      GAZEBO_MODEL_DATABASE_URI="", TMPDIR=str(folder), ROS_LOG_DIR=str(folder / "ros"),
                      OPENBLAS_NUM_THREADS="1", NUMBA_NUM_THREADS="1", RCUTILS_COLORIZED_OUTPUT="0")
    import rclpy
    from gazebo_msgs.msg import ModelStates
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    profile = load_profile(robot)
    launch = Path(__file__).resolve().parents[1] / "launch/fastbrt_nav.launch.py"
    defaults = runpy.run_path(str(launch))["ROBOT_DEFAULTS"][robot]
    forward = robot == "qbot_forward"
    entity = "qbot" if forward else robot
    goal = [-.7, 0.] if forward else json.loads(defaults["goal"])
    source = ROBOTS_DIR.parent / profile.world
    world = World.from_sdf(source, profile.sensor.height)
    probe = folder / "probe.world"
    observer = '<plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>'
    probe.write_text(source.read_text().replace("</world>", observer + "</world>"))
    log = folder / "launch.log"
    args = ["ros2", "launch", "fastbrt_nav", launch.name, "robot:=" + robot, "gazebo:=classic",
            "gui:=false", "nominal:=" + ("pursuit" if forward else "mppi"),
            "filter:=" + ("hj_cbf" if forward else "hj_backup"), "unknown:=free",
            "goal:=" + json.dumps(goal),
            "log_path:=" + str(folder / "nav.csv"), "world:=" + str(probe)]
    if forward:
        args.append("corners:=false")
    samples = {name: [] for name in ("scan", "odom", "cmd_vel", "truth")}

    def record(msg):
        if entity in msg.name:
            position = msg.pose[msg.name.index(entity)].position
            samples["truth"].append((time.monotonic(), position.x, position.y))

    def odom(msg):
        p = msg.pose.pose.position
        samples["odom"].append((time.monotonic(), p.x, p.y))

    def cmd(msg):
        samples["cmd_vel"].append((time.monotonic(), msg.linear.x, msg.angular.z))

    def scan(msg):
        samples["scan"].append((time.monotonic(), len(msg.ranges)))

    rclpy.init()
    node = rclpy.create_node("check_classic")
    proc = None
    try:
        until = time.monotonic() + 1.2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        if len(node.get_node_names()) != 1:
            raise RuntimeError("ROS domain already in use")
        for topic, kind, fn in [("/scan", LaserScan, scan), ("/odom", Odometry, odom),
                                ("/cmd_vel", Twist, cmd), ("/model_states", ModelStates, record)]:
            node.create_subscription(kind, topic, fn, qos_profile_sensor_data)
        with log.open("w") as stream:
            proc = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True, cwd=folder)
            deadline = time.monotonic() + 65
            done = ("goal reached at", "filter stopped", "stale state during motion", "control deadline exceeded",
                    "motion during stationary", "process has died", "Caught exception", "Traceback")
            with log.open(errors="replace") as reader:
                while proc.poll() is None and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.05)
                    if any(any(key in line for key in done) for line in reader):
                        break
            until = time.monotonic() + 1.2
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
    finally:
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=8)
        node.destroy_node()
        rclpy.shutdown()
        for name, rows in samples.items():
            np.savetxt(folder / (name + ".csv"), rows, delimiter=",")

    if not all(samples.values()) or len(samples["truth"]) < 20:
        raise RuntimeError("incomplete telemetry")
    truth = np.asarray(samples["truth"])
    xy = truth[:, 1:]
    d = world.distance(xy) - profile.footprint_radius
    # A 1-Lipschitz distance cannot dip below this bound on a straight
    # segment of length L between two observed endpoints.
    lengths = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    bound = np.min((d[:-1] + d[1:] - lengths) / 2)
    error = np.linalg.norm(xy[-1] - goal)
    spread = np.ptp(xy[-20:], axis=0).max()
    print(f"min clearance {min(d):.5f} m, chord bound {bound:.5f} m, goal error {error:.5f} m, spread {spread:.6f} m")
    if forward:
        commands = np.asarray(samples["cmd_vel"])[:, 1:]
        moving = commands[commands[:, 0] != 0]
        if (not len(moving) or not np.isfinite(commands).all() or
                np.any(moving[:, 0] < profile.phys["v_min"] - 1e-8) or
                np.any(moving[:, 0] > profile.phys["v_max"] + 1e-8) or
                np.any(abs(commands[:, 1]) > profile.phys["w_max"] + 1e-8)):
            raise RuntimeError("invalid forward-only command")
    return (bound > 0 and error <= float(defaults["goal_radius"]) and spread <= .003
            and truth[-1, 0] - truth[-20, 0] <= .8 and "goal reached at" in log.read_text(errors="replace")
            and (folder / "nav.csv").is_file() and np.allclose(samples["cmd_vel"][-1][1:], 0.))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", choices=["burger", "qbot", "qbot_forward"])
    parser.add_argument("--domain", required=True, type=int)
    parser.add_argument("--output", type=Path, default=Path.home() / "legobrt_logs")
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix=options.robot + "_check_", dir=options.output.resolve()))
    print("logs", directory, flush=True)
    raise SystemExit(0 if run(options.robot, options.domain, directory) else 1)
