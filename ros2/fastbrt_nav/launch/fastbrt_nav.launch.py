#!/usr/bin/env python3
"""
Gazebo world + robot and the fastbrt_nav node.  The spawn pose is passed to
both, since odometry starts at the spawn pose.  ``gazebo``: "classic" (Gazebo
Classic, ROS 2 Humble / Ubuntu 22.04: turtlebot3_controls/hj_launch_world_classic
.launch.py) or "gz" (the new Gazebo, ROS 2 Jazzy: hj_launch_world.launch.py);
default: classic on Humble, gz otherwise.  ``robot``: "burger" (TurtleBot3,
needs TURTLEBOT3_MODEL=burger) or "qbot" / "qbot_forward" (Gazebo Classic only:
qbot_launch_world_classic.launch.py with this package's QBot model).  World,
spawn pose, goal and goal radius left empty take the robot's defaults (ROBOT_DEFAULTS).

    ros2 launch fastbrt_nav fastbrt_nav.launch.py                       # Burger in hj_reach_target
    ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot           # QBot in qbot_arena
    ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot_forward nominal:=pursuit filter:=hj_cbf gui:=false
    ros2 launch fastbrt_nav fastbrt_nav.launch.py filter:=hj log_path:=/tmp/hj.csv   # hj, corners on (thread)
    ros2 launch fastbrt_nav fastbrt_nav.launch.py world:=<share>/worlds/occluded_4x4.world \
        x_pose:=-0.9 y_pose:=-1.4 yaw_pose:=0.0 goal:="[0.9, -0.3]" \
        map_origin:="[-2.1, -2.1]" map_size:="[4.2, 4.2]"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# robot -> world launch (Gazebo Classic, new Gazebo or None), world, spawn pose (x, y, yaw), goal, goal radius
ROBOT_DEFAULTS = {
    "burger": {"classic": "hj_launch_world_classic.launch.py", "gz": "hj_launch_world.launch.py",
               "world": "hj_reach_target.world", "x_pose": "-0.8", "y_pose": "-0.8", "yaw_pose": "0.2",
               "goal": "[0.7, 0.2]", "goal_radius": "0.1"},
    "qbot": {"classic": "qbot_launch_world_classic.launch.py", "gz": None,
             "world": "qbot_arena.world", "x_pose": "-1.2", "y_pose": "0.0", "yaw_pose": "0.0",
             "goal": "[1.2, -1.2]", "goal_radius": "0.2"},
}

# Shared chassis, separate controller dynamics and offline table.
ROBOT_DEFAULTS["qbot_forward"] = ROBOT_DEFAULTS["qbot"].copy()


def setting(context, name):
    """The launch argument, or the robot's default when it is left empty."""
    value = LaunchConfiguration(name).perform(context)
    if value != "":
        return value
    robot = LaunchConfiguration("robot").perform(context)
    if robot not in ROBOT_DEFAULTS:
        raise ValueError(f"no default {name} for robot {robot!r}: set {name}:=... (robots: {list(ROBOT_DEFAULTS)})")
    value = ROBOT_DEFAULTS[robot][name]
    if name == "world":
        value = os.path.join(get_package_share_directory("turtlebot3_controls"), "worlds", value)
    return value


def floats(text):
    return [float(v) for v in text.strip().strip("[]").split(",") if v.strip()]


def nav_node(context):
    a = lambda name: LaunchConfiguration(name).perform(context)
    kind = a("filter")
    if kind == "auto":
        kind = "hj_cbf" if a("robot") == "qbot_forward" else "hj_backup"
    retries = a("initial_witness_retries")
    if retries == "auto":
        # Only the Classic Burger starts in a static, noisy scene with these retries.
        retries = 7 if (a("gazebo").lower(), a("robot"), kind) == ("classic", "burger", "hj_backup") else 0
    params = {
        "classic_feedback": a("gazebo").lower() == "classic" and kind == "hj_backup",
        "robot": a("robot"),
        "goal": floats(setting(context, "goal")),
        "goal_radius": float(setting(context, "goal_radius")),
        "spawn": [float(setting(context, k)) for k in ("x_pose", "y_pose", "yaw_pose")],
        "nominal": a("nominal"),
        "filter": kind,
        "unknown": a("unknown"),
        "primitives": a("primitives"),
        "v0": a("v0"),
        "face_tol_cells": float(a("face_tol_cells")),
        "short_face_support": a("short_face_support").lower() == "true",
        "corners": a("corners"),
        "corner_mode": a("corner_mode"),
        "corner_queue": a("corner_queue"),
        "corner_grouping": a("corner_grouping"),
        "cbf_monitor": a("cbf_monitor").lower() == "true",
        "margin": float(a("margin")),
        "map_origin": floats(a("map_origin")),
        "map_size": floats(a("map_size")),
        "log_path": a("log_path"),
        "sensor_timeout": float(a("sensor_timeout")),
        "initial_witness_retries": int(retries),
        "use_sim_time": a("use_sim_time").lower() == "true",
    }
    return [Node(package="fastbrt_nav", executable="nav_node", name="fastbrt_nav", output="screen",
                 parameters=[params])]


def world_launch(context):
    a = lambda name: LaunchConfiguration(name).perform(context)
    gazebo, robot = a("gazebo").lower(), a("robot")
    if gazebo not in ("classic", "gz"):
        raise ValueError(f"gazebo must be classic or gz, got {gazebo!r}")
    if robot not in ROBOT_DEFAULTS:
        raise ValueError(f"no Gazebo world launch for robot {robot!r} (robots: {list(ROBOT_DEFAULTS)})")
    name = ROBOT_DEFAULTS[robot][gazebo]
    if name is None:
        raise ValueError(f"robot {robot!r} has no model for gazebo:={gazebo}; use gazebo:=classic")
    path = os.path.join(get_package_share_directory("turtlebot3_controls"), "launch", name)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={**{k: setting(context, k) for k in ("world", "x_pose", "y_pose", "yaw_pose")},
                          "use_sim_time": a("use_sim_time"), "gui": a("gui")}.items())]


def generate_launch_description():
    args = [
        ("gazebo", "classic" if os.environ.get("ROS_DISTRO", "") == "humble" else "gz"),
        ("robot", "burger"), ("gui", "true"),
        ("world", ""), ("x_pose", ""), ("y_pose", ""), ("yaw_pose", ""),   # "": the robot's defaults
        ("goal", ""), ("goal_radius", ""),
        ("nominal", "mppi"), ("filter", "auto"), ("unknown", "free"), ("primitives", "faces"), ("v0", ""),
        ("face_tol_cells", "0.0"), ("short_face_support", "false"),
        ("corners", "auto"), ("corner_mode", "thread"), ("corner_queue", "fifo"),
        ("corner_grouping", "cover"), ("cbf_monitor", "false"), ("margin", "-1.0"),
        ("map_origin", "[0.0, 0.0]"), ("map_size", "[0.0, 0.0]"),       # [0, 0]: the profile's map
        ("initial_witness_retries", "auto"),  # 0 restores a single startup attempt
        ("log_path", ""), ("sensor_timeout", "0.5"), ("use_sim_time", "true"),
    ]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args]
                             + [OpaqueFunction(function=world_launch), OpaqueFunction(function=nav_node)])
