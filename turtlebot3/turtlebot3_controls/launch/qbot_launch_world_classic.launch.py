#!/usr/bin/env python3
"""
Gazebo Classic (ROS 2 Humble, Ubuntu 22.04): a world of this package and the QBot Platform at (x_pose, y_pose,
yaw_pose), the counterpart of hj_launch_world_classic.launch.py for the Burger. The QBot model is this package's
models/qbot/model.sdf (simplified: cylinder base of the profile's footprint radius, diff drive, 2D LiDAR), with the
gazebo_ros plugins /scan (frame base_scan), /odom (and the odom -> base_footprint tf), /cmd_vel (geometry_msgs/Twist).
A static tf base_footprint -> base_scan (robots/qbot.yaml sensor.offset, sensor.height) is published for RViz; the
fastbrt_nav node itself uses the profile's sensor offset, not the tf.

The worlds' gz-sim plugins are left out as in hj_launch_world_classic.launch.py (classic_world).

Needs ros-humble-gazebo-ros-pkgs (apt).

    ros2 launch turtlebot3_controls qbot_launch_world_classic.launch.py x_pose:=-1.2 y_pose:=0.0 yaw_pose:=0.0
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GZ_SIM_PLUGIN = re.compile(r'\s*<plugin\s+filename="gz-sim-[^"]*"[^>]*/>\s*\n')
LIDAR = ("0.221", "0.0", "0.207")             # m, base_footprint -> base_scan (robots/qbot.yaml)


def classic_world(path: str) -> str:
    """A copy of the world without the plugins of the new Gazebo, in the temporary folder."""
    with open(path) as f:
        text = GZ_SIM_PLUGIN.sub("\n", f.read())
    with tempfile.NamedTemporaryFile(mode="w", prefix="classic_", suffix=".world", delete=False) as f:
        f.write(text)
        return f.name


def launch_setup(context):
    a = lambda name: LaunchConfiguration(name).perform(context)
    gazebo_ros = get_package_share_directory("gazebo_ros")
    controls_share = get_package_share_directory("turtlebot3_controls")
    use_sim_time = a("use_sim_time").lower() == "true"
    clock = os.path.join(get_package_share_directory("turtlebot3_controls"), "params", "classic_clock.yaml")
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
            launch_arguments={"world": classic_world(a("world")), "params_file": clock}.items()),
        Node(package="tf2_ros", executable="static_transform_publisher", output="screen",
             arguments=["--x", LIDAR[0], "--y", LIDAR[1], "--z", LIDAR[2],
                        "--frame-id", "base_footprint", "--child-frame-id", "base_scan"],
             parameters=[{"use_sim_time": use_sim_time}]),
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-entity", "qbot",
                        "-file", os.path.join(controls_share, "models", "qbot", "model.sdf"),
                        "-x", a("x_pose"), "-y", a("y_pose"), "-z", "0.01", "-Y", a("yaw_pose")]),
    ]
    if a("gui").lower() == "true":
        actions.insert(1, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzclient.launch.py"))))
    return actions


def generate_launch_description():
    controls_share = get_package_share_directory("turtlebot3_controls")
    args = [
        ("world", os.path.join(controls_share, "worlds", "qbot_arena.world")),
        ("x_pose", "-1.2"), ("y_pose", "0.0"), ("yaw_pose", "0.0"),
        ("use_sim_time", "true"), ("gui", "true"),
    ]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args]
                             + [OpaqueFunction(function=launch_setup)])
