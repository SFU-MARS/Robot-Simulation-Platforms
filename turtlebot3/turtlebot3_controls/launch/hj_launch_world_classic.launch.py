#!/usr/bin/env python3
"""
Gazebo Classic (ROS 2 Humble, Ubuntu 22.04) version of hj_launch_world.launch.py: a world of this package and a
TurtleBot3 at (x_pose, y_pose, yaw_pose), with the gazebo_ros plugins of the turtlebot3_gazebo models (humble
branch): /scan, /odom (and the odom -> base_footprint tf), /cmd_vel (geometry_msgs/Twist), /imu, /joint_states.

The TurtleBot3 models publish the Gazebo world pose as odometry (gazebo_ros_diff_drive's default odometry_source 1),
while fastbrt_nav expects odometry that starts at zero at the spawn pose (as on the real robot and in the new
Gazebo): the robot is spawned from a copy of its model.sdf with odometry_source 0 (wheel encoders) in the temporary
folder. The Burger copy also uses the matching URDF inertias for the body and wheels and a frictionless
caster support. The installed models and the world file remain untouched.

The worlds are written for the new Gazebo (gz sim) and name its world plugins (gz-sim-physics-system, ...), which
Gazebo Classic cannot load: they are left out of a copy of the world in the temporary folder. Everything else in
the worlds (boxes, ground, light, ODE physics) is plain SDF 1.6.

Needs ros-humble-gazebo-ros-pkgs and ros-humble-turtlebot3-gazebo (apt), and TURTLEBOT3_MODEL (e.g. burger).

    ros2 launch turtlebot3_controls hj_launch_world_classic.launch.py x_pose:=-0.8 y_pose:=-0.8 yaw_pose:=0.2
"""

import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GZ_SIM_PLUGIN = re.compile(r'\s*<plugin\s+filename="gz-sim-[^"]*"[^>]*/>\s*\n')


def classic_world(path: str) -> str:
    """A copy of the world without the plugins of the new Gazebo, in the temporary folder."""
    with open(path) as f:
        text = GZ_SIM_PLUGIN.sub("\n", f.read())
    with tempfile.NamedTemporaryFile(mode="w", prefix="classic_", suffix=".world", delete=False) as f:
        f.write(text)
        return f.name


def burger_dynamics(text: str, urdf: str) -> str:
    """Correct Classic's Burger dynamics in the spawned copy, retaining encoder odometry."""
    tree = ET.fromstring(text)
    model = tree.find("model")
    reference = ET.parse(urdf)
    # The Humble SDF has Izz = 0.653 kg m² for an 0.826 kg, 14 cm wide base.
    # Copy the same model's tensors in their local principal frames. Keep
    # SDF centres of mass, wheel dimensions, joint axes and motor limits.
    for name in ("base_link", "wheel_left_link", "wheel_right_link"):
        link = model.find(f"link[@name='{name}']")
        inertia = link.find("inertial")
        ref = reference.find(f"link[@name='{name}']/inertial")
        if not math.isclose(float(inertia.findtext("mass")), float(ref.find("mass").get("value")), rel_tol=1e-5):
            raise ValueError(f"Burger SDF and URDF masses disagree for {name}")
        for item in inertia.find("inertia"):
            item.text = ref.find("inertia").attrib[item.tag]
        if name.startswith("wheel_"):
            # The local z axis of the cylinder is the wheel axle.
            link.find("collision/surface/friction/ode/fdir1").text = "0 0 1"

    # Empty links otherwise introduce Gazebo's unit mass and inertia.
    for name in ("base_footprint", "imu_link"):
        link = model.find(f"link[@name='{name}']")
        if link.find("inertial") is None:
            link.append(ET.fromstring(
                "<inertial><mass>0.001</mass><inertia><ixx>1e-6</ixx><iyy>1e-6</iyy>"
                "<izz>1e-6</izz></inertia></inertial>"))

    # Solid sphere. The stock 5 g, 5 mm caster has I = 0.001 kg m².
    caster = model.find("link[@name='caster_back_link']")
    radius = float(caster.findtext("collision/geometry/sphere/radius"))
    moment = 0.4 * float(caster.findtext("inertial/mass")) * radius ** 2
    for axis in ("ixx", "iyy", "izz"):
        caster.find("inertial/inertia/" + axis).text = str(moment)
    # Model the passive ball as a frictionless support on a fixed joint.
    # Keep its contact location, radius and normal contact response. A spinning
    # ball with the stock contact parameters introduces substantial drag.
    model.find("joint[@name='caster_back_joint']").set("type", "fixed")
    surface = caster.find("collision/surface")
    friction = surface.find("friction")
    if friction is not None:
        surface.remove(friction)
    surface.append(ET.fromstring("<friction><ode><mu>0</mu><mu2>0</mu2></ode></friction>"))
    return ET.tostring(tree, encoding="unicode")


def encoder_odometry_model(path: str, burger_urdf=None) -> str:
    """A copy of the robot model whose diff drive integrates the wheel encoders, in the temporary folder."""
    with open(path) as f:
        text = f.read()
    if "<odometry_source>" not in text:
        text = text.replace("<publish_odom>", "<odometry_source>0</odometry_source>\n      <publish_odom>", 1)
    if burger_urdf is not None:
        text = burger_dynamics(text, burger_urdf)
    with tempfile.NamedTemporaryFile(mode="w", prefix="encoder_odom_", suffix=".sdf", delete=False) as f:
        f.write(text)
        return f.name


def launch_setup(context):
    a = lambda name: LaunchConfiguration(name).perform(context)
    gazebo_ros = get_package_share_directory("gazebo_ros")
    tb3_gazebo = get_package_share_directory("turtlebot3_gazebo")
    model = "turtlebot3_" + os.environ["TURTLEBOT3_MODEL"]
    burger_urdf = os.path.join(tb3_gazebo, "urdf", "turtlebot3_burger.urdf") if model == "turtlebot3_burger" else None
    robot_sdf = encoder_odometry_model(os.path.join(tb3_gazebo, "models", model, "model.sdf"), burger_urdf)
    use_sim_time = a("use_sim_time")
    clock = os.path.join(get_package_share_directory("turtlebot3_controls"), "params", "classic_clock.yaml")
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
            launch_arguments={"world": classic_world(a("world")), "params_file": clock}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3_gazebo, "launch", "robot_state_publisher.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items()),
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-entity", os.environ["TURTLEBOT3_MODEL"],
                        "-file", robot_sdf,
                        "-x", a("x_pose"), "-y", a("y_pose"), "-z", "0.01", "-Y", a("yaw_pose")]),
    ]
    if a("gui").lower() == "true":
        actions.insert(1, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzclient.launch.py"))))
    return actions


def generate_launch_description():
    controls_share = get_package_share_directory("turtlebot3_controls")
    args = [
        ("world", os.path.join(controls_share, "worlds", "hj_reach_target.world")),
        ("x_pose", "-0.8"), ("y_pose", "-0.8"), ("yaw_pose", "0.0"),
        ("use_sim_time", "true"), ("gui", "true"),
    ]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args]
                             + [OpaqueFunction(function=launch_setup)])
