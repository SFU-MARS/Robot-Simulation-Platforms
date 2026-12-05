#!/usr/bin/env python
#
# Copyright (c) 2011, Willow Garage, Inc.
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Darby Lim

import os
import select
import json
import math
import subprocess
import sys
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import TwistStamped
from tf2_msgs.msg import TFMessage
import rclpy
from rclpy.clock import Clock
from rclpy.qos import QoSProfile

if os.name == 'nt':
    import msvcrt
else:
    import termios
    import tty

BURGER_MAX_LIN_VEL = 0.22
BURGER_MAX_ANG_VEL = 2.84

WAFFLE_MAX_LIN_VEL = 0.26
WAFFLE_MAX_ANG_VEL = 1.82

LIN_VEL_STEP_SIZE = 0.01
ANG_VEL_STEP_SIZE = 0.1

TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']



def publish_command(pub, linear_vel=0.0, angular_vel=0.0):
    # Send angular velocities and linear velocities to the robot
    control_linear_velocity = linear_vel
    control_angular_velocity = angular_vel
    twist = Twist()
    twist.linear.x = control_linear_velocity 
    twist.linear.y = 0.0
    twist.linear.z = 0.0

    twist.angular.x = 0.0
    twist.angular.y = 0.0
    twist.angular.z = control_angular_velocity

    print("Publishing command: linear velocity = {}, angular velocity = {}".format(control_linear_velocity, control_angular_velocity))
    pub.publish(twist)

update_index = 0

class TimerController(Node):
    def __init__(self):
        super().__init__('controller_node')
       
        qos = QoSProfile(depth=10)
        pub = self.create_publisher(Twist, 'cmd_vel', qos)
        print(os.getcwd())
        with open(f'turtlebot3_controls/turtlebot3_controls/script/dubins_control_{self.config["velocity"]}.txt', 'r') as f:
            optimal_controls = list(map(float, f.readlines()))

        with open('turtlebot3_controls/turtlebot3_controls/script/robot_config.json', 'r') as f:
            self.config = json.load(f)
            velocity = self.config["velocity"]
            t_step = self.config["t_step"]
            self.startup_delay = self.config["startup_delay"]  # Delay for 10 timer updates
        self.pub = pub
        self.optimal_controls = optimal_controls
        self.velocity = velocity
        self.update_index = 0
        self.robot_position = None
        self.trajectories = {}
        self.pose_subscription = self.create_subscription(
            TFMessage,
            '/world/hj_reach_target/dynamic_pose/info',
            self.update_robot_position,
            qos,
        )

        self.timer = self.create_timer(
            t_step*self.config["control_delay_factor"],
            self.update_robot
        )

    def update_robot_position(self, msg):
        for transform in msg.transforms:
            frame_name = transform.child_frame_id
            if frame_name == 'burger' or frame_name.endswith('/burger'):
                position = transform.transform.translation
                orientation = transform.transform.rotation
                yaw = math.atan2(
                    2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                    1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
                )
                self.robot_position = (position.x, position.y, yaw)
                return

    def update_robot(self):
        if self.robot_position is None:
            print('Waiting for the robot pose...')
        else:
            x, y, yaw = self.robot_position
            print(
                f'Robot state {self.update_index}: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad '
                f'({math.degrees(yaw):.1f} deg)'
            )
            self.trajectories[self.update_index] = self.robot_position

        if self.startup_delay > 0:
            publish_command(self.pub, linear_vel=self.velocity, angular_vel=self.config["initial_pose"][2])  
            self.startup_delay -= 1
            return

        if self.update_index < len(self.optimal_controls):
            angular_vel = self.optimal_controls[self.update_index]
            publish_command(self.pub, linear_vel=self.velocity, angular_vel=float(angular_vel))
            self.update_index += 1
        elif self.update_index < len(self.optimal_controls):
            pass
        else:
            print("DONE")
            publish_command(self.pub, 0.0, 0.0)  # Send a final command to stop the robot
            file_name = f"robot_gz_trajectory_{self.velocity}.json"
            path = os.path.join(os.getcwd(),f"turtlebot3_controls/turtlebot3_controls/script/{file_name}")
            print(f"Saving robot trajectory to {path}")
            with open(path, "w") as f:
                json.dump(self.trajectories, f, indent=4)
            
            exit(0)
            self.timer.cancel()
            rclpy.shutdown()  # Wake spin() and let main() clean up the node

def reset_robot_state():
    # Reset the Gazebo model before creating the controller node. The world
    # must already be running and expose /world/hj_reach_target/set_pose.
    config_path = os.path.join(
        os.getcwd(),
        'turtlebot3_controls/turtlebot3_controls/script/robot_config.json',
    )
    with open(config_path, 'r') as config_file:
        config = json.load(config_file)

    x, y, yaw = config.get('initial_pose', {})
    x = float(x)
    y = float(y)
    yaw = float(yaw)
    half_yaw = yaw / 2.0
    pose_request = (
        f'name: "burger" position: {{x: {x} y: {y} z: 0.01}} '
        f'orientation: {{w: {math.cos(half_yaw)} z: {math.sin(half_yaw)}}}'
    )
    subprocess.run(
        [
            'ign', 'service',
            '-s', '/world/hj_reach_target/set_pose',
            '--reqtype', 'ignition.msgs.Pose',
            '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '3000',
            '--req', pose_request,
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    
def main():
    reset_robot_state()
    settings = None
    if os.name != 'nt':
        settings = termios.tcgetattr(sys.stdin)

    rclpy.init()
    node = TimerController()

    if os.name != 'nt':
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    print("Starting the control loop. Press Ctrl+C to exit.")
    
    import time
    time.sleep(3)
    
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('Main thread interrupted.')
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()
        

if __name__ == '__main__':
    main()
