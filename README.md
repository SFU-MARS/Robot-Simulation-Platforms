# Robot Platforms

This repository follows the [Fast-BRT Experiment Document](https://docs.google.com/document/d/1S5lzXlQSW35xeCZrHe30NN7NRfxiYE0QOhNOWc51FYE/edit?tab=t.0). The HJ computation is performed using `optimized_dp`. The output of `optimized_dp` **should** then be used to test on multiple robot simulation platforms. Most folders are submodules to other repositories. They must be explicitly cloned by adding the `--recurse-submodules` flag to a `git checkout` or `git clone`

## HJ Computation 

This computes the optimal control values for the 2D Dubins car (equivalent to turtle bot). The script should then output these commands into a text file for a robot simulation platform to read.

Follow the `optimized_dp` setup steps and setup the conda environment within this repository. The script can be run here:

```
cd turtlebot3/turtlebot3_controls/turtlebot3_controls/script
conda activate odp
python3 reach_avoid.py 
```


## Turtlebot3

Currently, the basic tutorial is present here. The outputs of `optimized_dp` will need to be used in the turtlebot simulation.

### Setup 

Follow setup instructions here: https://docs.robotis.com/docs/systems/turtlebot3/simulation/gazebo_simulation


```
cd turtlebot3
colcon build --packages-select turtlebot3_controls
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_controls hj_launch_world.launch.py world:=turtlebot3_controls/hj_reach_target.world x_pose:=-0.8 y_pose:=-0.8 yaw_pose:=0.2

```
### Launch simulation

We are following the basic example from https://docs.robotis.com/docs/systems/turtlebot3/simulation/gazebo_simulation.


```
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_controls hj_launch_world.launch.py world:=turtlebot3_controls/hj_reach_target.world x_pose:=-0.8 y_pose:=-0.8 yaw_pose:=0.2

```

Controlling the turtlebot can be done through this script: `turtlebot3/turtlebot3_controls/turtlebot3_controls/script/controls_keyboard.py`

```
cd turtlebot3
export TURTLEBOT3_MODEL=burger
colcon build --packages-select turtlebot3_controls
source install/setup.bash
ros2 run turtlebot3_controls controls_keyboard
```

In `turtlebot3/turtlebot3_simulations/turtlebot3_gazebo/params/turtlebot3_waffle_bridge.yaml` (or burger equivalent), change `TwistStamped` to `Twist`
```
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/TwistStamped"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```
Also add this parameter to allow the simulation to view the robot's state
```
# Bridge for HJ reach-avoid controller
- ros_topic_name: "/world/hj_reach_target/dynamic_pose/info"
  gz_topic_name: "/world/hj_reach_target/dynamic_pose/info"
  ros_type_name: "tf2_msgs/msg/TFMessage"
  gz_type_name: "gz.msgs.Pose_V"
  direction: GZ_TO_ROS
```

### Reset position
```
ign service -s /world/hj_reach_target/set_pose \
  --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean \
  --timeout 3000 \
  --req 'name: "burger" position: {x: -0.8, y: -0.8, z: 0.01} orientation: {w: 0.9950041653, z: 0.0998334166}'
```

### Troubleshooting

Sometimes if the simulation has been run a handful of times in one sitting, old gazebo runs may be hiding in the background. Ensure all of these are gone by running these commands

```
pkill -f gazebo
pkill -f ros
```