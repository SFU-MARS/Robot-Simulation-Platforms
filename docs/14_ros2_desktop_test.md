# 14 ROS 2 desktop test guide (desktop + Gazebo)

> Date: 2026-11-23. For labmates running `fastbrt_nav` on the desktop for the first time.
> This is the **first time the node runs in Gazebo**: the main goal is to confirm that the interfaces, timing and behaviour match the simulation; when something goes wrong, write it down; no parameter tuning is needed.
> Project background in [01](01_overview.md); safety filters in [05](05_safety_filter.md); corner correction in [13](13_online_local_update.md).
> 2026-12-01: the QBot (Dubins 4D) also has a Gazebo Classic adapter awaiting validation, see [14.8](#148-qbot-dubins-4d-in-gazebo-classic). Run the Burger tests T1–T7 first.

Quick flow: save the environment versions → download and verify `V₀` → run the two ROS-free test suites → build the two ROS packages → first check the Gazebo topics on their own → run T1–T7 one by one and save the evidence. Do not tune parameters during the first round of tests, otherwise differences between simulation and Gazebo cannot be traced.

## 14.1 What to send back

1. the output of the environment check in 14.3 step 0;
2. the test table of 14.6, filled in (one row per run);
3. for each run, the CSV log (`log_path`), the terminal output and one RViz screenshot; for runs with problems, also a `ros2 bag`;
4. any error message, pasted verbatim.

## 14.2 What the system does (in one paragraph)

A TurtleBot3 Burger drives from a start to a goal in a map it **does not know in advance**. Every 0.2 s (one control period) the node `fastbrt_nav`: updates the accumulated map with the latest `/scan` and `/odom` → the nominal controller (MPPI or pure pursuit) proposes a steering command → the safety filter decides the 4 turn rates actually used in this period (one every 0.05 s) → publishes them on `/cmd_vel`. The linear speed is a constant 0.1 m/s; the robot **cannot stop** and can only steer (turning radius 0.1 m).

The `filter` parameter selects the safety filter:

| filter        | How it works                                                                                                                                                                       | Safety         |
| ------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------- |
| `backup`    | only passes commands after which "a way out" still exists (the robot can circle in known free space)                                                                               | guaranteed     |
| `hj`        | classic HJ filter: when too close to an obstacle's BRT, turns away by the HJ optimal control; by default repairs the "leaks" at obstacle corners (computed on a background thread) | not guaranteed |
| `hj_backup` | HJ proposes a command first, backup checks that a way out exists                                                                                                                   | guaranteed     |
| `hj_cbf`    | discrete HJ-CBF condition, changes the nominal command as little as possible                                                                                                       | not guaranteed |

## 14.3 Preparation

### Step 0: environment check (send the output back)

```bash
lsb_release -ds; echo $ROS_DISTRO     # expect Ubuntu 22.04 / humble
gazebo --version                      # expect Gazebo Classic 11.x
python3 --version                     # expect 3.10
python3 -c "import numpy, scipy, contourpy, yaml; print(numpy.__version__, scipy.__version__, contourpy.__version__)"
nproc
```

**ROS version**: the desktop is **Ubuntu 22.04 + ROS 2 Humble**, with **Gazebo Classic 11** (Humble's default; the official TurtleBot3 support for Humble is also Classic). On Humble, `fastbrt_nav.launch.py` automatically uses `turtlebot3_controls/launch/hj_launch_world_classic.launch.py` (`gazebo:=classic`); on Jazzy it uses the new Gazebo (`gazebo:=gz`). The Classic launch file is new and **has not been run on a real machine yet**; if it has problems, paste them back verbatim.

Installation (Humble uses the system Python 3.10; numpy 1.21.5 and scipy 1.8.0 are the versions shipped with jammy, and the code passes the full test suite with this combination):

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-description \
                 python3-numpy python3-scipy python3-yaml python3-pip
pip3 install --user "contourpy<1.1"   # jammy has no python3-contourpy; 1.0.x supports numpy 1.21
pip3 install --user "numba==0.56.4"    # optional: compiled corner correction, bit-identical to numpy and over 10x faster; not required
```

### Step 1: code and V₀

```bash
git clone --recurse-submodules -b add_lidar git@github.com:SFU-MARS/Robot-Simulation-Platforms.git
cd Robot-Simulation-Platforms
git log --oneline -1                      # note the commit
cd nav_core && python3 scripts/fetch_v0.py && cd ..   # download the offline value function V₀ (14 MB, GitHub release)
```

`fetch_v0.py` checks the sha256; its last line should be `fetched ...` or `ok ...`.

### Step 2: ROS-free self-check (about 2 minutes)

```bash
cd nav_core
PYTHONPATH=. python3 -m pytest -q tests                              # expect all to pass; the count is whatever the current checkout collects
PYTHONPATH=. python3 scripts/run_sim.py                                  # default MPPI + HJ-backup
cd ../ros2/fastbrt_nav
PYTHONPATH=.:../../nav_core python3 -m pytest -q test               # expect all to pass; the count is whatever the current checkout collects
cd ../..
```

The last test replaces rclpy with stubs and, in the simulated world, publishes timestamped `/odom` (every 0.05 s) and `/scan` (every 0.2 s, later than the control period) as Gazebo would, running the node all the way through (all four filters reach the goal, and every scan is integrated at its true LiDAR pose). If it passes, the Python side is fine, and any later problem is in the ROS / Gazebo layer.

### Step 3: build

```bash
export PYTHONPATH=$PWD/nav_core:$PWD/fast-brt:$PYTHONPATH   # nav_core and fast_brt are not ROS packages; set this in every new terminal
cd turtlebot3
colcon build --base-paths . ../ros2 --packages-select turtlebot3_controls fastbrt_nav
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

Build only `turtlebot3_controls` and `fastbrt_nav`: the repo's `turtlebot3_simulations` submodule is the Jazzy version, while Humble uses the apt package `ros-humble-turtlebot3-gazebo`; do not build the submodule.

First check that Gazebo comes up on its own (you should see a 2 × 2 m arena and a Burger; `ros2 topic hz /scan` about 5 Hz):

```bash
ros2 launch turtlebot3_controls hj_launch_world_classic.launch.py x_pose:=-0.8 y_pose:=-0.8 yaw_pose:=0.2
```

The world files are written for the new Gazebo, and Classic cannot load the three `gz-sim-*` plugins at their top; the Classic launch file removes them, saves the result to `/tmp/classic_<world>` and loads that; everything else (walls, boxes, floor) is unchanged.

**Odometry origin**: the node expects `/odom` to start at zero at the spawn pose (as on the real robot and in the new Gazebo). The TurtleBot3 models of `turtlebot3_gazebo` publish the Gazebo world pose instead (`gazebo_ros_diff_drive`'s default `odometry_source` 1), which the node would move by the spawn pose a second time. The Classic launch file therefore spawns the Burger from a copy of its `model.sdf` with `odometry_source` 0 (wheel encoders), saved to `/tmp/encoder_odom_turtlebot3_burger.sdf`. Check: right after the start, `ros2 topic echo /odom --once` shows a position near (0, 0).

## 14.4 Running

One terminal per run (with `source install/setup.bash`, `PYTHONPATH` and `TURTLEBOT3_MODEL` set):

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py <arguments> log_path:=$HOME/fbn_<number>.csv
```

Another terminal for topics and RViz:

```bash
ros2 topic hz /scan                    # expect about 5 Hz (LDS-01)
ros2 topic hz /cmd_vel                 # expect about 20 Hz (one turn rate every 0.05 s)
ros2 topic echo /obstacle_events       # obstacle detection events (JSON)
rviz2                                  # Fixed Frame: odom; Add → By topic: /map (Map), /fastbrt_markers (MarkerArray)
```

RViz markers: blue lines = detected obstacle faces, purple lines = the free region the filter uses, red / orange points = convex / concave corners, **green squares = corner-correction windows** (by default only with `hj`).

To record a bag:

```bash
ros2 bag record /scan /odom /cmd_vel /map /fastbrt_markers /obstacle_events -o $HOME/fbn_<number>_bag
```

### Launch arguments

| Argument                                        | Default                                                                       | Meaning                                                                                                                                                                                                                                                                                     |
| ----------------------------------------------- | ----------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `robot`                                       | `burger`                                                                    | `burger` / `qbot` (14.8); picks the robot's world launch and the defaults below                                                                                                                                                                                                         |
| `world`, `x_pose`, `y_pose`, `yaw_pose` | Burger: hj_reach_target, (−0.8, −0.8, 0.2); QBot: qbot_arena, (−1.2, 0, 0) | Gazebo world and spawn pose (also passed to the node: odometry starts at the spawn pose)                                                                                                                                                                                                    |
| `goal`, `goal_radius`                       | Burger:`[0.7, 0.2]`, 0.1; QBot: `[1.2, -1.2]`, 0.2                        | goal (world coordinates, m) and the distance at which it counts as reached                                                                                                                                                                                                                  |
| `nominal`                                     | `mppi`                                                                      | `mppi` / `pursuit`                                                                                                                                                                                                                                                                      |
| `filter`                                      | `hj_backup`                                                                 | `none` / `backup` / `hj` / `hj_backup` / `hj_cbf`                                                                                                                                                                                                                                 |
| `unknown`                                     | `occupied`                                                                  | treat unknown space as obstacle (`occupied`) or as free (`free`)                                                                                                                                                                                                                        |
| `corners`                                     | `auto`                                                                      | `auto` uses the class default: on for the Burger's `hj` / `hj_cbf`, off for `backup` / `hj_backup`; off for every QBot filter. Can also be set explicitly to `true` / `false`                                                                                                 |
| `corner_mode`                                 | `thread`                                                                    | corner windows are computed on a background thread (use this online)                                                                                                                                                                                                                        |
| `corner_queue` | `fifo` | FIFO for the study, `priority` for nearest corner or `deadline` for the scheduler experiment |
| `corner_grouping` | `cover` | Use cover for Burger and explicitly pass cost for QBot. See [25](25_solver_decision.md) |
| `cbf_monitor` | `false` | With `hj_cbf`, append margins, slack and warnings to the CSV without changing controls. See [24](24_async_repair.md) |
| `margin`                                      | `-1`                                                                        | distance margin (m) of`hj` / `hj_backup`; < 0 uses the default (`hj` 0, `hj_backup` 0.02)                                                                                                                                                                                           |
| `map_origin`, `map_size`                    | the profile's                                                                 | map extent (must be set for the occluded world)                                                                                                                                                                                                                                             |
| `log_path`                                    | empty                                                                         | CSV log path                                                                                                                                                                                                                                                                                |
| `sensor_timeout`                              | `0.5`                                                                       | when no new`/scan` or `/odom` has arrived for this many seconds (node clock, time of receipt), the robot stops (speed 0, the rest of this period's turn rates dropped) until both come again; on resume, `backup` / `hj_backup` look for a new way out from where the robot stopped |

### LiDAR interface (how the node uses `/scan`)

| Item     | Burger in Gazebo (`model.sdf` of `turtlebot3_gazebo`)                                                                                                                                                    | Node / profile                                                                                                                                                                                                                                                    |
| -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| topic    | Classic (Humble): the`gazebo_ros_ray_sensor` plugin publishes `/scan` directly; new Gazebo (Jazzy): `gpu_lidar` → `ros_gz_bridge` → `/scan`. Both `sensor_msgs/LaserScan`, frame `base_scan` | subscribes to`scan` with sensor-data QoS (best effort, also receives reliable publishers)                                                                                                                                                                       |
| beams    | 360 beams,`min_angle` 0, `max_angle` 6.28, 5 Hz                                                                                                                                                          | angles computed from the message as`angle_min + i·angle_increment`; no assumed beam count                                                                                                                                                                      |
| range    | 0.12–3.5 m, noise σ = 1 cm, resolution 1.5 cm                                                                                                                                                              | software cut-off at the profile's 0.8 m: ≥ 0.8 m or`+inf` means "this beam is free for 0.8 m", `nan` / `-inf` / < 0.12 m are dropped (REP 117)                                                                                                             |
| mounting | `lidar_joint` **3.2 cm** behind the wheel-axle centre (`base_footprint`), 17.1 cm high                                                                                                             | profile`sensor.offset: [-0.032, 0.0]`: every scan is integrated from the LiDAR's actual position (in simulation too)                                                                                                                                            |
| timing   | scans are timestamped (simulation time,`use_sim_time` true by default); `/odom` about 30 Hz in Classic, about 50 Hz in the new Gazebo                                                                    | each scan's pose is interpolated from the`/odom` history at its timestamp; every scan received since the last period is integrated once per control period (none repeated, none missed). The log's `scan_age` is how much later than the scan the control ran |

Why align by timestamp: scans at 5 Hz and control at 5 Hz have a random phase, so a scan may be about 0.2 s old when used; with the robot turning at 1 rad/s, integrating with "the newest pose" would shift a point 0.8 m away by **about 11 cm** (108.6 mm measured in the ROS-free end-to-end test), 0 after alignment.

**Robot radius**: the Burger's base is a 14 cm square box, centred 3.2 cm behind the axle; its rear corners are √(0.102² + 0.07²) = **12.4 cm** from the axle centre (outer edge of the wheels 9.5 cm). The pose is at the axle, so the profile's `footprint_radius` is **0.124 m**: a circle around the axle centre that encloses the whole robot, so no part sweeps outside it when turning. All "minimum clearances" below are measured from this circle.

## 14.5 Test items and expectations

The expectations come from the ROS-free end-to-end test (the Gazebo emulation in `test/test_node_without_ros.py`: the same node, odometry every 0.05 s, timestamped scans at 5 Hz, robot radius 0.124 m, 2026-11-23). Gazebo's odometry, scan timing and physics are not identical, so **some differences are normal**, but "collides / does not collide" and "reaches / does not reach" should agree.

| #  | World           | Arguments                                         | Expected in simulation                                                                                                           |
| -- | --------------- | ------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------- |
| T1 | hj_reach_target | `nominal:=pursuit filter:=none`                 | **hits** the corner of obstacle 2 **at about 7.0 s** (shows that without a filter it collides; Ctrl-C after the hit) |
| T2 | hj_reach_target | `nominal:=pursuit filter:=backup`               | reaches, about 18.2 s, about 12 interventions, minimum 4.1 cm                                                                    |
| T3 | hj_reach_target | `filter:=backup` (MPPI)                         | reaches, about 18.2 s, 0 interventions, minimum 7.7 cm                                                                           |
| T4 | hj_reach_target | `nominal:=pursuit filter:=hj`                   | reaches, about 18.0 s, about 11 interventions, minimum 1.1 cm (very close)                                                       |
| T5 | hj_reach_target | `filter:=hj_backup` (MPPI)                      | reaches, about 19.6 s, about 19 interventions, minimum 5.1 cm                                                                    |
| T6 | occluded_4x4    | `filter:=backup` + the occluded arguments below | reaches, about 22.8 s, 0 interventions, minimum 12.5 cm                                                                          |
| T7 | occluded_4x4    | `filter:=hj` + the occluded arguments below     | reaches, about 22.8 s, 0 interventions, minimum 12.5 cm                                                                          |

Arguments for the occluded world:

```bash
world:=$(ros2 pkg prefix turtlebot3_controls)/share/turtlebot3_controls/worlds/occluded_4x4.world \
x_pose:=-0.9 y_pose:=-1.4 yaw_pose:=0.0 goal:="[0.9, -0.3]" map_origin:="[-2.1, -2.1]" map_size:="[4.2, 4.2]"
```

## 14.6 Test table (fill in and send back)

| #  | Outcome (reached / collision / stopped / stuck) | Time (s) | Interventions (last CSV row,`interventions`) | Maximum`decide_s` | Maximum period gap (difference of consecutive`t`) | Notes |
| -- | ----------------------------------------------- | -------- | ---------------------------------------------- | ------------------- | --------------------------------------------------- | ----- |
| T1 |                                                 |          |                                                |                     |                                                     |       |
| T2 |                                                 |          |                                                |                     |                                                     |       |
| T3 |                                                 |          |                                                |                     |                                                     |       |
| T4 |                                                 |          |                                                |                     |                                                     |       |
| T5 |                                                 |          |                                                |                     |                                                     |       |
| T6 |                                                 |          |                                                |                     |                                                     |       |
| T7 |                                                 |          |                                                |                     |                                                     |       |

A one-liner that computes these columns from the CSV:

```bash
python3 -c "import csv,sys; r=list(csv.DictReader(open(sys.argv[1]))); t=[float(x['t']) for x in r]; print('max decide_s', max(float(x['decide_s']) for x in r), 'max period', max(b-a for a,b in zip(t,t[1:])), 'interventions', r[-1]['interventions'], 'corner windows used (max)', max(int(x['corner_windows']) for x in r))" $HOME/fbn_T4.csv
```

### What to look at in each run

- **Scans**: `scan_age` should be between 0 and 0.2 s (how much later than the scan the control ran); if it stays above 0.2 s or keeps the same value, scans are not arriving on time.
- **Timing**: `decide_s` should be well below 0.2 s (in simulation about 20–40 ms for `backup`, about 10 ms for `hj`); consecutive `t` should be about 0.2 s apart. `hj`'s corner windows are computed on a background thread; if the gap grows noticeably (> 0.3 s), the background thread is slowing the control callback; please note it.
- **`hj`**: the CSV's `corner_windows` should be above 0 when the robot is near a wall corner, and green squares should show in RViz.
- **Behaviour**: does the robot follow the route seen in simulation; does it spin in place for a long time (`backup` circles in front of the narrow gap, which is expected).
- **Coordinates**: in RViz the blue lines (detected faces) should lie about 12 cm outside the obstacles in Gazebo (robot radius + one cell); if everything is offset, the spawn-pose arguments probably do not match Gazebo's actual spawn pose.

## 14.7 Troubleshooting

| Symptom                                                                    | Cause / fix                                                                                                                                                                                                                                                                  |
| -------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `no V0 file at ...`                                                      | V₀ not downloaded:`cd nav_core && python3 scripts/fetch_v0.py`                                                                                                                                                                                                            |
| `fast_brt.query is not importable`                                       | `PYTHONPATH` does not include `<repo>/fast-brt`, or the old Hu-Hanyang/FaST-BRT is on it by mistake                                                                                                                                                                      |
| `... does not match the sha256`                                          | the V₀ file was replaced: run`fetch_v0.py` again                                                                                                                                                                                                                          |
| the robot does not move although`/cmd_vel` has data                      | Classic: check with`ros2 topic info /cmd_vel -v` that `gazebo_ros_diff_drive` subscribes (type `geometry_msgs/msg/Twist`); new Gazebo: the bridge type (`Twist` / `TwistStamped`) does not match, see `turtlebot3_controls/params/turtlebot3_burger_bridge.yaml` |
| node log`filter stopped the robot: no witness at the start`              | `backup` / `hj_backup` found no way out at the start (the free space of the first scan cannot hold the circling circle). Check that `/scan` is fine and that the spawn point is not too close to a wall                                                                |
| node log`no scan ...` / `no odometry ... stopped until it comes again` | a sensor has been silent for more than`sensor_timeout` seconds and the robot has stopped; check with `ros2 topic hz /scan` and `ros2 topic hz /odom`. After recovery the log says `scan and odometry again: driving on`                                              |
| launch fails with`robot 'qbot' has no model for gazebo:=gz`              | the QBot model is for Gazebo Classic only: add`gazebo:=classic`                                                                                                                                                                                                            |
| node log`robot is outside the free region`                               | the robot is too close to an obstacle in the map (grazing); note the time and position                                                                                                                                                                                       |
| map and Gazebo misaligned / rotated                                        | the spawn pose`x_pose y_pose yaw_pose` does not match the world; odometry counts from the spawn pose. If `/odom` starts at the spawn pose instead of near (0, 0), the model publishes the world pose (`odometry_source` 1): see "Odometry origin" in 14.3 step 3       |
| launch cannot find`gazebo_ros` / `turtlebot3_gazebo`                   | `sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo`                                                                                                                                                                                                 |
| launch reports`ros_gz_sim` not found                                     | the new-Gazebo launch is being used: add`gazebo:=classic` on Humble (the default when `ROS_DISTRO=humble`)                                                                                                                                                               |
| Gazebo takes a long time on the first start                                | Classic downloads the model database over the network the first time;`export GAZEBO_MODEL_DATABASE_URI=""` before starting avoids this                                                                                                                                     |
| `gzserver` does not start / port in use                                  | the previous process did not exit:`pkill -f gzserver; pkill -f gzclient`                                                                                                                                                                                                   |
| `ModuleNotFoundError: contourpy`                                         | `pip3 install --user "contourpy<1.1"`                                                                                                                                                                                                                                      |

## 14.8 QBot (Dubins 4D) in Gazebo Classic

> Added 2026-12-01. Not yet run in Gazebo: the expectations below come from the ROS-free emulation. QBot background in [15](15_qbot_dubins4d.md).

The QBot can accelerate, brake and reverse: the state has the speed v, and the filter returns (a, ω) per 0.05 s sub-step. The node reads v from the `/odom` twist and turns each (a, ω) into the (v, ω) of `/cmd_vel`:

- **command** = the sub-step's mean speed under constant a (clipped at v_min = −0.2 and v_max = 0.8 m/s), so the robot covers the model's distance;
- **speed fed back** = the odometry speed + (model end speed − commanded mean speed) of the sub-step being driven. The odometry reports the mean speed, not the model's speed at the end of the sub-step; without this correction the filter takes an accelerating robot to be up to a_max·h/2 = 1.25 cm/s slower, underestimates its braking distance by about 2 cm, and in the emulation `pursuit + hj_backup` touched the L (−0.5 cm).

Control period 0.1 s (10 Hz), LiDAR 10 Hz, `/cmd_vel` 20 Hz.

### The Gazebo model

`turtlebot3_controls/models/qbot/model.sdf`: a simplified QBot Platform for Gazebo Classic, launched by `turtlebot3_controls/qbot_launch_world_classic.launch.py`.

| Item  | Model                                                                                                                                                                                     | Source                                                                         |
| ----- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| base  | cylinder r 0.285 m, 0.192 m high, 14.6 kg; two frictionless casters at x ±0.20 m                                                                                                         | footprint radius of`robots/qbot.yaml`; mass and size from the hj_nav_ws URDF |
| drive | `gazebo_ros_diff_drive`: track 0.390 m, wheel radius 0.04445 m, wheel acceleration limit 2 m/s² (well above a_max = 0.5), `odometry_source` 0 (odometry from zero at the spawn pose) | `robots/qbot.yaml`; hj_nav_ws URDF                                           |
| LiDAR | `gazebo_ros_ray_sensor`: 360 beams, 10 Hz, 0.15–12 m, σ = 1 cm, frame `base_scan`, **0.221 m ahead of the axle, 0.207 m high, facing forward**                                | `sensor` of `robots/qbot.yaml` (QLabs frames)                              |
| tf    | odom → base_footprint (diff drive), base_footprint → base_scan (static, from the launch file)                                                                                           |                                                                                |

Differences from the real QBot, on purpose: the hexagonal base is a cylinder; the real LiDAR is turned 90° (`laser_joint` yaw 1.5708 in hj_nav_ws) and gives about 1680 points per turn. The node assumes scan angle 0 = robot heading, so the real robot needs that yaw (a TODO for the real-robot adapter, see [15.7](15_qbot_dubins4d.md#157-known-issues-and-next-steps)).

### Running

Same build as 14.3 step 3 (`TURTLEBOT3_MODEL` is not needed for the QBot). First check Gazebo on its own: a 3.6 × 3.6 m arena with an L-shaped obstacle, `ros2 topic hz /scan` about 10 Hz, `ros2 topic echo /odom --once` near (0, 0):

```bash
ros2 launch turtlebot3_controls qbot_launch_world_classic.launch.py
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"   # drives forward until the next command
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"                     # stops
```

Then the node (defaults: qbot_arena, spawn (−1.2, 0, 0), goal (1.2, −1.2), radius 0.2 m):

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic nominal:=mppi filter:=hj_backup log_path:=$HOME/fbn_Q4.csv
```

The CSV has extra columns: `v` (speed fed to the filter), `a_nom`, `a` (nominal and executed acceleration of the first sub-step), `v_cmd` (its commanded speed).

### Test items and expectations

From the ROS-free emulation (`test/test_node_without_ros.py`, `drive`: odometry every 0.05 s, the plant follows the commanded speed as the diff drive does, scans at 10 Hz, 2026-12-01). Corner correction is off for every QBot filter (`corners:=auto`).

| #  | Arguments                                 | Expected in simulation                                                                                                                                                                                                                                        |
| -- | ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Q1 | `nominal:=pursuit filter:=none`         | **hits** the L at about 1.9 s (Ctrl-C after the hit)                                                                                                                                                                                                    |
| Q2 | `filter:=none` (MPPI)                   | reaches, about 5.0 s, minimum 5.9 cm, top speed 0.8 m/s                                                                                                                                                                                                       |
| Q3 | `filter:=backup` (MPPI)                 | reaches, about 5.0 s, about 1 intervention, minimum 6.9 cm                                                                                                                                                                                                    |
| Q4 | `filter:=hj_backup` (MPPI, the default) | reaches, about 7.2 s, about 21 interventions, minimum 8.3 cm, top speed about 0.6 m/s                                                                                                                                                                         |
| Q5 | `nominal:=pursuit filter:=hj_backup`    | **no collision, but stuck**: stops in front of the L and does not reach in 40 s (about 370 interventions, minimum 7.6 cm). Expected: pursuit keeps pointing at the obstacle after the stop ([15.7](15_qbot_dubins4d.md#157-known-issues-and-next-steps)) |

Use the table of 14.6 with rows Q1–Q5. In each run also check:

- `/cmd_vel` speeds stay within [−0.2, 0.8] m/s, and the `v` column follows `v_cmd` (the diff drive tracks the command within one sub-step);
- `decide_s` well below 0.1 s (one control period); the emulation has about 10–25 ms;
- the robot really stops when the filter brakes (`v` near 0), without sliding into the obstacle.
