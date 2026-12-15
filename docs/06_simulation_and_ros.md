# 06 Simulation and the ROS 2 node

[19 Simulation commands, baselines and QBot diagnostics](19_simulation_runs.md)

`nav_core.sim` and the ROS 2 node use the same mapping, nominal and safety code. They differ only in where the data comes from and how commands are executed: the former raycasts an SDF world and integrates the dynamics directly; the latter reads `/scan` and `/odom` and publishes `/cmd_vel`.

## 6.1 Why a ROS-free simulation

[`nav_core/sim/`](../nav_core/nav_core/sim/) stands in for Gazebo, but it is not a toy:

- **worlds are read directly from Gazebo SDF files**, so the obstacles match Gazebo exactly;
- the synthetic LiDAR follows the `LaserScan` conventions (`+inf`, `nan`, `range_min`);
- the plant integrates the unicycle exactly along circular arcs.

The benefit: full closed-loop and batch experiments run on a laptop without ROS (dozens of episodes in a few minutes), so parameters, units and algorithms are all validated before Gazebo.

## 6.2 World: obstacles from SDF

Code: [`sim/world.py`](../nav_core/nav_core/sim/world.py)

```python
world = World.from_sdf(path, plane_z=profile.sensor.height)
```

It walks every `<model>/<link>/<collision>` of the SDF, composes the poses, and **keeps only the boxes that cross the scan plane `plane_z`**. `hj_reach_target.world` has 14 models; at the 0.17 m scan height only **6 boxes** remain: 4 walls + 2 obstacles. The floor (top at z = 0) and the goal / start stickers (1.2 cm thick) are excluded automatically.

Non-box geometry raises an error instead of being silently ignored.

| Method | Use |
| --- | --- |
| `raycast(pos, phis, range_max)` | synthetic LiDAR, slab intersection, `+inf` when nothing is hit |
| `distance(xy)` | signed distance to the nearest box, used to detect real collisions |
| `bounds(margin)` | rectangle around all obstacles, used to size the map automatically when switching worlds |

## 6.3 Closed loop `run_episode`

Code: [`sim/loop.py`](../nav_core/nav_core/sim/loop.py)

```python
ep = run_episode(profile, world, x0, goal, nominal,
                 safety=None,          # safety hook: safety(x, w_nom, grid) -> turn rate(s)
                 t_max=60.0, goal_radius=0.1, n_sub=10,
                 noise_std=0.0,        # LiDAR range noise (m)
                 grid=None,            # custom map (when switching worlds)
                 tracker=None,         # pass an ObstacleTracker to collect events
                 snapshot_every=None)  # how often to store a map snapshot (for plots)
```

Every period: scan → map → (optional) tracking → nominal → safety hook → the plant takes `n_sub` sub-steps, checking collision and arrival at each.

The returned `Episode`:

| Field | Contents |
| --- | --- |
| `status` | `reached` / `collision` / `timeout` / `init_failed` / `filter_error` / `unsupported` |
| `t`, `traj`, `cmds` | time, trajectory, `(w_nom, w)` per period |
| `grid`, `snapshots` | final map, map snapshots over time |
| `events` | detection events of the ObstacleTracker |
| `error` | why the filter stopped |

The `safety` hook can be `backup`, `hj`, `hj_backup` or `hj_cbf`; `None` runs the nominal-only baseline.

## 6.4 Command line `run_sim.py`

```bash
cd nav_core

# defaults: MPPI + HJ-backup in the default world
PYTHONPATH=. python scripts/run_sim.py

# MPPI + backup filter + print detection events (needs the profile's V₀ file, see 05)
PYTHONPATH=. python scripts/run_sim.py \
    --nominal mppi --filter backup --events

# occluded world (the map size follows the world automatically)
PYTHONPATH=. python scripts/run_sim.py \
    --nominal mppi --filter backup \
    --world ../turtlebot3/turtlebot3_controls/worlds/occluded_4x4.world \
    --x0 -0.9 -1.4 0 --goal 0.9 -0.3 --t-max 60
```

Main options: `--robot --world --x0 --goal --t-max --noise --sensing-range --nominal --filter --unknown --v0 --events --out`

Output: the outcome, obstacle face lengths and detection events in the terminal; a four-panel figure in `outputs/` with the map, true obstacles, obstacle edges, filter region and trajectory.

## 6.5 Test worlds

| World | Contents | Use |
| --- | --- | --- |
| `hj_reach_target.world` | 2 × 2 m, 4 walls + 2 obstacles against the walls | default world; has a 0.4 m gap |
| `worlds/occluded_4x4.world` | 4 × 4 m, 3 screens (a box hidden behind one end of each) + 3 free-standing pillars | occlusion and free-standing obstacles |
| pillar world built in code | 4 walls + a pillar in the middle | the region's inner ring |

The occluded world was built to compare the two `unknown` modes: the boxes hide behind the ends of the screens, and the robot only sees them after rounding a screen's end, which creates exactly the situation "was the obstacle seen before it entered the BRT?".

## 6.6 ROS 2 node `fastbrt_nav`

Code: [`ros2/fastbrt_nav/`](../ros2/fastbrt_nav/)

**It runs the same logic as `run_episode`**; the node itself is thin:

```
/scan, /odom → accumulated map → nominal (pursuit | mppi) → safety filter → /cmd_vel
```

- every control period integrates each scan received since the last period, each **at the LiDAR pose at its own timestamp** (interpolated `/odom` history + the profile's `sensor.offset`: the Burger's LiDAR is 3.2 cm behind the wheel axle), then computes this period's turn rates from the newest pose;
- a sub-period timer publishes the filter's zero-order-hold commands (4 per Burger period, 2 per QBot period) in turn: the rate is picked by "how many sub-steps since this period started", not popped from a queue, so it does not matter which timer fires first at a period boundary; if the control callback is late, the last rate is held;
- Burger uses constant `v`. QBot uses the mean speed of each acceleration sub-step ([15](15_qbot_dubins4d.md)). Both command zero before the first scan, at the goal, after a filter failure, and while a sensor is silent (`sensor_timeout`, see [14](14_ros2_desktop_test.md)).

Only `LaserScan` / `Odometry` / `Twist` are used, with the same message interfaces on Humble and Jazzy. The QBot model requires Gazebo Classic.

### Frames

Gazebo's diff-drive odometry **starts at the spawn pose**. So the launch file passes `x_pose / y_pose / yaw_pose` to both the robot and the node, and the node converts to world coordinates with `odom_to_world` (map, goal and profile all use world coordinates). The map and markers are published in the `odom` frame.

All conversion functions are in [`conversions.py`](../ros2/fastbrt_nav/fastbrt_nav/conversions.py), which **does not import rclpy**, so they have unit tests on a laptop.

### Topics

| Topic | Type | Contents |
| --- | --- | --- |
| `cmd_vel` | `geometry_msgs/Twist` | control output |
| `map` | `nav_msgs/OccupancyGrid` | accumulated map (−1 unknown / 0 free / 100 obstacle) |
| `fastbrt_markers` | `MarkerArray` | obstacle faces (blue), filter region (purple), convex corners (red), concave corners (orange), corner-repair windows (green squares) |
| `obstacle_events` | `std_msgs/String` | one JSON per detection event: stable ID, kind, faces and lengths, corners |

`obstacle_events` is the interface for the labmate's leaking-corner module.

### Build and run

```bash
# nav_core and fast_brt are not ROS packages; they come in through PYTHONPATH (fast_brt only needs the numpy-only fast_brt.query)
export PYTHONPATH="$PWD/nav_core:$PWD/fast-brt:${PYTHONPATH:-}"

cd turtlebot3
colcon build --base-paths . ../ros2 --packages-select turtlebot3_controls fastbrt_nav
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch fastbrt_nav fastbrt_nav.launch.py
```

Launch arguments: `robot goal goal_radius nominal filter unknown primitives v0 corners corner_mode margin map_origin map_size log_path sensor_timeout`, plus `world x_pose y_pose yaw_pose` passed on to Gazebo. `corners=auto` uses the filter class's default: on for the Burger's `hj` / `hj_cbf`, off for `backup` / `hj_backup`; off for every QBot filter. `corner_mode` defaults to `thread` (corner windows are solved on a background thread, so the control callback is not blocked). The CSV log has one row per period: t, pose, w_nom, w, decide_s, intervened, interventions, corner_windows, corner_solves, corner_seconds.

The CLI and ROS defaults are `nominal=mppi`, `filter=hj_backup`, `unknown=occupied`. `hj`, `hj_cbf` and `backup` are mainly for comparison experiments.

End-to-end test without ROS: `ros2/fastbrt_nav/test/test_node_without_ros.py` replaces rclpy with stubs and runs the node through the simulated world (all four filters). Desktop steps and the test table are in [14](14_ros2_desktop_test.md).

### To check before the first desktop run

The node **has not been run in Gazebo yet** (desktop guide: [14](14_ros2_desktop_test.md)). On the first run, check:

1. `/scan` and `/odom` have data: `ros2 topic hz /scan`;
2. the robot moves when `/cmd_vel` is published (`Twist`; Classic's `gazebo_ros_diff_drive` subscribes directly, the new Gazebo needs `Twist` rather than `TwistStamped` in the bridge too);
3. the decision time is below `ctrl_dt` (the `decide_s` column of the CSV from `log_path`);
4. ROS distro and Gazebo version: `echo $ROS_DISTRO`, `gazebo --version` (Classic) or `gz sim --version` (new Gazebo).

On item 4: the `turtlebot3_simulations` pinned in the repo is `main@9be186f` (Jazzy, new Gazebo), while the desktop is **Ubuntu 22.04 + Humble** (Gazebo Classic 11). There are launch files for both: `turtlebot3_controls/launch/hj_launch_world.launch.py` (new Gazebo + `ros_gz_bridge`) and `hj_launch_world_classic.launch.py` (Classic + the apt package `ros-humble-turtlebot3-gazebo`; the `gz-sim-*` plugins at the top of the world file are removed at start-up). The `gazebo` argument of `fastbrt_nav.launch.py` picks one; on Humble the default is `classic`. The Burger model's LiDAR is the same in both (3.2 cm behind the axle, 360 rays, 5 Hz). The code passes the full test suite with Humble's Python stack (3.10, numpy 1.21.5, scipy 1.8.0).

## 6.7 Legacy: the old open-loop pipeline

The original `reach_avoid.py` + `controls_keyboard.py` in `turtlebot3_controls` are kept as a baseline: they solve a reach-avoid HJ problem once offline on a **known, complete map**, store the turn rates in a text file, and **replay them open loop** (without reading `/odom`).

It has known inconsistencies (solved with a 0.05 s step but replayed at 0.1 s, replays 1.0 m/s while the solve assumes 0.5 m/s, walls not treated as obstacles), recorded in the README. The new pipeline does not use this path at all.
