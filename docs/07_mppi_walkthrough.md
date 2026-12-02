# 07 The default navigation pipeline: `MPPI + hj_backup`

This document walks through one control period with the current default configuration. It does not rely on the numbers of any particular experiment; it answers where the data comes from, which objects it passes through, and who finally decides the executed control.

Default command:

```bash
cd nav_core
PYTHONPATH=. python scripts/run_sim.py
```

The key parameters it amounts to:

```text
robot   = burger
nominal = mppi
filter  = hj_backup
unknown = occupied
```

In one line:

```text
LiDAR → accumulated grid → MPPI proposal
                          → HJ proposal
                          → backup certificate
                          → executed control
```

## 7.1 What gets created at start-up

### Robot profile

[`load_profile`](../nav_core/nav_core/robots/profile.py) reads from [`robots/burger.yaml`](../robots/burger.yaml):

- physical dynamics: `v`, `w_max`, footprint radius;
- sensor: range, minimum range, offset, scan rate;
- map: origin, size, resolution;
- control period: `ctrl_dt`;
- offline value file: `base_value`.

Simulation, MPPI and the safety filter all use these parameters. Do not keep another copy of the robot size or speed in individual modules.

### World and robot map

In the ROS-free simulation, [`World.from_sdf`](../nav_core/nav_core/sim/world.py) reads the SDF collision boxes. `World` is the ground truth, used only to generate LiDAR scans and detect real collisions; the controllers cannot access it.

The robot maintains its own [`OccupancyGrid`](../nav_core/nav_core/mapping/occupancy.py). Initially every cell is `UNKNOWN`; evidence then accumulates only from scans and known poses.

### Nominal controller

[`make_nominal(profile, "mppi")`](../nav_core/nav_core/nominal/__init__.py) creates MPPI. MPPI cares about task completion: on the current map it looks for controls that make progress towards the goal while avoiding known occupied cells.

MPPI gives no safety guarantee. It treats unknown cells as plannable, so it explores actively and may also plan into dangerous, unobserved areas.

### Safety filter

[`make_filter(profile, "hj_backup")`](../nav_core/nav_core/safety/__init__.py) creates an [`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py). The constructor:

1. loads the offline `V₀` named in the profile;
2. checks the `V₀`'s dynamics, encoding, accuracy and release hash;
3. sets up the obstacle tracker that `SceneFilter` needs;
4. initializes the backup witness state.

The default `hj_backup` does not enable the corner local update. Its safety boundary comes from the backup certificate; to study the local update, set `corners=true` explicitly in an experiment or as a ROS parameter.

## 7.2 One control period, step by step

The main loop is [`run_episode`](../nav_core/nav_core/sim/loop.py). The ROS node's `on_control` follows the same order.

### Step 1: generate or read the scan at the sensor pose

The LiDAR is not necessarily at the origin of the robot state `(x, y)`. The code first computes the actual sensor pose from the profile's `sensor.offset`:

```text
robot pose + sensor offset → lidar pose
```

Simulation calls `World.raycast`; ROS uses the `/scan` message and interpolates the pose at the message timestamp from the odometry history.

### Step 2: integrate the scan into the `OccupancyGrid`

[`OccupancyGrid.integrate_scan`](../nav_core/nav_core/mapping/occupancy.py) updates two counts per cell:

```text
hits    a ray ended here
passes  a ray passed through here
```

Default counting model:

```text
hits + passes == 0                  → UNKNOWN
hits / (hits + passes) >= 0.2       → OCCUPIED
otherwise                           → FREE
```

`graze=0.3` keeps rays that only clip a cell's corner from erasing existing obstacle evidence. The result is an accumulated map, not a segmentation of a single scan.

### Step 3: MPPI produces `u_nom`

MPPI first builds a [`CostMap`](../nav_core/nav_core/nominal/mppi.py):

- `obst`: distance to the nearest occupied cell;
- `c2g`: geodesic distance to the goal around the inflated occupied cells.

It then samples candidate trajectories around the previous period's control sequence, simulates them forward with the robot dynamics, weights them by cost, and outputs the first step:

```python
u_nom = nominal.control(x, goal, grid)
```

For the Burger, `u_nom` is a turn rate `w`; for the QBot it is `(a, w)`.

### Step 4: build the current `Scene` from the grid

[`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) re-reads the current accumulated grid.

With the default `unknown="occupied"`:

1. [`free_region`](../nav_core/nav_core/mapping/boundary.py) extracts the known safe free region for the backup witness check;
2. [`extract_obstacles(grid, offset=r)`](../nav_core/nav_core/mapping/obstacles.py) extracts the C-space obstacle faces;
3. [`ObstacleTracker`](../nav_core/nav_core/mapping/tracking.py) keeps stable IDs for the obstacle components;
4. [`boundary_edges`](../nav_core/nav_core/mapping/boundary.py) extracts the frontier edges, treating the unknown boundary as obstacle geometry too.

`r` is the robot's footprint radius. For the difference between physical faces, C-space faces and the frontier, see [18](18_obstacle_detection.md).

### Step 5: turn faces into reusable HJ primitives

[`place_faces`](../nav_core/nav_core/safety/scene.py) calls `PrimitiveV0.place` to put the same canonical `V₀` on every face:

```text
face end points + free-space normal
        ↓
primitive length, pose and rectangle
        ↓
translate / rotate the query coordinates
        ↓
query the same offline V₀
```

Inward placement is the default: the primitive rectangle's free-facing side coincides with the C-space face, and its thickness lies on the obstacle side.

The initial combined value of several primitives is:

```text
U(x) = min_i V_i(x)
```

With `corners=true` set explicitly, the system also runs the stationary local update in nearby corner windows and uses, inside a window:

```text
min(primitive union, corrected corner value)
```

This is a local online HJ solve, not a recomputation of the whole map's BRT. Details in [13](13_online_local_update.md).

### Step 6: HJ produces this period's proposal

[`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py) first checks whether the sub-steps of executing `u_nom` stay outside the HJ margin throughout.

- If so, the HJ proposal is the original `u_nom`;
- if not, `hj_control` is queried at every sub-step to get the HJ avoidance control.

A Burger control period is `0.2 s`, and the filter uses four `0.05 s` sub-steps. The output is therefore not a scalar but a set of zero-order-hold controls.

The HJ proposal is not the final decision. The primitive union leaks at corners, and the online correction has latency and numerical error, so the proposal still goes through the backup gate.

### Step 7: the backup gate checks the proposal

[`BackupFilter._gate`](../nav_core/nav_core/safety/backup_filter.py) checks two things:

1. whether the proposal's trajectory over this period keeps the geometric clearance throughout;
2. whether a new witness can be found from the state at the end of the proposal.

A witness is a committable safe continuation:

- Burger / Dubins 3D: a rollout that ends on a loiter circle lying entirely in the safe region;
- QBot / Dubins 4D: a rollout that brakes to a stop at `v = 0`.

There are only two outcomes:

```text
proposal passes → execute the proposal and commit the new witness
proposal fails  → reject it and keep executing the witness committed in the previous period
```

So the fail-closed boundary of `hj_backup` is the witness validation. A local HJ update can improve the HJ proposal but cannot replace this certificate on its own.

### Step 8: execute and record

The simulation integrates every sub-step exactly with the robot model and checks collision and the goal in the ground-truth `World`. The ROS node publishes `/cmd_vel` on a sub-period timer.

Each episode records at least:

- `status`: `reached`, `collision`, `timeout`, `init_failed`, ...;
- the trajectory and the executed controls;
- intervention counts;
- the final grid and obstacle events;
- corner solve counts / time (if enabled).

Evaluate the collision rate and the task completion rate together. A `timeout` or `init_failed` has no collision but is not a task success either.

## 7.3 How the four filters differ

| Filter | Who proposes the control | Who does the final safety check | Typical use |
| --- | --- | --- | --- |
| `backup` | nominal | witness gate | certificate baseline |
| `hj` | nominal or HJ avoidance | no backup gate | studying the primitive union and the local update |
| `hj_cbf` | the feasible control closest to the nominal among discrete candidates | no backup gate | studying smoother HJ interventions |
| `hj_backup` | nominal or HJ avoidance | witness gate | current default |

Zero collisions of `hj` or `hj_cbf` in a batch of experiments should not be stated as a formal safety guarantee. Both are still affected by sensing, the corner-repair deadline, discrete time and value approximation.

## 7.4 Main differences between Burger and QBot

| | Burger | QBot |
| --- | --- | --- |
| State | `(x, y, theta)` | `(x, y, theta, v)` |
| Control | `w` | `(a, w)` |
| Nominal output | turn rate | acceleration + turn rate |
| Backup terminal behaviour | loiter circle | brake to stop |
| Default corner correction for `hj` | on | off (the benefit is small for a robot that can brake) |
| Control period | `0.2 s` | `0.1 s` |

The rest of the data flow (scan, grid, faces, primitives, filter) is the same.

## 7.5 Recommended debugging order

When a trajectory does not look right, check in this order:

```text
1. do the profile and V₀ match the robot dynamics
2. is the scan integrated at the right timestamp / sensor pose
3. are the grid's UNKNOWN / FREE / OCCUPIED cells right
4. are MPPI's CostMap and u_nom reasonable
5. are the C-space faces / frontier reasonable
6. did the HJ proposal intervene
7. why did the backup accept or reject the proposal
8. is the episode a collision, a timeout or a certificate failure
```

Do not only check that "the robot did not collide". If the backup rejects every command for a long time, or the nominal controller cannot finish the task, the system still has not met the navigation objective.

## 7.6 Where to read next

- Mapping and obstacle geometry: [03](03_mapping.md), [18](18_obstacle_detection.md)
- MPPI implementation: [04](04_nominal.md)
- Filters and witnesses: [05](05_safety_filter.md)
- Online corner correction: [13](13_online_local_update.md)
- Sensing / delay conditions: [16](16_safety_conditions.md)
- Reviewing the code function by function: [17](17_code_review_guide.md)
