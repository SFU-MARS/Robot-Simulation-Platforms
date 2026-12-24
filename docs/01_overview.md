# 01 Architecture

**Unknown-policy update (2026-12-23): `unknown=free` is now the default.** The Python safety-filter API, `run_sim.py`, ROS2 node/launch and new detection-A1 runner use free. Occupancy maps retain UNKNOWN labels; only detected obstacle faces enter default primitive/BRT construction. A frontier is an observation boundary, not automatically a physical obstacle. MPPI already treats unknown as traversable. Free does not certify unseen space as safe; A2 must assess sensing range, occlusion and dynamics together. `--unknown occupied` remains available explicitly. Frozen `benchmarks/study.yaml` and existing scenario manifests retain their explicit occupied policy for historical reproducibility; the new A1 runner overrides policy on the same cases and writes a separate directory.


This document answers three questions: what the system does in each control period, how `fast-brt` and this repo split the work, and how far the safety claim of each filter mode goes.

## 1.1 The problem

The task is to drive the robot from a start to a goal in a **map it does not know in advance**:

- it has only a 2D LiDAR; whatever it cannot see is unknown;
- the Burger baseline is a **constant-speed Dubins car** (constant speed, it can only steer and cannot stop); the QBot uses a Dubins 4D model with speed, so it can accelerate, brake and reverse;
- safety and task completion are both recorded: "no collision" without reaching the goal is not a full success;
- for obstacles already observed, faces, lengths and corners are estimated online as the geometric input of the HJ primitives and the local update.

The last point prepares the input for the labmate's leaking-corner work: corners are exactly where the union of primitives leaks.

**Terminology (2026-12-20).** A **primitive** is the offline-computed, reusable canonical HJ value function `V₀`. Its numerical representation is a full-state value table with grid, units and dynamics metadata, for fixed dynamics, control bounds, encoding, α and look-back horizon. A **primitive instance** `V_i` is obtained by applying that primitive to a detected face through coordinate transformation and length adaptation. The associated rectangle is **obstacle geometry**, not the primitive itself. “2D” refers to the spatial obstacle geometry used to construct and instantiate the primitive; `V₀` still includes heading and, for QBot, speed. Historical “primitive counts” count instances / faces, not offline tables. The subscript `0` denotes the canonical encoding, not the unsolved PDE initial condition `ℓ₀`.

## 1.2 Split between the two repos

| | [`fast-brt`](../fast-brt/) submodule | this repo |
| --- | --- | --- |
| Owns | offline `V₀`, primitive query / placement, corner local update | robot profiles, mapping, nominal controllers, safety filters, simulation, ROS 2 / Gazebo adapter |
| Online dependencies | the query and corner modules mainly use numpy; the 4D corner update can use numba (optional) | `nav_core` does not depend on ROS; the ROS adapter depends on `nav_core` |

**Dependencies point one way**: this repo imports `fast-brt`, and `fast-brt` does not import navigation or ROS code. The canonical primitive `V₀` is solved offline; online, coordinate transforms, length-dependent value shifts and interpolation produce its instances `V_i`, with the query-domain rules described in [10](10_primitive_alpha_accuracy.md). With corner correction enabled, a stationary local HJ update also runs online in small windows; it never re-solves the BRT of the whole map.

## 1.3 Data flow in one control period

The main loop is `run_episode` in [`nav_core/sim/loop.py`](../nav_core/nav_core/sim/loop.py); the ROS version is `on_control` in [`nav_node.py`](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py). Both run the same steps in the same order:

```
          ┌─ lidar scan (simulated raycast / real /scan)
          ▼
   ① OccupancyGrid.integrate_scan      accumulated map: hit / pass counts
          │
          ├──► ② free_region            region the robot may use (shrunk by the footprint) ─┐
          │                                                                                   │
          ├──► ③ extract_obstacles      obstacles → faces (lengths), corners                 │
          │         │                                                                         │
          │         └──► ④ ObstacleTracker  stable IDs + change events                       │
          │                                                                                   │
          └──► ⑤ nominal.control        MPPI / pursuit → w_nom                               │
                        │                                                                     │
                        ▼                                                                     ▼
                  ⑥ safety filter ◄──────────── primitives (from faces) + region
                        │   pass, modify, or switch to the committed witness
                        ▼
                  ⑦ /cmd_vel (turn rates of 4 sub-steps)
```

## 1.4 Three design threads

### (A) Safety and perception are two layers

First keep the two geometric layers apart:

| Layer | Output | Responsible for |
| --- | --- | --- |
| **region layer** | outer ring + an inner ring for each free-standing obstacle | **safety**: covers every detected cell, the frontier, and the witness margin |
| **obstacle layer** | per obstacle: faces (lengths), corners, stable ID | **primitives**: HJ candidate controls, and the corner list for leaking-corner repair |

For `backup` / `hj_backup`, the final certificate comes from the geometric check of the witness; the HJ face values mainly shape the candidate controls and efficiency. A local HJ update is therefore not a full certificate by itself. Pure `hj` / `hj_cbf` have no backup; they depend more directly on the primitives, the corner correction, discrete-time conditions and numerical error, and do not inherit the same guarantee.

Why not only the region: it has no obstacle identity, no side lengths and no corner list, and its edges are cut at arbitrary places, so it does not match the "detected obstacle → primitive → BRT" story of the paper.

Why not only the obstacle layer: coverage, occlusion and unknown space would all have to be redesigned and re-proved.

### (B) For a Burger that cannot stop, safety means always having a way out

The robot drives at constant speed and cannot stop. So the rule of the safety filter is not "do not collide" but:

> Accept a command if and only if, after executing it, **a verified way out still exists** that keeps the robot safe forever.

The simplest "safe forever" is **circling on the smallest circle** (loiter circle). So every step checks: after these 0.2 s, can the robot still reach a known free area big enough to circle in?

This rule has a structural limit: circling needs about 0.49 m of free width (circle diameter 0.2 m + body 2 × 0.124 m + margin), so **the robot never enters a passage narrower than that**, even if it would physically fit. The Dubins 4D QBot, which can brake, does not have this limit.

### (C) Two unknown-space modes, kept for comparison

| Mode | Unknown space | Safety |
| --- | --- | --- |
| `unknown="occupied"` (explicit option) | treated as obstacle; frontier edges also get primitives | fails closed on unseen space, but needs a LiDAR range large enough to hold the backup |
| `unknown="free"` (default) | treated as drivable; only detected obstacles count | optimistic known-map model; no guarantee for unseen obstacles |

Results in [08](08_results.md): with a 0.3 m range, `free` collides, while `occupied` cannot even start (which is also safe).

## 1.5 Directory layout

```
Robot-Simulation-Platforms/
  robots/                       # one profile per robot
    burger.yaml                 #   TurtleBot3 Burger, dubins3d, ready
    qbot.yaml                   #   Quanser QBot Platform, dubins4d (see 15)
    crazyflie.yaml              #   Crazyflie, 6D, placeholder
  nav_core/                     # ROS-free navigation core (pip-installable)
    nav_core/
      robots/                   #   profile loading, physical ↔ model units
      mapping/                  #   occupancy grid, region, obstacle layer, tracking
      nominal/                  #   pursuit, MPPI
      safety/                   #   filter implementations and the fast-brt adapter
      sim/                      #   SDF worlds, synthetic LiDAR, unicycle plant, closed loop
    scripts/run_sim.py          # command-line entry, plots
    tests/                      # nav_core unit / integration tests
  ros2/fastbrt_nav/             # ROS 2 node (thin)
  turtlebot3/
    turtlebot3_controls/        #   worlds, launch files, bridge parameters, legacy scripts
    turtlebot3_simulations/     #   submodule (ROBOTIS), unchanged
  mujoco/, unitree_mujoco/      # submodules (Unitree, MuJoCo)
  docs/                         # this documentation
```

Two things worth noting:

- **`nav_core` deliberately does not import `rclpy`.** The three robots will eventually run on different simulators (Gazebo, Crazyflie's own sim); the core logic is written once, and the full test suite runs on a laptop without ROS.
- **`nav_core/nav_core` is two directories with the same name**, the standard Python package layout: the outer one is the project (with `pyproject.toml` and `tests/`), the inner one is the package that gets imported. `turtlebot3_controls` follows the same pattern.

## 1.6 Supported robots

| Robot | Dynamics | Simulator | Status |
| --- | --- | --- | --- |
| TurtleBot3 Burger | Dubins 3D `(x, y, θ)`, constant speed | Gazebo | profile ready, full pipeline runs |
| Quanser QBot | Dubins 4D `(x, y, θ, v)` | ROS-free + Gazebo Classic | offline V₀, four filters, 4D corner correction and ROS adapter implemented, Gazebo validation pending ([15](15_qbot_dubins4d.md)) |
| Crazyflie | 6D | to be decided | placeholder, waiting for dynamics |

The dynamics are provided by the labmate on the FaST-BRT side; this repo only wires the profile parameters into them.

The Burger is the platform with the strongest local-update evidence so far; the QBot checks that the method extends to Dubins 4D and to systems that can stop; the Crazyflie is a later platform.

## 1.7 Current status

Available now:

- ROS-free closed-loop simulation that reads Gazebo SDF worlds directly;
- accumulated mapping + obstacle layer (faces, lengths, corners) + stable IDs and detection events;
- two nominal controllers, pursuit and map-aware MPPI;
- four filter modes `backup`, `hj`, `hj_backup`, `hj_cbf`; two unknown-space modes; two primitive sources;
- the ROS 2 node `fastbrt_nav` (**not yet run in Gazebo**).

To do (the README TODO has the full list):

- validate the ROS / Gazebo interface and timing on the simulation desktop;
- keep checking the independent contribution of the local update to safety, task completion and deadlines;
- dynamics and profile of the Crazyflie (6D); Gazebo validation and hardware timing of the QBot (4D).
