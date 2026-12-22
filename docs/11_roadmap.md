# 11 Roadmap: current status and next steps

The [full MPPI comparison](27_filter_benchmark.md) covers M0–M7 and B_hj on the same 240 cases, totaling 2,160 runs. It explains global CFL, FIFO scheduling and 12,773 local solves, with outcomes by map.

The [held-out M4/M5 benchmark](26_heldout_benchmark.md) covers 120 pairs per robot across three map families. All 480 runs are included. Next, check real worker timing in Gazebo.

See [25 Solver and safety-filter decision](25_solver_decision.md). Use global CFL, active_set, FIFO and strict HJ-CBF. Log warnings without intervening.

See [repair timing and P2 results](23_repair_and_cbf.md). Paired runs on 30 development cases per robot support keeping strict HJ-CBF. Use `--relax-rate` for experiments only.

Navigation uses `active_set` when repair is enabled. Frozen benchmark v1 keeps `value`. Use `--corner-warm active_set` or `--corner-warm cold` for development comparisons. See [P0.1 results and commands](22_warm_start.md).

[Warm-start audit and research priorities](22_warm_start.md) cover QBot 001, 017 and 021. Keep [Option A](20_benchmark.md) as the baseline. The [Burger 028 replay and archived soft-cost experiment](21_collision_and_guidance.md) document earlier results. DualGuard is the planned sampling comparison.

Updated: 2026-12-15.

This document only tracks current decisions and unfinished work. Historical discussions from the implementation are kept in [09](09_fast_brt_integration.md), [10](10_primitive_alpha_accuracy.md), [12](12_local_update_brt.md) and [13](13_online_local_update.md).

## 11.1 Project goal

The goal is not a single controller but to validate a complete unknown-environment navigation pipeline:

```text
offline reusable full-state BRT primitive
        ↓
online 2D obstacle geometry
        ↓
primitive placement and HJ query
        ↓
local corner repair when needed
        ↓
nominal navigation + safety filter
```

The paper's main question, tentatively:

> Can reusable HJ reachability primitives provide useful safety information in unknown environments, and can an online local update repair corner leakage under realistic sensing and computation delays?

Evaluations must report together:

- safety: collisions, minimum clearance, certificate failures;
- task performance: reached, timeout, `init_failed`, travel time and path efficiency;
- online feasibility: decision latency, corner solve latency, stale-window rate.

## 11.2 Current default configuration

| Item                     | Current default                                             | Reason                                                                                                                                                                                                                                  |
| ------------------------ | ----------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Nominal controller       | `mppi`                                                    | completes the task better than pursuit; pursuit is kept as a stress-test baseline                                                                                                                                                       |
| Safety filter            | `hj_backup`                                               | HJ provides the avoidance proposal, the backup witness the fail-closed boundary                                                                                                                                                         |
| Unknown policy           | `occupied`                                                | unobserved space enters the safety model; refuses to start if the range is too short                                                                                                                                                    |
| Primitive source         | `faces`                                                   | matches the detected obstacle geometry directly; frontier added with unknown occupied                                                                                                                                                   |
| Placement                | `inward`                                                  | the primitive's free-facing side coincides with the C-space face                                                                                                                                                                        |
| Offline`V₀`           | linear,`accuracy="low"`, α=20, BRT                       | same scheme order as the stationary local update                                                                                                                                                                                        |
| Burger corner correction | on by default for`hj` / `hj_cbf`; off for `hj_backup` | the pure HJ modes depend on the repair; with a backup, the repair showed no task-completion benefit                                                                                                                                     |
| QBot corner correction   | off by default                                              | for a robot that can brake, the primitive union is already close to the joint BRT; if it is turned on, use`corner_grouping="cost"`, which brings the solve time per period down to 0.06–0.08 s ([16 §16.9](16_safety_conditions.md)) |

The certificate of the default `hj_backup` comes from the backup continuation, not from the local update. A local update can improve the HJ proposal but cannot automatically be stated as a full safety proof.

## 11.3 Implementation done

### Navigation core

- known-pose LiDAR mapping: counting model, graze protection, REP-117 invalid-range handling;
- `free_region`, frontier and C-space obstacle faces; closed outlines start at a real corner, so a side is no longer split into two faces ([18](18_obstacle_detection.md));
- stable obstacle IDs, geometry events and ROS visualization;
- pursuit, MPPI, 3D / 4D robot dynamics;
- ROS-free single runs and batch experiments;
- four filter modes `backup`, `hj`, `hj_backup`, `hj_cbf`.

### Reusable HJ primitives

- Dubins 3D and Dubins 4D offline `V₀` export;
- release manifest, download and sha256 validation;
- arbitrary face length, pose transport, inward placement;
- short-face extension, long-face thickness cap;
- pure-numpy point queries for value, margin, gradient sign and optimal control.

### Online local update

- BRT-compatible local-update rule;
- stationary corner update that depends only on the last slice of the converged `V₀`;
- 3D / 4D windows;
- `sync`, `delayed`, `thread` execution modes;
- window reuse, warm start, priority queue, frontier exclusion;
- optional numba backend;
- crossing face pairs are also recognized as corners;
- optional: cost-based merging of corner windows (`corner_grouping="cost"`), convex / concave corners (`corner_convex`), queueing by nearest corner distance (`corner_queue="priority"`), modelled solve time for `delayed` (`corner_delay="model"`, results independent of machine load); see [16 §16.9](16_safety_conditions.md).

### Robots and deployment

- TurtleBot3 Burger / Dubins 3D end to end;
- QBot / Dubins 4D profile, offline `V₀`, MPPI, stop witness and batch simulation;
- ROS 2 node, timestamp-aligned scan integration, sensor timeout and marker output;
- a ROS-free stub test covering the node's main control flow.

## 11.4 How to read the current evidence

### Strong evidence for primitives + local update

In the Burger paired experiments, `hj_cbf + MPPI`:

- without the local update: 18 collisions;
- with the local update: 0 collisions;
- task completion 81 / 97, vs 55 / 97 for the backup baseline.

This shows that for a Dubins 3D system that cannot stop, the local update does fix the corner failures of the primitive union while keeping the ability to pass narrower spaces. Detailed configuration and limits in [16 §16.8](16_safety_conditions.md).

But this is still an empirical result, not a full formal guarantee: `hj_cbf` uses discrete candidates, a sampled-time condition and an approximate value.

### Results under the same backup certificate

When `backup` / `hj_backup` use the same witness certificate, the local update reduces some backup rejections of the HJ proposal, but does not consistently improve the arrival rate, narrow-passage ability or trajectory efficiency, and it adds online query cost.

So the default `hj_backup` does not enable the corner update automatically. If the research claim is the independent contribution of the local update, it must be a controlled comparison against a no-update baseline under the same certificate.

### QBot / Dubins 4D

The QBot can brake to a stop, so the union of single-face BRTs is already close to the joint BRT, and the local update brings little; 4D windows are also larger, with higher solve latency. The QBot is currently better suited to validating reusable full-state primitives and backup navigation than to being the main evidence for the local update. With cost-based window merging, the QBot's corner-repair waiting drops 8–10× and the solve time per period falls below the 0.1 s control period ([16 §16.9](16_safety_conditions.md)), so latency is no longer the main obstacle.

## 11.5 Work in progress

Follow the [research sequence](22_warm_start.md) for development. P0 audits warm starts, P1 isolates numerical error, P2 tests Relaxed CBF, P3 evaluates deadline-aware scheduling and P4 compares DualGuard separately. The remaining tasks are grouped by project area.

### Unified benchmark v1

- [x] Freeze 30 development and 120 held-out cases per robot with full initial states, goals, reference controls and seeds.
- [x] Run the M0–M7 pilot and add CBF infeasibility, conflict diagnostics and paired analysis. See [20](20_benchmark.md).
- [ ] Review failures on the full development set, evaluate range, unknown policy and parameters, then select C methods.
- [x] Run M4/M5 with fixed inputs and a source snapshot, retaining every failure. See [26](26_heldout_benchmark.md).
- [x] Complete the nine-arm MPPI study, verify the original M4/M5 commands and states, and record per-window timing.

### ROS / Gazebo validation

- [ ] complete the test matrix of [14](14_ros2_desktop_test.md) on Humble + Gazebo Classic;
- [ ] check the `/scan` timestamps, sensor offset, `/odom` frame and `/cmd_vel` timing;
- [ ] measure whether the `thread` corner worker affects the 200 ms control deadline;
- [ ] save CSV, bag, terminal log and RViz screenshot.

### paper evidence for the local update

- [ ] add maps, corner angles, sensing ranges and seeds for `hj_cbf + MPPI`;
- [ ] paired statistics of collision reduction together with task completion;
- [ ] record the repair-ready deadline: `R >= d_leak + v(T_wait + T_solve)`;
- [ ] classify collision causes: corner leakage, late detection, stale repair, single-face error or controller failure.

### combining certificate and performance

- [ ] study `hj_cbf + backup`, and whether the backup reintroduces narrow-passage conservatism;
- [ ] reduce the corner-window query overhead by only querying windows that cover the current states;
- [ ] decide whether the local update is worth enabling by default in certified modes.

## 11.6 Platform work not yet done

- [X] QBot ROS / Gazebo adapter: read `v` from odometry and convert `(a, w)` into platform commands; Gazebo Classic model ([15.9](15_qbot_dubins4d.md#159-ros-node-and-gazebo-2026-12-01));
- [ ] run the QBot in Gazebo on the desktop ([14.8](14_ros2_desktop_test.md#148-qbot-dubins-4d-in-gazebo-classic)); real QBot: LiDAR 90° mounting yaw, Quanser driver topics, Jetson timing;
- [ ] measure 4D query and corner solve latency on the Jetson Orin Nano;
- [ ] Crazyflie / 6D dynamics, sensor model and simulator integration;
- [ ] height-band projection from 3D point clouds to 2D obstacle geometry;
- [ ] automatic start-up check that the sensing range can support the selected certificate.

## 11.7 Claim boundary

What can safely be said now:

- the offline canonical full-state BRT can be reused for online detected 2D obstacle geometry;
- the stationary local update can substantially repair Dubins 3D corner leakage;
- `backup` / `hj_backup` provide a fail-closed continuation mechanism;
- online feasibility depends on sensing range, vehicle speed, queueing and local-solve latency.

What should not be said directly:

- that the local update alone is a full safety certificate of the whole unknown-environment system;
- that 0 collisions in a batch of simulations equals a formal proof;
- that lowering collisions without reporting completion proves better navigation;
- that the 4D local update on the QBot already meets real-time deployment.
