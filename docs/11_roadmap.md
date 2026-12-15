# 11 Roadmap: current status and next steps

Updated: 2026-12-15.

This document only tracks current decisions and unfinished work. Historical discussions from the implementation are kept in [09](09_fast_brt_integration.md), [10](10_primitive_alpha_accuracy.md), [12](12_local_update_brt.md) and [13](13_online_local_update.md).

See [19](19_simulation_runs.md) for the latest checks. All 77 navigation and 19 ROS-free node and conversion tests passed. Single runs are verified. The unified benchmark and live Gazebo tests remain open.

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

| Item | Current default | Reason |
| --- | --- | --- |
| Nominal controller | `mppi` | completes the task better than pursuit; pursuit is kept as a stress-test baseline |
| Safety filter | `hj_backup` | HJ provides the avoidance proposal, the backup witness the fail-closed boundary |
| Unknown policy | `occupied` | unobserved space enters the safety model; refuses to start if the range is too short |
| Primitive source | `faces` | matches the detected obstacle geometry directly; frontier added with unknown occupied |
| Placement | `inward` | the primitive's free-facing side coincides with the C-space face |
| Offline `V₀` | linear, `accuracy="low"`, α=20, BRT | same scheme order as the stationary local update |
| Burger corner correction | on by default for `hj` / `hj_cbf`; off for `hj_backup` | the pure HJ modes depend on the repair; with a backup, the repair showed no task-completion benefit |
| QBot corner correction | off by default | for a robot that can brake, the primitive union is already close to the joint BRT; if it is turned on, use `corner_grouping="cost"`, which brings the solve time per period down to 0.06–0.08 s ([16 §16.9](16_safety_conditions.md)) |

The certificate of the default `hj_backup` comes from the backup continuation, not from the local update. A local repair can improve the HJ proposal but cannot automatically be stated as a full safety proof.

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
- optional: cost-based merging of corner windows (`corner_grouping="cost"`), convex / concave corners (`corner_convex`), queueing by time to reach (`corner_queue="priority"`), modelled solve time for `delayed` (`corner_delay="model"`, results independent of machine load); see [16 §16.9](16_safety_conditions.md).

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

This shows that for a Dubins 3D system that cannot stop, the local repair does fix the corner failures of the primitive union while keeping the ability to pass narrower spaces. Detailed configuration and limits in [16 §16.8](16_safety_conditions.md).

But this is still an empirical result, not a full formal guarantee: `hj_cbf` uses discrete candidates, a sampled-time condition and an approximate value.

### Results under the same backup certificate

When `backup` / `hj_backup` use the same witness certificate, the local update reduces some backup rejections of the HJ proposal, but does not consistently improve the arrival rate, narrow-passage ability or trajectory efficiency, and it adds online query cost.

So the default `hj_backup` does not enable the corner update automatically. If the research claim is the independent contribution of the local update, it must be a controlled comparison against a no-update baseline under the same certificate.

### QBot / Dubins 4D

The QBot can brake to a stop, so the union of single-face BRTs is already close to the joint BRT, and the local repair brings little; 4D windows are also larger, with higher solve latency. The QBot is currently better suited to validating reusable full-state primitives and backup navigation than to being the main evidence for the local update. With cost-based window merging, the QBot's corner-repair waiting drops 8–10× and the solve time per period falls below the 0.1 s control period ([16 §16.9](16_safety_conditions.md)), so latency is no longer the main obstacle.

## 11.5 Work in progress

### P0: a unified default benchmark

- [ ] run the canonical Burger and QBot cases with `MPPI + hj_backup`;
- [ ] report collisions, completion, timeouts, `init_failed` and latency together;
- [ ] pin seeds, V₀ release, robot profiles and commit;
- [ ] save the summary together with the per-episode CSV.

### P1: ROS / Gazebo validation

- [ ] complete the test matrix of [14](14_ros2_desktop_test.md) on Humble + Gazebo Classic;
- [ ] check the `/scan` timestamps, sensor offset, `/odom` frame and `/cmd_vel` timing;
- [ ] measure whether the `thread` corner worker affects the 200 ms control deadline;
- [ ] save CSV, bag, terminal log and RViz screenshot.

### P2: paper evidence for the local update

- [ ] add maps, corner angles, sensing ranges and seeds for `hj_cbf + MPPI`;
- [ ] paired statistics of collision reduction together with task completion;
- [ ] record the repair-ready deadline: `R >= d_leak + v(T_wait + T_solve)`;
- [ ] classify collision causes: corner leakage, late detection, stale repair, single-face error or controller failure.

### P3: combining certificate and performance

- [ ] study `hj_cbf + backup`, and whether the backup reintroduces narrow-passage conservatism;
- [ ] reduce the corner-window query overhead by only querying windows that cover the current states;
- [ ] decide whether the local update is worth enabling by default in certified modes.

## 11.6 Platform work not yet done

- [x] QBot ROS / Gazebo adapter: read `v` from odometry and convert `(a, w)` into platform commands; Gazebo Classic model ([15.9](15_qbot_dubins4d.md#159-ros-node-and-gazebo-2026-12-01));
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
