# Robot-Simulation-Platforms documentation

This repo studies safe navigation in unknown environments. The robot does not know where the obstacles are in advance; at run time it repeats four steps:

1. update an `OccupancyGrid` from LiDAR;
2. extract obstacle faces, corners and frontier from the map;
3. let a nominal controller propose a control that makes progress on the task;
4. let a safety filter check or modify that control.

The current default combination is **`MPPI + hj_backup`**. `MPPI` drives to the goal, the HJ primitives provide avoidance information, and the backup certificate fails closed when the HJ judgement is not enough. Note that not every filter mode gives the same strength of guarantee; see [05](05_safety_filter.md) and [16](16_safety_conditions.md) for the boundaries.

## Reading order

| Document | Contents |
| --- | --- |
| [01 Architecture](01_overview.md) | split between the two repos, data flow, three design threads, directory layout |
| [02 Robot profile](02_robot_profile.md) | `robots/*.yaml`, unit conversion, motion capability checks |
| [03 Mapping](03_mapping.md) | occupancy grid, free region, obstacle layer, obstacle tracking |
| [04 Nominal controller](04_nominal.md) | pursuit, MPPI, cost-to-go |
| [05 Safety filter](05_safety_filter.md) | four filter modes, witness, **2D primitive**, `Scene` |
| [06 Simulation and ROS 2](06_simulation_and_ros.md) | `nav_core.sim`, SDF worlds, the `fastbrt_nav` node |
| [07 MPPI walkthrough](07_mppi_walkthrough.md) | **one full period, from loading the map to the controller to the 2D primitives** |
| [08 Results](08_results.md) | numbers and conclusions of the batch experiments |
| [09 Integrating fast-brt (discussion draft)](09_fast_brt_integration.md) | state of SFU-MARS/fast-brt, gap list, reuse plan, open questions |
| [10 Primitive placement, α and accuracy](10_primitive_alpha_accuracy.md) | inward placement, offline `V₀` accuracy check (mars-14), choice of α, closed-loop comparison |
| [11 Roadmap](11_roadmap.md) | **progress overview**: decisions made, done, in progress, to do, open questions |
| [12 BRT version of the local update](12_local_update_brt.md) | why a BRS cannot be used for avoidance, why it cannot be turned into a BRT afterwards, what changed in HJ_local_update, validation |
| [13 Online leaking-corner repair](13_online_local_update.md) | stationary local update (only the converged V₀, no time history): why the plan changed, convergence evidence, interpolation risk, progress |
| [14 ROS 2 desktop test guide](14_ros2_desktop_test.md) | for labmates: first run of `fastbrt_nav` on a desktop with Gazebo, steps, test items and expectations, what to send back |
| [15 QBot (Dubins 4D)](15_qbot_dubins4d.md) | a robot that can brake: units, speed limits (dynamics saturation), 4D offline V₀, stop-as-backup, new maps, results |
| [16 Safety conditions](16_safety_conditions.md) | **discussion draft**: the two conditions LiDAR range, maximum speed and compute latency must satisfy, four knobs; what the 4D corner repair does and its latency |
| [17 Code review guide](17_code_review_guide.md) | commands and the files / functions they go through, in run order (offline primitives → online navigation) |
| [18 Obstacle detection and side-length estimation](18_obstacle_detection.md) | from scans to faces and lengths, frontier edges, curved surfaces, accuracy and error sources, demo scripts |
| [19 Simulation commands, baselines and QBot diagnostics](19_simulation_runs.md) | single runs, paired batches, controller and filter choices, timeout diagnosis |

Read by purpose:

- **to get it running**: [01](01_overview.md), [07](07_mppi_walkthrough.md) and [14](14_ros2_desktop_test.md);
- **to review the implementation**: [17](17_code_review_guide.md), then follow the links into the code;
- **to understand the safety claims**: [05](05_safety_filter.md), [13](13_online_local_update.md) and [16](16_safety_conditions.md);
- **to see the current progress**: [11](11_roadmap.md).

## Glossary

| Term | Meaning |
| --- | --- |
| **nominal controller** | a controller that only drives to the goal and does not guarantee safety (pursuit or MPPI) |
| **safety filter** | modifies or rejects the nominal command; whether it carries a full certificate depends on the mode |
| **witness** | a verified "way out": a rollout plus a loiter circle at its end, collision-free all the way |
| **loiter circle** | the only way a constant-speed robot can "wait in place": full turn on the smallest circle |
| **stop (the 4D backup)** | how a robot that can brake (QBot) "waits in place": brake to v = 0 and stay; see [15](15_qbot_dubins4d.md) |
| **primitive** | the facing-side primitive of FaST-BRT, one per obstacle face; see [05](05_safety_filter.md) |
| **region** | the free region the robot may use (outer ring + inner rings of free-standing obstacles) |
| **face** | an enclosing straight line along one side of an obstacle; its length is the estimated length of that side |
| **BRT** | Backward Reachable Tube: the states that are bound to collide **at some time** in [0, T]; used for avoidance |
| **BRS** | Backward Reachable Set: the states that are bound to be in the obstacle **exactly at time T**; cannot be used for avoidance, see [12](12_local_update_brt.md) |

## Code entry points

```bash
cd nav_core

# default: MPPI + HJ-backup
PYTHONPATH=. python scripts/run_sim.py

# nominal-only baseline
PYTHONPATH=. python scripts/run_sim.py --nominal mppi --filter none

# backup-only baseline
PYTHONPATH=. python scripts/run_sim.py --nominal mppi --filter backup --events

# tests
PYTHONPATH=. python -m pytest -q tests
```
