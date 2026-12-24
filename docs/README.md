# Robot-Simulation-Platforms documentation

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1 (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](49_theory_first_a1.md); [gallery](experiment_a1_gallery.md).
<!-- DETECTION_FREE_STATUS_END -->

**Unknown-policy update (2026-12-23): `unknown=free` is now the default.** The Python safety-filter API, `run_sim.py`, ROS2 node/launch and new detection-A1 runner use free. Occupancy maps retain UNKNOWN labels; only detected obstacle faces enter default primitive/BRT construction. A frontier is an observation boundary, not automatically a physical obstacle. MPPI already treats unknown as traversable. Free does not certify unseen space as safe; A2 must assess sensing range, occlusion and dynamics together. `--unknown occupied` remains available explicitly. Frozen `benchmarks/study.yaml` and existing scenario manifests retain their explicit occupied policy for historical reproducibility; the new A1 runner overrides policy on the same cases and writes a separate directory.


<!-- DETECTION_STATUS_START -->
**Historical occupied baseline stopped (2026-12-23): 26/32 complete, 16 pass, 10 fail strict acceptance, 6 unfinished.** Completed artifacts are preserved. Current work uses unknown=free solver-only validation and separate finite-horizon physical diagnostics; see [49 §9.12](49_theory_first_a1.md).
<!-- DETECTION_STATUS_END -->

**A1 stage closure (2026-12-23, §9.9):** all 32 frozen cases pass actual cached V₀ → reference-free upward certificate → complete descending update. Burger / forward-only QBot maximum full-interior errors are 5.76e-11 / 3.59e-10; final sign misses/extras are zero. All original initializer hashes match. Includes 32 case figures and a concrete distinction between a lower-order defect and a leaking-corner sign miss. This closes the fixed represented-geometry/common-operator stage, not online-window or detection validation. [49](49_theory_first_a1.md).

**Reference-free initializer bounds (2026-12-23, §9.8):** hybrid controls isolate the oblique cached face, rather than the min operation, as the source of the large ordering deficit. Two constructions now pass: an anytime cold envelope and a warm upward projection starting from the actual V₀ union. Both 37° warm cases pass an outward-rounded supersolution certificate and then recover the matched J_h within 2.13e-11. The positive-speed/fixed-boundary comparison proof is explicit. QBot certification still takes 102 s with full sweeps; prioritize sparse acceleration, not an unproved epsilon. Navigation defaults are unchanged. [49](49_theory_first_a1.md).

**Grid compatibility controls (2026-12-23, §9.5):** 24 controlled configurations, domain/joint-translation controls and independent reference brackets are complete. Matched grids pass; exact nested-node restriction can violate ordering even without rotation or interpolation. Common-grid/operator/boundary single-face minima remain valid controls. Sufficient conditions and counterexamples are documented; no new mars-14 export is requested. [49](49_theory_first_a1.md).

**Production correction and independent refinement (2026-12-23, §9.4):** constrained speed is integrated as an opt-in and all 32 frozen A1 cases are complete. Terminal-start reaches full-F residual tolerance in 16/16 forward-only QBot cases; actual V₀ initializer compatibility remains unresolved. Separate XY/theta refinement, figures and commands are included. No mars-14 recomputation is requested yet. [49](49_theory_first_a1.md).

**Primitive validation (2026-12-23):** [49 §9.3](49_theory_first_a1.md) completes local length shifts, rotation refinement, native ODP-export replay and speed-boundary controls. Length shifts agree to float64 roundoff; legacy export replay differs by at most 2.87e-6. General-angle reuse still breaks ordering, and QBot speed sign-ghost separately breaks shifts. Next isolate production speed-boundary correction and rotation-compatible initialization.

**Actual V₀ reuse (2026-12-23):** [49 §9.2](49_theory_first_a1.md#92-actual-exported-v₀-reuse-initializer-only-ablation) completes the same 32 cases with only initialization changed and full-domain updates. Final miss counts are zero, but Burger / forward-only QBot retain 9,705 / 26,542 extra state samples and nonzero full fixed-point residuals; strict `U<J_h` counterexamples are documented. Resolve initializer compatibility before detection/windows; four new case figures are included.

[中文文档](../docs_zh/README.md) and the [Chinese project progress report](../docs_zh/project_progress_report.md) are tracked alongside these English docs. Update both languages together when settings, results or commands change.

**T0/T1/T2 reference validation:** [49](49_theory_first_a1.md) now contains explicit operator/active-set proofs and all 32 static A1 cases with tolerance refinement, plus seven tighter checks. This supports the specified complete-grid discrete theory; the production speed ghost, exported V₀ and finite windows are not certified by these results.

[47: Deployment correctness](47_deployment_correctness.md) records five verified concerns, the terminal-cap initialization fix, four paired snapshot regressions, the remaining A15 closure and the next validation steps. Earlier A1/A2 figures retain their pre-fix provenance.

[48: Stopping and reactivation](48_stopping_reactivation.md) fixes queue-empty convergence, validates residual closure on four snapshots and A15, compares full Jacobi, and records timing and remaining numerical limitations.

See [46: candidate corners and local windows](46_candidate_windows.md) for the complete implementation: pairing, grouping, three radii, seeds, frozen boundaries, stopping, queries and residual-miss evidence.

**Terminology:** primitive = offline canonical HJ value function `V₀`; `V_i` is a placed primitive instance; the rectangle is its obstacle geometry. “2D” describes the spatial geometry, while `V₀` is defined on the full state space. See [the primitive definitions and placement formula](10_primitive_alpha_accuracy.md).

[Experiment A timing and Burger audit](43_experiment_a_timing.md) explains sync, delayed and thread modes, compares solver work and examines sustained steering at the last full-turn opportunity.

[Experiment A](42_experiment_a.md) compares fixed-geometry HJ fields and 288 paired navigation runs with pursuit, local MPPI and geodesic MPPI.

[Experiment A1 atlas](experiment_a1_gallery.md) contains 32 four-panel figures: physical scene, true/detected C-space geometry, and detected-geometry primitive-union/local-update BRTs overlaid with the same physical-obstacle numerical reference.

[A1 reference and four-case audit](45_a1_reference_audit.md): count definitions, online pipeline, and geometry/residual/window/resolution controls.

[Forward-only corner audit](41_forward_leaks.md) checks the 12 M4 collisions against physical and fitted geometry, then compares delayed and synchronous M5.

[Forward-only QBot benchmark](40_forward_benchmark.md) tests local update on a positive-speed plant, with matched MPPI feedback and a reversible control on the same 120 pairs.

[Burger fitting and MPPI feedback](39_burger_feedback.md) separates short-face support, local update and three MPPI warm starts on the same 120 seed-43 pairs.

[Forward-only QBot](38_qbot_forward_v0.md) covers the positive speed floor and the commands to compute a new primitive on mars-14, transfer it and verify it locally.

[Seed 43 replication](37_replication.md) covers common settings on both robots, 100/200 s time limits, Burger collision replays and a forward-only 4D pilot.

[Simulation settings and coverage](36_defaults_coverage.md) compares QBot warm starts, identifies the Burger collision cohorts and documents the separate seed-43 manifests.

[QBot fitting and executed-action feedback](35_qbot_feedback.md) compares three obstacle fits and five MPPI warm starts, including a full paired test for last-action feedback and an update on both spatial boundaries.

[QBot controller diagnosis](34_qbot_controller.md) separates two query boundaries from obstacle fitting and MPPI stalls. Includes 120 paired scenarios, case 058, and three Burger controller probes.

[Matched repair regressions and swept checks](33_repair_regressions.md) explains padding, spatial switches, early warnings and interventions across 480 Burger traces.

[Primitive boundary and CBF feasibility](32_primitive_feasibility.md) compares both spatial extensions, reserve settings and publication timing on Burger, with reproducible case diagnostics.

[Window entry and HJ-CBF](31_window_boundary.md) traces Burger 002 and 030, audits all 240 M5 runs and tests the effect of replacing one 50 ms command in eight failed episodes.

[QBot fit comparison](30_qbot_fit.md) covers 216 M5 simulations, noisy rotated gap probes, fixed-state margin diagnostics and two candidate Gazebo commands.

[QBot geometry audit](29_qbot_geometry.md) traces a blocked gap from the scan contour to the inward rectangles and compares two fit tolerances on 30 development cases.

The [full MPPI comparison](27_filter_benchmark.md) covers M0–M7 and B_hj on the same 240 cases, totaling 2,160 runs. It explains global CFL, FIFO scheduling and 12,773 local solves, with outcomes by map.

The [held-out M4/M5 benchmark](26_heldout_benchmark.md) covers 120 pairs per robot across three map families. All 480 runs are included. Next, check real worker timing in Gazebo.

See [repair timing and P2 results](23_repair_and_cbf.md). Paired runs on 30 development cases per robot support keeping strict HJ-CBF. Use `--relax-rate` for experiments only.

[Warm-start audit and research priorities](22_warm_start.md) cover QBot 001, 017 and 021. Keep [Option A](20_benchmark.md) as the baseline. The [Burger 028 replay and archived soft-cost experiment](21_collision_and_guidance.md) document earlier results. DualGuard is the planned sampling comparison.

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
| [20 Navigation benchmark](20_benchmark.md) | scenarios, methods and commands |
| [21 Collision replay and archived study](21_collision_and_guidance.md) | Burger 028 and QBot soft costs |
| [22 Warm starts](22_warm_start.md) | assumptions, window history, error sources and next experiments |
| [23 Repair timing and CBF feasibility](23_repair_and_cbf.md) | paired results, failure diagnostics and reproduction |
| [24 Asynchronous repair and warnings](24_async_repair.md) | thread timing, PDE sites and CBF warning quality |
| [25 Solver decision](25_solver_decision.md) | selected configuration, timing, scheduling and intervention tests |
| [26 Held-out benchmark](26_heldout_benchmark.md) | results by map, paired outcomes, failure cases and reproduction |
| [27 Full MPPI comparison](27_filter_benchmark.md) | nine arms, local PDE solves, scheduling and timing |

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
