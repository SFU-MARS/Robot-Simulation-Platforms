# 11 Roadmap: current status and next steps

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1 (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](49_theory_first_a1.md); [gallery](experiment_a1_gallery.md).
<!-- DETECTION_FREE_STATUS_END -->

**Unknown-policy update (2026-12-23): `unknown=free` is now the default.** The Python safety-filter API, `run_sim.py`, ROS2 node/launch and new detection-A1 runner use free. Occupancy maps retain UNKNOWN labels; only detected obstacle faces enter default primitive/BRT construction. A frontier is an observation boundary, not automatically a physical obstacle. MPPI already treats unknown as traversable. Free does not certify unseen space as safe; A2 must assess sensing range, occlusion and dynamics together. `--unknown occupied` remains available explicitly. Frozen `benchmarks/study.yaml` and existing scenario manifests retain their explicit occupied policy for historical reproducibility; the new A1 runner overrides policy on the same cases and writes a separate directory.


<!-- DETECTION_STATUS_START -->
**Historical occupied baseline stopped (2026-12-23): 26/32 complete, 16 pass, 10 fail strict acceptance, 6 unfinished.** Completed artifacts are preserved. Current work uses unknown=free solver-only validation and separate finite-horizon physical diagnostics; see [49 §9.12](49_theory_first_a1.md).
<!-- DETECTION_STATUS_END -->

**A1 stage closure (2026-12-23, §9.9):** all 32 frozen cases pass actual cached V₀ → reference-free upward certificate → complete descending update. Burger / forward-only QBot maximum full-interior errors are 5.76e-11 / 3.59e-10; final sign misses/extras are zero. All original initializer hashes match. Includes 32 case figures and a concrete distinction between a lower-order defect and a leaking-corner sign miss. This closes the fixed represented-geometry/common-operator stage, not online-window or detection validation. [49](49_theory_first_a1.md).

**Reference-free initializer bounds (2026-12-23, §9.8):** hybrid controls isolate the oblique cached face, rather than the min operation, as the source of the large ordering deficit. Two constructions now pass: an anytime cold envelope and a warm upward projection starting from the actual V₀ union. Both 37° warm cases pass an outward-rounded supersolution certificate and then recover the matched J_h within 2.13e-11. The positive-speed/fixed-boundary comparison proof is explicit. QBot certification still takes 102 s with full sweeps; prioritize sparse acceleration, not an unproved epsilon. Navigation defaults are unchanged. [49](49_theory_first_a1.md).

**Cached-union convergence (2026-12-23, §9.7):** 8/8 actual-V₀, reference-assisted ordering controls converge to the matched discrete reference; maximum full-domain error 4.26e-11. Raw aligned unions retain about 2e-7 error; raw 37° pairs retain 0.1224 / 0.0811. The squeeze proof and nonexpansive error bound are documented. Next priority remains reference-free oblique initializer bounds and boundary compatibility; retain cached V₀ and the local-update mechanism. These scalar controls are diagnostics, not a production epsilon. [49](49_theory_first_a1.md).

**Actual-V₀ aligned prototype (2026-12-23, §9.6):** completed native-node continuation and parallel/orthogonal/37° pair checks for Burger and forward-only QBot. Single/aligned configurations agree at about 1e-7 under a common cached boundary; 37° lower-order gaps remain 0.1224 / 0.0811. Keep the opt-in prototype and target oblique second-face transfer and boundary compatibility next. No online defaults or mars-14 assets changed. [49](49_theory_first_a1.md).

**Grid compatibility controls (2026-12-23, §9.5):** 24 controlled configurations, domain/joint-translation controls and independent reference brackets are complete. Matched grids pass; exact nested-node restriction can violate ordering even without rotation or interpolation. Common-grid/operator/boundary single-face minima remain valid controls. Sufficient conditions and counterexamples are documented; no new mars-14 export is requested. [49](49_theory_first_a1.md).

**Production correction and independent refinement (2026-12-23, §9.4):** constrained speed is integrated as an opt-in and all 32 frozen A1 cases are complete. Terminal-start reaches full-F residual tolerance in 16/16 forward-only QBot cases; actual V₀ initializer compatibility remains unresolved. Separate XY/theta refinement, figures and commands are included. No mars-14 recomputation is requested yet. [49](49_theory_first_a1.md).

**Primitive validation (2026-12-23):** [49 §9.3](49_theory_first_a1.md) completes local length shifts, rotation refinement, native ODP-export replay and speed-boundary controls. Length shifts agree to float64 roundoff; legacy export replay differs by at most 2.87e-6. General-angle reuse still breaks ordering, and QBot speed sign-ghost separately breaks shifts. Production correction is now tested in §9.4; rotation/grid-compatible initialization remains next.

**Actual V₀ reuse (2026-12-23):** [49 §9.2](49_theory_first_a1.md#92-actual-exported-v₀-reuse-initializer-only-ablation) completes the same 32 cases with only initialization changed and full-domain updates. Final miss counts are zero, but Burger / forward-only QBot retain 9,705 / 26,542 extra state samples and nonzero full fixed-point residuals; strict `U<J_h` counterexamples are documented. Resolve initializer compatibility before detection/windows; four new case figures are included.

**T0/T1/T2 reference validation:** [49](49_theory_first_a1.md) now contains explicit operator/active-set proofs and all 32 static A1 cases with tolerance refinement, plus seven tighter checks. This supports the specified complete-grid discrete theory; the production speed ghost, exported V₀ and finite windows are not certified by these results. Acceleration remains deferred; the actual reuse result and next priority are above.

**Runtime fixes retained:** [47](47_deployment_correctness.md) enforces the terminal upper cap; [48](48_stopping_reactivation.md) adds residual-checked closure. The four cases and A15 windows pass the residual check, but misses/false closure remain. Preserve these fixes and historical A1/A2 data; do not present them as completed theory validation.

The [full MPPI comparison](27_filter_benchmark.md) covers M0–M7 and B_hj on the same 240 cases, totaling 2,160 runs. It explains global CFL, FIFO scheduling and 12,773 local solves, with outcomes by map.

The [held-out M4/M5 benchmark](26_heldout_benchmark.md) covers 120 pairs per robot across three map families. All 480 runs are included. Next, check real worker timing in Gazebo.

See [25 Solver and safety-filter decision](25_solver_decision.md). Use global CFL, active_set, FIFO and strict HJ-CBF. Log warnings without intervening.

See [repair timing and P2 results](23_repair_and_cbf.md). Paired runs on 30 development cases per robot support keeping strict HJ-CBF. Use `--relax-rate` for experiments only.

Navigation uses `active_set` when repair is enabled. Frozen benchmark v1 keeps `value`. Use `--corner-warm active_set` or `--corner-warm cold` for development comparisons. See [P0.1 results and commands](22_warm_start.md).

[Warm-start audit and research priorities](22_warm_start.md) cover QBot 001, 017 and 021. Keep [Option A](20_benchmark.md) as the baseline. The [Burger 028 replay and archived soft-cost experiment](21_collision_and_guidance.md) document earlier results. DualGuard is the planned sampling comparison.

Updated: 2026-12-22.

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
| Unknown policy | `free` | Only detected obstacles enter the default model; unknown remains unobserved, not certified safe |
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
