# Robot Simulation Platforms

<!-- A1_THEORY_STATUS_START -->
**A1 — strict numerical validation of the theoretical pipeline: 32/32 strict passes.** Frozen ideal represented geometry → actual cached V₀ length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h. Mathematical proofs are in [03](docs/03_local_update.md); finite experiments do not replace proof or certify physical coverage. [A1 protocol and results](docs/04.0_experiment_a1.0.md) · [gallery](docs/04.0_experiment_a1.0.md#theory-gallery).
<!-- A1_THEORY_STATUS_END -->

**Experiment route:** A1.0 core validation → A1.1 detection/geometry coverage → A1.2 online execution and real-time feasibility → A2 general online navigation. [Current stage definitions](docs/08_roadmap.md#experiment-stages).

<!-- OBSERVED_ELL_STATUS_START -->
**Current A1.1 occupied-cell `ell`: 32/32 strict PASS.** Actual LiDAR detection + cached `V₀` + strict max certificate + complete min; Burger / forward-only QBot each pass 16/16, with maximum matched discrepancies `8.45e-11` / `1.53e-09` and zero full-state sign differences. This closes frozen-observation geometry solver correctness; conservatism, primitive acceleration benefits and online deployment remain unaccepted. [All results and 32 figures](docs/04.1_experiment_a1.1.md#observed-full32) · [Proposed A1.2 order](docs/08_roadmap.md#a12-online-order).
<!-- OBSERVED_ELL_STATUS_END -->

<!-- A12_OBSERVATION_STATUS_START -->
**Execution mode: blocking replay, not online real-time.** The 0.1 s scan interval is simulation time; each frame waits for completion. Parallel case workers are not asynchronous controller/PDE execution.

**A1.2 step 1: four cases / 24 events pass.** Successive LiDAR scans, fixed query-covering grids and complete cached-`V₀` → max/min updates match the same-problem discrete reference with zero full-state sign differences (max discrepancy `3.764e-10`). 15 complete updates and 9 reuses; real-time latency remains unresolved. Exact geometry reuse and full/sparse warm comparisons also pass 24 replay events plus four deletion controls per arm; sparse/full fields are bitwise equal, but real-time budgets remain unmet. [Step 2 results](docs/08_roadmap.md#a12-step2). [Settings, commands and figures](docs/08_roadmap.md#a12-step1).
**Certificate inheritance study:** all 28 events pass; added-geometry frames skip max iteration, but this upward-rounded implementation does not improve median latency. It remains opt-in and blocking. [Proof](docs/03_local_update.md#certificate-reuse) · [Results and next steps](docs/08_roadmap.md#a12-certificate-reuse).
<!-- A12_OBSERVATION_STATUS_END -->


<!-- DETECTION_FREE_STATUS_START -->
**A1.1 rectangle-geometry comparison — unknown=free (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](docs/04.1_experiment_a1.1.md#detection-followup); [gallery](docs/04.1_experiment_a1.1.md#detection-gallery).
<!-- DETECTION_FREE_STATUS_END -->

## Current documentation

Start with the [documentation index](docs/README.md) / [中文入口](docs_zh/README.md), the shared [Project progress report](docs_zh/project_progress_report.md), [local-update theory](docs/03_local_update.md) and [current A1 protocol](docs/04.0_experiment_a1.0.md).

New API/CLI/ROS defaults use `unknown=free`; occupancy still retains UNKNOWN evidence. Historical study manifests retain their explicit policy. The certified complete-grid max/min baseline is not yet the online window solver or a rerun of historical A2/B. Executable `run_sim.py` still defaults to `MPPI + hj_backup`; M4/M5 research comparisons select HJ-CBF explicitly.

<details>
<summary>Earlier development notes — historical settings and conclusions</summary>

These entries record earlier investigation stages. Follow the current documents above for stage closure and next steps.

**Unknown-policy update (2026-12-23): `unknown=free` is now the default.** The Python safety-filter API, `run_sim.py`, ROS2 node/launch and new detection-A1 runner use free. Occupancy maps retain UNKNOWN labels; only detected obstacle faces enter default primitive/BRT construction. A frontier is an observation boundary, not automatically a physical obstacle. MPPI already treats unknown as traversable. Free does not certify unseen space as safe; A2 must assess sensing range, occlusion and dynamics together. `--unknown occupied` remains available explicitly. Frozen `benchmarks/study.yaml` and existing scenario manifests retain their explicit occupied policy for historical reproducibility; the new A1 runner overrides policy on the same cases and writes a separate directory.


<!-- DETECTION_STATUS_START -->
**Occupied baseline A1 (2026-12-23): 16/32 complete, 16 pass.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Pending cases are not passes. [Protocol and live results](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md); [gallery](docs/04.0_experiment_a1.0.md#theory-gallery).
<!-- DETECTION_STATUS_END -->

**A1 stage closure (2026-12-23, §9.9):** all 32 frozen cases pass actual cached V₀ → reference-free upward certificate → complete descending update. Burger / forward-only QBot maximum full-interior errors are 5.76e-11 / 3.59e-10; final sign misses/extras are zero. All original initializer hashes match. Includes 32 case figures and a concrete distinction between a lower-order defect and a leaking-corner sign miss. This closes the fixed represented-geometry/common-operator stage, not online-window or detection validation. [English](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md).

**Reference-free initializer bounds (2026-12-23, §9.8):** hybrid controls isolate the oblique cached face, rather than the min operation, as the source of the large ordering deficit. Two constructions now pass: an anytime cold envelope and a warm upward projection starting from the actual V₀ union. Both 37° warm cases pass an outward-rounded supersolution certificate and then recover the matched J_h within 2.13e-11. The positive-speed/fixed-boundary comparison proof is explicit. QBot certification still takes 102 s with full sweeps; prioritize sparse acceleration, not an unproved epsilon. Navigation defaults are unchanged. [English](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md).

**Cached-union convergence (2026-12-23, §9.7):** all 8 reference-assisted ordering controls, derived from actual V₀ unions, converge to the specified discrete reference within 4.26e-11 over the complete calculation domain. Unchanged aligned unions retain float32-scale error; 37° pairs retain larger lower-order violations. The scalar controls diagnose the theorem premise and are not deployable initializer corrections. Proof, convergence curves and one-step transfer diagnostics: [English](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md).

**Actual-V₀ aligned prototype (2026-12-23, §9.6):** the opt-in local grid inherits actual canonical nodes, with state/dynamics/gradient transforms verified. Single, parallel and orthogonal frozen-boundary checks agree with their matched numerical references at about 1e-7; a 37° second face still violates lower ordering (Burger 0.1224 / forward-only QBot 0.0811). Boundary controls and figures are included. Navigation defaults are unchanged; next focus is oblique transfer and boundary compatibility. [Results](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md).

**Grid compatibility controls (2026-12-23, §9.5):** 24 controlled configurations, domain/joint-translation controls and independent reference brackets are complete. Matched grids pass; exact nested-node restriction can violate ordering even without rotation or interpolation. Common-grid/operator/boundary single-face minima remain valid controls. Sufficient conditions and counterexamples are documented; no new mars-14 export is requested. [Results and figures](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md).

**Production speed correction (2026-12-23):** opt-in constrained-speed stencil and all 32 frozen A1 checks are complete. QBot terminal-start now passes full-F residual checks in 16/16 cases; actual V₀ initializer compatibility remains unresolved. Separate XY/theta refinement and figures: [§9.4](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md). No new ODP export is needed yet.

**Primitive validation (2026-12-23):** local length shifts pass to roundoff; native ODP-export replay agrees within 2.87e-6. Rotation ordering and QBot speed-ghost incompatibilities are isolated. [Experiments and four figures, §9.3](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md).

**Actual V₀ reuse update (2026-12-23):** the 32-case initializer-only ablation found lower-order violations (`U<J_h`); full-domain descending updates do not recover the common joint reference. See [results and figures, §9.2](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) / [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md). Initializer compatibility is the next priority.

[English documentation](docs/README.md) · [中文文档](docs_zh/README.md) · [Project progress report（中文）](docs_zh/project_progress_report.md). Both documentation directories are version-controlled and updated together.

**Theory-first static A1:** completed T0 operator/active-set proofs and T1/T2 checks on all 32 cases, with tolerance refinement and seven tighter checks. These support the specified discrete reference, not production/continuous-time safety. [Results](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) · [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md)

**[Deployment correctness audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/47_deployment_correctness.md)** · Local-window initialization now applies `W0=min(U_raw,ell)` before freezing nodes. Four detected-geometry regressions remove positive frozen obstacle values, but reference misses and the A15 false closure remain. The audit separates initialization, window coverage, unknown frontier, geometry revisions and containment; historical A1/A2 figures remain pre-fix results. [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/47_deployment_correctness.md)

**[Stopping and reactivation](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/48_stopping_reactivation.md)** · Queue exhaustion now triggers a full unfrozen-grid residual check. Closure preserves the original seed pass, only lowers its field and tracks every subsequent write. All four audited windows pass `tol=1e-4` with two checks each and similar measured solve times. Physical-reference misses and the A15 closure remain; full-Jacobi controls show why residual tolerance is not a value-error bound. [中文](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/48_stopping_reactivation.md)

**Terminology:** primitive = offline canonical HJ value function `V₀`; `V_i` is a placed primitive instance; the rectangle is its obstacle geometry. “2D” describes the spatial geometry, while `V₀` is defined on the full state space. See [the primitive definitions and placement formula](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/10_primitive_alpha_accuracy.md).

**[Experiment A timing and Burger audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/43_experiment_a_timing.md)** · On 36 forward-only corner trials, immediate publication reduced M5 collisions from 22 to 17. The follow-up also tests an opt-in equivalent 4D queue and audits Burger steering failures.

**[Experiment A · Safety filter effectiveness](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/42_experiment_a.md)** · 288 runs across Burger and forward-only QBot. On 36 corner trials per robot, delayed M5 reduced Burger collisions from 25 to 11 relative to M4. QBot stayed at 22, with 16 collisions before any repair was queried. [All outcomes](docs/figures/experiment_a_outcomes.png) · [A06 trajectories](docs/figures/experiment_a_paths.png)

**[Forward-only QBot corner audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/41_forward_leaks.md)** · On the same 120 shifted MPPI pairs, M4 and delayed M5 each had 12 collisions. Synchronous M5 had 10, with three recoveries and one regression relative to M4. This offline comparison required 6,153 solves, including 23 capped windows. [Paired outcomes](nav_core/benchmarks/results/forward_43/attribution.json) · [003 close-up](docs/figures/forward_003.png) · [027 corner](docs/figures/forward_027.png)

**[Forward-only QBot benchmark](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/40_forward_benchmark.md)** · On 120 feasible seed-43 pairs, MPPI had 15 collisions. Both M4 and delayed M5 had 12 with shifted MPPI, 15 with last-action feedback and 13 with mean feedback. Local update changed individual outcomes without reducing the collision count relative to M4. See the [primitive setup](docs/07_reproduction_and_deployment.md#forward-v0) and [case evidence](nav_core/benchmarks/results/forward_43).

**[Burger fitting and MPPI feedback](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/39_burger_feedback.md)** · On 120 seed-43 pairs with spatial extensions and shifted MPPI, short-face support reduced collisions from 14 to 9 for M4 and from 6 to 4 for M5. Both reached 111 goals. M5 had five timeouts. Last-action and mean feedback led to five and seven M5 collisions.

**[Seed 43 replication](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/37_replication.md)** · On 120 new pairs per robot, Burger M4 and M5 with spatial extensions recorded 14 and 6 collisions, with 0 and 7 timeouts. With common fitting, extensions and mean MPPI feedback they recorded 8 and 7 collisions. QBot M0, M4 and M5 with feedback matched at 113 arrivals, zero collisions and seven timeouts. The [case audits](nav_core/benchmarks/results/replication_43) include a 200 s sensitivity test and a forward-only 4D pilot. Simulation and ROS defaults remain unchanged.

**[QBot support fitting, Burger collisions and scenario coverage](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/36_defaults_coverage.md)** · On 120 inspected QBot cases, M5 with 6 cm short-face support reached 117 goals with zero observed collisions and three timeouts under either executed-action warm start. Only 058 changed outcome versus MPPI alone. A separate seed-43 set of 120 pairs per robot passed offline validation. The frozen study and ROS defaults are unchanged.

**[QBot fitting and MPPI feedback](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/35_qbot_feedback.md)** · With a 4 cm fit and last-action feedback, M5 reached 116 goals with zero observed collisions and four timeouts on 120 inspected test cases. Fixed-cost MPPI alone reached 116 with one collision and three timeouts. M5 recovered 058 and lost 080 to timeout. A new collision on dev 024 keeps feedback experimental. The [earlier stall-triggered cost study](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/34_qbot_controller.md) used a different planner setting.

**[Full MPPI comparison](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/27_filter_benchmark.md)** · 2,160 runs across nine methods, including MPPI alone and HJ switching. Burger recorded 20 collisions with MPPI alone, 23 with HJ switching and 10 with repaired switching. On QBot, geometric backup reached 111 goals without an observed collision, compared with 96 for repaired HJ-CBF. [Results and timing data](nav_core/benchmarks/results/all_filters_20261215) include 12,773 window solves in aggregate. The rerun reproduced all 480 original M4/M5 trajectories and controls.

**[Held-out navigation results](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/26_heldout_benchmark.md)** · 480 simulations across three map families, 120 paired cases per robot. Local update changed Burger from 103 arrivals, 17 collisions and no timeouts to 110 arrivals, 8 collisions and 2 timeouts. QBot went from 95 to 96 arrivals and from one collision to none. The same 24 QBot cases timed out in both arms. The runs used modeled repair delays. Gazebo timing remains open.

**Selected comparison** · Use [study.yaml](nav_core/benchmarks/study.yaml) for MPPI with strict HJ-CBF, without (M4) and with (M5) local update. M5 uses global CFL, fresh active-set initialization, full padding and FIFO. [Decision, diagnostics and commands](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/25_solver_decision.md) explain the timing experiments and why warnings remain observational.

[Asynchronous repair and CBF warnings](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/24_async_repair.md) reports a paced QBot pilot and a 60-case warning audit. The control loop met the 100 ms deadline in the pilot, while most requested windows covering the robot were stale. Keep the global-CFL solver and strict HJ-CBF. Smaller halos and local CFL changed some safety signs.

[Development benchmark](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/23_repair_and_cbf.md) covers 30 frozen scenarios per robot. With strict HJ-CBF, local update changed Burger from 29 arrivals and one collision to 28 arrivals and two timeouts. QBot had 24 arrivals and six timeouts in both arms. Optimized window solves matched the previous active-set trajectories across 120 strict episodes. Rate relaxation introduced new failures and remains experimental. Navigation uses `active_set` for enabled repairs. [Frozen v1](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/20_benchmark.md) retains historical `value` initialization.

</details>

This repository follows the [Fast-BRT Experiment Document](https://docs.google.com/document/d/1S5lzXlQSW35xeCZrHe30NN7NRfxiYE0QOhNOWc51FYE/edit?tab=t.0). Most folders are git submodules. Clone them explicitly by adding `--recurse-submodules` to `git clone`, or run `git submodule update --init --recursive` after a checkout.

## Navigation status · 2026-12-15

Start with the [simulation commands and comparisons](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/19_simulation_runs.md), [safety filters](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/05_safety_filter.md) and [roadmap](docs/08_roadmap.md). The [documentation index](docs/README.md) covers the full pipeline.

- **Working locally** — Burger (Dubins 3D) and QBot (Dubins 4D) run closed loop on SDF worlds without ROS. Both use LiDAR mapping, reusable full-state BRT values and optional stationary corner repair. The default is `mppi` + `hj_backup`, with `unknown=occupied`, `placement=inward` and repair off.
- **Research result** — In [97 paired Burger episodes](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/16_safety_conditions.md), MPPI + `hj_cbf` went from 73 arrivals and 18 collisions to 81 arrivals and zero collisions with repair. With `hj_backup`, repair did not improve completion. These results depend on the filter, maps and seeds. Only the backup modes require a verified continuation.
- **Validation** — 144 navigation and ROS-free adapter tests passed locally. Gazebo Classic models and ROS 2 adapters are in place. Desktop runs and hardware timing remain open.

From the repository root, with submodules initialized and Python 3.10+:

```bash
cd nav_core
python -m pip install -e . matplotlib pytest
python scripts/fetch_v0.py
python scripts/run_sim.py --out outputs/burger.png
python scripts/run_sim.py --robot qbot --x0 -1.2 0 0 --goal 1.2 -1.2 --out outputs/qbot.png
```

Pass the QBot coordinates explicitly. The single-run CLI uses Burger coordinates for both robots. In the QBot arena the entire default goal disk overlaps the L-shaped wall, even with a longer time limit.

## Goal

The robot navigates an **unknown** map: it does not know the obstacles in advance. It senses them with a LiDAR, builds its own map while driving, and reaches a goal. An HJ reachability filter can modify the nominal control to avoid obstacles.

Each control period:

```
/scan + /odom ──► mapping: accumulated occupancy grid ──► boundary edges (obstacle | frontier)
                                                                │  edge length = obstacle side estimate
/odom ──► nominal controller (MPPI or pursuit) ──► u_nom       ▼
                                                  safety filter (2D primitives, BRT) ──► /cmd_vel
```

- **Nominal controller.** It drives towards the goal and carries no safety guarantee. Two are available: pure pursuit, which ignores the map, and MPPI on the accumulated map, which is optimistic about unknown space. The default is `mppi`.
- **Safety filter.** There is one 2D line primitive per obstacle face, transported from a single precomputed BRT value function. The filter overrides the nominal control only when needed. By default unknown space is treated as occupied.
  - A [local HJ update](docs/03_local_update.md) repairs some false-safe states near corners. In single runs it defaults on for Burger `hj` and `hj_cbf` only. Batch runs require `--corners`.
  - The default is `hj_backup`: HJ proposes the control and the backup witness is the safety net. `hj`, `hj_cbf`, `backup` and `none` remain available for experiments; see [docs/05](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/05_safety_filter.md) §5.8.
- **Map.** It accumulates over the whole run. The environment is static, so the known free space only grows. In simulation the pose is known (odometry / ground truth), so no SLAM is needed.

### Division of work

|            | [fast-brt](https://github.com/SFU-MARS/fast-brt) (submodule `fast-brt/`, branch `robot-sim`)                                                                                                                       | this repository                                                                                                             |
| ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| Scope      | dynamics, primitives, HJ value functions (offline solves), leaking-corner local update ([HJ_local_update](https://github.com/SFU-MARS/HJ_local_update), submodule `fast-brt/HJ_local_update/`, branch `robot-sim`) | navigation: robot profiles, mapping and obstacle detection, nominal controllers, safety filters, ROS 2 / Gazebo integration |
| Depends on | numpy / scipy;`optimized_dp` + HeteroCL for solves                                                                                                                                                                  | fast-brt, ROS 2                                                                                                             |

- **Dependency direction.** Dependencies point one way: this repository → fast-brt → HJ_local_update. No HJ solver code lives here.
- **Branches.** Both submodules track our own branch `robot-sim`. Never push to their `main`.
- **Offline V0, online point query.** The backup filter reads one offline value function V₀ (`python -m fast_brt export-v0` in fast-brt, on the odp machine) with fast-brt's `fast_brt.query`, which is numpy only. The V₀ file is set per robot (`base_value` in `robots/<name>.yaml`, a path from the repository root). It is not in git: the V₀ files are assets of a GitHub release of this repository, listed with their sha256 in `robots/v0_release.yaml`; `cd nav_core && python scripts/fetch_v0.py` downloads them to `fast-brt/results/v0/`, and loading a listed file checks its checksum. `ROBOT_SIM_V0=<file>` overrides the profile's V₀. `nav_core.safety` imports `fast_brt.query` from `PYTHONPATH`, or else from the `fast-brt/` submodule. The old [Hu-Hanyang/FaST-BRT](https://github.com/Hu-Hanyang/FaST-BRT) is no longer used; don't put it on `PYTHONPATH` (its package has the same name).
- **Offline base solve, optional online repair.** The profile loads a precomputed BRT. Online corner repair runs a stationary update in local windows with NumPy or optional Numba.
- **odp utilities online.** Online code may import `odp`'s grid / index utilities, which do not need HeteroCL. It reaches them through `PYTHONPATH`.

### Robots

| Robot             | Dynamics                                 | Simulator                        | Status                                                                                                       |
| ----------------- | ---------------------------------------- | -------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| TurtleBot3 Burger | Dubins 3D (x, y, θ), constant speed     | ROS-free, Gazebo adapter         | 3D V₀, four filters, loiter witness, optional corner repair, ROS node                                       |
| Quanser QBot      | Dubins 4D (x, y, θ, v), control (a, ω) | ROS-free, Gazebo Classic adapter | 4D V₀, four filters, braking witness, optional corner repair, ROS node ([docs/15](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/15_qbot_dubins4d.md)) |
| Crazyflie         | 6D                                       | TBD                              | placeholder                                                                                                  |

Each robot has one profile, `robots/<name>.yaml`. It is the single source of the robot's parameters:

- dynamics name and physical limits;
- footprint;
- sensor: type, range, rate;
- map extent and resolution;
- world file and precomputed value file.

The map size and the LiDAR range are therefore chosen per robot.

## Repository layout

```
Robot-Simulation-Platforms/
  CLAUDE.md                     # conventions for Claude Code (repo split, git rules, environment)
  docs/                         # module-by-module docs (English), roadmap in 08_roadmap.md
  fast-brt/                     # submodule SFU-MARS/fast-brt (branch robot-sim): primitives, offline values, local update
    HJ_local_update/            #   its submodule SFU-MARS/HJ_local_update (branch robot-sim)
  robots/                       # per-robot profiles: burger.yaml, qbot.yaml, crazyflie.yaml
  nav_core/                     # ROS-free navigation core (pip-installable project)
    pyproject.toml
    nav_core/                   # the importable package
      robots/                   #   profile loading, physical <-> model units
      mapping/                  #   occupancy grid, region, boundary edges, obstacle layer (faces, corners)
      nominal/                  #   nominal controllers: pursuit, map-aware MPPI
      sim/                      #   ROS-free closed loop: SDF world, synthetic LiDAR, unicycle plant
      safety/                   #   safety filters as hooks (unit conversion, map -> scene, primitive placement)
    scripts/run_sim.py
    experiments/                #   e.g. alpha_study.py (primitive placement and alpha, docs/10)
    tests/
  turtlebot3/
    turtlebot3_controls/        # ROS 2 package: worlds (hj_reach_target, worlds/occluded_4x4), launch, bridge params, legacy scripts
    turtlebot3_simulations/     # submodule (ROBOTIS), not modified
  ros2/fastbrt_nav/             # ROS 2 node: /scan + /odom -> nav_core + safety filter -> /cmd_vel, RViz map and markers
  mujoco/unitree_mujoco/        # submodule (Unitree, MuJoCo)
  unitree_mujoco/               # submodule (same commit as above)
```

Planned addition: our own copy of the robot SDF models, so that the LiDAR range and rate can be set per profile without modifying `turtlebot3_simulations`.

`nav_core` deliberately does not import `rclpy`. All robots and simulators share it, and it is tested without ROS.

## nav_core

Requirements: Python ≥ 3.10, `numpy`, `scipy`, `contourpy`, `pyyaml`. It is tested with ROS 2 Humble's versions (numpy 1.21.5, scipy 1.8.0) and with current versions. Ubuntu 22.04 has no apt package for `contourpy`. Install it with `pip install "contourpy<1.2"`, which leaves the system numpy alone.

```
cd nav_core
PYTHONPATH=. python -m pytest -q tests
```

Minimal use:

```python
from nav_core.robots import load_profile
from nav_core.mapping import OccupancyGrid, boundary_edges

profile = load_profile("burger").require_ready()
grid = OccupancyGrid.from_profile(profile)
grid.integrate_scan(pose, angles, ranges, profile.sensor.range)   # every scan, world-frame pose (x, y, theta)
edges = boundary_edges(grid)                                      # side-length estimates (point robot)
safe_edges = boundary_edges(grid, footprint_radius=profile.footprint_radius)   # for the safety filter
```

- **Edge labels.** An `obstacle` edge has an observed occupied cell behind it. A `frontier` edge has unknown space behind it.
- **Accuracy.** In the test world, obstacle side lengths are recovered to within about one cell (2 cm). Marching squares chamfers convex corners, and these corners are snapped back by intersecting the adjacent sides.
- **Corner clearance.** At convex corners the free region can exceed the true free space by less than one cell. The safety clearance should include at least one cell.

**ROS-free closed loop.** `nav_core.sim` stands in for one Gazebo run. It reads the collision boxes of the same SDF world, keeping those that span the LiDAR plane. It ray-casts a synthetic scan that follows the `LaserScan` conventions and integrates a unicycle exactly. Every control period it runs scan → map → nominal → optional safety hook `safety(x, w_nom, grid) -> w`. The safety filter plugs into this hook.

```
cd nav_core
PYTHONPATH=. python scripts/run_sim.py                   # burger, MPPI + HJ-backup, hj_reach_target.world
PYTHONPATH=. python scripts/run_sim.py --noise 0.01      # 1 cm range noise
PYTHONPATH=. python scripts/run_sim.py --nominal pursuit --filter none  # nominal-only collision baseline
```

With the explicit pursuit-only baseline, the Burger grazes the corner of obstacle 2 and collides at t ≈ 7.3 s. This is the case the safety filter has to handle. Figures are written to `nav_core/outputs/`.

### Backup filter and historical experiments

**Backup filter (formerly "witness gatekeeper").** `nav_core.safety.BackupFilter` is the safety hook (`--filter backup`); the witness search is in `nav_core.safety.witness`. Each period it does three things:

1. It takes the region the robot may use from the accumulated map, shrunk by the footprint (`free_region`). The region is an outer boundary plus one closed ring around every obstacle inside it.
2. It puts one primitive on every obstacle face (plus the frontier edges with `unknown=occupied`), placed inward, with its value from V₀ (`fast_brt.query`).
3. It checks clearance throughout the proposed period and searches from its endpoint for a continuation to a free loiter circle (Burger) or rest (QBot). The first candidate uses HJ feedback. See the [rollout details](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/05_safety_filter.md).

Two modes (`unknown=`), to be compared:

- `occupied` (default): keep the witness in observed free space and include frontiers as primitives. This depends on reliable mapping, localization and model tracking.
- `free`: only detected obstacles count. The region is everything but the detected obstacles. It is less conservative, but late detection may invalidate a previously accepted continuation.

In both modes the modelled obstacle is the complement of the region. Every detected obstacle cell, grown by the footprint, is therefore covered completely, not just outlined by thin primitives. A free-standing obstacle (a pillar, a rock) is enclosed by its own ring. This holds even when only one face has been seen (`nav_core.safety.Scene`).

```
PYTHONPATH=. python scripts/run_sim.py --filter backup --unknown free --out outputs/backup_free.png
```

Burger, default start and goal (pursuit): the run reaches the goal at t ≈ 17.9 s, with 12 interventions in 90 periods and a 4.3 cm minimum clearance. Batches of random starts × goals (`experiments/filter_batch.py`, pursuit, the default V₀ and inward placement, robot radius 0.124 m, 2026-11-23) gave these results (no collision with either filter mode):

| world                                  |                  | reached | collision | timeout |
| -------------------------------------- | ---------------- | ------- | --------- | ------- |
| `hj_reach_target` (26 runs)          | nominal only     | 8       | 18        | 0       |
|                                        | unknown occupied | 15      | 0         | 11      |
|                                        | unknown free     | 15      | 0         | 11      |
| walls + free-standing pillar (28 runs) | nominal only     | 17      | 11        | 0       |
|                                        | unknown occupied | 28      | 0         | 0       |
|                                        | unknown free     | 28      | 0         | 0       |

- **Modes look alike here.** The two modes barely differ because the 2 m arena with a 0.8 m LiDAR range has little occlusion. A larger, more occluded world is needed to compare them.
- **Timeouts.** Pure pursuit ignores obstacles, so the backup filter keeps rejecting it and the robot loiters on its certified circle. This is a liveness problem of the nominal controller, not of the filter.
- **Geometry.** The 2 m arena is tight for a certified loiter circle. What matters is the turning radius v / ω_max. At 0.2 m there is no witness at the start, so the Burger profile uses 0.1 m (v = 0.1 m/s, ω_max = 1 rad/s). This is also within the differential-drive limit v + ω_max · track / 2 ≤ wheel speed, which `load_profile` checks. The Burger's 0.22 m/s and 2.84 rad/s maxima cannot be reached at the same time.
- **Primitive placement.** The results above use the default `placement="inward", cut=False`: the rectangle's free-facing side lies on the face, so the BRT depends only on the face length L and no cutting is needed (Design decision 3). The earlier `placement="centered", cut=True` (the face as the rectangle's midline, long faces cut so that no primitive reaches more than one cell off its face) is kept as an option; it also has no collisions, with more interventions and 3–4 times more primitives ([01](docs/01_primitive.md), [roadmap](docs/08_roadmap.md) §11.3).

**Nominal controllers.**

- `pursuit` always turns the robot's heading towards the goal, at a turn rate proportional to the heading error (capped at ω_max). It ignores the map, so it drives straight into obstacles.
- `mppi` samples many short turn-rate sequences, simulates each one, and blends them, favouring low cost. The cost has two parts:

  - the shortest-path distance to the goal through the known map, computed around obstacles;
  - a penalty for getting close to occupied cells.

  It is optimistic: unknown space counts as drivable.

Batches of random starts × goals, with no filter and with the backup filter:

| world                         | nominal | nominal only              | + backup filter (unknown occupied)                             |
| ----------------------------- | ------- | ------------------------- | -------------------------------------------------------------- |
| `hj_reach_target` (26 runs) | pursuit | 8 reached, 18 collisions  | 15 reached, 0 collisions, 11 timeouts (intervention rate 0.26) |
|                               | mppi    | 19 reached, 7 collisions  | 15 reached, 0 collisions, 11 timeouts (0.080)                  |
| walls + pillar (28 runs)      | pursuit | 17 reached, 11 collisions | 28 reached (0.072)                                             |
|                               | mppi    | 28 reached                | 28 reached (0.015)                                             |

The runs are those of [01](docs/01_primitive.md) whose start is at least the robot radius + 0.12 m from the obstacles: with the radius 0.124 m (since 2026-11-23, before 0.105 m) one start of `hj_reach_target` drops out.

**Why the 11 timeouts in `hj_reach_target` do not go away with MPPI.** The robot model cannot stop: it always drives at constant speed and can only steer. The only way to "wait safely" is to drive in a tight circle (radius 0.1 m). The backup filter therefore accepts a command only if, afterwards, the robot still has a way to reach known free space wide enough to circle in. That takes about 0.49 m: the circle's 0.2 m diameter, plus the robot's width (2 × 0.124 m), plus a margin. The upper-left area of this world is reachable only through a 0.4 m gap between obstacle 1 and the north wall. The robot itself would fit, but it could not circle inside the gap, so the backup filter never lets it in. Exactly 11 of the 26 runs need that gap. This is a limit of the constant-speed model, not of the nominal controller. A robot that can brake (Dubins 4D, QBot) can "wait safely" by stopping and does not have it.

**Occluded world and the two filter modes.** `worlds/occluded_4x4.world` is a 4 × 4 m arena with:

- three screens, each with a box hidden right behind one of its ends;
- three free-standing pillars.

The sweep uses MPPI as the nominal controller and varies the LiDAR range. There are 23 runs per row: random starts × goals (`experiments/filter_batch.py --worlds occluded --ranges 0.3 0.5 0.8`, robot radius 0.124 m, 2026-11-23).

| LiDAR range                 | no filter                | unknown = occupied                   | unknown = free                       |
| --------------------------- | ------------------------ | ------------------------------------ | ------------------------------------ |
| 0.3 m (3 × turning radius) | 20 reached, 3 collisions | cannot start (23 runs)               | 15 reached,**8 collisions**    |
| 0.5 m (5 ×)                | 20 reached, 3 collisions | 16 reached, 0 collisions, 7 timeouts | 17 reached, 0 collisions, 6 timeouts |
| 0.8 m (8 ×)                | 22 reached, 1 collision  | 17 reached, 0 collisions, 6 timeouts | 17 reached, 0 collisions, 6 timeouts |

How to read the table:

- *`unknown = free` is not safe when the LiDAR range is short.* This mode treats unseen space as drivable, so the filter can approve a path into space that hides an obstacle. With a 0.3 m range, the obstacle is seen too late to turn away.
- *`unknown = occupied` had zero collisions here, but needs a minimum range.* After the first scan, the known free space must already hold the circle the robot waits on: roughly LiDAR range ≥ robot radius + 2 × turning radius + margin ≈ 0.36 m. At 0.3 m it cannot start.
- *At 5× and 8× the turning radius both modes had zero collisions in this sweep.* `free` was not faster (one run more at 0.5 m).

**Obstacle layer.** `extract_obstacles(grid, offset=0)` returns the obstacles of the accumulated map (README, Design decisions 1–4):

- the obstacles themselves: connected components of occupied cells, with touching objects merged into one;
- their faces: enclosing lines with a free-side normal;
- their corners: where two faces meet, flagged convex or concave with respect to the obstacle.

Results:

- *Test world, noise-free.* `hj_reach_target` gives one obstacle with 12 faces. Its 4 convex corners are exactly the outer corners of obstacles 1 and 2. Obstacle 1's sides come out as 0.43 / 0.50 / 0.53 / 0.39 m (true 0.4 × 0.5 m).
- *Enclosure.* Every face lies at least 0.95 cm outside the true obstacles. With `offset` = the footprint radius, the faces describe the configuration-space obstacle.
- *Noise.* With 1 cm range noise and 10 scans per place, there are 13 faces and 5 convex corners. Here a face can cut up to 0.6 cm into the true obstacle, because the map itself is noisy; the safety clearance (1.5 cells) covers this.

Backup filter comparison, primitives from faces vs from the region's rings: there are no collisions with either. Reached and timeout counts are identical. The minimum clearance grows from 3.4 to 5.5 cm (`hj_reach_target`) and from 2.5 to 4.8 cm (pillar world). This is because the faces enclose the obstacles with square corners. The cost stays at about 15–30 ms per step.

**Obstacle tracking and detection events.** `extract_obstacles` relabels the map from scratch every period, so its obstacle ids are not stable. `ObstacleTracker.update(obstacle_map, t)` fixes that:

- *Matching.* It matches each obstacle to the previous period's by shared occupied cells. Occupied cells persist: an obstacle grows as more of it is seen.
- *Relabelling.* It relabels the obstacle map with stable ids.
- *Events.* It reports what changed:

  - `new` — a first detection;
  - `updated` — the number of faces or corners changed, or a face endpoint moved by more than 2 cells; e.g. more of the obstacle was seen;
  - `merged` — two tracked obstacles touched; the merged obstacle keeps the older id;
  - `split` and `removed` — caused by noise.

  Each event carries the obstacle's faces (with lengths) and corners. Obstacles of fewer than 4 cells are tracked but not reported.
- *Purpose.* Downstream work (the leaking-corner update, logs) can then act only on the obstacles that changed.

Where it is used:

- `run_episode(..., tracker=ObstacleTracker())` collects the events, and `run_sim.py --events` prints them. In the occluded world, for example, screen_1 grows from 0.91 m to its true 1.40 m as the robot drives along it. The hidden box is detected at t ≈ 8.6 s and ends at faces of about 0.22 × 0.20 m (true 0.2 × 0.2 m).
- `BackupFilter` gives its faces stable ids and keeps the period's events in `gate.events`.
- The ROS 2 node publishes every event as JSON on `obstacle_events`.

**Map update model.** Each cell counts how often a ray *ended* in it (hit) and how often a ray *passed through* it (pass):

- *occupied* if hits ≥ 20 % of all its observations (τ = 0.2);
- *free* if it was observed with fewer hits than that;
- *unknown* if it was never observed.

Why counting rather than the classic additive log-odds score:

- *Surface cells are partly free.* A 2 cm cell on an obstacle surface is partly obstacle and partly free. Rays that graze its free part pass through it far more often than rays end in it. With log-odds (hit +0.85, pass −0.7, clipped at ±4) those passes wipe the cell back to unknown, and faces and corners flicker.
- *Low hit ratios still count.* A hit ratio of 20 % keeps such a cell occupied. A stray noisy hit in open space (1 hit among many passes) stays free.
- *No clipping.* Nothing is clipped, so evidence is never forgotten.

In addition, a cell that has been hit is counted as passed only by rays that go near its centre (within 0.3 cells), not by rays clipping its corner (`graze`).

Comparison on the occluded world (three routes, MPPI, no filter):

| map model                                    | flicker events (0 / 1 / 2 cm noise) | false obstacle cells in open space (2 cm) | deepest face cut into a true obstacle (1 / 2 cm) |
| -------------------------------------------- | ----------------------------------- | ----------------------------------------- | ------------------------------------------------ |
| log-odds (previous default)                  | 38 / 80 / 112                       | 0                                         | 3.0 / 2.0 cm                                     |
| log-odds + graze                             | 25 / 61 / 76                        | 0                                         | 3.0 / 1.5 cm                                     |
| counts, τ = 0.1                             | 0 / 6 / 23                          | 31                                        | 0 / 4.5 cm                                       |
| **counts, τ = 0.2 + graze (default)** | **2 / 15 / 27**               | 5                                         | 0.3 / 0.6 cm                                     |
| counts, τ = 0.3                             | 6 / 19 / 35                         | 0                                         | 3.0 / 1.0 cm                                     |

A flicker event is an `updated` event in which an obstacle lost cells; in a static world an obstacle should only grow. The previous model is still available as `OccupancyGrid(..., model="logodds")`.

Switching the default did not change the batch results of that time except the occluded sweep, which moved by one or two runs. There were no collisions with either filter mode. (The batches above were rerun on 2026-11-22 with the ported filter and the new V₀.)

**Scan conventions** (REP 117):

- `+inf`, or a reading ≥ range max, means no return: the ray is free up to the range.
- `nan`, `-inf` and readings below `range_min` are invalid and are skipped. They never clear cells.

**Units.** The HJ Dubins 3D model is nondimensional (v = 1, |ω| ≤ 1, turning radius 1). For the Burger profile (v = 0.1 m/s, ω_max = 1 rad/s), one model length unit is 0.1 m and one model time unit is 1 s (`profile.units`).

## ROS 2 node: fastbrt_nav

`ros2/fastbrt_nav` runs the same loop as `nav_core.sim` against Gazebo (or a real robot):

```
/scan, /odom → accumulated map → nominal (pursuit | mppi) → safety filter (backup | hj | hj_backup | hj_cbf) → /cmd_vel
```

Behaviour:

- It integrates queued scans using the pose history at each scan timestamp.
- It publishes zero-order-hold sub-step commands. Burger uses constant speed. QBot uses odometry speed and converts acceleration to a mean speed over each sub-step.
- It commands zero velocity before startup, on sensor timeout, at the goal or after filter failure.
- The sensor and command interfaces use `LaserScan`, `Odometry` and `Twist`. The QBot launch requires Gazebo Classic.

On ROS 2 Humble (Ubuntu 22.04) it uses Gazebo Classic (`turtlebot3_controls/launch/hj_launch_world_classic.launch.py`, launch argument `gazebo:=classic`, the default on Humble); for Burger on Jazzy the new Gazebo (`gazebo:=gz`). It has not run in Gazebo yet. Without ROS, the message conversions are unit-tested and `test/test_node_without_ros.py` runs the whole node (rclpy and messages stubbed) in the simulated world with every filter. The step-by-step desktop test is [07](docs/07_reproduction_and_deployment.md).

Build and run (from `turtlebot3/`, next to `turtlebot3_controls`):

```
export PYTHONPATH="$PWD/../nav_core:$PWD/../fast-brt:${PYTHONPATH:-}"     # nav_core and fast_brt are not ROS packages
colcon build --base-paths . ../ros2 --packages-select turtlebot3_controls fastbrt_nav
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch fastbrt_nav fastbrt_nav.launch.py                       # hj_reach_target, (-0.8, -0.8, 0.2) -> (0.7, 0.2)
ros2 launch fastbrt_nav fastbrt_nav.launch.py \
    world:=$(ros2 pkg prefix turtlebot3_controls)/share/turtlebot3_controls/worlds/occluded_4x4.world \
    x_pose:=-0.9 y_pose:=-1.4 yaw_pose:=0.0 goal:="[0.9, -0.3]" map_origin:="[-2.1, -2.1]" map_size:="[4.2, 4.2]"
```

Launch arguments:

- `robot` (profile, default `burger`), `goal`;
- `nominal` (`mppi` by default | `pursuit`), `filter` (`hj_backup` by default | `backup` | `hj` | `hj_cbf` | `none`), `unknown` (`occupied` | `free`), `primitives` (`faces` | `rings`), `v0` (V₀ file; default the profile's `base_value`);
- `corners` (`auto`: on only for Burger `hj` and `hj_cbf` | `true` | `false`), `corner_mode` (`thread`, the corner windows solved on a background thread), `margin` (`hj` / `hj_backup` / `hj_cbf` distance margin in m; < 0: the filter's default);
- `map_origin` / `map_size` (default: the profile's map);
- `log_path` (CSV per period: t, pose, w_nom, w, decision time, intervened, interventions, corner windows in use, corner solves and their time).

**Frames.** The node expects odometry to read zero at spawn. The Classic launch uses encoder odometry to avoid applying the spawn transform twice. The launch file therefore passes `x_pose` / `y_pose` / `yaw_pose` to the node, which maps odometry to world coordinates. The map, the goal and the profile are in world coordinates. The map and markers are published in the `odom` frame.

**RViz topics.**

- `map` (`nav_msgs/OccupancyGrid`);
- `fastbrt_markers`: obstacle faces (blue), filter region (purple), convex corners (red), concave corners (orange);
- `obstacle_events` (`std_msgs/String`): one JSON object per detection event: stable id, kind, faces with lengths, corners, in world coordinates.

**To check on the simulation machine:**

- `/scan` and `/odom` are published;
- the robot moves on `/cmd_vel` (`Twist`, per the bridge parameters);
- the decision time stays below `ctrl_dt` (see `log_path`).

## TurtleBot3

### Setup

Follow the setup instructions here: https://docs.robotis.com/docs/systems/turtlebot3/simulation/gazebo_simulation

```
cd turtlebot3
colcon build --packages-select turtlebot3_controls
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_controls hj_launch_world.launch.py world:=turtlebot3_controls/hj_reach_target.world x_pose:=-0.8 y_pose:=-0.8 yaw_pose:=0.2
```

On Humble use `hj_launch_world_classic.launch.py` with the same arguments (Gazebo Classic; the `gazebo_ros` plugins publish `/scan` and `/odom` and subscribe to `/cmd_vel` directly, no bridge). On the new Gazebo, the bridge (`turtlebot3_controls/params/turtlebot3_burger_bridge.yaml`) forwards `/scan`, `/odom`, `/tf`, `/imu` and `cmd_vel`. The Burger's LDS-01 LiDAR has 360 beams, a 0.12–3.5 m range and a 5 Hz rate. The Burger profile cuts the range at 0.8 m in software, so that obstacles are discovered while driving.

### Launch simulation

We are following the basic example from https://docs.robotis.com/docs/systems/turtlebot3/simulation/gazebo_simulation.

```
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_controls hj_launch_world.launch.py world:=turtlebot3_controls/hj_reach_target.world x_pose:=-0.8 y_pose:=-0.8 yaw_pose:=0.2
```

In `turtlebot3/turtlebot3_simulations/turtlebot3_gazebo/params/turtlebot3_waffle_bridge.yaml` (or the burger equivalent), change `TwistStamped` to `Twist`:

```
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/TwistStamped"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

### Legacy: offline HJ with a known map, open-loop replay

This is the previous pipeline, kept as a baseline.

1. `reach_avoid.py` computes the reach-avoid HJ value with `optimized_dp` from the **known** obstacles. It then simulates the 2D Dubins car (equivalent to the TurtleBot) in the solver's own model, and writes the turn rates to `dubins_control.txt`. Follow the `optimized_dp` setup steps and set up its conda environment first:

   ```
   cd turtlebot3/turtlebot3_controls/turtlebot3_controls/script
   conda activate odp
   python3 reach_avoid.py
   ```
2. `controls_keyboard.py` then replays these commands at 10 Hz, without reading `/odom`:

   ```
   cd turtlebot3
   export TURTLEBOT3_MODEL=burger
   colcon build --packages-select turtlebot3_controls
   source install/setup.bash
   ros2 run turtlebot3_controls controls_keyboard
   ```

Known mismatches in this baseline:

- The solver steps at 0.05 s, but the replay runs at 0.1 s.
- The replay publishes a linear velocity of 1.0 m/s. The solver assumes 0.5 m/s, and the Burger's maximum is about 0.22 m/s.
- The replay is open loop, with no state feedback.
- The arena walls are not obstacles in the solve.

### Troubleshooting

If the simulation has been run several times in one sitting, old Gazebo runs may still be running in the background. Make sure they are all gone:

```
pkill -f gazebo
pkill -f ros
```

## Design decisions

Decisions taken so far, with their reasons, so that they are not revisited by accident. Decisions 1–5 date from 2026-11-15; decision 3 was revised and decisions 6–9 were added on 2026-11-21. The full list is in [docs/11 §11.2](docs/08_roadmap.md).

**1. Two layers: region for safety, obstacles for primitives (hybrid).** Both layers are computed from the accumulated occupancy grid in every control period.

- *Safety layer (region).* The region is the part of the map the robot may use, shrunk by the footprint: an outer boundary plus one closed ring around every obstacle inside it. The complement of the region is the modelled obstacle. Witnesses are verified against its signed distance. This layer guarantees that every detected cell is covered and handles frontiers and occlusion.
- *Obstacle layer.*
  - Connected components of occupied cells are the obstacles.
  - Each obstacle yields faces: enclosing lines along its free-facing boundary, with collinear pieces merged.
  - Faces give side-length estimates, obstacle IDs and the list of corners where two faces meet.
  - The faces (plus frontier edges, in the `unknown=occupied` mode) become the primitives. The primitives feed the HJ terms: candidate controls, U.
- *Why not region only.* There is no obstacle identity, no side lengths and no corner list, and edges are cut at arbitrary points. It also does not match the method's story: detect an obstacle → primitive → BRT.
- *Why not obstacles only.* Coverage, occlusion and unknown space would have to be redesigned and re-proven.
- *Consequences.* Backup validation uses the footprint-shrunk region. Burger also checks primitive rectangles by default. Value-only filters depend directly on the fitted faces and the HJ approximation.

**2. Obstacles that touch are one obstacle.** A connected component of occupied cells is one obstacle, even when it is physically several objects. For example, in `hj_reach_target.world` obstacle 1, obstacle 2 and the west wall touch, so they form a single obstacle. The faces and corners are still correct; only the IDs merge. Splitting such a component (e.g. at concave corners) is possible later if needed.

**3. Inward placement, one primitive per face (revised 2026-11-21).** A primitive of length L is an L × L/√α rectangle.

- *New rule.* The rectangle's free-facing side lies on the face, so all of its thickness is inside the obstacle. The BRT on the free side then depends only on L, and long faces need no cutting.
- *Faces shorter than L_min.* They are extended symmetrically to `L_min ≈ 2·dx·√α` (about 0.45 turning radii for a 241 grid and α = 20). This is conservative.
- *The old rule was a deployment deviation.* The face was the rectangle's midline, and long faces were cut into collinear pieces so that a long wall's primitive would not reach far into free space.
- *Code.* The default is `placement="inward", cut=False` in `SceneFilter`.

**4. Corner list.** Detection records corners on each obstacle. The online solver also checks nearby pairs across obstacles and intersections inside segments ([03](docs/03_local_update.md)).

**5. Two unknown-space policies are kept for comparison.**

- `unknown=occupied` treats unknown space as an obstacle. The frontier bounds the known free region.
- `unknown=free` counts only detected obstacles.

**6. Primitives use the BRT, not the BRS.** The BRS (`TargetSetMode "None"`) has height 0 in front of a face: a state heading straight into the face is judged safe. Avoidance needs the BRT (`minVWithV0`). The local update has a BRT option too (`brt=True` in HJ_local_update, `target_set_mode="brt"` in fast-brt).

**7. Burger offline value: linear encoding, first order, 241 grid, α = 20.**

- *Encoding.* The value is `max(|x|, √α|y|) − L/2`, odp `accuracy="low"`, solved on a 241 grid (`v0_dubins_3d_linear_alpha20_low.npz`).
- *Why first order.* The local update recomputes first-order steps, so every primitive that goes into it must be solved with `accuracy="low"`; using one V₀ everywhere keeps it simple.
- *Accuracy.* The old setup was a quadratic encoding, first order, 121 grid. It underestimates the BRT in front of a face by about 0.22 turning radii on average. The new setup is off by about 0.09; `accuracy="medium"` would give about 0.04 but cannot be used with the local update ([01](docs/01_primitive.md)).
- *Options.* Linear / quadratic × low / medium V₀ are all kept, to compare them (`experiments/filter_batch.py --v0 ...`).

**8. Filter selection.** Use `none` for the unfiltered baseline, `hj` for classic switching and `hj_cbf` for a discrete barrier condition on the HJ margin. Use `backup` to check nominal commands directly or `hj_backup` to check HJ proposals. See the [comparison protocol](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/19_simulation_runs.md).

## Next steps

The [roadmap](docs/08_roadmap.md) tracks the current priorities. Earlier tables above record individual experiments with their original settings.

- [ ] Pin the profiles, release, seeds and commit for a unified Burger/QBot benchmark. Include failures, clearance, completion and timing.
- [ ] Run the [Gazebo test matrix](docs/07_reproduction_and_deployment.md) and check odometry, scan alignment, command timing and sensor recovery.
- [ ] Expand paired corner experiments across sensing ranges and geometries. Separate late repairs, stale windows and value errors.
- [ ] Evaluate combining discrete HJ-CBF with a backup witness, including narrow-passage costs.
- [ ] Validate the real QBot sensor mounting, driver and Jetson timing. Crazyflie remains a placeholder.

### Additional engineering backlog

- [ ] Pin the `optimized_dp` version fast-brt needs: the old `Grid(min, max, dims, pts, pDim)` signature, from before odp commit 689548e
- [ ] Register `optimized_dp` as a submodule. It is listed in `.gitmodules` but is not a gitlink in the tree, so a recursive clone does not fetch it.
- [ ] Decide whether both `unitree_mujoco/` and `mujoco/unitree_mujoco/` are needed (they pin the same commit).
- [ ] Start-up check that the LiDAR range lets `unknown=occupied` start (≈ robot radius + 2 × turning radius + margin)
- [ ] Derive the face-fit tolerance from the sensor noise (profile field). Defaults to 1.5 cells, which suits ~1 cm noise with several scans per place; 2 cm noise needs about 2 cells
- [ ] Agree on the corner-list / event format with the HJ_local_update side
- [ ] Recompute primitives only for obstacles with an event (now every period, from scratch)
- [ ] Our own copy of the Burger SDF, with the LiDAR rate and range taken from the profile
- [ ] Check the HeteroCL BRT local update and its timing on mars-14 (`pytest -m slow -k tube`, `experiments/local_update_timing.py`)
- [ ] Second-order local update (the kernel is first order now), or a hybrid correction

## Open questions

- **ROS 2 distro and Gazebo version.** Answered: the desktop runs Ubuntu 22.04 with Humble, so Gazebo Classic 11 with the apt `ros-humble-turtlebot3-gazebo`. The pinned `turtlebot3_simulations` commit (`main@9be186f`, `gz_sim_vendor`) is for Jazzy and is not built there; `hj_launch_world_classic.launch.py` loads the same worlds in Classic.
- **Online compute.** How often do the NumPy or optional Numba workers deliver usable windows before the robot reaches the corner on the deployment hardware?
- **Crazyflie sensor and simulator.** Which simulator? Which sensor: an ideal LiDAR, or the 5-beam Multi-ranger deck?
