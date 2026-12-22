# 43 · Experiment A2 | When can a repair change the command?

[Baseline and frozen cases](42_experiment_a.md) · [Synchronous pairs](../nav_core/benchmarks/results/experiment_a/sync.json) · [Matched timings](../nav_core/benchmarks/results/experiment_a/speed.json) · [Paced runs](../nav_core/benchmarks/results/experiment_a/paced.json) · [Burger audit](../nav_core/benchmarks/results/experiment_a/burger.json)

## Three clocks

For the numerical operator, queue termination and the A06 residual-reactivation pilot, see [Local update convergence](44_local_update_convergence.md).

The control period, worker service time and time to first useful action are distinct. Background work can keep the control loop responsive even when a particular repair takes several seconds.

| `corner_mode` | Behaviour in [SceneFilter](../nav_core/nav_core/safety/scene.py) | Question answered |
|---|---|---|
| `sync` | Solve on the caller. Simulation time stands still until the new field is available in the current scan. | How does the closed loop behave without publication delay? |
| `delayed` | Compute the field on the caller, withhold it until a virtual FIFO worker is ready. | How does the closed loop behave under a reproducible latency model? |
| `thread` | Submit to one background worker and poll at control boundaries. | What happens with actual contention and wall-clock timing on this machine? |

For FIFO job j, the modeled ready time is `max(submit_j, ready_(j-1)) + service_j`. A2 models service from point updates, grid size and a fixed cost. A delayed or threaded controller can use a previously published window or the primitive union while waiting. An available window can miss the current state, leave the minimum unchanged, or change h without changing the command.

The frozen A2 run used the automatic Numba backend with one Numba thread per simulation process. Multiple processes run independent episodes. Numba parallelism inside a solve is a separate setting. The compiled sweep releases the GIL. Only its parallel sections share work across Numba threads.

## P0 · Synchronous reference

The [paired replay](../nav_core/benchmarks/a_sync.py) retains the original A01–A12 forward-only QBot starts, seeds, maps, nominal controller, global CFL, active-set ordering, uncut geometry, grid, tolerance and window reuse policy. The same strict HJ-CBF sees immediately available repairs. The [audit](../nav_core/benchmarks/a_sync_report.py) checks matching states and nominal commands up to the first difference in applied controls. After that, poses, detections and future solve requests can all diverge. Immediate publication also removes pending-job suppression. This is a closed-loop timing counterfactual, not a performance bound.

All 36 runs completed. The table counts collisions out of 12 per controller. Every other run reached the goal, with no timeout.

| Nominal | Delayed M5 | Synchronous M5 | Collision → arrival |
|---|---:|---:|---:|
| pursuit | 12 | 8 | 4 |
| local_mppi | 10 | 9 | 1 |
| mppi | 0 | 0 | 0 |
| Total | 22 | 17 | 5 |

The recoveries were A02, A04, A06 and A12 with pursuit, plus A02 with local MPPI. No arrival regressed. Commands changed on all 36 trajectories, including the 12 geodesic MPPI arrivals.

Synchronous M5 requested 1,392 solves, all converged, versus 57 in delayed M5 on these L cases. There were 1,390 measured decision periods over 100 ms out of 3,724 periods. These batch wall times include contention. They cannot be used as isolated hardware latency. Immediate availability improved outcomes but did not remove CBF infeasibility. The strict failure count was 1,550/7,448 substeps, versus 620/5,354 with delay, on different closed-loop trajectories.

In all 17 synchronous collisions, the first failing period began with positive h (0.00134–0.01229 m). This records the period's initial h, while the failure can occur in either substep. A06 local MPPI queried a fresh window at 0 s, changed its first command at 3.8 s, with initial h = +2.195 mm and a failing substep, and collided at 7.51 s. A physical joint trap was detected at 6.6 s. The original delayed collision occurred at 8.46 s. This shows why a faster repair alone cannot establish recursive feasibility.

## P2 · Solver and background timing

The opt-in [packed backend](../fast-brt/fast_brt/corner_packed.py) groups active headings at each (x, y, v) in a bit mask and propagates groups to neighbours. Each sweep still evaluates the same scalar 4D stencil against the previous field before committing updates. It preserves global CFL, the active nodes and the stopping test. It reduces queue bookkeeping, without reducing the required node visits. Only 4D grids with frozen XY borders and at most 32 headings are supported. Default `auto` is unchanged.

The equivalence argument is per Jacobi sweep. The initial masks encode exactly the original unfrozen queue. Each active node calls the original scalar stencil using the old V. Both implementations commit those same values and activate the union of changed nodes and their neighbours under the same tolerance. Bit shifts implement the periodic heading neighbours. Induction therefore preserves the active set and value field despite a different queue order. This concerns equivalence to the existing discrete solver, including its numerical limitations.

[Timing script](../nav_core/benchmarks/a_speed.py) uses the first job on the actual initial LiDAR scans of A01, A06 and A07. Each of the four configurations runs twice per window, reversing order between repeats after warm-up. The script rejects any mismatch in value bytes, activity mask, sweeps, updates or convergence. Timings cover the entire solve. The separate paced test uses A06 with local MPPI, a 100 ms release period and a real single FIFO worker. It measures release through command clipping, excluding plant integration, shutdown, ROS transport and actuation. The first finite query may read a candidate state. It need not change the chosen action.

All 24 isolated solves matched bit-for-bit, including the active mask and work counts. Each cell below is the mean of two complete solves in seconds.

| Backend | Numba threads | A01 | A06 | A07 |
|---|---:|---:|---:|---:|
| Original Numba queue | 1 | 4.631 | 9.788 | 11.425 |
| Original Numba queue | 4 | 2.165 | 4.779 | 5.506 |
| Packed queue | 1 | 3.708 | 7.727 | 9.046 |
| Packed queue | 4 | 1.356 | 3.080 | 3.509 |

The packed single-thread queue improved whole-solve speed by 1.25–1.27×. Combining it with four threads improved speed by 3.18–3.42× against the original single-thread queue. All three fields converged with exactly the same respective update counts of 108,265,753, 229,911,131 and 269,037,736. These are first-scan jobs on three cases. Two repetitions do not provide a hardware-wide performance bound.

The real background A06 runs used each configuration twice, reversing order on the second pass. All solves converged. All 908 control periods met 100 ms, with maximum response 46.824 ms.

| Background solver | Threads | First job finished, s | First finite query, simulation s | Outcome over two runs |
|---|---:|---:|---:|---|
| Original Numba queue | 1 | 10.31–10.36 | No query before termination | 2 collisions |
| Original Numba queue | 4 | 5.18–5.20 | 5.2 | 2 collisions |
| Packed queue | 1 | 8.26–8.38 | 8.3–8.4 | 2 collisions |
| Packed queue | 4 | 3.36–3.38 | 3.4 | 2 arrivals |

Packed with four threads reached the goal at about 19.74 s wall time in both runs. Its per-run p95 response was 43.55–43.95 ms, compared with 30.77–31.95 ms for the other configurations. Faster background work still creates contention. Publication, future snapshots and trajectories vary with wall-clock scheduling. The synchronous version of this same case collided, so immediate publication is not a monotone safety improvement. This pilot supports the optimization and records a useful timing-dependent outcome. It does not establish the same effect across all cases or isolate the causal publication.

The existing deterministic delay model depends on node visits and grid size, which the packed implementation preserves. Its coefficients must be remeasured before using that model to predict this optimization. Do not scale the model by the observed ratio and call that a hardware result. Keep packed opt-in, retain global CFL and preserve the original A2 data.

## P1 · Burger failure audit

[The offline audit](../nav_core/benchmarks/a_burger.py) selects all 11 original delayed M5 Burger collisions, including three different controllers on A01. The same scenarios with synchronous publication recovered only A02 pursuit. This selected cohort cannot measure regressions among arrivals.

![Burger, full-turn alternatives on A05 and A12](figures/experiment_a_orbit.png)

For constant speed v = 0.1 m/s and maximum turn rate 1 rad/s, the centre follows a circle of radius R = 0.1 m. The body radius r = 0.124 m exceeds R. A full maximum turn therefore sweeps the disk of radius R + r = 0.224 m centred R to the left or right of the axle. At each control tick, measure the distance from each circle centre to the physical boxes and subtract 0.224 m. Positive clearance proves that holding that turn indefinitely avoids all static obstacles. Losing both circles does not exclude another evasive trajectory. A safe circle alone does not reach the goal.

The diagnostic finds the last tick with such an orbit on each original trajectory. It replays scans and FIFO publications, verifies h and the applied controls, then compares the four 50 ms substeps on the same observed field. The physical map and retrospective timing are used only for offline analysis.

At the last orbit tick, six traces passed all four strict CBF checks on both the selected controls and the full-turn alternative. In these six, the filter preferred the control closest to the nominal. In four other traces the selected path had failed substeps and the orbit also violated at least one predicted step. A12 local MPPI was the exception. The selected sequence ran into infeasibility even though committing to the left turn for the whole period passed all four checks. The greedy substep policy does not search over entire sequences. In all 11 cases, the current h differed from the preceding scene queried at this same state by less than 0.008 mm at that tick. This check cannot exclude earlier geometry errors.

For example, at 2.0 s in A05 pursuit, h was +11.79 mm. The actual four commands ended at +5.58 mm and passed the local constraint. The best remaining full-circle clearance fell from +11.92 to −0.12 mm. Turning right at −1 rad/s throughout would have left h at +7.80 mm and preserved that orbit. At 3.8 s the physical witness certified joint blockage. Collision followed at 4.575 s.

| Retrospective probe on the same 11 failures | Reached | Collided |
|---|---:|---:|
| Immediate publication | 1 | 10 |
| Force the physical orbit direction for 0.2 s, then resume delayed M5 | 1 | 10 |
| Hold that direction for 1.6 s (about 92°), then resume delayed M5 | 10 | 1 |

The controller, map and seed are unchanged before intervention. The probes override M5, including when it disagrees, and keep the normal shifted MPPI plan. The remaining A05 local MPPI collision occurred at 19.25 s. Neither the physical direction nor the retrospectively chosen time is available online. This selected diagnostic supports investigating sustained steering and recursive feasibility. It supplies no deployable success rate or safety guarantee.

## Reproduction

Start from the completed [A2 baseline](42_experiment_a.md#repeat-locally) and its raw traces. Reuse its environment, path and single-thread exports. For timing, run sequentially after the batches finish. Use a fresh directory for revised solvers.

```bash
# From nav_core, using the A2 output folder
out=outputs/experiment_a
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python -m benchmarks.a_sync "$out" --workers 9
python -m benchmarks.a_sync_report "$out"
NUMBA_NUM_THREADS=4 python -m benchmarks.a_speed "$out/speed.json"
NUMBA_NUM_THREADS=4 python -m benchmarks.a_speed "$out/paced.json" --cases A06 --paced
python -m benchmarks.a_burger "$out" --workers 4
python -m benchmarks.a_orbit_plot "$out" "$out/orbit.png"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
NUMBA_NUM_THREADS=4 python -m pytest -q --noconftest ../fast-brt/tests/test_corner_packed.py
```
