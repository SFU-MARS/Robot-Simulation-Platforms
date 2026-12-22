# 41 · Forward-only QBot | Why a corrected corner can still lead to contact

[Benchmark and settings](40_forward_benchmark.md) · [Collision evidence](../nav_core/benchmarks/results/forward_43/leak_evidence.json) · [Matched work](../nav_core/benchmarks/results/forward_43/matched_work.json) · [Corner suite](../nav_core/benchmarks/results/forward_43/corner_suite.json)

Use the same seed-43 scenarios, accumulated LiDAR map, inward placement, 6 cm fit tolerance with short-face support, unknown occupied, primitive extension, γ = 0.2 and **shifted MPPI**. M4 projects the nominal controls using the primitive union. M5 also reads the local correction with window extension. The extra analyses below use ground truth offline only.

## How the online update works

1. The [mapping adapter](../nav_core/nav_core/safety/scene.py) inflates observed obstacles for the 285 mm footprint, extracts faces and places rectangles. The [corner detector](../fast-brt/fast_brt/corner.py) tests the shortest distance between every pair of finite free-facing segments. A distance ≤ 0.3 model units (0.48 m) admits touching, crossing, close parallel and convex pairs too. This is a broad candidate test. A geometric corner alone cannot establish a leak.
2. Cost grouping greedily merges nearby candidates when one XY grid is cheaper. Obstacle-only pairs and faces remain in the PDE after grouping. Unknown frontiers still enter the base HJ query. A distant window is skipped beyond its half-width plus the primitive reach in the infinity norm. The matched slot reuses a solution if clipped segments still match within 1.5 map cells (6 cm). The benchmark uses FIFO, without distance or deadline priority.
3. In model units, 1 length unit is 1.6 m and 1 time unit is 2 s. The original reversible QBot sizes and seeds from 1.5 times braking distance, 0.6. The positive floor adds travel after braking. The [sizing calculation](40_forward_benchmark.md) gives 0.8, plus 0.8 padding for a minimum half-width of 1.6. Only the forward seed radius uses the whole primitive reach of 1.6. The query inset excludes 0.6 at each edge, with a continuous surrogate through the padding.
4. On the local grid (8 cm, 11 speeds, 30 headings), initialize from the current U = minᵢ Vᵢ. For each pair, seed free cells within the radius, in front of at least one face, where |ℓᵢ − ℓⱼ| < 1.5 √α Δx. Include all speeds and headings and dilate once. Freeze occupied cells and two exterior XY layers. Run stationary Jacobi sweeps with global CFL, requeuing neighbors of changes over 10⁻⁴. The forward cap is 8,000 sweeps. Active-set warm start prioritizes old correction sites within the new queue. It imports no old values.
5. Delayed simulation computes a result but exposes it only at its modeled FIFO ready time. Until then M5 may use a previous solution or only U. Actual background execution uses thread mode. Sync publishes immediately in simulation time while preserving the 6 cm reuse rule. A fresh snapshot instead discards all slots. These experiments do not establish hardware latency.

### Three different clocks

| M5 batch, 120 each | Episodes with solves | Solves | Median updates / solve | Median modeled service | Median submit → ready | Median batch wall / solve | Total modeled service / control tick |
|---|---:|---:|---:|---:|---:|---:|---:|
| Reversible, mean | 120 | 746 | 33.44 M | 2.01 s | 2.15 s | 2.72 s | 72 ms |
| Forward, mean | 120 | 342 | 132.02 M | 5.42 s | 6.26 s | 7.91 s | 152 ms |
| Forward, shifted | 120 | 329 | 131.69 M | 5.43 s | 6.15 s | 8.81 s | 160 ms |

The old [amortized result](16_safety_conditions.md) averaged over many ticks without a solve. An average below 100 ms can coexist with seconds of latency per window. The model uses historical coefficients and the wall times include batch contention. A slot with a pending FIFO job cannot launch another for every geometry change. Job volume also depends on trajectory length. Only 99/120 scenarios share pose, goal and seeds across dynamics.

On six matched development scans, keep faces, XY lattice, window, 11 speeds, 30 headings and sweep cap fixed. All 24 solves converged. Median point updates for radius 0.6 → 1.6 were **27.91 → 28.70 M** on the reversible table and **124.72 → 126.10 M** on the forward table. At 1.6, median sweeps rose from 980.5 to 1,612 across models. The velocity domain, grid spacing in velocity, dynamics and V₀ change together. Most extra work persists even with the smaller seed. The stationary correction can propagate well past its seed.

## P0 · Which M4 collisions involve a leak?

For the same initial state and horizon, a physical leak means each obstacle separately admits an avoiding control history, while no single history avoids their union. A primitive estimate can also be wrong for just one obstacle. We test the geometry independently of h.

At **all 12** M4 impacts, a joint obstruction appeared earlier on the trajectory. At the first certified obstruction, all speeds were 0.1 m/s, hence a 0.2 m minimum turning radius. **11/12** still had positive h₄ and positive best CBF slack. In 064, h₄ was already −4.68 mm. All 12 had an earlier or concurrent positive-h₄ joint obstruction on the fitted obstacle rectangles. For 064 this occurred at 6.7–7.7 s, before the ground-truth test at 7.9 s. These are within-trajectory findings. They do not imply 12 preventable collisions.

| ID | First physical joint obstruction (s) | h₄ there (mm) | h₄ → fresh h₅ one tick earlier (mm) | First delayed action change (s) |
|---|---:|---:|---:|---:|
| 011 | 9.2 | 54.0 | 63.2 → −13.0 | 6.5 |
| 027 | 2.7 | 30.1 | 36.2 → −12.8 | 3.3 |
| 043 | 17.7 | 45.8 | 46.2 → −12.6 | none |
| 059 | 0.9 | 7.8 | 9.3 → −42.5 | none |
| 064 | 7.9 | −4.7 | −2.3 → −63.9 | 8.5 |
| 068 | 16.7 | 36.6 | 44.0 → −8.8 | 15.7 |
| 071 | 23.1 | 50.7 | 59.0 → −12.8 | none |
| 080 | 12.6 | 35.8 | 43.0 → −11.7 | 10.7 |
| 092 | 21.7 | 46.4 | 48.1 → −13.9 | 19.7 |
| 105 | 11.1 | 47.9 | 54.0 → −11.0 | 9.9 |
| 108 | 22.5 | 47.1 | 52.0 → −12.3 | 20.6 |
| 115 | 3.5 | 40.5 | 47.7 → −12.4 | 2.9 |

Seven delayed pairs already differed before the M4 obstruction, two first changed afterwards and three never changed. Once controls differ the obstruction time belongs to M4 alone. Fresh M5 changed all 12 commands at the selected earlier snapshots. The first certified time is an upper bound on onset. A preceding tick can already be too late.

![Two incompatible turns and the fitted obstacle geometry](figures/forward_027.png)

### Independent checks and limits

[Geometry test](../nav_core/benchmarks/forward_leak.py) · [Scan replay](../nav_core/benchmarks/forward_evidence.py)

Let s point along the initial heading. For t < π/(2ωₘₐₓ), any admissible trajectory has positive forward projection. Its speed is at least the maximum-braking profile, and cos(Δθ) ≥ cos(ωₘₐₓ t). It reaches each projected distance s no later than the braking, maximum-turn arc. At that distance its absolute lateral slope is bounded by tan(ωₘₐₓ t_arc(s)). Integrating bounds every crossing between the two extreme arcs. A section fully inside the inflated union blocks every trajectory. A single convex obstacle suffices if it contains both endpoints. Otherwise check 129 points with a half-spacing signed-distance allowance. For inward rectangles meeting only at a shared front vertex, split there and check both convex halves, treating coincident vertices within 10⁻¹² m as one. Ten of the 11 matching fitted cases use this convention. The physical check needs no endpoint snapping.

Check extreme paths every 10 ms through 3.14 s with a half-sample travel allowance. Separately verify that each physical obstacle admits a collision-free trajectory over 3.2 s using 41 constant yaw rates with maximum braking at 5 ms intervals. Failure to find a path alone proves nothing. The sufficient obstruction test can miss later traps. All 12 physical witnesses passed both checks.

At the preceding M4 snapshot, compare fresh repair to a full-grid BRT initialized directly from the union terminal field, with no V₀, seed, slot or stationary stopping rule. Center the 73×73×11×30 grid at the query, use 0.05 model spacing and 1.6 model time units, rounding up to a CFL step. Recompute speed derivative bounds each sweep, taking min(previous, terminal, Euler step). The stencil is shared with fast-brt. Both the true inflated signed distance and the fitted obstacle-only rectangular field gave negative values in all 12 checks. Only signs are comparable. This finite-resolution calculation is supporting evidence, not an exact reference or the unconstrained Euler variant of direct_solve.

## P1 · Zero publication delay

[Selected pilot](../nav_core/benchmarks/results/forward_43/sync_pilot.json) covers the 12 M4 collisions plus the delayed regression 003. Sync recovered 011, 059 and 064 and retained arrival in 003. Nine collisions remained. The first certified obstruction was joint in 043, 068, 071, 092 and 108, and single-obstacle in 027, 080, 105 and 115. One tick earlier, eight of nine already had negative h₅ and negative best slack. These are selected failures. Evaluate net outcomes over all 120 below.

[068 replay](../nav_core/benchmarks/results/forward_43/sync_reuse.json) reproduced every command and margin from the last solve at 11.8 s. A fresh solve at 16.7 and 16.8 s gave the same h and commands as reuse. At 16.7 s, h was +0.77 mm with +0.013 mm best slack. At the physical joint obstruction at 16.8 s, h was still +0.59 mm but best slack was −0.235 mm. The full grid gave a negative sign for true geometry and a positive sign for the fitted field despite the shared-vertex obstruction. This isolates a false-safe sign even without publication delay or reuse. It leaves the contributions of fitting, discretization and interpolation unresolved.

[All 120 paired traces](../nav_core/benchmarks/results/forward_43/attribution.json) were checked for initial state, controls, plant transitions, terminal events and minimum clearance. The pilot records agree exactly with their entries in the full report.

| Shifted MPPI | Reached | Collision | Timeout | Cases with an action change vs M4 | Window solves |
|---|---:|---:|---:|---:|---:|
| M4 | 108 | 12 | 0 | — | 0 |
| M5 delayed FIFO | 108 | 12 | 0 | 26 | 329 |
| M5 sync | 110 | 10 | 0 | 73 | 6,153 |

Relative to M4, sync had 107 joint arrivals, nine joint collisions, three recoveries (011, 059, 064) and one regression (112). The observed net gain is two arrivals, with only four discordant cases (two-sided exact McNemar p = 0.625). Delayed recovered 011 and lost 003. Faster publication also changes which geometries get solved and the later scans, so the comparison measures the entire scheduling change. It gives no monotonicity or real-time guarantee.

In 112, M4 arrived at 7.89 s through the 0.70 m gap. Delayed also arrived. Sync had 20 converged solves. At 3.8 s, h dropped from 32.27 to 5.67 mm on the common state. The second substep changed from −0.308 to −0.125 rad/s. At 3.9 s the CBF became infeasible. The robot later moved away from the goal and entered a joint obstruction at 21.3 s before contact at 22.55 s. This trace identifies the first change without establishing that it alone caused contact.

**Compute caveat.** Sync solved a median 41.5 windows per episode. Across 13,590 control periods, 6,223 exceeded 100 ms of wall time in the parallel experiment. The frozen 8,000-sweep cap was reached by 23/6,153 windows in 045, 050, 051, 055, 065 and 073. All six arrived in every arm. Excluding them leaves 12, 12 and 10 collisions on 114 pairs. Repeated runs of 045, 050 and 051 had identical trajectories and controls. Capped solves remain flagged in the results. No delayed solve hit the cap.

![Millimetre-scale divergence and signed footprint clearance](figures/forward_003.png)

In 003, M4 and delayed M5 share the state and proposal through 5.10 s. Both are infeasible. The selected ω flips from −0.5 to +0.5 rad/s with a 5.1 s old window. A same-scan solve selects −0.5. At 5.66 s their centers differ by 15.58 mm. True clearance is +13.74 versus −0.41 mm. M4 arrives at 16.40 s. Sync M5 diverges from the start and arrives at 8.32 s with 95.95 mm minimum clearance. This separate run cannot isolate one command as the entire cause.

**Why h₅ ≤ h₄ does not order closed-loop outcomes.** For a shared state and scene, write h₅ = h₄ − δ. The CBF slack changes by 0.8 δ(x) − δ(x⁺), of either sign. The implemented filter maximizes successor h when all candidates fail. In [sync 027](../nav_core/benchmarks/results/forward_43/sync_turn.json), h = −11.29 mm at 2.15 s. Straight for 50 ms scores −13.46 mm versus −13.84 mm for continued maximum left turn. Straight leaves a certified single-wall obstruction. Continued turning admits a 3.2 s escape with sampled minimum clearance 2.22 mm, at least 1.72 mm including inter-sample travel. This establishes a short escape, with no claim of eventual arrival.

## P2 · Targeted corner states

[Suite generator](../nav_core/benchmarks/forward_corners.py). Four fixed, already-inflated layouts, 45 positions from 65 to 505 mm at 10 mm increments and four speeds (0.1, 0.2, 0.4, 0.6 m/s). Approach L and U on the diagonal at −135°. The offset leaves both faces 40 mm short of their intersection. The 360 mm parallel corridor uses a straight centerline heading. These are 720 static queries independent of MPPI, scan fitting and queueing. L and U share local geometry. Counts are correlated.

| Layout | Joint traps | Detected by M4 / fresh M5 / full grid | Witnessed 3.14 s escapes | Negative h on escapes, M4 / fresh M5 / full grid |
|---|---:|---:|---:|---:|
| L | 34 | 0 / 34 / 34 | 90 | 0 / 29 / 10 |
| U | 34 | 0 / 34 / 34 | 90 | 0 / 43 / 10 |
| Offset ends | 0 | — | 180 | 0 / 72 / 33 |
| Parallel corridor | 0 | — | 180 | 0 / 0 / 0 |

Each L and U also has 21 single-obstacle and 35 unresolved samples. The escape test covers 3.14 s, the full grid approximately 3.2 s and local update is stationary. A negative value on the short escape set signals possible conservatism, without establishing an infinite-horizon error. Prioritize the observed loss of a viable turn after infeasibility and delayed publication separately. Keep the controller and production defaults fixed during attribution.

## Reproduction

First generate the [shifted and mean logs](40_forward_benchmark.md#reproduction) and the sibling [replication_43/qbot_common logs](37_replication.md). Use the same environment and one Numba thread per worker. The sync runner validates completed episodes before reusing them. Use a new output root if the solver, profile or table changes.

```bash
cd nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
out=outputs/forward_43
python -m benchmarks.forward_work "$out" --workers 2 > "$out/work.json"
python -m benchmarks.forward_leak "$out" --workers 3
python -m benchmarks.forward_evidence "$out" > "$out/evidence.json"
python -m benchmarks.forward_sync "$out" --workers 7
python -m benchmarks.forward_turn "$out" > "$out/turn.json"
python -m benchmarks.forward_reuse "$out" > "$out/reuse.json"
python -m benchmarks.forward_attribution "$out" --pilot-only > "$out/pilot.json"
python -m benchmarks.forward_sync "$out" --all --workers 9
python -m benchmarks.forward_attribution "$out" > "$out/attribution.json"
python -m benchmarks.forward_corners --workers 2 > "$out/corners.json"
python -m benchmarks.forward_detail "$out" ../docs/figures
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
