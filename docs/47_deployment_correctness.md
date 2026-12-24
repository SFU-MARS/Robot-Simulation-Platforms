# 47 Deployment correctness: from theoretical conditions to the online implementation

Updated: 2026-12-22.

**P1 follow-up:** [48](48_stopping_reactivation.md) implements residual-checked stopping and reactivation. The P0-only residual table below is historical; all four windows now pass the stated residual tolerance, while physical-reference misses remain. Keep the two stages separate.

This document records five concerns, the first runtime fix, and acceptance criteria for the remaining work. **Primitive = V₀**; `U_raw = min_i V_i` is the placed/interpolated union queried on a window; `ell = min_i ell_i` is the terminal field of those same placed rectangles; `J` is the stationary limit of complete terminal-start iteration for a specified grid, operator and boundary. It is not automatically continuous physical-world ground truth.

## 1. Findings and status

| Concern | Finding | Status |
|---|---|---|
| Positive primitive union violates initialization ordering | **Positive values are normal; `U_raw > ell` violates the upper bound.** Some `ell<=0` nodes had positive values and were frozen | P0 initialization fixed; four snapshots and A15 checked; lower bound remains unproved |
| Windows omit required updates | **Complete coverage is not guaranteed.** However, all inspected physical-reference misses in A04/A05/A06 are inside the usable window | P1: isolate operator, residual, boundary and resolution with frozen geometry |
| Unknown frontier blocks a feasible passage | One A15 negative band comes from frontier and another from fitting; a later M5 closure persists without frontier | P2: isolated policy comparison before changing the default |
| Detection jumps; unchanged obstacles keep updating | Fitting/split/merge can change geometry; there is no permanent “fully detected” state. Cache reuse avoids PDE solves when its conditions hold, but detection still runs | P3: geometry revision, reuse and publication consistency |
| Detection/placement covers every detected obstacle | No end-to-end guarantee currently establishes this; local contour support does not prove containment by finite rectangles | P4: define the coverage target, then trade boundary count against cost |

These are gaps between a **conditional theorem and its deployment**. Correctness under stated hypotheses does not show that current M5 satisfies those hypotheses, and one initialization fix does not establish navigation safety.

## 2. P0: make the initializer compatible with the terminal

### 2.1 Positivity and ordering are different

For example, `J=-0.1, U_raw=0.1, ell=0.2` satisfies `J<=U_raw<=ell` despite positive `U_raw`. Local update may need to propagate a reduction there. Conversely, `ell=-0.01, U_raw=0.002` violates the upper bound; offline primitive convergence cannot justify ignoring it.

See [13 §13.4](13_online_local_update.md) and [46 §17](46_candidate_windows.md) for the conditional theorem. Offline table convergence does not automatically preserve ordering through rotation, transfer and interpolation. Directly evaluated terminal geometry and interpolated finite-grid values can disagree.

Previously, `solve_window` queried `U_raw` and froze `ell<=0` nodes at that value. An initially positive obstacle node could never be corrected by the active queue. Increasing the sweep cap, enlarging seeds or waiting for asynchronous publication cannot fix that frozen node.

### 2.2 Runtime change

In [`fast_brt.corner.solve_window`](../fast-brt/fast_brt/corner.py), after evaluating `ell` and before freezing nodes or computing 4D derivative bounds:

```python
# active_set / cold: U is the fresh primitive union.
# legacy value mode: the historical-value cap has already been applied.
np.minimum(U, ell, out=U)  # W0 = min(U, ell)
```

`active_set` still uses historical activity only to prioritize seeds; `cold` ignores history; legacy `value` still applies its historical-value minimum first. The terminal cap covers all three modes and NumPy/Numba/packed backends. No epsilon, candidate/grid/window-size change, unknown-policy change, MPPI change or scheduling change was introduced.

This enforces **`W0<=ell` on the current window's native grid**, preserved by descending updates. If both `J<=U` and `J<=ell` already hold, it preserves `J<=W0`. It cannot restore an initializer already below J, prove the frozen obstacle-interior values equal the stationary solution, or establish the same property for query extensions, uncomputed regions or stale windows under new geometry.

### 2.3 Paired regression on four real snapshots

Detection, geometry, grid, seeds, tolerance and sweep cap are held fixed. Only local windows are recomputed; reference fields and original gallery arrays are unchanged. Full results: [a1_terminal_cap.json](../nav_core/benchmarks/results/experiment_a/a1_terminal_cap.json).

| Case | Original `count(U_raw-ell>1e-4)` | Positive frozen obstacle nodes, before → after | Physical-reference `miss`, before → after | `extra`, before → after |
|---|---:|---:|---:|---:|
| Burger A09 | 1,911 | **31 → 0** | 196 → 193 | 2,583 → 2,583 |
| forward-only QBot A04 | 82,533 | **483 → 0** | 378 → 371 | 7,532 → 7,544 |
| forward-only QBot A05 | 70,714 | 0 → 0 | 320 → 319 | 3,157 → 3,159 |
| forward-only QBot A06 | 76,298 | **135 → 0** | 102 → 102 | 5,265 → 5,265 |

All four have **zero `count(W0>ell)`**. Final scene queries at the original suspect nodes also retain no strictly positive values, including an additional `>1e-10` check. Frozen counts cover the full PDE state grid; they must not be added to the heading/speed-slice miss counts.

The right-hand columns count **sign disagreements at discrete state samples**:

```text
miss  = count(mask AND V_method >= 0 AND V_reference < 0)
extra = count(mask AND V_method < 0 AND V_reference >= 0)
mask  = physical C-space clearance > 0 AND approach side
```

The approach side is `dot(xy-focus, initial_xy-focus)>=0`; samples use the case's initial heading/speed. The reference is the archived physical-obstacle numerical field, **not an analytic or certified ground truth**. These detected-geometry diagnostics neither replace the original ideal A1 totals nor count closed-loop collisions.

Substantial misses remain: P0 fixes a necessary local inconsistency, not every gap. Finite active queues, tolerance and initialization-dependent 4D bounds also mean the two final fields need not be pointwise ordered. The JSON records both increases and decreases; this is not simply a downward translation of every final value. The three QBot cases retain identical fixed bounds before/after, so a bounds change does not explain their differences in this run.

### 2.4 A15 negative control: enlargement alone is not success

With Burger A15's additional `+0.2 m` scan, identical default grid and obstacle-only queries:

| Quantity | Archived | After terminal cap |
|---|---:|---:|
| Centerline state margin at `s=-0.45 m` | −0.001408 m | −0.001425 m |
| `s` interval of entirely nonpositive sampled cross sections | `[-0.644,-0.301] m` | Same |
| Number of these discrete cross sections | 344 | 344 |

This state has an admissible straight-then-loiter witness with continuous clearance lower bound about **0.03259 m**; see [45 §7](45_a1_reference_audit.md) for that witness and grid refinement. P0 does not remove the false positive and slightly lowers its margin. Subsequent evaluation must check **misses and known feasible witnesses**, not only enlarge the negative set.

## 3. P1: separate window coverage from numerical errors inside it

Candidates are geometric heuristics: nearby face segments form pairs, then groups form windows. Seeds lie within corner reach, in at least one face's free side, and in a terminal switching band. They are broadcast across heading/speed and dilated once. Reach is the initial activation radius, not a hard propagation cutoff; however, outer XY layers and obstacle interiors remain frozen. Worked examples are in [46](46_candidate_windows.md).

Three conditions remain unverified: all necessary interactions produce candidates; every required residual component is activated or reactivated; fixed boundaries do not contaminate the required query region. `stats.converged` currently means that the active queue stopped, not that a full-domain residual check passed.

**The first post-P0 P1 check is complete:** an independent NumPy stencil scans whole-window unfrozen nodes, matching each solve's 4D fixed bounds, and computes `r=W-min(W,ell,S_h(W))`. All four runs return `converged=True`, but retain:

| Case | `count(r>1e-4)`, before → after | Post-fix `max(r)`, raw value units |
|---|---:|---:|
| Burger A09 | 1,126 → **1,118** | 0.006567 |
| forward-only QBot A04 | 44,671 → **41,962** | 0.009180 |
| forward-only QBot A05 | 42,127 → **44,445** | 0.007632 |
| forward-only QBot A06 | 41,044 → **47,005** | 0.012420 |

This residual includes one pseudo-time increment; it is **not metres, residual/dt or value error to the correct BRT**. Frozen obstacle/outer nodes are excluded; their terminal consistency was checked separately in P0. Positive residual confirms that queue completion does not establish a whole-window fixed point, but does not attribute all physical-reference misses. P1 therefore prioritizes stopping/reactivation before window-size changes.

Existing counterchecks matter:

- All inspected QBot A04/A05/A06 physical-reference misses are **inside** the usable inset. Enlarging half-width by `1 model unit = 1.6 m` did not reduce them. Burger A09's `0.1 m` enlargement did not reduce physical-reference misses, although same-rectangle misses fell from 37 to 19.
- Additional residual reactivation of the archived fields barely changed physical misses: `196→196, 378→375, 320→320, 102→102`. Enlarging the active set is not an established general fix.
- Refining XY or heading resolution improves A15's closure. The default Burger local grid has only 30 headings while its primitive table has 60. QBot has coarser physical XY spacing and coupled speed/spatial/heading transport, not independent 3D slices.

**Next sequence:** build on the residual check above by aligning a full-update reference with the same rectangle terminal, grid, numerical operator (including 4D fixed bounds) and boundary; then vary seeds, reactivation, domain/padding and resolution separately. Compare value error, miss, extra, witness margin, time and node count. Isolate discrete solver errors before comparing with physical-obstacle references, so geometry error is not misattributed to the solver.

**Acceptance:** state whether residual and boundary conditions hold for the selected discrete problem and attribute the remaining disagreement. Retain the A15 feasible witness. Finite-tolerance experimental agreement is not a global convergence or continuous safety proof. Earlier expansion/refinement controls predate P0 and need checking under the new initializer.

## 4. P2: decide unknown-frontier policy with isolated controls

`unknown=occupied` represents unknown boundaries through **frontier primitives**, not by assigning every unknown state a negative value. With `corner_frontier=False`, frontier faces are excluded from local PDE pairs/terminals, but grouping currently occurs before their removal, so they can still change window centers/sizes.

In A15's initial scan, frontier alone creates the negative band `s∈[-0.314,-0.243] m`; removing it helps. Fitted rectangles separately intrude on the entrance centerline, and after an additional scan M5 still closes the passage **without frontier**, as in §2.4. Thus unknown-free alone is not an established A15 fix.

Run two distinct controls: remove only the query's frontier contribution while freezing detected rectangles/windows to isolate attribution; then run the actual `unknown=free` pipeline with matched scans, seeds and controller, allowing its grouping to change. Include A15 and forward-only blind corners; record false blockage, misses, physical collisions, interventions, deadlines and solve cost. Decide the default from paired evidence.

`unknown=free` means **no obstacle constraint is imposed on unobserved space**, not that it is known clear. Sensing range, occlusion, speed and update delay must be evaluated together for dynamics that cannot stop. The current default is retained; no new planner setting was added.

## 5. P3: geometry updates and reuse do not mean a PDE solve every frame

[`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) extracts geometry from the accumulated map every cycle and calls [`ObstacleTracker.update`](../nav_core/nav_core/mapping/tracking.py). The tracker maintains IDs and reports tolerance-based events, but returns the newly fitted faces. **No `updated` event does not mean identical geometry.**

With an identical categorical map and fitting settings, deterministic obstacle extraction should not change physical-obstacle faces merely because robot pose changes. Nearby window selection can change, and additional observation changes frontier/fitting. Hit/pass-ratio occupancy is not occupied-only monotonic growth: static physical obstacles do not imply nested occupancy or fitted rectangles. Split/merge, short-face removal and recomputed junctions can make `ell` and `U_raw` jump.

The cache matches window centers and compares clipped face segments using sampled bidirectional distances, with default `corner_reuse=1.5 map cells`. A compatible existing result is reused without a PDE solve. Otherwise work is queued, and an old window may still be queried while waiting. Leaving the nearby slot set and returning can trigger recomputation even for unchanged obstacles. This is neither a permanent per-obstacle cache nor a full rectangle-terminal equivalence test.

**Planned:** first add an identical-map regression asserting identical geometry and no extra solve. Then track geometry revisions including rectangle dimensions/normals, grid and dynamics/operator settings; distinguish identical, approximate reuse, stale and pending results. Publication must check result-revision compatibility with current geometry. Measure `Δell / ΔU / Δh` on fixed probe states before considering hysteresis; suppressing tracker events alone is insufficient.

**Acceptance:** explain request/reuse/publication behavior for exact repeats, small contour growth, split/merge, leaving and returning, and geometry changes during computation. Do not reduce update counts by prematurely freezing partially observed obstacles.

## 6. P4: define coverage before choosing the number of boundaries

Distinguish LiDAR hits, observed occupied cells, physical obstacles, footprint-inflated C-space sets, fitted faces, placed rectangles and dynamic BRTs. Support shifts in [`_run_faces` / `extract_obstacles`](../nav_core/nav_core/mapping/obstacles.py) constrain contour samples assigned to a face; finite endpoints, minimum length, junctions and inward rectangle thickness still need checking. **A one-sided supporting line enclosing samples does not prove that finite rectangles cover the entire occupied-cell footprint expansion.**

The first coverage target is `O_known ⊕ robot_disk`, where `O_known` is the union of complete observed occupied cells. Keep simulator physical geometry as a separate error diagnostic. Finite LiDAR scans cannot establish coverage of arbitrary unobserved physical geometry.

On frozen A1 snapshots and sequential scans, jointly record uncovered area/maximum gap, overcoverage, feasible connectivity, face count, candidate/window count, PDE nodes/time, miss/extra and revision jumps. Then compare fitting tolerance, short-face support and boundary simplification rather than minimizing face count alone.

A guarantee for **every position** in represented geometry needs a containment check, such as conservative polygon/cell coverage or a distance certificate with an error bound. More grid samples provide empirical evidence. Even certified geometry coverage would not replace the `J<=W0`, local-update equivalence or sampled-data HJ-CBF arguments.

## 7. Reproduction and validation scope

The new [`a1_terminal_cap.py`](../nav_core/benchmarks/a1_terminal_cap.py) diagnostic requires the saved local `nav_core/outputs/experiment_a1_audit/` and `experiment_a1_overlay/` arrays and installed Burger/forward-only QBot primitives. It checks reconstructed raw initializers and terminals pointwise against the archives before recomputing local windows. Results contain input/source SHA256 values, and historical-array hashes are checked before and after execution.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_terminal_cap

PYTHONPATH=.:../fast-brt NAV_CORE_REQUIRE_V0=1 NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m pytest -q \
  tests/test_safety.py tests/test_warm_start.py tests/test_forward_study.py \
  tests/test_window_boundary.py tests/test_primitive_extension.py

cd ../fast-brt
PYTHONPATH=. NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  tests/test_corner.py tests/test_corner_packed.py tests/test_query.py
```

Results: **51 navigation tests passed; 59 fast-brt tests passed and 4 ODP reference tests skipped**. New parametrized regressions cover 3D/4D, NumPy/Numba/packed, cold/active_set/value, including zero-sweep terminal compatibility, frozen nodes and already-compatible input preservation.

The gallery, original ideal A1 and A2 remain pre-fix historical results. This change does not rerun the full benchmark or update Overleaf figures. New arrays are in `outputs/experiment_a1_terminal_cap/` with a separate JSON summary; historical navigation outcomes must not be presented as post-fix results before P1 validation.
