# A1 reference, counting protocol and detected-geometry local-update audit

Updated: 2026-12-23

## Separate finite-horizon pilot completed

Primary A1 no longer computes stationary physical references; see [49 §9.12](49_theory_first_a1.md). The independent pilot uses [physical_reference.yaml](../nav_core/benchmarks/physical_reference.yaml) to solve a fixed-horizon field from complete physical geometry. Its results neither initialize the method nor serve as horizon-matched error comparisons with stationary method fields.

| Case | Horizon | XY refinement | Certified-safe straight witnesses | False-unsafe witnesses, coarse → fine | Two PDE solve times |
|---|---:|---|---:|---:|---:|
| Burger A15 | 2.0 s | 1 → 0.5 cm | 235 | 0 → 0 | 1.53 + 9.05 s |
| forward-only QBot A04 | 3.2 s | 8 → 4 cm | 120 | 0 → 0 | 6.17 + 39.79 s |
| forward-only QBot A16 | 3.2 s | 8 → 4 cm | 35 | **2 → 1** | 8.25 + 50.15 s |

Witness queries use fixed `17×17` world-coordinate positions plus the actual initial position, with the previously established A16 test point added there. Each case uses its actual initial heading/speed and zero controls. A 1-Lipschitz clearance bound verifies the whole finite-horizon trajectory. These are specific finite counterexample checks, **not full-state misclassification rates or new navigation cases**.

At 4 cm, the previous A16 witness now has value `+0.00128678`. Another point, `(0.229891, -0.231210) m`, still has value `−5.8873e-5`, despite a continuous clearance lower bound of **+0.0369865 m** along its entire 3.2 s straight trajectory. Independent evidence therefore confirms a false-unsafe classification even though the negative value is small. Fixing one point at 4 cm does not validate the entire reference.

Every case records `completed=true, accuracy_certified=false`. Even A15/A04, with no sign counterexamples in this witness set, retain discrepancies from admissible-trajectory value lower bounds. Two resolution levels do not establish a global convergence/error certificate. Further refinement, witness controls and domain checks belong to this separate diagnostic and must not block primary A1 again.

[Pilot summary](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/summary.json) · [Burger A15](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/burger_A15.png) · [QBot A04](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/qbot_forward_A04.png)

![A16 independent finite-horizon pilot](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/qbot_forward_A16.png)

## A16 physical-reference misclassification audit (2026-12-23)

**Confirmed: the archived blue physical numerical reference has a false-unsafe classification in A16 and cannot serve as exact physical ground truth. Controlled runs identify coarse spatial discretization / numerical diffusion as a key factor for this witness, beyond plotting, query interpolation or the speed ghost.** Earlier results below are retained, but physical-reference sign disagreements are not automatically true unsafe misses.

### Controls at the same state, geometry, domain and horizon

The test state is `(x,y,theta,v)=(0.304343,-0.390749,2.235041,0.758503)` in physical units. The 0.760 m gap and 0.570 m robot diameter leave **0.190 m** of center clearance width. The exact `a=omega=0` trajectory has continuous clearance at least **+0.0784173 m** throughout approximately **3.223820 s**, including room walls. Under the same distance encoding, the continuous value is therefore at least **+0.0490108**. This admissible-control lower bound does not depend on another PDE reference.

| Control | XY spacing | Heading / speed nodes | Value at test state |
|---|---:|---:|---:|
| Full legacy-kernel replay | 8 cm | 30 / 11 | −0.0185063 |
| Constrained speed stencil only | 8 cm | 30 / 11 | −0.0180907 |
| Theta refinement on corrected stencil | 8 cm | 60 / 11 | −0.0139170 |
| Speed refinement on corrected stencil | 8 cm | 30 / 21 | −0.0189162 |
| XY refinement on corrected stencil | **4 cm** | 30 / 11 | **+0.00123492** |
| Keep 8 cm; match the 4 cm run's time step | 8 cm | 30 / 11 | −0.0180553 |

Spatial grids are nested with the same domain and origin. Refinement preserves the total horizon; float32 accumulation changes elapsed time by less than `1.4e-7 s`. The 4 cm and time-step-only controls have identical 200-step elapsed horizons, excluding a smaller `dt` alone as the explanation for the sign change. These are finite-horizon controls, not extra stationary sweeps.

Evidence:

- **Plot/replay:** the entire archived `301×301` display array is reproduced with maximum difference **0**. The negative value is stored numerical data, not a visual inference.
- **Initial geometry:** the exact terminal value is `+0.1843311`, versus coarse-grid terminal query `+0.1850671`; the point was not initially inside the obstacle.
- **Interpolation:** of the 16 PDE nodes contributing to this query, **10** have directly stored negative values despite positive-clearance straight witnesses, for both legacy and corrected kernels. Nodal errors exist before query interpolation.
- **Speed boundary:** correction raises the query by only about `4.16e-4` without fixing its sign. The previously identified speed ghost is real, but is not the main explanation here.
- **Kernel/precision/remote XY boundary:** an independent float64 vectorized stencil with fixed XY terminal data differs from the corrected float32 kernel with extrapolated XY boundaries by just **8.35e-12** at this query. This local control gives no evidence that kernel algebra or roundoff explains the `~1e-2` discrepancy; it is not a global boundary-equivalence claim.

### Why can the spatial grid fill a traversable passage with blue?

The first-order LF spatial contribution reduces to upwind neighbor mixing. For example, with `f_x>0`, its x contribution is `dt*f_x*(W[x+dx]-W[x])/dx`. At finite spacing, this introduces **numerical diffusion** as well as transport: neighboring low values can affect a state that has a precise safe trajectory. Here, the 19 cm net passage spans only **2.375 coarse 8 cm spacings**. Theta discretization also matters, but doubling theta resolution alone did not remove this misclassification.

**4 cm corrects this witness's sign; it does not establish reference accuracy.** Its `+0.00123492` is still below the independently established continuous-value lower bound `+0.0490108`, leaving at least approximately `0.04778` value discrepancy. A refined result is not automatically ground truth, and this counterexample does not prove the entire coarse BRT is a conservative outer approximation.

![A16 reference controlled audit](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/reference_audit.png)

### Consequences for A1 comparisons

Keep three questions separate:

1. `W_updated ≈ J_detected,h`: **discrete solver consistency** for identical detected rectangles, grid, operator, terminal and boundary. Existing max-certificate/full-min-update passes remain meaningful; the old physical-overlay counterexample does not directly invalidate them.
2. Signs of `J_detected,h` versus `J_physical,h`: geometry, encoding, boundary and both discretization errors contribute. These differences cannot all be assigned to detection or local-update faults.
3. `J_physical,h,T` versus the continuous physical BRT: requires independent trajectory witnesses and grid/time/domain checks. A16 disproves the archived reference's accuracy at this level.

**The new stationary physical overlays also had insufficiently prominent acceptance reporting.** At this audit snapshot, the new free-policy batch had completed 16 Burger and 11 forward-only QBot cases, all passing the same-detected-geometry solver checks. Burger physical references passed discrete convergence 16/16; QBot physical references passed **0/11**. QBot upper solves reached 30,000 sweeps with upper/lower bracket widths approximately `0.67–0.72`. These are not accepted stationary references. See [49](49_theory_first_a1.md) for live progress beyond this snapshot.

The publisher/renderer now withholds blue overlays when physical-reference acceptance fails and labels the figure **`Physical overlay WITHHELD`**. Those cases are excluded from accepted physical-reference count tables. Raw arrays and diagnostic counts remain available with explicit acceptance metadata. Categorical shading no longer interpolates class labels, avoiding a manufactured blue class-1 edge between classes 0 and 2. Historical figures are preserved.

Next, fix the physical-reference horizon and acceptance protocol, continue resolution/witness checks, then restore physical miss/extra interpretation. Merely increasing the stationary iteration budget does not fix continuum discretization error. Historical rectangle-A1 counts `13,954 → 16` / `3,083 → 27` remain reproducible discrete sign differences, not continuous safety evidence.

Reproduce from the repository root:

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a16_straight_witness
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a16_reference_audit
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a16_reference_audit
```

[Audit script](../nav_core/benchmarks/a16_reference_audit.py) · [Witness](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [XY refinement](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/audit_xy_half.json) · [Time-step control](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/audit_time_fine.json)

## Earlier audit retained below

**Follow-up:** the terminal-cap runtime fix and new paired regressions are recorded in [47](47_deployment_correctness.md). The fields, expansion/refinement controls and figures in this audit remain pre-fix archives.

This audit investigates **Burger A09 and forward-only QBot A04/A05/A06**, where M5 does not cover parts of the physical reference in the four-panel gallery. Original A1/A2 results, gallery fields and runtime defaults are preserved. Residual reactivation, window enlargement and reference refinement below are separate offline diagnostics.

## 1. Where the reference BRT comes from

**It is not analytic, not a new `optimized_dp`/ODP calculation, and not convergence-certified ground truth.** It is this repository's first-order full-grid Lax–Friedrichs HJ numerical reference. Knowing the physical geometry does not eliminate numerical error in its BRT.

| Reference | Terminal geometry | Purpose |
|---|---|---|
| Original A1 rectangle reference | Ideal scenario approach faces, converted to inward rectangles | Original `13,954 → 16` and `3,083 → 27` counts |
| Gallery physical reference | Complete physical boxes plus circular footprint, including room walls | Identical dashed teal contours in C/D |
| New detected-rectangle reference | Actual obstacle rectangles from the initial scan, excluding frontier rectangles | Hold detection fixed and inspect remaining differences on M5's modeled obstacle geometry |

The physical terminal field is

`ell_phys(x,y) = (min_box signed_distance((x,y), box) - footprint_radius) / model_length`,

broadcast over heading/speed nodes. Box signed distances are analytic; **propagating that field into a BRT is numerical**.

Both full-grid solvers start at `W^0 = ell` and update all grid nodes using

`W^(k+1) = min(W^k, ell, S_h(W^k))`.

`S_h` uses first-order one-sided differences, LF dissipation and a CFL time step, with avoidance convention `H(x,p)=max_u p·f(x,u)`. Burger state order is `(x,y,theta)`; the 4D PDE uses `(x,y,v,theta)`. Heading is periodic, XY uses the implemented extrapolated ghost values, and QBot acceleration respects speed limits.

Requested horizons are **2 s / 3.2 s** for Burger / forward-only QBot. The solvers take `ceil(T/dt)` steps. Initial XY spacings are **1 cm / 8 cm**, with 30 heading nodes and 11 speed nodes in 4D. Local update instead targets a stationary result. Different stopping targets mean `extra_negative` is not automatically an implementation error.

[3D solver and counts](../nav_core/benchmarks/a_values.py) · [4D solver](../nav_core/benchmarks/forward_leak.py) · [Gallery reference](../nav_core/benchmarks/a1_overlay.py)

Full-grid and local solvers share their underlying stencil/kernel. The original A1 can test initialization, restricted execution and composition differences, but is not an independent solver cross-check. An ODP comparison must align dynamics, geometry, terminal encoding, horizon, grid and boundary conventions.

## 2. Reproducing the original counts

All count fields for all 32 archived cases were recomputed from `values/*.npz` and match `a1.json`. The headline table sums only **A01–A12, the L-shaped cases**.

For each case:

1. Sample `61 × 61` XY positions around `focus`, with half-width 0.14 m for Burger and 0.72 m for QBot.
2. Query three headings, `rotation + pi + {-15°, 0°, +15°}`. These generally **differ from the initial heading**; QBot uses the initial speed.
3. Exclude points inside any ideal placed rectangle.
4. Compare primitive union, local update and the ideal-rectangle full-grid reference at each remaining state sample.

**Label: sign-disagreement counts on discrete state samples (reference-negative direction).**

`miss = count(mask AND V_method >= 0 AND V_reference < 0)`

`N_extra = sum(mask & (V_method < 0) & (V_ref >= 0))`

| A01–A12 | Valid states | Reference negative | Primitive miss → local-update miss | Primitive extra → local-update extra |
|---|---:|---:|---:|---:|
| Burger | 95,970 | 29,180 | 13,954 → 16 | 0 → 519 |
| forward-only QBot | 118,587 | 14,729 | 3,083 → 27 | 1,028 → 2,962 |

These correlated state samples are **not collision counts or area percentages**. No epsilon is applied, so signs very close to zero also contribute.

The four named cases originally had: Burger A09 **826 → 5**; QBot A04 **507 → 0**, A05 **120 → 0**, A06 **236 → 3**. Those counts do not describe the new gallery, whose geometry, reference geometry, heading, viewport and sampling differ.

## 3. Online detection and local PDE update

The complete code-level walkthrough, including every seed condition, grouping rule, radius, frozen boundary and stopping criterion, is in [Candidate corners and local windows](46_candidate_windows.md). It also lists the actual pairs and windows of these four cases. The current priority is to freeze detection and isolate local-update error.

### 3.1 LiDAR to primitive union

`scan + known pose → accumulated OccupancyGrid → occupied components / free-facing contours → enclosing fitted faces → footprint offset → inward rectangles → transformed V_0 → min_i V_i`.

Rays accumulate pass/hit evidence into FREE/OCCUPIED/UNKNOWN cells. The gallery has only a t=0 scan; online mapping continues accumulating scans. The detector extracts free-facing contours, simplifies and snaps corners, merges shallow turns, then shifts fitted lines outward to enclose their assigned observations. Circular-footprint offset and `short_face_support` follow. The frozen `face_tol_cells=1.5` means 3 cm for Burger and 6 cm for QBot.

Inward placement aligns a rectangle's free-facing edge with a detected C-space face. **Enclosing assigned boundary samples does not mean the rectangles cover the entire physical C-space obstacle.** Backsides, ends, thickness and unobserved geometry require separate inspection. With `unknown=occupied`, frontier primitives also enter the final union. Planner and filter unknown policies are independently configured; this audit concerns the filter field.

### 3.2 Selecting local-update windows

Selection is a **geometric candidate heuristic**, not a proof that leakage exists:

1. Pair placed free-facing segments within `gap=0.3 model units`: 3 cm for Burger, 48 cm for QBot. Touching, crossing and nearby faces qualify.
2. Group candidates using `cover` for Burger and `cost` for QBot; convex candidates are currently allowed.
3. Remove frontier pairs/faces from local solves, while retaining frontiers in the primitive union.
4. Process nearby windows that may affect the robot. Reuse a solved window while clipped face geometry stays within the reuse tolerance; otherwise submit a new solve.

[Candidate/window construction](../fast-brt/fast_brt/corner.py) · [Online filtering and scheduling](../nav_core/nav_core/safety/scene.py)

### 3.3 Solving and querying a window

Initialize `U=min_i V_i` from fresh primitive values and `ell=min_i ell_i` from the same window's rectangles. Initial active seeds lie in a face-pair switching band, `abs(ell_i-ell_j)<1.5*sqrt(alpha)*dx`, within corner reach and in front of at least one face, followed by stencil dilation.

Active Jacobi sweeps use `V_new=min(V_old,ell,S_h(V_old))`. Changes above `tol=1e-4` reactivate the node and its stencil neighbors. Rectangle interiors (`ell<=0`) and the outer two XY layers remain frozen. Active-set warm start only prioritizes fresh seeds; it does not inherit old value caps. The gallery's first snapshot has no previous window.

Termination is queue empty or a sweep cap: 2,000 for Burger and 8,000 for forward-only QBot. **Queue empty does not mean the full-window downward residual is below tolerance.**

Burger's standard half-width is 0.35 m, with a 0.23 m usable half-width. Positive-speed-floor braking heuristics and grouping size QBot windows; these are not certified stationary-BRT influence radii. The three audited QBot half-widths are 3.36–3.52 m, with usable half-widths 2.40–2.56 m.

Queries take the minimum of primitive margin and local-window margins. `window_extension` supplies a continuous surrogate outside the usable inset, not a PDE solve there. Gallery solves finish synchronously, so **A2 asynchronous publication delay cannot explain these gaps**.

## 4. Controlled case diagnostics

To examine the robot's approach side, this audit retains each gallery's `301 × 301` positions and actual initial heading/speed and uses

`physical_free & dot(xy-focus, start_xy-focus) >= 0`.

This reproducible **approach-side diagnostic mask** is not a safety criterion or replacement for the original A1 benchmark. Its counts must not be added to the original table. All corresponding physical-reference miss points lie in observed-FREE grid cells except one point in QBot A04. That does not imply the full physical obstacle relevant to future trajectories has been observed.

### 4.1 Fixed method fields, different numerical references

| Case | Physical ref: M4 → M5 miss | Rectangle ref: M5 miss | Half-XY physical ref: M5 miss | Half-XY rectangle ref: M5 miss |
|---|---:|---:|---:|---:|
| Burger A09 | 478 → 196 | 37 | 189 | 74 |
| forward-only QBot A04 | 1591 → 378 | 0 | 367 | 148 |
| forward-only QBot A05 | 727 → 320 | 17 | 351 | 132 |
| forward-only QBot A06 | 651 → 102 | 8 | 147 | 151 |

Only the reference XY grid is refined: Burger 1 → 0.5 cm, QBot 8 → 4 cm. Heading/speed nodes and gallery M4/M5 fields are unchanged. Counts depend materially on reference resolution, particularly for rectangle terminals. Zero misses against a coarse reference are not proof of exactness; the finer reference is not proven converged either.

### 4.2 Residual reactivation and larger windows

| Case | Initial max downward residual | Rescan passes | Final max residual | Physical miss: original → reactivation → larger window |
|---|---:|---:|---:|---:|
| Burger A09 | 0.00656655 | 22 | 0.00009992 | 196 → 196 → 196 |
| forward-only QBot A04 | 0.01462305 | 31 | 0.000099997 | 378 → 375 → 378 |
| forward-only QBot A05 | 0.01871134 | 200 | 0.00013357 | 320 → 320 → 320 |
| forward-only QBot A06 | 0.01241988 | 200 | 0.00015801 | 102 → 102 → 102 |

Each pass scans all unfrozen nodes and reactivates `r_down > 1e-4`. **A05/A06 still exceed tolerance at the 200-pass budget** and are not residual-converged. Residuals are in raw solver value units, not meters. Continuation does not substantially remove the physical-reference gaps.

Window enlargement retains spacing and the original faces and adds 1 model unit to half-width: 0.1 m for Burger, 1.6 m for QBot. It does not eliminate the four physical-reference gaps. Burger A09 coarse rectangle-reference misses decrease from 37 to 19, showing some window sensitivity; all QBot physical-reference misses were already inside usable windows.

### 4.3 Terminal encoding and local-grid controls

| Case | Same rectangles: weighted-linear miss | Signed-distance miss | Original physical misses also negative in rectangle-SDF reference |
|---|---:|---:|---:|
| Burger A09 | 37 | 246 | 82 / 196 |
| forward-only QBot A04 | 0 | 0 | 0 / 378 |
| forward-only QBot A05 | 17 | 73 | 29 / 320 |
| forward-only QBot A06 | 8 | 20 | 0 / 102 |

This changes only terminal encoding on the same detected rectangles and coarse grid/horizon. Burger A09 is particularly sensitive. Differences between physical and rectangle references therefore mix geometry and numerical encoding effects; they are not a pure geometry-error measurement. QBot A04/A06 physical misses remain nonnegative in the rectangle-SDF reference, supporting closer inspection of physical-versus-modeled collision geometry.

**QBot A04 local-grid pilot:** reduce local spacing from 8 cm to 4 cm while preserving the physical window, heading/speed grid and physical frozen-halo width; scale tolerance by `dt_new/dt_old`. Misses against the 4 cm rectangle reference decrease **148 → 23**, and against the 4 cm physical reference **367 → 309**. Local discretization matters, but refinement does not eliminate the physical-reference discrepancy and has not undergone full residual closure. Tolerance and halo layers are adjusted alongside spacing, so this is not a one-parameter benchmark.

### 4.4 Case figures

A compares physical C-space with detected rectangles. B holds M5 fixed and overlays physical, weighted-linear rectangle and signed-distance rectangle references. C refines only the physical reference. Red points are reference-negative/M5-nonnegative samples within the approach-side mask; black x marks the initial position. Contours are numerical results, not certified ground truth.

**Burger A09.** Gaps occur near faces/ends and the corner. Of 196 coarse physical misses, 101 lie outside the usable inset. Enlargement improves some rectangle-reference differences without reducing physical misses; residual completion does not change classifications. Encoding sensitivity is substantial, so neither one missed corner seed nor fitting alone is an established explanation.

![Burger A09 audit](figures/a1_audit/burger_A09.png)

[PNG](figures/a1_audit/burger_A09.png) · [SVG](figures/a1_audit/burger_A09.svg)

**forward-only QBot A04.** The principal gap lies on the inner L-shaped BRT front, entirely inside the usable window. Zero misses against the coarse rectangle reference become 148 against the finer reference, then 23 after local refinement. Main physical-reference gaps persist under padding, residual completion and reference XY refinement; terminal geometry coverage needs further inspection.

![forward-only QBot A04 audit](figures/a1_audit/qbot_forward_A04.png)

[PNG](figures/a1_audit/qbot_forward_A04.png) · [SVG](figures/a1_audit/qbot_forward_A04.svg)

**forward-only QBot A05.** Gaps include two face/end regions and the corner neighborhood, all inside the usable window. Residual reactivation remains slightly above tolerance after 200 passes and does not reduce original physical miss counts; enlargement does not help either. Rectangle-reference counts depend on encoding and resolution. This case is not fully corrected.

![forward-only QBot A05 audit](figures/a1_audit/qbot_forward_A05.png)

[PNG](figures/a1_audit/qbot_forward_A05.png) · [SVG](figures/a1_audit/qbot_forward_A05.svg)

**forward-only QBot A06.** The main gap lies near one face/end, entirely inside the usable window. Original physical misses do not overlap misses against either rectangle encoding. Enlargement and residual reactivation do not resolve the gap, and residuals still exceed tolerance after 200 passes. Inspect terminal geometry before separating reference and local discretization effects.

![forward-only QBot A06 audit](figures/a1_audit/qbot_forward_A06.png)

[PNG](figures/a1_audit/qbot_forward_A06.png) · [SVG](figures/a1_audit/qbot_forward_A06.svg)



## 5. Interpretation and next steps

Separate three questions:

1. **Geometry coverage:** do detected rectangles represent the relevant physical C-space collision set? Local PDE propagation cannot recover physical geometry missing from its terminal field. An exact solution for the modeled rectangles is not automatically the physical-obstacle BRT.
2. **Discrete solver closure:** do geometric seeds and threshold reactivation leave significant downward residuals? Do frozen boundaries and query insets affect results? Queue-empty residuals need better diagnostics, but do not alone explain the observed physical-reference gaps.
3. **Reference reliability:** the full-grid reference also has finite-resolution error. XY, heading/speed, domain/horizon and independent-solver checks must be distinguished.

The current priority is to **freeze detected rectangles and isolate local seed/reactivation/stopping, then boundary/query support and numerical resolution**. Retain geometry-coverage differences as diagnostic context and defer detection optimization. Add an explicit offline residual-completion validation gate and compare matched numerical problems; moving residual scans into online execution requires separate timing measurements. See the acceptance sequence in [46 §13](46_candidate_windows.md). Epsilon, enlarged windows and a larger sweep cap are not established general fixes: solver error on modeled geometry and missing physical collision geometry are different issues.

## 6. Reproduction and artifacts

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache XDG_CACHE_HOME=/private/tmp/rsp-font-cache

# Requires gallery fields generated using the gallery instructions
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_audit --workers 2
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_sensitivity --workers 2
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_audit --sdf-only --workers 1
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_local_resolution
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_audit_plot
```

[Baseline audit](../nav_core/benchmarks/results/experiment_a/a1_audit.json) · [Encoding control](../nav_core/benchmarks/results/experiment_a/a1_encoding.json) · [Local-grid pilot](../nav_core/benchmarks/results/experiment_a/a1_local_resolution.json) · [Input/source hashes](../nav_core/benchmarks/results/experiment_a/a1_audit_provenance.json) · [Sensitivity records](../nav_core/benchmarks/results/experiment_a/a1_sensitivity.json) · [Four-panel gallery](experiment_a1_gallery.md) · [Local-update theorem and stopping rules](44_local_update_convergence.md)

Arrays are stored in `nav_core/outputs/experiment_a1_audit/` and `nav_core/outputs/experiment_a1_sensitivity/`. Changes are confined to diagnostic scripts and documentation; runtime local solvers, fitting defaults and frozen results are unchanged.


<a id="burger-a15-audit"></a>

## 7. Burger A15: is the corridor actually blocked?

A15 exposes three distinct effects: **frontier contributions, fitting conservativeness, and local-grid numerical conservativeness**.

### 7.1 Two narrowings in the initial scan

The physical inner gap is **0.342 m**. Subtracting the robot diameter `2 × 0.124 m` leaves a **0.094 m** C-space corridor. Straight motion for 1.6 m at the initial heading has minimum physical clearance approximately **4.36 cm**, so the physical passage is traversable.

For measurement, `s` runs along the corridor centerline with its origin at the corridor center, and `r` is lateral offset. These diagnostic coordinates do not replace the gallery's world coordinates.

- **Entrance fitting:** initial detected rectangles directly occupy the centerline over `s∈[-0.611,-0.574] m`. The obstacle-only primitive field is nonpositive over `[-0.640,-0.574] m`, expanding to `[-0.656,-0.574] m` after local update.
- **Observation frontier:** the second nonpositive interval, `[-0.314,-0.243] m`, comes from frontier contributions. Removing them makes obstacle-only M5 positive there; M4/M5 coincide on that interval. The current `unknown=occupied` implementation represents frontiers with primitives, rather than assigning negative values to every unknown cell.
- **The initial slice is not completely closed:** across 101 lateral samples in `r∈[-0.0469,0.0469] m`, no full cross-section is nonpositive. The sampled positive XY region remains connected from `s=-0.6` to `s=0.5`. This does not certify a dynamically feasible path in the estimated field, but thick plot lines alone do not establish complete closure.

Additional scans at advances of 0.2 m and 0.4 m along the physically checked straight path move the frontier's centerline interval to `[-0.111,-0.040] m` and `[0.092,0.165] m`. This is an offline observation diagnostic, not a successful controller rollout.

![Burger A15 initial snapshot attribution](figures/a1_audit/burger_A15_corridor.png)

### 7.2 A later snapshot does have artificial M5 closure

After the **+0.2 m scan**, the detected rectangles no longer occupy the centerline and M4's positive slice remains connected. M5 nevertheless makes every sampled lateral position nonpositive over `s∈[-0.644,-0.301] m`, even without frontier contributions. A fresh solve exactly reproduces the reused-window field on this diagnostic grid, ruling out reuse as the cause for this snapshot.

Fresh and reused fields differ at +0.4 m, but both retain entrance closure; caching cannot explain the entire effect.

At centerline `s=-0.45 m` and the actual initial heading `14.892°`, baseline obstacle-only M5 margin is **−0.001408 m**. An explicit admissible witness exists:

1. Travel 1.1 m with `v=0.1 m/s, omega=0`.
2. Continue indefinitely on a circle with `omega=1 rad/s`, radius `R=0.1 m`.

The complete physical scene includes room walls. Analytic line/circle trajectories and the signed distance's 1-Lipschitz property convert dense sampled clearances into a continuous-path lower bound of approximately **0.03259 m > 0**. An analytic slab-intersection check also finds no intersection between the infinite straight ray from this state and any detected obstacle rectangle in this snapshot.

Thus the negative value cannot be explained by actual unavoidable collision at this state. It is a **numerical false positive / extra conservativeness** for the frozen geometry, supported by a feasible witness rather than solely by another numerical reference.

### 7.3 Local-grid sensitivity with fixed geometry

All variants use the +0.2 m snapshot, fresh solves and the same initial heading/geometry; frontier contributions are removed to isolate local update. Refinements retain the current tolerance/sweep cap, so these are sensitivity checks rather than a strict convergence study.

| Local grid | Fully nonpositive cross-section range in `s` | Obstacle-only M5 margin at `s=-0.45 m` |
|---|---|---:|
| XY 1 cm, 30 headings (12°) | `[-0.644,-0.301] m` | −0.001408 m |
| XY 1 cm, 60 headings (6°) | `[-0.493,-0.366] m` | −0.000279 m |
| XY 1 cm, 120 headings (3°) | None observed | +0.000136 m |
| XY 0.5 cm, 30 headings (12°) | None observed | +0.000055 m |
| XY 0.5 cm, 120 headings (3°) | None observed | +0.001903 m |

Burger's exported primitive table has **60 heading nodes**, whereas current local updates use **30**. A narrow corridor's feasible heading band can be narrower than 12°; heading/XY dissipation and interpolation can remove the positive passage. Both refinements help, so the cause is not isolated to a single axis. Small positive margins do not certify the whole field.

![Burger A15 feasible witness and resolution sensitivity](figures/a1_audit/burger_A15_resolution.png)

A15 should become a **false-positive regression case with a known feasible witness**. Validation must check both missed dangerous states and incorrectly closed feasible passages; a larger updated BRT alone is insufficient. Adding epsilon would further enlarge the negative set and does not address this issue. Runtime defaults are unchanged.

[Corridor diagnostics](../nav_core/benchmarks/results/experiment_a/a15_corridor.json) · [Grid variants and witness](../nav_core/benchmarks/results/experiment_a/a15_resolution.json)

```bash
# In the nav_core environment configured above
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a15_corridor
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a15_resolution
```

## 8. Why is forward-only QBot more sensitive? Does the extra dimension matter?

The speed state affects computation and numerical error, but the current differences cannot be attributed to dimensionality alone. Dynamics, robot size, sensing, fitting and physical grid resolution also differ.

| Setting | Burger | forward-only QBot |
|---|---:|---:|
| State | `(x,y,theta)` | `(x,y,theta,v)`; PDE order `(x,y,v,theta)` |
| Speed | Constant 0.1 m/s | 0.1–0.8 m/s |
| `omega_max` | 1 rad/s | 0.5 rad/s |
| Instantaneous minimum turning radius `v/omega_max` | 0.1 m | 0.2–1.6 m |
| Footprint radius | 0.124 m | 0.285 m |
| Map resolution / fitting tolerance | 2 cm / 3 cm | 4 cm / 6 cm |
| Local/reference XY spacing | 1 cm | 8 cm |
| Local heading nodes | 30 | 30 |
| Local speed nodes | Not needed | 11; physical spacing 0.07 m/s |
| A15 C-space width / XY spacing | 9.4 cm / 1 cm ≈ 9.4 cells | 19 cm / 8 cm ≈ 2.4 cells |

4D is not eleven independent 3D solves. The Hamiltonian includes `a * partial_v V`, coupling neighboring speed slices; speed also changes XY transport and requires speed-boundary treatment. Global CFL adds `a_max / delta_v`:

`dt <= CFL / (v_max/dx + v_max/dy + a_max/dv + omega_max/dtheta)`.

Eleven speed nodes first multiply node count by roughly eleven at fixed XY/heading resolution, before time-step, activity and window-size effects. Actual audited windows illustrate this: Burger A09 has `71×71×30 = 151,230` nodes; QBot A04 has `89×89×11×30 = 2,613,930`, approximately **17.3 times** as many. This is not a universal runtime ratio.

The conditional local-update convergence argument does not fail merely because the state dimension changes from three to four: operator, initializer, seed coverage, reactivation and boundary conditions still matter. **“2D primitive” concerns geometric reuse; the value/PDE remains a full-state 3D/4D problem.**

Visual impressions do not establish many more problematic QBot cases. Under the same approach-side mask and a permissive “at least one physical-reference miss” rule, Burger has 13/16 and QBot 14/16. This includes near-zero signs and unobserved geometry and does not count extra-conservative effects such as A15; it is neither a performance ranking nor a dimension-controlled experiment. [Per-case counts](../nav_core/benchmarks/results/experiment_a/a1_dynamics_context.json).

Prioritize controlled checks of **narrow-passage resolution, speed/heading resolution, fitting and residual stopping** on frozen snapshots before choosing defaults. Changing dynamics or enlarging unsafe sets alone is not evidence of an improved method.
