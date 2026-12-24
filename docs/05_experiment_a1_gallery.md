# 05 Experiment A1 — Geometry and BRT gallery

<!-- DETECTION_FREE_GALLERY_START -->
## Current gallery: unknown=free: detection + complete max/min update

**Progress: 32/32 complete, 31 pass solver acceptance, 0 pending.** Practical agreement: 32/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate. A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h. Not passed (no convergence claim): qbot_forward_A11.

These links are newly computed results, not relabeled historical plots. See [A1 protocol](04_experiment_a1.md#pipeline) for protocol and acceptance.

The primary pipeline is separate from physical diagnostics. New solver-only cases do not wait for a physical PDE or fabricate its overlay; existing diagnostics retain separate acceptance states.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

Panels: A physical scene; B true/detected C-space geometry; C terminal-capped primitive union; D complete max/min update. Colors remain orange detected boundaries, grey frontiers (observation only; excluded from BRT), purple method zero contours and teal dashed **stationary physical numerical reference**. B–D share world-coordinate Detail view and explicitly state nearest grid heading/speed. These may differ from the actual start; some Burger starts are outside the archived PDE domain and are shown fully only in A.

The physical overlay has different geometry, encoding and boundary values. Solver correctness is checked against the same-detected-geometry reference, so purple/teal mismatches do not all mean unconverged PDE updates. Historical finite-horizon/window plots are preserved below.

**Physical references that fail their separate convergence checks are hidden and marked `Physical overlay WITHHELD`. Method fields and same-geometry solver acceptance are unaffected; see [04](04_experiment_a1.md) for status.**

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [6.94e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A01.png) | [3.98e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A01.png) |
| A02 | [4.67e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A02.png) | [1.55e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A02.png) |
| A03 | [5.66e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A03.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A03.png) |
| A04 | [5.81e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A04.png) | [4.73e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png) |
| A05 | [3.96e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A05.png) | [1.4e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A05.png) |
| A06 | [6.19e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A06.png) | [1.25e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A06.png) |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A07.png) | [1.56e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A07.png) |
| A08 | [3.91e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A08.png) | [6.85e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A08.png) |
| A09 | [3.8e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A09.png) |
| A10 | [3.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A10.png) | [5.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A10.png) |
| A11 | [3.47e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A11.png) | [0.000451](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A11.png) **practical only** |
| A12 | [4.63e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A12.png) | [1.02e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A12.png) |
| A13 | [4.02e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A13.png) | [9.32e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A13.png) |
| A14 | [4.38e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A14.png) | [1.44e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A14.png) |
| A15 | [1.42e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png) | [4.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A15.png) |
| A16 | [7.22e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A16.png) | [1.58e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A16.png) |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png)

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)

## Historical gallery below (original text and figures retained)
<!-- DETECTION_FREE_GALLERY_END -->

<!-- DETECTION_GALLERY_START -->
**Occupied baseline status:** Burger passes 16/16. QBot A01–A04 have exhausted 30,000 descending sweeps without convergence; reference solves are still running. They are not passes, nor does this disprove eventual theoretical convergence. The configured iteration budget is insufficient for these discrete problems; the free-policy paired comparison will test the frontier contribution.

| Case | Descending sweeps | Full F residual | Converged |
|---|---:|---:|---|
| qbot_forward_A01 | 30000 | 3.7871284e-06 | False |
| qbot_forward_A02 | 30000 | 3.6834947e-06 | False |
| qbot_forward_A03 | 30000 | 3.3510025e-06 | False |
| qbot_forward_A04 | 30000 | 3.9139592e-06 | False |

## Occupied baseline: frozen detection + complete max/min update

**Progress: 16/32 complete, 16 pass solver acceptance, 16 pending.** Complete QBot solves are still running; pending cases do not count as passes. The batch publisher updates this block as results arrive.

These links are newly computed results, not relabeled historical plots. See [49 §9.10](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) for protocol and acceptance.

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.1e-10 | 0 / 0 |
| forward-only QBot | 0 / 16 | Pending | — | — |

Panels: A physical scene; B true/detected C-space geometry; C terminal-capped primitive union; D complete max/min update. Colors remain orange detected boundaries, grey frontiers, purple method zero contours and teal dashed **stationary physical numerical reference**. B–D share world-coordinate Detail view and explicitly state nearest grid heading/speed. These may differ from the actual start; some Burger starts are outside the archived PDE domain and are shown fully only in A.

The physical overlay has different geometry, encoding and boundary values. Solver correctness is checked against the same-detected-geometry reference, so purple/teal mismatches do not all mean unconverged PDE updates. Historical finite-horizon/window plots are preserved below.

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [5.77e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A01.png) | Pending |
| A02 | [5.52e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A02.png) | Pending |
| A03 | [5.87e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A03.png) | Pending |
| A04 | [5.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A04.png) | Pending |
| A05 | [8.45e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A05.png) | Pending |
| A06 | [7.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A06.png) | Pending |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A07.png) | Pending |
| A08 | [3.89e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A08.png) | Pending |
| A09 | [5.4e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png) | Pending |
| A10 | [5.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A10.png) | Pending |
| A11 | [3.17e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A11.png) | Pending |
| A12 | [5.12e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A12.png) | Pending |
| A13 | [6.74e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A13.png) | Pending |
| A14 | [1.1e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A14.png) | Pending |
| A15 | [7.61e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png) | Pending |
| A16 | [4.46e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A16.png) | Pending |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/physical_free_slice_comparison.json)

## Historical gallery below (original text and figures retained)
<!-- DETECTION_GALLERY_END -->

**2026-12-23 theory-stage update:** [49 §9.9](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) contains the new 32/32 actual-V₀ max/min convergence checks and all case figures. Those tests freeze ideal represented geometry; this gallery retains its earlier detection/geometry provenance. Do not relabel the historical plots as the new solver results.

Updated: 2026-12-21

**Result provenance:** these figures retain the pre-terminal-cap archived fields. The initialization fix and new four-case/A15 comparisons are separate in [47 Deployment correctness](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/47_deployment_correctness.md); the gallery is not a post-fix benchmark.

This gallery contains **16 frozen cases × 2 dynamics = 32 four-panel figures**, covering Burger and forward-only QBot. Every figure uses the accepted layout: **initial-scan detected geometry** supplies both the primitive-union and local-update fields, with the same physical-obstacle numerical reference overlaid on both.

This is a **detected-geometry diagnostic supplement** to the original A1. The original ideal-geometry arrays, counts and conclusions remain in [Experiment A](06_navigation_experiments.md); their `miss/extra` counts are not transferred to these new figures. A2 trajectories are outside this gallery's scope.

[Reference and local-update audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/45_a1_reference_audit.md) explains the original A1 counts and examines geometry, residual, window and resolution sensitivity for Burger A09 and forward-only QBot A04/A05/A06. References are numerical results, not analytic or certified ground truth.

See [46: candidate corners and local windows](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/46_candidate_windows.md) for the complete implementation: pairing, grouping, three radii, seeds, frozen boundaries, stopping, queries and residual-miss evidence.

## Reading the four panels

| Panel | Meaning |
|---|---|
| **A — Physical scene and initial robot state** | Dark gray: physical obstacles. Red circle: initial robot footprint; arrow: initial velocity direction. Green star: goal. The dashed black **Detail view** box marks the display bounds of B–D, **not a local-update/PDE window**. |
| **B — C-space geometry: true vs detected** | Solid blue: **C-space obstacle boundary** of the full physical geometry inflated by the circular footprint. Solid orange: **Detected C-space obstacle boundary** after detection and footprint offset, used for primitive placement. Transparent orange: the resulting **rectangle approximation**. Both boundaries share the same coordinates and scale. |
| **C — Primitive-union BRT** | Primitive transfer from B's detected geometry, combined through `min_i V_i`. Frontier contributions from the current `unknown=occupied` policy are retained. Solid purple: the resulting field's `V=0` boundary. |
| **D — Local-update BRT** | Completed local update on **exactly the same detected geometry and initial heading/speed** as C. Solid purple: the updated field's `V=0` boundary. |

All axes use **world coordinates in meters**. B–D share identical display limits. Each figure gives the initial position, heading, speed and footprint radius. BRTs are XY slices at the initial heading/speed, not projections over all headings/speeds.

The **dashed teal Physical reference BRT boundary** is identical in C/D: it is the zero contour of the numerical reference for the complete physical obstacles, not the upper or lower surface of a rectangle. The former purple rectangle-reference and black physical-reference lines are no longer mixed in this gallery.

| Fill or line | Meaning |
|---|---|
| Pale blue `Reference BRT only` | Reference field nonpositive; computed field positive. |
| Pale purple `Computed BRT only` | Computed field nonpositive; reference field positive. |
| Gray-purple `Overlap of both BRTs` | Both fields nonpositive. |
| White | Both fields positive. |
| Dotted gray `Unknown-space boundary` | Unknown-space frontier after the initial scan, **not a detected physical obstacle boundary**. |

The fills compare set membership, not certified error classes: geometry information, terminal encoding and horizon conditions differ between the method and reference. BRTs may extend beyond the Detail view, which is not a complete state-space depiction.

## Geometry and computation settings

Each frozen initial state generates **one t=0 LiDAR scan**, with the configured sensor extrinsic, range, beam count and map resolution. Range noise is zero and pose is known. Settings retain `face_tol_cells=1.5`, `short_face_support`, `inward placement`, `primitive_extension` and `window_extension`. The current policy is `unknown=occupied`, so C/D include frontier contributions; local solves exclude frontier pairs. Unobserved backsides are not treated as detected boundaries.

Generation checks that C/D have identical geometry arrays. D is a **synchronous frozen-snapshot diagnostic**, showing the field after local update finishes, not what an asynchronous online run necessarily has available at that instant. The solver uses its stationary target and active-queue stopping rule. An empty queue satisfies the configured numerical stopping rule; it is not a continuous/global convergence certificate. Per-case window counts and queue status are recorded in the manifest.

The **Physical reference BRT** starts from the complete physical collision geometry, including room walls:

`ell_phys(p) = (min_box signed_distance(p, box) - footprint_radius) / model_length`.

It does not use detection, fitted rectangles or primitive initialization. Box distances are evaluated analytically, but the **BRT is solved numerically with the first-order full-grid Lax–Friedrichs solver**. It is neither analytic ground truth nor a new ODP/mars-14 computation.

| Reference setting | Burger | forward-only QBot |
|---|---:|---:|
| XY spacing | 0.01 m | 0.08 m |
| Heading nodes | 30 | 30 |
| Speed nodes | constant speed | 11 |
| Requested horizon | 2.0 s | 3.2 s |
| Display XY samples | 301 × 301 | 301 × 301 |

The PDE domain adapts to each scene/view, adding `v.reach + 0.2` model units of half-width padding beyond the display region; the old small crops are not extrapolated. Grid shape, `dt`, steps and effective horizon are recorded per case. The full-grid solver runs `ceil(T/dt)` steps, so its effective horizon can exceed the requested horizon by less than one step. Local updates target a stationary result, while the reference has a finite horizon. No new grid/domain refinement study is included, so contour differences cannot all be assigned to one error source.

`ell_0 = max(|x'|, sqrt(alpha)|y'|)` and `ell_L = ell_0 - L/2` define rectangles of thickness `L/sqrt(alpha)`. With matching dynamics, controls and horizon, the primitive constant-shift identity is exact. Representing physical obstacles by those rectangles is a **geometry approximation**; finite-grid solutions, interpolation and query-domain continuation are separate numerical/implementation issues. See [primitive accuracy](01_primitive.md).

Read **A → B → C → D**: locate the physical scene, inspect detected boundary fitting and unobserved regions, then identify what local update changes on the same geometry. If D appears unchanged, first check whether windows exist and whether this slice intersects their influence; do not infer no effect over all states.

## Reproduction and artifacts

The frozen manifest, matching robot profiles and primitive tables are required. Start at the repository root:

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache XDG_CACHE_HOME=/private/tmp/rsp-font-cache

# All 32 cases; reuse fields only when computation/input hashes match
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --all --workers 2 --reuse

# Render saved fields without solving the PDE again
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --all --workers 2 --render-only

# Recompute selected cases
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --cases burger_A01 qbot_forward_A01 --workers 2
```

[Generator](../nav_core/benchmarks/a1_overlay.py) · [All parameters and window records](../nav_core/benchmarks/results/experiment_a/a1_overlay.json) · [Original A1/A2 design and results](06_navigation_experiments.md)

New fields/metadata are in `nav_core/outputs/experiment_a1_overlay/`; PNGs and scalable SVGs are in `docs/figures/a1_overlay/`. The original ideal-geometry A1 arrays and six-panel images are preserved. Manifest wall times describe offline diagnostic computation, not an online timing benchmark.

## Case index and all 32 figures

| Case | Burger | forward-only QBot |
|---|---|---|
| A01 | [Burger A01](#burger-a01) | [forward-only QBot A01](#qbot-forward-a01) |
| A02 | [Burger A02](#burger-a02) | [forward-only QBot A02](#qbot-forward-a02) |
| A03 | [Burger A03](#burger-a03) | [forward-only QBot A03](#qbot-forward-a03) |
| A04 | [Burger A04](#burger-a04) | [forward-only QBot A04](#qbot-forward-a04) |
| A05 | [Burger A05](#burger-a05) | [forward-only QBot A05](#qbot-forward-a05) |
| A06 | [Burger A06](#burger-a06) | [forward-only QBot A06](#qbot-forward-a06) |
| A07 | [Burger A07](#burger-a07) | [forward-only QBot A07](#qbot-forward-a07) |
| A08 | [Burger A08](#burger-a08) | [forward-only QBot A08](#qbot-forward-a08) |
| A09 | [Burger A09](#burger-a09) | [forward-only QBot A09](#qbot-forward-a09) |
| A10 | [Burger A10](#burger-a10) | [forward-only QBot A10](#qbot-forward-a10) |
| A11 | [Burger A11](#burger-a11) | [forward-only QBot A11](#qbot-forward-a11) |
| A12 | [Burger A12](#burger-a12) | [forward-only QBot A12](#qbot-forward-a12) |
| A13 | [Burger A13](#burger-a13) | [forward-only QBot A13](#qbot-forward-a13) |
| A14 | [Burger A14](#burger-a14) | [forward-only QBot A14](#qbot-forward-a14) |
| A15 | [Burger A15](#burger-a15) | [forward-only QBot A15](#qbot-forward-a15) |
| A16 | [Burger A16](#burger-a16) | [forward-only QBot A16](#qbot-forward-a16) |

<a id="burger-a01"></a>

## Historical result — Burger A01

`L, angle=74.1°` · initial `(x, y)=(-0.318, -0.525) m`, `heading=58.5°`, `speed=0.100 m/s`.

Initial scan: **7** obstacle faces; local-update windows: **5**; queue-empty windows: **5/5**.

![Burger A01: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A01.png)

[PNG](figures/a1_overlay/burger_A01.png) · [SVG](figures/a1_overlay/burger_A01.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a02"></a>

## Historical result — Burger A02

`L, angle=70.0°` · initial `(x, y)=(-0.735, -0.280) m`, `heading=0.3°`, `speed=0.100 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **4**; queue-empty windows: **4/4**.

![Burger A02: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A02.png)

[PNG](figures/a1_overlay/burger_A02.png) · [SVG](figures/a1_overlay/burger_A02.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a03"></a>

## Historical result — Burger A03

`L, angle=64.7°` · initial `(x, y)=(0.667, -0.512) m`, `heading=146.4°`, `speed=0.100 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **4**; queue-empty windows: **4/4**.

![Burger A03: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A03.png)

[PNG](figures/a1_overlay/burger_A03.png) · [SVG](figures/a1_overlay/burger_A03.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a04"></a>

## Historical result — Burger A04

`L, angle=79.5°` · initial `(x, y)=(0.615, 0.765) m`, `heading=-97.0°`, `speed=0.100 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![Burger A04: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A04.png)

[PNG](figures/a1_overlay/burger_A04.png) · [SVG](figures/a1_overlay/burger_A04.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a05"></a>

## Historical result — Burger A05

`L, angle=91.5°` · initial `(x, y)=(-0.445, 0.432) m`, `heading=-12.4°`, `speed=0.100 m/s`.

Initial scan: **2** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![Burger A05: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A05.png)

[PNG](figures/a1_overlay/burger_A05.png) · [SVG](figures/a1_overlay/burger_A05.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a06"></a>

## Historical result — Burger A06

`L, angle=81.3°` · initial `(x, y)=(0.178, 0.690) m`, `heading=-99.9°`, `speed=0.100 m/s`.

Initial scan: **5** obstacle faces; local-update windows: **3**; queue-empty windows: **3/3**.

![Burger A06: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A06.png)

[PNG](figures/a1_overlay/burger_A06.png) · [SVG](figures/a1_overlay/burger_A06.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a07"></a>

## Historical result — Burger A07

`L, angle=89.0°` · initial `(x, y)=(0.491, -0.687) m`, `heading=111.7°`, `speed=0.100 m/s`.

Initial scan: **5** obstacle faces; local-update windows: **3**; queue-empty windows: **3/3**.

![Burger A07: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A07.png)

[PNG](figures/a1_overlay/burger_A07.png) · [SVG](figures/a1_overlay/burger_A07.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a08"></a>

## Historical result — Burger A08

`L, angle=96.5°` · initial `(x, y)=(0.005, -0.999) m`, `heading=84.3°`, `speed=0.100 m/s`.

Initial scan: **3** obstacle faces; local-update windows: **0**; queue-empty windows: **0/0**. This initial snapshot has no local-update window, so C/D are identical.

![Burger A08: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A08.png)

[PNG](figures/a1_overlay/burger_A08.png) · [SVG](figures/a1_overlay/burger_A08.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a09"></a>

## Historical result — Burger A09

`L, angle=119.6°` · initial `(x, y)=(0.338, 0.483) m`, `heading=-134.3°`, `speed=0.100 m/s`.

Initial scan: **2** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![Burger A09: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A09.png)

[PNG](figures/a1_overlay/burger_A09.png) · [SVG](figures/a1_overlay/burger_A09.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a10"></a>

## Historical result — Burger A10

`L, angle=102.7°` · initial `(x, y)=(0.338, -0.559) m`, `heading=90.3°`, `speed=0.100 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **2**; queue-empty windows: **2/2**.

![Burger A10: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A10.png)

[PNG](figures/a1_overlay/burger_A10.png) · [SVG](figures/a1_overlay/burger_A10.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a11"></a>

## Historical result — Burger A11

`L, angle=106.0°` · initial `(x, y)=(0.147, 0.894) m`, `heading=-91.2°`, `speed=0.100 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **0**; queue-empty windows: **0/0**. This initial snapshot has no local-update window, so C/D are identical.

![Burger A11: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A11.png)

[PNG](figures/a1_overlay/burger_A11.png) · [SVG](figures/a1_overlay/burger_A11.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a12"></a>

## Historical result — Burger A12

`L, angle=111.5°` · initial `(x, y)=(-1.040, -0.079) m`, `heading=16.7°`, `speed=0.100 m/s`.

Initial scan: **1** obstacle faces; local-update windows: **0**; queue-empty windows: **0/0**. This initial snapshot has no local-update window, so C/D are identical.

![Burger A12: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A12.png)

[PNG](figures/a1_overlay/burger_A12.png) · [SVG](figures/a1_overlay/burger_A12.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a13"></a>

## Historical result — Burger A13

`wall` · initial `(x, y)=(-0.296, 0.394) m`, `heading=-47.6°`, `speed=0.100 m/s`.

Initial scan: **2** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![Burger A13: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A13.png)

[PNG](figures/a1_overlay/burger_A13.png) · [SVG](figures/a1_overlay/burger_A13.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a14"></a>

## Historical result — Burger A14

`convex` · initial `(x, y)=(0.004, 0.695) m`, `heading=-89.3°`, `speed=0.100 m/s`.

Initial scan: **3** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![Burger A14: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A14.png)

[PNG](figures/a1_overlay/burger_A14.png) · [SVG](figures/a1_overlay/burger_A14.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a15"></a>

## Historical result — Burger A15


**A15 diagnostic:** the initial narrowing combines frontier and entrance-fitting effects. Later observations expose local-grid numerical conservativeness that closes the fixed-heading slice. See the [feasible witness and resolution controls](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/45_a1_reference_audit.md).


`corridor` · initial `(x, y)=(-0.857, -0.228) m`, `heading=14.9°`, `speed=0.100 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **3**; queue-empty windows: **3/3**.

![Burger A15: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A15.png)

[PNG](figures/a1_overlay/burger_A15.png) · [SVG](figures/a1_overlay/burger_A15.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="burger-a16"></a>

## Historical result — Burger A16

`separated` · initial `(x, y)=(-0.679, -0.804) m`, `heading=42.5°`, `speed=0.100 m/s`.

Initial scan: **2** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![Burger A16: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/burger_A16.png)

[PNG](figures/a1_overlay/burger_A16.png) · [SVG](figures/a1_overlay/burger_A16.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a01"></a>

## Historical result — forward-only QBot A01

`L, angle=74.7°` · initial `(x, y)=(2.302, 0.080) m`, `heading=-180.0°`, `speed=0.116 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A01: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A01.png)

[PNG](figures/a1_overlay/qbot_forward_A01.png) · [SVG](figures/a1_overlay/qbot_forward_A01.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a02"></a>

## Historical result — forward-only QBot A02

`L, angle=69.1°` · initial `(x, y)=(-1.738, -1.305) m`, `heading=7.8°`, `speed=0.402 m/s`.

Initial scan: **8** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A02: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A02.png)

[PNG](figures/a1_overlay/qbot_forward_A02.png) · [SVG](figures/a1_overlay/qbot_forward_A02.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a03"></a>

## Historical result — forward-only QBot A03

`L, angle=64.2°` · initial `(x, y)=(-0.101, 2.294) m`, `heading=-83.8°`, `speed=0.539 m/s`.

Initial scan: **5** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A03: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A03.png)

[PNG](figures/a1_overlay/qbot_forward_A03.png) · [SVG](figures/a1_overlay/qbot_forward_A03.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a04"></a>

## Historical result — forward-only QBot A04

`L, angle=77.9°` · initial `(x, y)=(-0.932, 1.423) m`, `heading=-22.6°`, `speed=0.669 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A04: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A04.png)

[PNG](figures/a1_overlay/qbot_forward_A04.png) · [SVG](figures/a1_overlay/qbot_forward_A04.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a05"></a>

## Historical result — forward-only QBot A05

`L, angle=94.4°` · initial `(x, y)=(-1.717, -0.106) m`, `heading=30.4°`, `speed=0.111 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A05: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A05.png)

[PNG](figures/a1_overlay/qbot_forward_A05.png) · [SVG](figures/a1_overlay/qbot_forward_A05.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a06"></a>

## Historical result — forward-only QBot A06

`L, angle=84.8°` · initial `(x, y)=(-1.501, -1.827) m`, `heading=55.2°`, `speed=0.392 m/s`.

Initial scan: **5** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A06: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A06.png)

[PNG](figures/a1_overlay/qbot_forward_A06.png) · [SVG](figures/a1_overlay/qbot_forward_A06.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a07"></a>

## Historical result — forward-only QBot A07

`L, angle=85.7°` · initial `(x, y)=(0.101, -1.384) m`, `heading=74.2°`, `speed=0.532 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A07: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A07.png)

[PNG](figures/a1_overlay/qbot_forward_A07.png) · [SVG](figures/a1_overlay/qbot_forward_A07.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a08"></a>

## Historical result — forward-only QBot A08

`L, angle=95.1°` · initial `(x, y)=(1.753, 0.777) m`, `heading=-160.5°`, `speed=0.657 m/s`.

Initial scan: **3** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A08: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A08.png)

[PNG](figures/a1_overlay/qbot_forward_A08.png) · [SVG](figures/a1_overlay/qbot_forward_A08.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a09"></a>

## Historical result — forward-only QBot A09

`L, angle=116.8°` · initial `(x, y)=(-0.057, 1.724) m`, `heading=-92.9°`, `speed=0.235 m/s`.

Initial scan: **5** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A09: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A09.png)

[PNG](figures/a1_overlay/qbot_forward_A09.png) · [SVG](figures/a1_overlay/qbot_forward_A09.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a10"></a>

## Historical result — forward-only QBot A10

`L, angle=103.6°` · initial `(x, y)=(2.302, -0.663) m`, `heading=130.1°`, `speed=0.438 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A10: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A10.png)

[PNG](figures/a1_overlay/qbot_forward_A10.png) · [SVG](figures/a1_overlay/qbot_forward_A10.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a11"></a>

## Historical result — forward-only QBot A11

`L, angle=109.9°` · initial `(x, y)=(1.412, -1.613) m`, `heading=135.0°`, `speed=0.463 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A11: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A11.png)

[PNG](figures/a1_overlay/qbot_forward_A11.png) · [SVG](figures/a1_overlay/qbot_forward_A11.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a12"></a>

## Historical result — forward-only QBot A12

`L, angle=112.9°` · initial `(x, y)=(0.100, -1.841) m`, `heading=125.4°`, `speed=0.725 m/s`.

Initial scan: **5** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A12: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A12.png)

[PNG](figures/a1_overlay/qbot_forward_A12.png) · [SVG](figures/a1_overlay/qbot_forward_A12.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a13"></a>

## Historical result — forward-only QBot A13

`wall` · initial `(x, y)=(1.655, -0.428) m`, `heading=166.1°`, `speed=0.112 m/s`.

Initial scan: **2** obstacle faces; local-update windows: **0**; queue-empty windows: **0/0**. This initial snapshot has no local-update window, so C/D are identical.

![forward-only QBot A13: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A13.png)

[PNG](figures/a1_overlay/qbot_forward_A13.png) · [SVG](figures/a1_overlay/qbot_forward_A13.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a14"></a>

## Historical result — forward-only QBot A14

`convex` · initial `(x, y)=(-1.163, -1.251) m`, `heading=50.3°`, `speed=0.427 m/s`.

Initial scan: **4** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A14: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A14.png)

[PNG](figures/a1_overlay/qbot_forward_A14.png) · [SVG](figures/a1_overlay/qbot_forward_A14.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a15"></a>

## Historical result — forward-only QBot A15

`corridor` · initial `(x, y)=(1.983, -0.601) m`, `heading=156.4°`, `speed=0.546 m/s`.

Initial scan: **8** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

![forward-only QBot A15: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A15.png)

[PNG](figures/a1_overlay/qbot_forward_A15.png) · [SVG](figures/a1_overlay/qbot_forward_A15.svg) · [Back to index](#case-index-and-all-32-figures)

<a id="qbot-forward-a16"></a>

## Historical result — forward-only QBot A16

`separated` · initial `(x, y)=(1.437, -1.443) m`, `heading=128.1°`, `speed=0.759 m/s`.

Initial scan: **6** obstacle faces; local-update windows: **1**; queue-empty windows: **1/1**.

**This is the historical `unknown=occupied` + old local-window solver result, not the current `unknown=free` + complete max/min update.** D records one queue-empty window, not the new complete-domain convergence certificate. Teal/pale blue is the finite-horizon numerical reference for full physical obstacles (requested T=3.2 s); purple uses single-scan detected rectangles, frontiers and the old local update. Geometry, horizon and solver differ, so uncovered blue regions cannot all be attributed to leaking-corner update failure. Use the tables at the top for new A16 progress; this old image does not stand in for the new result.

**New physical-reference counterexample (2026-12-23): the gap admits a straight passage; the old blue set is not exact ground truth.** The physical gap is **0.760 m**, robot diameter **0.570 m**, and net C-space width **0.190 m**. At an actual stored XY plot sample `(0.304343, -0.390749) m`, with the plotted `theta=128.06 deg` and `v=0.758503 m/s`, the old reference is **−0.0185063**. Yet admissible constant control `a=0, omega=0` produces an exact straight trajectory with continuous-time footprint-clearance lower bound **+0.0784173 m** over the full **3.223820 s** physical horizon, including room walls.

Sampling uses `dt_sample≤0.0005 s`. Because signed obstacle distance is 1-Lipschitz, `min(sampled clearance) − v*max(dt_sample)/2` bounds clearance along the entire straight path; this is not merely a collision-free list of samples. The corresponding continuous value is at least `0.0784173/1.6=+0.0490108`, contradicting the negative numerical reference. Thus the old plot contains a demonstrable **false-unsafe / over-conservative numerical classification**. Failure to cover all old blue pixels cannot be counted automatically as true unsafe misses by our method.

The witness starts at the stated point before the gap, not at the original scenario start; retaining the original start and heading with constant controls collides. It certifies only the archived finite horizon, not infinite-horizon viability. The old bilinear reference query at the gap origin `(0,0)` is approximately **+0.0048676**, so not every point in the gap is negative. The archived reference uses **0.08 m** spatial spacing, 30 heading nodes (12-degree spacing), 11 speed nodes and the old LF/speed-boundary path. The follow-up controlled audit isolates a spatial-resolution effect: 8 cm → 4 cm refinement removes the negative sign at this witness, while speed-boundary correction, theta/speed refinement or a smaller time step alone do not. Direct PDE nodes also have false-unsafe classifications, before query interpolation. See [45: A16 reference audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/45_a1_reference_audit.md) for evidence and plots.

Convergence of max/min to a specified discrete `J_h` and approximation of the continuous physical BRT are different validations. This witness challenges the physical accuracy of the archived reference, not matched-grid/operator convergence, and does not assert that the new stationary reference has the same defect.

[Witness data](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [Reproduction script](../nav_core/benchmarks/a16_straight_witness.py)

![A16 safe straight passage versus archived numerical reference](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.png)

![forward-only QBot A16: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A16.png)

[PNG](figures/a1_overlay/qbot_forward_A16.png) · [SVG](figures/a1_overlay/qbot_forward_A16.svg) · [Back to index](#case-index-and-all-32-figures)
