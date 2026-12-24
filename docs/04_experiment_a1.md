# 04 Experiment A1: primitive reuse and certified complete-update theory validation

Updated: 2026-12-24.

<!-- A1_THEORY_STATUS_START -->
**A1 — strict numerical validation of the theoretical pipeline: 32/32 strict passes.** Frozen ideal represented geometry → actual cached V₀ length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h. Mathematical proofs are in [03](03_local_update.md); finite experiments do not replace proof or certify physical coverage. [A1 protocol and results](04_experiment_a1.md) · [gallery](05_experiment_a1_gallery.md).
<!-- A1_THEORY_STATUS_END -->

**Primary A1 does not use LiDAR detection.** It validates the solver pipeline for specified represented geometry. Real-detection runs remain a separate [detection / geometry-coverage follow-up](#detection-followup); their failures, unconverged A11 and physical counterexamples are preserved and are not counted in primary A1's 32/32.

- [Question and pipeline](#pipeline)
- [Fixed problem contract](#contract)
- [Stopping and strict acceptance](#acceptance)
- [Primary A1 results](#results)
- [Detection and physical-coverage follow-up](#detection-followup)
- [Reproduction](#reproduction)
- [Investigation history](#history)

<a id="experiment-stages"></a>
## Experiment route: A1 → A1.1 → A1.2 → A2

| Stage | Changed condition | Acceptance and current status |
|---|---|---|
| A1 | Ideal represented geometry; actual cached V₀ → max certificate → complete min | Strict numerical validation of the core theoretical pipeline; 32/32 strict passes |
| A1.1 | Add actual LiDAR detection, freeze its geometry, retain complete max/min | Separate matched-solver agreement from physical geometry coverage; existing results and A01/A09 counterexamples, coverage not yet accepted |
| A1.2 | Restore sparse/batched execution, local windows, geometry revisions, asynchronous publication and real-time budgets one at a time | Paired comparisons with the complete baseline; existing sparse tests do not establish online readiness |
| A2 | General online navigation after the preceding pipeline works | 120 feasible pairs per dynamics across three maps, paired M0/M4/M5; new baseline not yet run |

`length reuse` means **length-dependent value shift + placement coordinate transformation**, not uniform spatial or dynamics scaling. Independent A1.2 profiling may continue, but it cannot establish complete online-method acceptance while A1.1 coverage remains unresolved. Previous targeted closed-loop A2 and general-navigation B records retain their names as **legacy A2 / legacy B**. Artifact paths, frozen configurations and historical outcomes stay unchanged and do not count as new A2 results.


<a id="pipeline"></a>
## 1. Question and pipeline

Freeze the **represented rectangles** placed from ideal faces. Test whether actual cached $V_0$, certified initialization and complete iteration recover the corresponding discrete $J_h$.

```text
Fixed ideal represented rectangles, grid, terminal ell, operator and boundary
    → actual cached V0 length/pose reuse
    → primitive union U_raw
    → terminal cap + prescribed XY boundary → U_c
    → max iteration → full supersolution certificate → B
    → complete min iteration → W
    → match discrete J_h for the same represented geometry

Independent evaluator (not provided to the method initializer):
    terminal ell → upper iteration
    constant lower field + prescribed boundary → lower iteration
    → residual / upper-lower bracket / W-reference comparison
```

$V_0$ is always the actual offline canonical primitive, **not** a recomputed single-face field. Neither method initialization nor its max certificate reads reference values. Primary A1 excludes detection, candidate-corner gates, restricted active seeds, online spatial windows and realtime deadlines. Complete means all interior nodes of a fixed finite domain, not infinite space.

**Proof versus experiment:** [03](03_local_update.md#certificate) states assumptions and proves initializer bounds / complete-update convergence. A1 checks implementation certificates and numerical agreement with independent discrete references on frozen cases. Thirty-two finite experiments are not a mathematical proof for arbitrary geometry or an exact continuous physical BRT.

<a id="contract"></a>
## 2. Fixed problem contract

Retain the seed-46 manifest: 16 cases per dynamics, comprising twelve L-shaped configurations plus wall, convex obstacle, corridor and separated-endpoint negative controls. Use scenario ideal C-space faces, apply actual inward placement, and freeze the resulting rectangles. **Ideal faces do not mean the complete physical C-space obstacle is used as the terminal.**

| Setting | Burger | forward-only QBot |
|---|---|---|
| Dynamics | Constant speed 0.1 m/s; turn bound 1 rad/s | Speed 0.1–0.8 m/s; acceleration 0.5 m/s²; turn bound 0.5 rad/s |
| Complete-update XY spacing | 0.01 m | 0.08 m |
| Heading / speed nodes | 30 / singleton | 30 / 11 |
| Arithmetic / CFL factor | float64 / 0.8 | float64 / 0.8 |
| Geometry | Frozen ideal-face placed rectangles | Frozen ideal-face placed rectangles |
| Terminal | Pointwise minimum of rectangle encodings | Same |
| Boundary | Prescribed XY values; periodic heading | Same; constrained speed self-neighbors |
| Detection / unknown policy | Outside primary A1 | Outside primary A1 |

Per-case domains, actual V₀ asset hashes, source hashes and parameters are in the [original summary](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/summary.json). Initialization uses production `grid_min_value`, retaining recorded interpolation, fallback and long-face handling. CBF `primitive_extension` / `window_extension` surrogates do not enter raw PDE values. Changing geometry, terminal or boundary changes $J_h$.

<a id="acceptance"></a>
## 3. Stopping and strict acceptance

The max stage must pass the complete outward-rounded supersolution check: **positive residual=0, violating nodes=0**, without an epsilon relaxation.

| Check | Frozen strict setting |
|---|---|
| Method min-iteration tolerance | $10^{-11}$ |
| Independent upper/lower reference tolerance | $10^{-12}$ |
| Maximum sweeps per solve | 30,000, a failure guard |
| Accepted method full-$F$ residual | ≤ $10^{-10}$ |
| Reference upper/lower bracket | ≤ $10^{-8}$ |
| Final full-interior max discrepancy | ≤ $10^{-8}$ |
| Lower-reference bound check | $\max(J_{\rm lower}-B,0)\leq10^{-12}$ |
| Convergence flags | Method, upper and lower must all pass |

Also record sign disagreements across every interior state:

$$
N_{\rm miss}=\#\{j:W_j\geq0,\ J_{{\rm ref},j}<0\},\qquad
N_{\rm extra}=\#\{j:W_j<0,\ J_{{\rm ref},j}\geq0\}.
$$

These are counts of discrete state samples, not navigation collisions or geometric areas. Primary A1 uses strict checks, **not the post-hoc $10^{-3}$ practical criterion from the detection follow-up**. Exact conditions are in [a_initializer_certificate.py](../nav_core/benchmarks/a_initializer_certificate.py) and saved records.

<a id="results"></a>
## 4. Primary A1 results: 32/32 strict passes

| Dynamics | Strict passes | Max certificates | Max discrepancy | Max full-F residual | Max reference bracket | Miss / extra |
|---|---:|---:|---:|---:|---:|---:|
| Burger | 16/16 | 16/16 | 5.76e-11 | 8.27e-12 | 9.17e-12 | 0 / 0 |
| forward-only QBot | 16/16 | 16/16 | 3.59e-10 | 9.71e-12 | 7.68e-11 | 0 / 0 |


This is the existing ideal-geometry batch, now explicitly the primary A1 experiment. No recomputation, tolerance change, asset replacement or relabeling of detection failures is involved. All 32 actual cached-union hashes match their recorded originals.

[All 32 figures and reading guide](05_experiment_a1_gallery.md#theory-gallery). References in these figures are the **same rectangle target's discrete $J_h$**, without a different physical-reference problem overlaid.

![A1 ideal geometry aggregate](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/all_cases.png)

<a id="figures"></a>
## 5. A1.1: detection / geometry-coverage validation

<a id="detection-followup"></a>

**The following is a separate validation after adding detection, not primary A1 acceptance.** Pipeline: one LiDAR scan → current detection → inward rectangles → freeze geometry → actual cached V₀ → max certificate → complete min update. Unknown=free; Burger/QBot sensing ranges are 0.8/2 m and occupancy spacing 0.02/0.04 m. Matched solver agreement and physical coverage have separate acceptance criteria.

### 5.0 Preserved frozen-detection results

<!-- DETECTION_FREE_RESULTS_START -->
**Progress: 32/32 complete, 31 pass solver acceptance, 0 pending.** Practical agreement: 32/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate. A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h. Not passed (no convergence claim): qbot_forward_A11.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

Counts cover all interior state samples for the same detected rectangles / grid / operator / terminal / boundary. Physical diagnostics are separate.

32/32 geometry/scan replays audited; independent numpy query maximum discrepancy 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).

[32-case detection gallery](05_experiment_a1_gallery.md#detection-gallery) · [All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)
<!-- DETECTION_FREE_RESULTS_END -->

### A11: practical agreement without strict convergence

Forward-only QBot A11 passes its max certificate after 927 sweeps. Method and upper reference both exhaust 30,000 descending sweeps. Across 3,104,970 interior state samples:

| Metric | Value |
|---|---:|
| Maximum method / upper-iterate difference | $4.51056\times10^{-4}$ |
| Mean difference magnitude | $1.54262\times10^{-5}$ |
| Miss / extra | 0 / 0 |
| Method / upper full-$F$ residual | $9.51257\times10^{-6}$ / $9.52786\times10^{-6}$ |
| Upper/lower reference bracket | 0.754608 |

Thus the practical criterion passes, but the discrepancy is not an error bound to fixed $J_h$. The theorem remains conditional on certified initialization and complete limiting iteration; the finite computation has not demonstrated strict completion for this case.

Recorded whole-case time for A11 is about 53.2 minutes, including certification, method and references. QBot A14 / A16 take about 15.9 / 27.3 minutes. These concurrent offline timings are not online latency or isolated speedup measurements; see per-stage records in the [published summary](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json).



**2026-12-24 coverage audit:** Burger A01/A09 have zero same-geometry miss/extra but retain **46 / 58** physical-reference misses in collision-free XY slices at nearest initial heading/speed. Thirteen of the sixteen Burger cases retain such discrepancies. Practical agreement here is a solver-consistency result, not a physical-scene coverage pass. See [per-case counts and paired diagnostic plots](05_experiment_a1_gallery.md#reference-scope-audit).

The [32-case detection gallery](05_experiment_a1_gallery.md#detection-gallery) retains the four-panel layout and detailed per-case links:

| Panel | Meaning |
|---|---|
| A | Physical scene and full initial state; dashed box selects the Detail view |
| B | Physical C-space boundary, detected C-space boundary and placed rectangles |
| C | Terminal-capped actual cached union |
| D | Complete max/min result |

Orange denotes detected boundaries, purple the method zero contour, gray the observed frontier excluded from the default BRT. B–D share world coordinates and scale. Heading/speed slices use annotated nearest grid nodes. Teal/blue physical-reference overlays, when present, are separate diagnostics; matched-geometry numerical agreement is reported by the metrics, not inferred from coverage of those overlays.

![Burger A09 current complete update](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

![Forward-only QBot A04 current complete update](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png)

The physical reference uses full physical obstacles and footprint clearance, with different geometry, terminal encoding and boundary values. Failed convergence/bracket checks withhold its overlay. Passing those checks still does not establish continuum accuracy. In A16, independent safe straight-trajectory witnesses exposed a coarse-grid false-unsafe region; XY refinement reduced it but did not remove every discrepancy. See [45](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/45_a1_reference_audit.md) for the exact witness and physical-reference pilot.

The primary runner now saves the method and matched references immediately, without waiting for a stationary physical PDE. Separate finite-horizon physical diagnostics use [physical_reference.yaml](../nav_core/benchmarks/physical_reference.yaml); their horizons differ from the stationary target. Geometry coverage and physical-BRT accuracy must not be merged into the solver-consistency pass count.

<a id="physical-reference-controls"></a>
### 5.1 The physical numerical reference is not exact BRT: A01/A09 controls

**2026-12-24: physical-reference false-unsafe counterexamples are now confirmed.** Blue-only samples are cross-problem numerical sign discrepancies; they cannot all be counted as true unsafe misses by the method.

#### What did the earlier single-face experiment test?

T1 used ideal placed rectangles, a common grid/operator and joint-terminal XY boundary. Each $V_i=F_i^{N_i}(\ell_i)$ was a terminal-start single-face field; its minimum initialized the complete joint update. Burger used 62 single-face sweeps (about 2.002 model seconds). These were neither analytic nor necessarily stationary single-face solutions. T1 tested rectangle-problem ordering and iteration, not physical coverage.

Even **exact** single-obstacle BRTs generally do not cover the joint BRT when simply unioned. For the same control problem,

$$
J=\sup_u\min_i\inf_t\ell_i(x^u(t))
\;\leq\;\min_i\sup_u\inf_t\ell_i(x^u(t))=\min_iV_i.
$$

Thus $\{\min_iV_i<0\}\subseteq\{J<0\}$. Avoiding each obstacle separately need not admit one control trajectory avoiding all of them: this motivates joint updates. Even exact joint computation needs suitable physical-geometry coverage and numerical accuracy to transfer its conclusion to the physical scene.

#### Initializer-only control on current frozen detection

Reconstruct single-face fields with the original T1 terminal-start construction, take their minimum, then complete the joint update. The actual cached $V_0$ and production settings remain unchanged.

| Case | Updated fresh single-face union vs joint reference: full-state max difference | Difference from cached path on final XY slice | Physical-free miss against physical reference |
|---|---:|---:|---:|
| Burger A01 | 6.07e-13 | 7.01e-11 | 46, unchanged |
| Burger A09 | 3.01e-12 | 5.74e-12 | 58, unchanged |

These residual discrepancies are not removed by replacing the cached initializer. This does not say raw cache reuse is error-free; its ordering and max certificate remain separate issues.

#### Are the blue states necessarily unsafe?

At each physical-free discrepancy state, search legal constant turns with $v=0.1$ m/s and $0.25\leq|\omega|\leq1$ rad/s. The analytic trajectory is a full circle, period $2\pi/|\omega|$, repeatable indefinitely. Sample each circle at $N=2048$ points against the full physical scene, including room walls, and use

$$
d_{\rm lower}=\min_k\bigl[d_{\rm obstacle}(p_k)-r_{\rm robot}\bigr]
-\frac{|v/\omega|\pi}{N}.
$$

Distance is 1-Lipschitz and the final term bounds arc distance to the nearest sample. Positive $d_{\rm lower}$ certifies the entire circle. An independent radial-interval circle-to-oriented-box calculation also verifies every reported positive witness.

| Case | Physical-free discrepancy states | Safe indefinitely repeatable circles found | Entire circle inside PDE domain |
|---|---:|---:|---:|
| Burger A01 | 46 | 11 | 11 |
| Burger A09 | 58 | 23 | 20 |

Representative witnesses:

- A01: $(x,y)=(-0.305491,-0.310254)$ m, $\theta=60^\circ$, $\omega=-1$ rad/s. Reference `-0.00459647`, continuous clearance lower bound **12.773 mm**, independent geometric clearance 12.926 mm.
- A09: $(x,y)=(0.074232,0.312796)$ m, $\theta=-132^\circ$, $\omega=+1$ rad/s. Reference `-0.00224761`, lower bound **24.058 mm**, independent geometric clearance 24.212 mm.

Both circles lie wholly inside the PDE domain, ruling out domain exit as an explanation for these counterexamples. They concern this project's static, disturbance-free Burger model, not controller discovery, goal reachability or hardware safety. The other 35/35 states remain unclassified; failure to find this simple witness is not evidence of inevitable collision.

![Initializer / encoding controls and safe-circle counterexamples](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/controls.png)

#### Geometry, encoding and boundary controls

Replace linear rectangle encoding by Euclidean signed distance without changing its negative terminal set. Native boundary values change with the encoding. Then fix the linear-rectangle, SDF-rectangle and physical-SDF problems to the common outer XY values `min(ell_linear, ell_physical)` to separate boundary effects. All joint controls pass upper/lower solves and bracket checks.

| Physical-free XY slice comparison | A01 miss | A09 miss |
|---|---:|---:|
| Original linear rectangle result vs original physical reference | 46 | 58 |
| SDF rectangle result vs original physical reference | 56 | 24 |
| Common boundary: linear rectangles vs SDF rectangles | 5 | 49 |
| Common boundary and SDF encoding: rectangles vs physical obstacles | 56 | 24 |

Changing to the common boundary changes zero signs in the linear-rectangle slice; it changes six physical-reference signs in A01 and zero in A09. The observed pattern is therefore not chiefly an initializer effect or merely an outer-boundary effect. **Finite-grid encoding sensitivity, different geometry, and physical-reference false-unsafe errors all matter.** Rows use different comparisons and are not additive error contributions. SDF does not improve both cases, so this is not grounds to change the default encoding.

Nonnegative stencil weights ensure monotonicity, not continuous-BRT contour accuracy. At finite spacing the neighboring-node mixture introduces numerical diffusion. A smaller iteration residual solves the same discrete problem more precisely; it does not remove spatial/angular discretization error. Validate reference accuracy before judging physical coverage, rather than optimizing solely to cover every blue region.

#### Nested-grid refinement at fixed witness states

Keep geometry, domain, terminal/boundary functions and query states fixed; refine only XY and/or theta. Coarse nodes are nested in the refined grids, so queries require no interpolation. Use only the 11/20 proven-safe states whose full circles remain in-domain. Counts below are negative physical-reference values at those **same proven-safe states**, not resampled cases.

| XY spacing | Theta nodes / spacing | A01 false-unsafe / 11 | A09 false-unsafe / 20 |
|---|---|---:|---:|
| 1 cm | 30 / 12° | 11 | 20 |
| 1 cm | 60 / 6° | 5 | 9 |
| 0.5 cm | 30 / 12° | 10 | 18 |
| 0.5 cm | 60 / 6° | 4 | 8 |

All new upper terminal-start solves meet the `1e-12` residual criterion. This refinement does not repeat lower-bracket certification or establish a global accuracy bound. Theta refinement helps more than XY-only refinement on these fixed witnesses, supporting **angular/spatial discretization as a contributor to physical-reference false-unsafe errors**. Remaining counterexamples prevent treating the refined result as exact ground truth. This refines the local physical-reference grid, not the offline primitive asset; no mars-14 computation is needed.

[Refinement A01](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A01_refinement.json) · [A09](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A09_refinement.json).

[Full A01 controls](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A01.json) · [A09](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A09.json). No production changes or primitive recomputation:

```bash
cd nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_coverage_controls
# Identical positions/headings, no interpolation; domain-contained circle witnesses only.
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_coverage_controls --refine-only
```

<a id="odp-reference-controls"></a>
### 5.2 Independent optimized_dp control: 16/16 complete (2026-12-24)

All 16 sequential Burger A01/A09 jobs completed on mars-14 and were downloaded with archive and per-file checksum verification. The primary target uses full **physical obstacles plus robot radius**, initialized from the terminal rather than cached primitives. Settings: `uMode=max`, no disturbance, `minVWithV0`, periodic theta and native ODP XY derivative boundary. This differs from the original fixed-Dirichlet stationary problem. The [comparison summary](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/summary.json) records the ODP commit and actual source hashes.

These are **finite-horizon numerical BRTs**, not analytic ground truth or a direct error test of stationary M5. Each horizon starts independently from the original terminal. See [05 ODP visualization](05_experiment_a1_gallery.md#odp-visualization) for figures and legends, and [07 §1.2](07_reproduction_and_deployment.md#odp-physical-reference) for remote commands.

**False-unsafe counts on proven-safe states** (each has an indefinitely repeatable collision-free circle):

| ODP setting | Burger A01: 11 witnesses | Burger A09: 23 witnesses |
|---|---:|---:|
| low, XY 10 mm, theta 12°, T=4 s | 10 | 23 |
| medium, XY 10 mm, theta 12°, T=4 s | 2 | 2 |
| medium, XY 10 mm, theta 6°, T=4 s | 0 | 1 |
| medium, XY 5 mm, theta 6°, T=4 s | 0 | 1 |
| Same, T=2 s | 0 | 0 |
| Same, T=8 s | 0 | 1 |
| Same, T=4 s, padding 0.85 → 1.05 m | 0 | 1 |

The count is `count(known_safe_witness AND V_ODP < 0)`, not the total error count over all states. A09 includes three witnesses leaving the old small domain but remaining safe in the physical scene; its denominator is 23 rather than the 20 used in the preceding refinement. Removing selected counterexamples does not certify global accuracy.

**Remaining A09 witness #10**: `(x,y)=(0.144232,0.272796) m`, `theta=-132°`, `v=0.1 m/s`. Constant `omega=-1 rad/s` gives a safely repeatable circle. Analytic circle-to-box distance minus the footprint gives minimum clearance **0.163429 mm**; the sampled Lipschitz lower bound remains **0.010044 mm > 0**. Fine/medium ODP returns `V(T=4)=-0.002733866` and `V(T=8)=-0.002725599`: a remaining numerical false-unsafe. These are model values, not geometric boundary displacements or meters. The clearance is much smaller than the 5 mm grid, making this a near-zero-level-set counterexample rather than a deep interior error. The blue background fixes the initial heading; heading changes along the green circle, so crossing its XY projection does not establish collision.

**Horizon / domain sensitivity** over all exported ROI XY/theta samples (1,713,660 for A01; 1,965,660 for A09), rather than only the plotted heading slice. Nested-grid comparisons use shared nodes without interpolation.

| Comparison | A01 max absolute value difference / sign differences | A09 max absolute value difference / sign differences |
|---|---:|---:|
| T=2 → 4 s | 0.601625 / 4216 | 0.122727 / 236 |
| T=4 → 8 s | 0.005905 / 1 | 0.141217 / 0 |
| T=4 s, padding 0.85 → 1.05 m | 0 / 0 | 0 / 0 |

The negative sets at T=4/8 are close, but values need not be, particularly for A09. This does not establish stationary convergence. Enlarging the domain has no observed effect in this ROI, not a general boundary-independence proof.

**Geometry control** solves the physical signed-distance target and frozen detected-rectangle linear target with identical fine/medium, T=4 s, grid and ODP boundary. Both start from their terminals; **purple is not the cached-primitive or max/min update result**. Differences combine geometry representation and terminal encoding, not detection alone. Physical-safe witnesses need not be safe for the rectangle target, so that control is not scored as physical false-unsafe.

**Interpretation**: independent ODP results support numerical false-unsafe as a contributor to the earlier blue physical-reference gaps; those gaps do not automatically invalidate local updates. Medium accuracy and theta refinement substantially improve this witness set. Remaining geometry differences and other states still require separate analysis. Retain historical figures and identify these new controls separately rather than relabeling finite-horizon ODP as exact ground truth.

Regenerate five figures and summary locally without a PDE solve:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_odp \
  --manifest outputs/a1_odp_reference/manifest.json \
  --compare outputs/a1_odp_reference/returned/results \
  --out benchmarks/results/experiment_a/a1_odp_reference
```

<a id="independent-safety-audit"></a>
### 5.3 Independent safety knowledge audits both references

**A whole-initial-heading-slice audit finds false-unsafe states in both references, substantially more in the old physical-reference.** No PDE is rerun, and M4/M5 signs do not select test points. Search independent safe controls at every interior node of the original A01/A09 XY grid using the full physical scene, including room walls, then query both references at identical states. ODP fields are sampled directly at nested common nodes without interpolation. ODP solve spacing is 5 mm in the fine setting; common evaluation spacing is 10 mm.

**Safety criterion.** Burger has `v=0.1 m/s`. Search 182 admissible constant turns: `omega=±[0.10,0.11,...,1.00] rad/s`. Their circle trajectories satisfy

$$
p(t)=p_0+\frac{v}{\omega}
\begin{pmatrix}
\sin(\theta_0+\omega t)-\sin\theta_0\\
-\cos(\theta_0+\omega t)+\cos\theta_0
\end{pmatrix}.
$$

For each oriented filled box, radii attained relative to the circle center form an interval $[r_{\min},r_{\max}]$. The exact circle-to-box distance is the distance from circle radius $r=|v/\omega|$ to that interval. Take the minimum over boxes and subtract robot radius to obtain whole-circle clearance $\delta$. Accept only $\delta>10^{-9}\,\mathrm m$; failure to find a positive margin is inconclusive. Independently cross-check the representative plus 32 states selected with seed `20261224` per case using 8192 trajectory samples and a Lipschitz bound; all checks pass.

Main counts additionally require **the complete robot-center circle to remain inside the old PDE XY domain**, avoiding counterexamples that merely leave its window. A circle repeats indefinitely, establishing safety for stationary and every finite horizon alike.

| Reference | A01: false-unsafe among 653 proven-safe states | A09: false-unsafe among 1703 proven-safe states |
|---|---:|---:|
| Original physical-reference, stationary | 62 | 84 |
| ODP low, 10 mm / 12°, T=4 s | 61 | 84 |
| ODP medium, 10 mm / 12°, T=4 s | 18 | 21 |
| ODP medium, 10 mm / 6°, T=4 s | 7 | 9 |
| ODP medium, 5 mm / 6°, T=4 s | 4 | 8 |
| ODP medium, 5 mm / 6°, T=8 s | 4 | 8 |

**The earlier 0/1 counts in §5.2 used only 11/23 selected witnesses.** This audit searches the entire slice independently of numerical signs and uses denser control samples. All 4/8 remaining fine-ODP counterexamples are also negative in the old reference, which has another 58/76 errors. These are counts on the certified subset, not global error rates.

**Errors are not confined to grazing states.** Requiring whole-circle clearance $>5$ mm leaves 614/1639 safe states; the old reference misclassifies **32/41**, fine ODP **0/0**. At clearance $>10$ mm, the old reference still misclassifies **17/13**. Maximum proven clearance among remaining fine-ODP false-unsafe states is **1.439 / 4.130 mm**.

Two illustrative counterexamples:

| Case | `(x,y)` m; heading; control | Whole-circle minimum clearance | Original physical-reference value | ODP fine/medium T=4 value |
|---|---|---:|---:|---:|
| A01 | `(-0.145491,-0.390254)`; `60°`; `omega=+1` | 23.401 mm | -0.006154 | +0.174510 |
| A09 | `(0.074232,0.312796)`; `-132°`; `omega=+1` | 24.212 mm | -0.002248 | +0.183254 |

These certify neighborhoods, not merely isolated points: translate the initial position by $\Delta p$ while retaining heading/control, and the complete trajectory translates equally. By the 1-Lipschitz distance property its clearance is at least $\delta-\|\Delta p\|$. Every displacement with $\|\Delta p\|<\delta$ therefore remains safe. Small green disks show these start-position neighborhoods; large green circles show actual center trajectories. This argument does not depend on a PDE grid.

Two necessary checks also pass: all references classify **3111/3042** already-colliding interior states negative. Maximum positive terminal-cap discrepancy is about $1.14\times10^{-7}$ in ODP float32 exports. Neither check excludes free-space false-safe states. Safe controls also yield the continuous physical value bound $J_T\ge\delta/\text{length unit}$; both references violate this bound at some states, so **correct sign does not establish accurate value**. Full diagnostics are in the [JSON](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/independent_witness_audit.json).

**Interpretation and next step.** The old reference is not strict physical ground truth. ODP low behaves similarly on these witnesses; medium accuracy and refinement improve it, supporting numerical scheme/resolution as important contributors rather than choosing a library as truth. Fine ODP retains counterexamples and is not certified ground truth either. This known-safe set is a subset of the continuum safe set; other states remain unclassified. A future false-safe audit requires an independent unavoidable-collision upper bound or verified reachability enclosure, not failed circle searches. Cached primitives, max/min theory, navigation defaults and historical acceptance results remain unchanged.

[Independent safety-set figures](05_experiment_a1_gallery.md#independent-safety-visualization). Reproduce without solving a PDE:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reference_witnesses
```

<a id="gap-certificates"></a>
### 5.4 A1 uncovered states: independent safe / unsafe certificates

**Physical coverage does not pass this audit.** The gaps include both reference false-unsafe states and genuinely physical-unsafe states. One corner state in each of A01/A09 has a stronger diagnosis: collision is unavoidable in the physical scene, yet an indefinitely safe path exists for the represented rectangles. These two discrepancies include **geometry representation error**, not something additional PDE iterations or finer reference resolution alone can remove.

**Scope and mask.** Inventory all 32 cases. All 16 Burger cases have saved physical fields. Only 11 forward-only QBot cases do, and their stationary physical references have not passed acceptance; they are diagnostic candidate sets only. QBot A11/A13/A14/A15/A16 lack the array and are unavailable, not zero-gap passes. Evaluate the nearest initial-heading/speed XY slice, excluding outer XY nodes:

`gap = (W >= 0) AND (physical_reference < 0) AND (physical_clearance >= 0)`.

This is neither the complete 3D/4D state space nor a navigation failure rate. All certificates use the full physical scene, including room walls. A single unknown=free observation does not reveal the whole scene, so many full-domain gaps are unobserved. Report observed-center and rotated-corner masks separately; observed center does not imply footprint or future-path visibility.

**Three exclusive classifications:**

1. `safe_witness`: an indefinitely safe circle, or a constant-turn/QBot-braking prefix followed by a safe circle. Use analytic dynamics and a sampled-clearance Lipschitz bound for the prefix; use exact circle-to-box clearance for the tail. New physical witnesses may leave the old PDE domain; containment is recorded separately. An exiting witness proves physical safety, not correctness of the old artificial-boundary problem.
2. `unavoidable_collision`: enclose positions for **all admissible controls**. Heading-rate and acceleration bounds give velocity-component intervals over each time slab. Integrate those intervals in each physical box's frame. If all four corners of the resulting outer rectangle lie inside one disk-inflated box, convexity places every reachable position in collision. Search 0–2 s with 0.01 s slabs using bounds over each entire slab, **not a finite control sample or one failed rollout**.
3. `unresolved`: neither sufficient certificate succeeds. This is not classified safe or unsafe.

The safety search uses 182 circle controls; prefixes use nine turn rates and 24 durations, plus nine maximum-braking prefixes to `v_min=0.1 m/s` for QBot. No reversing, stopping at zero, or excessive control is used. PDE values do not determine trajectory safety. Archived fields, max/min tolerances and navigation defaults remain unchanged.

#### Results across available cases

| Dynamics / mask | Gap samples | Proven safe | Proven unavoidable collision | Unresolved |
|---|---:|---:|---:|---:|
| Burger, 16 cases, all physical-free gaps | 3302 | 430 | 2187 | 685 |
| Burger, observed center | 1480 | 295 | 623 | 562 |
| Burger, observed center + corner ROI | 470 | 32 | 208 | 230 |
| forward-only QBot, 11 unaccepted physical fields, all gaps | 6037 | 697 | 4711 | 629 |
| forward-only QBot, observed center | 127 | 31 | 35 | 61 |
| forward-only QBot, observed center + corner ROI | 50 | 17 | 4 | 29 |

QBot counts diagnose candidates selected by unconverged physical fields and must not be pooled with Burger as reference accuracy or method success rates. The independent certificates do not depend on reference convergence. Per-state controls, clearance, collision enclosures, masks and source hashes are in the [results directory](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates). Per-case counts follow.

| Case | Gap | Safe | Unsafe | Unresolved | Observed corner ROI: safe / unsafe / unresolved |
|---|---:|---:|---:|---:|---|
| burger_A01 | 46 | 11 | 5 | 30 | 0 / 5 / 0 |
| burger_A02 | 7 | 0 | 7 | 0 | 0 / 7 / 0 |
| burger_A03 | 0 | 0 | 0 | 0 | 0 / 0 / 0 |
| burger_A04 | 131 | 22 | 56 | 53 | 4 / 55 / 31 |
| burger_A05 | 18 | 7 | 11 | 0 | 5 / 8 / 0 |
| burger_A06 | 39 | 11 | 8 | 20 | 0 / 6 / 0 |
| burger_A07 | 0 | 0 | 0 | 0 | 0 / 0 / 0 |
| burger_A08 | 531 | 72 | 253 | 206 | 2 / 58 / 87 |
| burger_A09 | 58 | 23 | 12 | 23 | 7 / 4 / 6 |
| burger_A10 | 71 | 24 | 39 | 8 | 9 / 3 / 8 |
| burger_A11 | 278 | 41 | 89 | 148 | 5 / 62 / 92 |
| burger_A12 | 747 | 104 | 460 | 183 | 0 / 0 / 6 |
| burger_A13 | 1 | 0 | 1 | 0 | 0 / 0 / 0 |
| burger_A14 | 0 | 0 | 0 | 0 | 0 / 0 / 0 |
| burger_A15 | 9 | 6 | 0 | 3 | 0 / 0 / 0 |
| burger_A16 | 1366 | 109 | 1246 | 11 | 0 / 0 / 0 |
| qbot_forward_A01 | 227 | 26 | 187 | 14 | 0 / 0 / 4 |
| qbot_forward_A02 | 414 | 72 | 285 | 57 | 0 / 0 / 0 |
| qbot_forward_A03 | 578 | 170 | 320 | 88 | 1 / 2 / 0 |
| qbot_forward_A04 | 925 | 94 | 800 | 31 | 3 / 0 / 3 |
| qbot_forward_A05 | 204 | 4 | 179 | 21 | 2 / 0 / 2 |
| qbot_forward_A06 | 415 | 7 | 317 | 91 | 0 / 0 / 0 |
| qbot_forward_A07 | 769 | 148 | 588 | 33 | 3 / 1 / 1 |
| qbot_forward_A08 | 755 | 22 | 694 | 39 | 2 / 0 / 8 |
| qbot_forward_A09 | 313 | 11 | 181 | 121 | 3 / 1 / 4 |
| qbot_forward_A10 | 558 | 77 | 461 | 20 | 0 / 0 / 0 |
| qbot_forward_A11 | unavailable | — | — | — | — |
| qbot_forward_A12 | 879 | 66 | 699 | 114 | 3 / 0 / 7 |
| qbot_forward_A13 | unavailable | — | — | — | — |
| qbot_forward_A14 | unavailable | — | — | — | — |
| qbot_forward_A15 | unavailable | — | — | — | — |
| qbot_forward_A16 | unavailable | — | — | — | — |


#### Two counterexamples isolated to geometry representation

| Case / nearest-slice state | Updated W | ODP physical target | ODP detected-rectangle target |
|---|---:|---:|---:|
| Burger A01, `(-0.115491,-0.170254,60°)` | +0.214022508 | -1.250690222 | +0.214022502 |
| Burger A09, `(0.074232,0.132796,-132°)` | +0.059601660 | -1.218522906 | +0.059601661 |

Both ODP columns use fine/medium, T=4 s. Both states lie in the observed-center corner ROI, not merely unseen back-side regions.

**Independent physical-unsafe proof.** Every admissible Burger control satisfies

$$
\|p(t)-[p_0+vt\,e(\theta_0)]\|\le\tfrac12 v\omega_{\max}t^2.
$$

All positions lie in this analytic disk. By the 1-Lipschitz physical signed-distance property,

$$
\ell_{\mathrm{phys}}(p(t))
\le\ell_{\mathrm{phys}}(p_0+vt\,e(\theta_0))
+\tfrac12 v\omega_{\max}t^2.
$$

Here $\ell_{\mathrm{phys}}$ is in meters and already subtracts robot radius. The upper bound is **−21.708 mm** at `t=0.659 s` for A01, and **−39.710 mm** at `t=0.943 s` for A09. This proves collision for all controls independently of either numerical reference. It also confirms all five A01 and all twelve A09 interval-certified points. Across the audit, this simpler disk bound confirms 1517 Burger and 2399 QBot interval counterexamples; QBot uses radius $\tfrac12(a_{\max}+v_0\omega_{\max})t^2$. Remaining interval certificates are not refuted; the coarser bound is inconclusive. All 6898 interval certificates have their four corners rechecked through the independent world-distance API. Four related tests pass.

**Independent rectangle-safe proof.** From the same states, apply `omega=-1 rad/s` for 0.5 s in A01 or 0.85 s in A09, then `omega=+1 rad/s` forever, at speed 0.1 m/s. Clearance lower bounds against all represented rectangles are **3.606 / 3.152 mm > 0**. Rectangles are already C-space targets, so robot radius is not inflated twice. These paths are safe for the represented geometry and unsafe for the physical scene; the corresponding continuous BRT signs actually differ.

There is no contradiction with the theorem: its $J_h$ corresponds to a **specified terminal/geometry/operator/boundary**. It does not establish equivalence or conservative coverage of the physical C-space collision set by the represented rectangles. Here independent paths support a positive value for the rectangle problem, and ODP returns almost the same positive value for that target. **Target representation is isolated in these examples, but all-case causes have not been attributed separately to detection, face fitting, endpoint connections or inward rectangle depth.**

[Classification and geometry-counterexample figures](05_experiment_a1_gallery.md#gap-certificate-visualization). Prioritize a `physical C-space → detected boundaries → rectangle union` containment/gap audit on these two cases, correcting the represented target while retaining cached $V_0$ and the max/min workflow. Then rerun the same certificates. Increasing horizon, iterations or a uniform epsilon cannot substitute for correcting this target discrepancy.

Reproduce without a PDE solve:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_certificates
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_diagnostics
/opt/miniconda3/envs/hj_nav/bin/python -m pytest -q tests/test_a1_gap_certificates.py
```

<a id="reproduction"></a>
## 6. Reproduction and retained artifacts

Existing JSON/PNG evidence is tracked. Large NPZ fields and running checkpoints are ignored, so a fresh clone can read results but does not contain all arrays needed to re-render or resume them. Use a **new `outputs/` directory** to recompute; never delete strict-failure records or weaken provenance checks to resume. Commands assume the local environment at `/opt/miniconda3/envs/hj_nav` and repository location shown below; on another machine substitute its compatible Python and checkout path.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python

# Fetch the configured cached V0 assets if absent.
$PY scripts/fetch_v0.py
$PY scripts/forward_v0.py --verify

# Primary A1: fixed ideal represented geometry; no detection.
$PY -m benchmarks.a_initializer_certificate --workers 1 \
  --cases burger_A09 qbot_forward_A04 --out outputs/a1_theory_review
$PY -m benchmarks.a_initializer_certificate --workers 2 --out outputs/a1_theory_full

# Separate detection follow-up; never overwrite archived case records.
$PY -m benchmarks.a_detection_certificate --unknown free --workers 1 \
  --cases burger_A09 qbot_forward_A04 --out outputs/a1_detection_review
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_detection_review
$PY -m benchmarks.a_detection_audit --allow-partial --out outputs/a1_detection_review

# All 32 cases, fresh output directory.
$PY -m benchmarks.a_detection_certificate --unknown free --workers 2 \
  --out outputs/a1_detection_full
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_detection_full
$PY -m benchmarks.a_detection_audit --out outputs/a1_detection_full

# Separate historical-policy comparison, with separate output.
$PY -m benchmarks.a_detection_certificate --unknown occupied --workers 2 \
  --out outputs/a1_detection_occupied_review

```

The forward-only asset must be installed separately if verification fails; follow [the asset reference](07_reproduction_and_deployment.md#forward-v0). Physical diagnostics retain their [archived commands](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) and input requirements. The existing `a_physical_reference` script has a fixed tracked output directory and no `--out` option; it is not part of a fresh primary A1 run.

Completed cases resume only when settings/source/assets/baselines match and required arrays exist. Source archives permit the documented runner-only pipeline split, not arbitrary scientific changes. Plotting requires saved NPZ slices. The geometry audit also needs the cached V0 assets.

`benchmarks.a_detection_publish` updates the tracked baseline's generated documentation blocks; it is not a generic publisher for arbitrary `--out` directories. Its full CLI also audits/resumes the baseline, requiring its local arrays. Re-running a fresh case does not automatically replace published baseline evidence.

| Evidence | Location |
|---|---|
| Current free-policy records | [a1_detection_free](../nav_core/benchmarks/results/experiment_a/a1_detection_free) |
| Independent scan/geometry/query audit | [geometry_parity.json](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json) |
| Ideal-geometry max/min controls | [a1_initializer_certificate](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate) |
| Historical occupied-policy records | [a1_detection_certificate](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate) |
| Physical finite-horizon pilot | [a1_physical_finite](../nav_core/benchmarks/results/experiment_a/a1_physical_finite) |

<a id="history"></a>
## 7. Investigation history and next step

The [complete investigation archive](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md) preserves figures, numerical controls, proofs and commands under the original section numbers:

| Historical sections | Purpose / outcome |
|---|---|
| T0–T2, §§1–9.1 | Establish common monotone operator, compatible initializers and active-set controls |
| §9.2–9.5 | Reveal actual-cache ordering violations; isolate length/rotation/grid and speed-boundary effects |
| §9.6–9.7 | Primitive-aligned actual-V0 continuation; verify convergence after diagnostic ordering correction |
| §9.8 | Reference-free cold envelope and warm upward supersolution certificate |
| §9.9 | Ideal placed rectangles + actual cache + complete max/min: 32 strict passes |
| §9.10–9.12 | Add frozen detection, compare unknown policy, separate physical diagnostics |

Do not mix the ideal-geometry 32/32 strict result with current detection's 31/32 strict result. The historical occupied batch stopped at 26/32 complete, 16 strict passes, 10 strict failures and six unfinished; it is not a new pending run.

Primary A1 passes all 32 strict checks for ideal represented geometry. Practical agreement in the detection follow-up does not resolve physical coverage. First isolate geometry-coverage loss, then restore sparse execution, finite-window coverage/boundaries, geometry revisions and publication timing one factor at a time, then freeze and run new A2 general online navigation. Current results do not certify arbitrary physical geometry coverage, continuous-time safety or real-time operation.

<a id="sparse-validation"></a>
## 8. A1.2: sparse-execution validation on frozen-detection problems

This follow-up reconstructs detection and actual cached V₀ and requires the raw/terminal-capped union, terminal and observed-map hashes to match the original records. It compares full and sparse max/min fields over **all interior states**, without solving a new physical/reference PDE. Original detection-baseline artifacts and strict/practical acceptance flags remain untouched.

Scheduling acceptance requires elementwise equal max/min fields (`max_abs=0`, zero sign differences), a strict max certificate, identical descending sweep counts and matching convergence flags at the same budget. A11 may match the 30,000-sweep baseline exactly while both remain unconverged: that passes the execution comparison, not a new fixed-point theorem test.

The runner records setup, kernel, queue and final-audit wall times, stencil evaluations, dense sweeps and batching. It warms Numba before timing and preserves source/asset/input signatures plus baseline arrays for compatible resumes. Full-budget cases use the original 1e-11 descending tolerance and 30,000-sweep cap. Timings are exploratory paired measurements under the recorded worker concurrency.

<!-- SPARSE_EXECUTION_STATUS_START -->
**Sparse scheduling: 32/32 complete; 32/32 pass the execution-equivalence comparison.** Pending cases are not passes; this does not change the detection baseline fixed-point convergence flags.

| Dynamics | Completed / 16 | Median max speedup | Median min speedup | Median total speedup | Median max / min work ratio |
|---|---:|---:|---:|---:|---:|
| Burger | 16 | 1.72× | 0.98× | 1.47× | 0.335 / 0.924 |
| forward-only QBot | 16 | 1.71× | 1.03× | 1.29× | 0.202 / 0.716 |

Speedup > 1 is faster; work ratio < 1 means fewer stencil evaluations. Timings exclude JIT and include setup/queue/final audit, under the recorded concurrency; they are not isolated-core latency guarantees.

[Execution summary](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/summary.json)

![Sparse execution comparison](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/scheduling.png)
<!-- SPARSE_EXECUTION_STATUS_END -->

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python

# All 32 frozen cases; a separate output directory, no original A1 overwrite.
$PY -m benchmarks.a_sparse_update --workers 4 --batches 1 \
  --dense-fraction 0.5 --min-dense-fraction 0.1 \
  --out outputs/a1_sparse_full32
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32
# In a separate terminal while the run is active: publish completed cases and update EN/ZH status.
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32 --watch

# Separate batching comparison; settings/source signatures prevent mixed resumes.
$PY -m benchmarks.a_sparse_update --cases burger_A09 burger_A15 qbot_forward_A04 \
  --workers 1 --batches 1 2 4 --dense-fraction 0.5 --min-dense-fraction 0.5 \
  --out outputs/a1_sparse_batching
```
