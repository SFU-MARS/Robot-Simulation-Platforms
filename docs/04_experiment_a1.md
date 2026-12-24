# 04 Experiment A1: frozen detection and complete max/min verification

Updated: 2026-12-24.

**Stage closed for practical agreement: 32/32; strict acceptance: 31/32.** Every case retains the actual cached $V_0$ and passes the max certificate. The unresolved strict case is forward-only QBot A11. This page defines the current protocol and evidence; [03](03_local_update.md) owns the operator and proofs.

- [Question and pipeline](#pipeline)
- [Frozen problem contract](#contract)
- [Stopping and acceptance](#acceptance)
- [Current results](#results)
- [Figures and physical references](#figures)
- [Reproduction](#reproduction)
- [Investigation history and next step](#history)

<a id="pipeline"></a>
## 1. Question and pipeline

Can actual detection → cached $V_0$ → reference-free initializer certificate → complete descending updates match the numerical solution for **the same represented geometry, grid, operator, terminal and boundary**?

```text
Physical scene + full initial state
    → one LiDAR scan → current detection → detected C-space boundaries
    → inward rectangle placement → freeze this geometry
    → actual cached V0 placement / length reuse → raw union
    → terminal cap + common XY boundary → U_c
    → max iteration → full supersolution certificate → B
    → complete min iteration → W

Independent evaluation only:
    same terminal ell → upper iteration; lower initial field → lower iteration
    → convergence / bracket checks → comparison with W
```

Neither reference values nor reference-error masks enter the method initializer or its certificate. The complete solve includes all represented rectangles and interior states. There is no candidate-corner gate, restricted seed mask, obstacle-interior freezing, active queue or online publication deadline. The finite computational domain is retained; “complete” does not mean infinite space.

<a id="contract"></a>
## 2. Frozen problem contract

The original scenario manifest contains 16 cases per dynamics: 12 L-shaped scenes and four negative controls (wall, convex obstacle, corridor and separated endpoints), seed 46. Physical feasibility was checked offline. Initial states include heading and, for QBot, speed; goals specify position only. See [06](06_navigation_experiments.md) for generation and [gallery](05_experiment_a1_gallery.md) for all cases.

| Setting | Burger | forward-only QBot |
|---|---|---|
| Dynamics | Constant speed 0.1 m/s; turn bound 1 rad/s | Speed 0.1–0.8 m/s; acceleration bound 0.5 m/s²; turn bound 0.5 rad/s |
| Footprint radius | 0.124 m | 0.285 m |
| LiDAR / occupancy spacing | 0.8 m / 0.02 m | 2 m / 0.04 m |
| Complete-update XY spacing | 0.01 m | 0.08 m |
| Heading / speed nodes | 30 / singleton | 30 / 11 |
| Arithmetic / CFL factor | float64 / 0.8 | float64 / 0.8 |
| XY domain | Archived case-specific theory domain | Archived case-specific theory domain |

The current runner overrides the frozen study's unknown policy to **free**, keeping only detected obstacle faces. Occupancy retains UNKNOWN labels; observed frontier lines can still be drawn. Excluding frontier primitives changes the terminal and its boundary values. The method and its own matched reference always share the same values; comparisons across unknown policies do not share a terminal.

Initialization uses actual production `grid_min_value` queries, including existing interpolation, fallback and long-face collapse. It does not replace the cache with newly solved single-face fields. `primitive_extension` and `window_extension` CBF margin surrogates are excluded from these raw PDE values. XY boundary is fixed to the detected terminal, heading is periodic, and speed uses constrained self-neighbors. Some Burger initial positions lie outside the archived PDE domain; they are shown in the scene panel, without claiming an updated value at that start.

<a id="acceptance"></a>
## 3. Stopping and acceptance

The method uses the [certified max/min construction](03_local_update.md#certificate). Max acceptance requires a full outward-rounded check with **zero positive residual and zero violating nodes**. This condition has not been relaxed.

| Check | Frozen strict setting |
|---|---|
| Method descending stopping tolerance | $10^{-11}$ |
| Independent upper/lower reference tolerance | $10^{-12}$ |
| Maximum sweeps per solve | 30,000; a failure guard, not a real-time deadline |
| Accepted full-$F$ residual | ≤ $10^{-10}$ |
| Reference bracket and final max discrepancy | ≤ $10^{-8}$ |
| Additional bound check | $\max(J_{\rm lower}-B,0)\leq10^{-12}$ |

The implementation also retains per-solve convergence flags. Exhausting the budget without passing the checks is not strict convergence. Inspect [runner](../nav_core/benchmarks/a_detection_certificate.py) and case JSON for the exact recorded conjunction.

At stage closure, we adopted a **post-hoc practical agreement** criterion: max discrepancy ≤ $10^{-3}$ in model-value units, zero sign disagreement, and a passed max certificate. It is a separate report field; archived strict `passed` flags remain unchanged.

For the full interior mask $\mathcal I$:

$$
N_{\rm miss}=\#\{j\in\mathcal I:W_j\geq0,\ J_{{\rm ref},j}<0\},
\qquad
N_{\rm extra}=\#\{j\in\mathcal I:W_j<0,\ J_{{\rm ref},j}\geq0\}.
$$

These are **sign-disagreement counts on discrete state samples**, not collision counts or geometric areas. The reference is the current terminal-start numerical iterate; when unconverged, it must not be called fixed $J_h$. Small residual, small iterate difference, zero sign disagreement and a narrow upper/lower bracket are different observations.

<a id="results"></a>
## 4. Current results

<!-- DETECTION_FREE_RESULTS_START -->
**Progress: 32/32 complete, 31 pass solver acceptance, 0 pending.** Practical agreement: 32/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate. A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h. Not passed (no convergence claim): qbot_forward_A11.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

Counts cover all interior state samples for the same detected rectangles / grid / operator / terminal / boundary. Physical diagnostics are separate.

32/32 geometry/scan replays audited; independent numpy query maximum discrepancy 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).

[32-case gallery](05_experiment_a1_gallery.md) · [All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)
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

<a id="figures"></a>
## 5. Figures and physical references

The [32-case gallery](05_experiment_a1_gallery.md) retains the four-panel layout and detailed per-case links:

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

# Small fresh run; never overwrite archived case records.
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

This stage supports practical closure of the matched discrete pipeline. Next restore sparse execution, finite-window coverage/boundaries, geometry revisions and publication timing one factor at a time, then rerun A2 and freeze B. Current results do not certify arbitrary physical geometry coverage, continuous-time safety or real-time operation.
