# 04 Experiment A1: primitive reuse and certified complete-update theory validation

Updated: 2026-12-24.

<!-- A1_THEORY_STATUS_START -->
**A1 — strict numerical validation of the theoretical pipeline: 32/32 strict passes.** Frozen ideal represented geometry → actual cached V₀ length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h. Mathematical proofs are in [03](03_local_update.md); finite experiments do not replace proof or certify physical coverage. [A1 protocol and results](04_experiment_a1.md) · [gallery](05_experiment_a1_gallery.md).
<!-- A1_THEORY_STATUS_END -->

**Primary A1 does not use LiDAR detection.** It validates the solver pipeline for specified represented geometry. Real-detection runs remain a separate [detection / geometry-coverage follow-up](experiment_a1_1_detection.md#detection-followup); their failures, unconverged A11 and physical counterexamples are preserved and are not counted in primary A1's 32/32.

- [Question and pipeline](#pipeline)
- [Fixed problem contract](#contract)
- [Stopping and strict acceptance](#acceptance)
- [Primary A1 results](#results)
- [Detection and physical-coverage follow-up](experiment_a1_1_detection.md#detection-followup)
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

<a id="reproduction"></a>
## 5. Reproduction and retained artifacts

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

```

[A1 artifacts](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate) · [A1 gallery](05_experiment_a1_gallery.md) · [A1.1 detection commands and results](experiment_a1_1_detection.md#reproduction).

<a id="history"></a>
## 6. Investigation history and next step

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
