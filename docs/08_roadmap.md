# 08 Roadmap: A1.2 conclusions, commands and implementation order

> [A1.4 online navigation](04.4_experiment_a1.4.md) covers GPU sweeps, CPU query bounds, primitive reuse and fixed-clock and Gazebo Classic trials. [The latest braking experiment](04.4_experiment_a1.4.md#braking) improves offline intervention certificates. Reliable fixed-clock arrival remains open.

Updated: 2026-12-27.

> [Experiment 04.2](04.2_experimenta_1.2.md) defines A1.0–A1.2 and M0–M5, with [ordering counterexamples](04.2_experimenta_1.2.md#ordering), [M5 (Split) checks](04.2_experimenta_1.2.md#split) and [16 feedback simulations](04.2_experimenta_1.2.md#nav). All eight fixed-clock runs stopped early.

> [§2.12](#m0m4) compares M0–M4 on fixed grids and one-step actions. The [previous checkpoint](#a12-pause) remains available. Real-time feedback is still open.

> **A1.2 on mars-13.** [§2.7](#a12-mars13) covers native CPU solves, CUDA validation and bounded asynchronous replay. The earlier experiments in §§2.1–2.6 use blocking replay. [§2.10](#a12-motion) separates startup and update costs and reports version mismatches and infeasible controls in ROS-free feedback simulations. Real-time feasibility remains open.

**Conclusion: A1/A1.1 each pass 32/32 strict checks; A1.2 step 1 passes four cases / 24 events with successive scans, fixed grids and complete updates.** Exact geometry reuse, previous-field warm starts and sparse comparisons also pass; see [§2.5](#a12-step2). Real-time budgets remain unmet. Production navigation has not integrated certified max/min; real-time acceptance remains open.

**Relation to prior evidence:** retain the 32/32 rectangle-`ell` sparse results. The earlier 14-event Burger pilot had out-of-grid A15 queries; this run expands its fixed grid and checks them again. See [§2](#a12-step1); these four cases do not complete all of A1.2 or navigation acceptance.

## 1. Reading and acceptance order

Read [02 detection](02_online_detection.md) → [03 operator/certificate/scheduling](03_local_update.md) → [A1.1 complete results](04.1_experiment_a1.1.md#observed-full32) → [07 commands](07_reproduction_and_deployment.md#a12-reproduction), then follow the A1.2 sequence below. The [Project Progress Report](../docs_zh/project_progress_report.md) provides the overview.

<a id="experiment-stages"></a>
## Experiment route: A1.0 → A1.1 → A1.2 → A2

| Stage | Changed condition | Acceptance and current status |
|---|---|---|
| A1.0 | Ideal represented geometry; actual cached V₀ → max certificate → complete min | Strict numerical validation of the core theoretical pipeline; 32/32 strict passes |
| A1.1 | Actual LiDAR detection; occupied cells + footprint define ell, cached V₀ initializes; frozen complete max/min | 32/32 strict PASS closes frozen observed-geometry solver correctness; complete physical coverage and conservatism remain separate |
| A1.2 | Successive scans/map revisions first, then sparse/warm starts, asynchronous publication, moving windows and real-time budgets | Compare each snapshot with complete baseline; earlier rectangle sparse results do not validate the current ell |
| A2 | General online navigation after the preceding pipeline works | 120 feasible pairs per dynamics across three maps, paired M0/M4/M5; new baseline not yet run |

`length reuse` means **length-dependent value shift + placement coordinate transformation**, not uniform spatial or dynamics scaling. A1.1 closes frozen observed-geometry solver correctness; A1.2 separately validates changing observations and online execution without claiming full physical coverage. Previous targeted closed-loop A2 and general-navigation B records retain their names as **legacy A2 / legacy B**. Artifact paths, frozen configurations and historical outcomes stay unchanged and do not count as new A2 results.


<a id="a12-online-order"></a>
## A1.2 implementation order: observations change as the robot moves

A1.1 freezes `ell` after one scan. Relax that condition first. This sequence is now being implemented; step 1 settings and results are below. Full online integration remains incomplete. Retain actual cached `V₀`, the occupied-cell `ell`, and the same dynamics/operator/CFL, with comparable complete-solve baselines throughout.

| Order | Added online condition | Retained controls | Acceptance |
|---|---|---|---|
| 1 | Robot follows a fixed reproducible short trajectory; successive scans accumulate occupancy and produce per-frame `ell` | Fixed PDE grid, complete max/min, no deadline, blocking replay; no MPPI/CBF | Each snapshot matches its complete reference; identical problems reuse correctly, changed problems do not inherit a falsely current solution |
| 2 | Reduce updated nodes on the same snapshots; evaluate previous-field warm starts | Same grid/boundary and complete acceptance; full solves remain evaluators | Cover all initial residuals and reverse dependencies; additions and deletions both re-establish the certificate; compare total cost against `ell`-start cold solves |
| 3 | Asynchronous worker with fixed scan/control periods | Initially keep a fixed grid and immutable job snapshots | Record observation/submission/completion/publication/query versions and times; old solutions cannot be labeled current; measure backlog, field age, publication latency and missed budgets |
| 4 | Moving/local spatial windows and controller integration | Complete-domain references for the same observations | Check boundaries, missing dependencies, switching and query coverage before A2 closed-loop comparisons |

The fixed grid in step 1 must cover the specified robot replay path, query points and validation region. The earlier Burger A15 replay had the robot outside the original detail window; it validated field revisions, not current-state queries. This run checks `inside_grid` and never silently extrapolates. If needed, predefine a larger domain and regenerate its matched baseline; this is distinct from an online moving window.

Record `map_version`, `ell_hash`, faces/raw-initializer hashes, grid/operator/boundary contract, strict certificate, full residual and matched sign counts for each snapshot. Reuse depends on the entire discrete problem, not just faces or physical obstacle motion. The existing 14-event A09/A15 replay is preliminary evidence: unchanged faces can accompany new occupied cells, and occupied classifications can also disappear.

**Obstacle deletion cannot use descending min updates alone.** The old field may lie below the new problem's `J_h`, requiring a reconstructed/certified initializer. Additions also require `min(raw U, ell)` to enforce `U ≤ ell`, followed by a certificate check; arbitrary previous fields are not assumed valid.

**Test primitive reuse benefits with a separate equal-accuracy ablation.** Compare actual cached `V₀` against `ell`-start cold solves on the same snapshots, including raw query, max, min, queue and final audit time and node evaluations. Existing 32-case sparse scheduling equivalence used rectangle `ell`; it does not validate the new occupied-cell configuration. Quantify efficiency before choosing the sparse/window/asynchronous combination; do not loosen correctness thresholds for speed.

<a id="a12-step1"></a>
## 2. A1.2 step 1: successive scans, fixed grid, complete updates

The first four-case run is complete. Keep controllers and deadlines out: move the robot along a prescribed short dynamics trajectory, integrate scans every 0.1 s, and solve complete max/min for each new `ell`. The question is whether changing observations still produce the discrete `J_h` for the current observed map.

### 2.1 Frozen cases

| Case | Reason | Scan times | Fixed PDE grid |
|---|---|---|---|
| Burger A09 | Connected-face geometry diagnosis; map revisions | 0, 0.1, 0.2, 0.3, 0.4 s | 91 × 91 × 30 |
| Burger A15 | Passage; previous robot query outside detail grid | Same | Expanded before replay to 177 × 177 × 30 |
| forward-only QBot A04 | 4D corner comparison | 0, 0.1, 0.2 s | 99 × 99 × 11 × 30 |
| forward-only QBot A15 | 4D passage comparison | Same | 99 × 99 × 11 × 30 |

Retain original complete initial states and speeds; hold angular rate and acceleration at zero under the actual dynamics. Only Burger A15 expands its domain, retaining spacing, grid phase, heading nodes, operator and CFL. All queries have a two-cell boundary margin. The domain is fixed throughout replay. Recompute the reference on the enlarged domain rather than comparing against the old small-grid field.

### 2.2 Observation versus reuse

After each case's initial and final scan, query the identical frozen snapshot once more without scan integration. This directly tests identical-problem reuse. Reintegrating a scan changes hits/passes and is a different operation.

Record map/ell versions, faces/hash, raw actual-cached-`V₀` union hashes and the grid/operator/boundary contract. Reuse requires the full sampled `ell` and fixed problem to match; unchanged faces alone are insufficient. New problems still start from actual cached `V₀`; previous-field warm starts are not introduced here.

In addition to full-state signs, value discrepancy, reference bracket and the strict max certificate, compare the interpolated robot-state query with that same reference at the same state. `checked_query()` rejects XY/speed extrapolation instead of silently clipping.

### 2.3 Reproduce this run

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
# Fresh output directory; completed checkpoints with identical provenance can resume.
$PY -m benchmarks.a12_observation --preflight-only --out outputs/a12_step1_repro
$PY -m benchmarks.a12_observation --workers 2 --out outputs/a12_step1_repro
# Replay sensing and audit saved complete arrays without further PDE solves.
$PY -m benchmarks.a12_observation_audit --out outputs/a12_step1_repro
$PY -m benchmarks.a12_observation_plot --out outputs/a12_step1_repro
```

Install actual `V₀` assets through [07](07_reproduction_and_deployment.md). Protocol, JSON and PNG are in the [run directory](../nav_core/benchmarks/results/experiment_a/a12_observation); complete `.npz` arrays remain local. Each completed solve is checkpointed. Changed sources/settings require a fresh directory.

### 2.4 Current results

<!-- A12_STEP1_RESULTS_START -->
**Step 1 passes: four cases, 24/24 events.** There are 16 actual scans, 15 complete updates and 9 field reuses.

| Case | Events | Complete updates / reuses | Max value discrepancy | Complete-update total (s) | Reuse checks (s) |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 7 | 4 / 3 | `4.151e-11` | 2.955–3.335 | 0.021–0.024 |
| Burger A15 | 7 | 5 / 2 | `5.830e-11` | 15.559–20.882 | 0.093–0.113 |
| forward-only QBot A04 | 5 | 3 / 2 | `3.764e-10` | 135.192–141.108 | 0.241–0.273 |
| forward-only QBot A15 | 5 | 3 / 2 | `3.739e-10` | 148.087–153.590 | 0.255–0.301 |

Every full-state comparison has `miss = extra = 0`. The mask covers all interior XY × theta/speed nodes and excludes the fixed XY boundary. Maximum full residual is `9.675e-12`; the independent upper/lower reference bracket is `8.303e-11`. Interpolated queries at the actual complete robot states also have identical signs, with maximum discrepancy `2.442e-11` and no out-of-grid clipping.

**What this run establishes:**

- Burger A15 expands from `107×107×30` to `177×177×30` before replay, preserving spacing/phase/axes/operator and fixing the earlier query-coverage gap.
- Burger A09 at `t=0.1 s` receives a new scan without changing the discrete problem, so reuse is valid. At `t=0.2 s`, faces remain unchanged but an occupied cell is added: an update is required. Reuse depends on `ell + grid/operator/boundary`, not faces alone.
- All eight repeated-snapshot checks reuse the field without reintegrating a scan.
- Complete updates remain much slower than the 0.1 s scan period. This is finite-case consistency under changing observations, not online real-time or closed-loop safety acceptance.

**The subsequent sparse / previous-field warm comparison is now complete; see §2.5.** Freeze these snapshots and grids; compare actual cached `V₀`, previous-field and `ell`-start cold paths with a renewed certificate and matched stopping accuracy. Measure max/min node evaluations and total time before adding asynchronous publication.

See [acceptance.json](../nav_core/benchmarks/results/experiment_a/a12_observation/acceptance.json). Per-event versions, hashes, controls, stale-field diagnostics and timings are in the adjacent `*_trace.json` files. Columns below show initial/middle/final scans: orange is observed cells + footprint (`ell<0`); purple is the updated BRT; teal dashed is the **same-ell numerical reference**. Gray denotes physical obstacles and red denotes robot path/heading. BRT plots use the nearest heading/speed node; acceptance covers the complete state grid and actual interpolated robot queries.

These short trajectories do not remove occupied cells, so dynamic obstacle-deletion revisions remain untested; add that direction to warm-start validation.

![Burger A09 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/burger_A09_sequence.png)

![Burger A15 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/burger_A15_sequence.png)

![forward-only QBot A04 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/qbot_forward_A04_sequence.png)

![forward-only QBot A15 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/qbot_forward_A15_sequence.png)

<!-- A12_STEP1_RESULTS_END -->

This is blocking observation replay, not real-time closed-loop navigation. Method timing includes detection, raw queries, max/min and final field audit; references, checkpoint I/O, plots and hindsight stale-field diagnostics are separate. Two concurrent workers do not establish isolated real-time latency. Reuse events still query raw `U`, hash it and audit the full-grid residual for diagnostics; this is not the minimum production cost of accessing a cached field. Sparse/warm/cold comparisons come next on these same snapshots.


<a id="a12-step2"></a>
## 2.5 A1.2 step 2: geometry reuse, previous-field warm starts, then sparse execution

**Execution remains blocking replay, not online real-time.** Freeze step 1 observations/grids/`ell` and change computation only. The first field is the accepted actual-cached-`V₀` method output `W` from step 1, never reference `J_h`. First-frame solve cost is inherited from step 1, not claimed as zero-cost warm initialization.

1. **Geometry reuse:** use the exact occupied-mask cache in [02 §6](02_online_detection.md#geometry-reuse). Reuse unchanged `ell`, evaluate additions only, rebuild for deletion. Independently reconstruct full `ell` on each event as an evaluator and require elementwise equality.
2. **Full warm updates:** for changed geometry, construct `U=min(W,ell_new)` from this arm's previous output, impose the new `ell` boundary, then renew the max certificate and run complete min. Subsequent frames do not restart from raw primitive union. Identical problems reuse the field.
3. **Cold comparison:** start at `ell` with the same problem and tolerance and measure separately. This is an ablation, not a replacement default for cached `V₀`.
4. **Sparse warm updates:** after full comparisons finish, restore existing `solve_sparse()` on the same warm initializers. Start with a full sweep, then track every changed node and its reverse dependencies, without a positive activation threshold. Grid/operator/CFL/boundary/stopping accuracy stay fixed; final `B` and `W` must be bitwise equal to full warm execution.

Freeze `batch_sweeps=1`, max `dense_fraction=0.5`, min `dense_fraction=0.1`. This reduces updated nodes on some sweeps; it is neither spatial-window truncation nor Local CFL. Max still requires a strict certificate, min tolerance is `1e-11`, value/full-residual thresholds are `1e-8` / `1e-10`, and full-state signs must agree exactly.

**Label deletion controls separately:** after each sequence, revert observed geometry from its final to initial snapshot, retain the final robot-query state, force a warm solve from the final method field and disable the whole-field cache shortcut. This checks whether max removes old-field overconservatism after occupied-cell deletion. It is an artificial geometry revision, not another LiDAR scan or a moving-obstacle navigation experiment.

Run in the workspace containing step 1 full local arrays; references need no new solves:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -m benchmarks.a12_warm_update --stage full --workers 2
$PY -m benchmarks.a12_warm_update --stage sparse --workers 2
$PY -m benchmarks.a12_warm_audit
$PY -m benchmarks.a12_warm_report
```

These commands need local `a12_observation/*.npz`, not just tracked JSON. Outputs go into separate `a12_warm_update/`; source/input hash changes refuse resume rather than overwrite records. Two workers parallelize different cases only. Geometry/max/min/audit timings are separate; solver timings exclude reference loads, checkpoint I/O and JIT warmup.

<!-- A12_WARM_RESULTS_START -->
**Step 2 passes: four cases, 24 original events plus four artificial deletion controls, independently audited for both full and sparse warm paths.** All method/reference signs agree; maximum discrepancy is `5.655e-10`. Sparse and full warm final `B` and `W` are bitwise identical.

**Median solver times for changed-scan updates** (seconds; exclude initial frame, exact reuse and artificial deletion controls):

| Case | Changed scans | ell-start cold | Full warm | Sparse warm |
|---|---:|---:|---:|---:|
| Burger A09 | 3 | 0.755 | 1.652 | 1.006 |
| Burger A15 | 4 | 4.251 | 7.727 | 4.324 |
| forward-only QBot A04 | 2 | 48.718 | 72.386 | 35.778 |
| forward-only QBot A15 | 2 | 56.149 | 93.871 | 46.395 |

Sparse update-node evaluations / full warm (exclude certificate checks, queue and audit work):

| Case | Max phase | Min phase |
|---|---:|---:|
| Burger A09 | 21.6% | 82.6% |
| Burger A15 | 15.1% | 82.2% |
| forward-only QBot A04 | 15.8% | 42.4% |
| forward-only QBot A15 | 6.9% | 70.2% |

**Geometry reuse works:** across 16 actual scans (exclude the eight deliberately repeated snapshots from the benefit count), cell-to-grid level evaluations fall from 1,381 full-rebuild contributions to 392, a `71.6%` reduction. Every `ell` is elementwise equal to full reconstruction. One contribution evaluates one cell on the query grid; this is not a PDE state-node count. All four deletion controls rebuild geometry and correctly remove the old minimum.

**Do not assume warm starts are fastest.** Retain the same-accuracy cold comparison above. Actual cached-`V₀` initialization is still required for the first frame; inheriting that field is not zero-cost startup. A field close to `J_h` can still have roundoff-scale positive residual under the strict outward-rounded max certificate. Initial-certificate diagnostics are saved; do not interpret this work as the physical influence region of newly added cells. No epsilon relaxes certification.

**Real-time remains unachieved.** Sparse scheduling removes some PDE work, but changed-map solves still take seconds and miss the 0.1 s scan period. Parallel case workers are not asynchronous navigation. Next target max recertification and remaining propagation costs, then validate bounded asynchronous workers, versions, backlog and publication latency. Production navigation does not yet use this path.

| Deletion control | Removed cells | Full warm (s) | Sparse warm (s) |
|---|---:|---:|---:|
| Burger A09 | 3 | 2.488 | 1.080 |
| Burger A15 | 21 | 13.561 | 8.271 |
| forward-only QBot A04 | 5 | 170.427 | 60.854 |
| forward-only QBot A15 | 25 | 170.930 | 89.840 |

![A1.2 blocking replay cost comparison](../nav_core/benchmarks/results/experiment_a/a12_warm_update/cost_comparison.png)

[Full audit](../nav_core/benchmarks/results/experiment_a/a12_warm_update/acceptance.json) · [Timing and work summary](../nav_core/benchmarks/results/experiment_a/a12_warm_update/comparison.json)
<!-- A12_WARM_RESULTS_END -->

<a id="a12-certificate-reuse"></a>
## 2.6 Inheriting certificates for added obstacles: correctness passes, this implementation is not faster

**A certified previous output can skip the next max iteration when only occupied cells are added.** All 24 events plus four synthetic deletion controls pass; all 11 added-geometry updates use `max_sweeps=0`. However, the new per-operation upward-rounded min kernel is more expensive. Median update times did not improve in any of the four cases, so this remains opt-in. Execution is still blocking, without a controller or asynchronous worker.

### Method

Reuse the same §2.1 snapshots, fixed grids, stored-coefficient PDE stencil and accuracy thresholds. The first field is the archived **actual cached-`V₀` method output**, never the reference. A one-time conversion establishes a certificate retained during descent. Original `V₀` startup costs remain inherited and are separate from conversion timings.

- **Identical discrete problem:** reuse the entire field and check the current robot query.
- **Only additions:** verify `ell_new <= ell_old` everywhere and the previous certificate. Set `U=min(previous_field,ell_new)` and proceed directly to the new min update. Full pre/post inheritance checks remain included in solver time.
- **Deletions:** recertify with max, then min. All four synthetic deletion controls use this route.

[03 §4.4](03_local_update.md#certificate-reuse) gives the proof and floating-point construction. A small ordinary-min roundoff residual is not a strict certificate. The prototype uses the same monotone upward-rounded operator for checking and descent, without relaxing the certificate or changing obstacle `ell`. The fixed lower anchor is `-max(1, 2*(map_resolution+footprint_radius)/length_unit)`; every frame checks that fields stay above it. It is not obstacle padding.

### Acceptance and timing

**All 28 events have zero method/reference sign differences.** Maximum value discrepancy is `5.660e-10` and maximum original-operator residual is `9.734e-12`. The new certificate has strictly zero positive residual at every event.

Burger A09 also has a full-execution control: final fields are **bitwise identical** to sparse at all eight events. Reloaded arrays receive full new-certificate, original-operator residual, reference bracket, value, sign and robot-query audits. An additional 80-digit Decimal check evaluates the original stored-coefficient supersolution inequality at 64 sampled states per event; sampling supplements rather than replaces the full certificate. `legacy_outward_check` is retained diagnostically, without conflating the two rounding enclosures.

| Case | Added-geometry updates | Previous sparse max/min (s) | Preserved certificate (s) | One-time conversion (s) | Deletion control (s) |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 3 | 1.006 | 1.551 | 0.520 | 0.861 |
| Burger A15 | 4 | 4.324 | 9.027 | 2.210 | 9.117 |
| forward-only QBot A04 | 2 | 35.778 | 56.403 | 18.547 | 54.342 |
| forward-only QBot A15 | 2 | 46.395 | 117.366 | 19.423 | 97.351 |


The two update-time columns are medians over added-geometry frames, excluding first frames, exact reuse and deletion controls. They include inheritance checks, max/min and their final checks; exclude JIT, reference I/O, independent acceptance audits and checkpoint writes. Conversion excludes the previously paid actual-`V₀` startup cost. Both sparse runs use two case workers, but these are single-run wall times rather than statistically replicated speedup estimates.

| Case | New / previous update-node evaluations | New mean min evaluated fraction |
|---|---:|---:|
| Burger A09 | 73.5% | 69.2% |
| Burger A15 | 82.7% | 74.1% |
| forward-only QBot A04 | 69.4% | 31.1% |
| forward-only QBot A15 | 90.1% | 66.0% |


Update-node counts exclude certificate, queue and audit work. Skipping max and sparsifying some min sweeps saves evaluations, but per-node upward rounding offsets these savings. **This establishes when repeated max can be omitted; it does not establish a faster implementation.**

![Certificate inheritance: blocking replay cost comparison](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/cost_comparison.png)

[Frame audits](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/acceptance.json) · [Timings and node counts](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/comparison.json)

### Reproduction

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
# Full/sparse bitwise control on Burger A09, then all four sparse cases.
$PY -m benchmarks.a12_certificate_reuse --stage full --cases burger_A09 --workers 1
$PY -m benchmarks.a12_certificate_reuse --stage sparse --workers 2
$PY -m benchmarks.a12_certificate_report
```


Requires step-1 local `a12_observation/*.npz`; the report also reads step-2 sparse timing records. JSON alone cannot re-audit complete fields. Results go to `a12_certificate_reuse/`; changed source/input hashes reject record reuse. Retain startup conversion and deletion controls rather than selecting only cheap additions.

### Rounding microbenchmark: replacing nextafter with bit operations did not help

An IEEE-754 binary64 successor was tested as a replacement for `nextafter(x,+inf)`. One million random bit patterns plus signed-zero, subnormal and infinity edges passed; single full sweeps for both dynamics were bitwise identical. Ten alternating repetitions on random fields gave median times of **Burger: 10.18 → 12.13 ms;forward-only QBot: 132.61 → 234.14 ms**. The replacement was slower, so it is not wired into the solver or made the default.

This is an isolated-sweep microbenchmark, not complete-convergence or real-scene acceleration evidence. See [rounding_cost.json](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/rounding_cost.json). The negative result points toward the overall arithmetic implementation and a provable rounding enclosure, rather than a manual nextafter replacement; any new enclosure must still validate its bound and monotonicity independently.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q tests/test_rounding.py
PYTHONPATH=. NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 /opt/miniconda3/envs/hj_nav/bin/python benchmarks/rounding_cost.py \
  --out ../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/rounding_cost.json
```


### Next sequence

1. Retain the inheritance result and baseline; optimize **rounding overhead in the min kernel**, requiring bitwise equivalence. Do not gain speed by ignoring positive residuals.
2. Reduce remaining min propagation work by analyzing changed nodes and reverse dependencies, then test sparse/dense scheduling. Retain full residual audits before introducing truncated windows or Local CFL.
3. Then integrate a bounded asynchronous worker and validate snapshot versions, field age, backlog and publication latency. Asynchrony alone does not reduce PDE work.

### Existing scan pilot: inspect records and rerun

Inspect saved records first. This reads Git-tracked JSON and needs no local `.npz`:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY - <<'CHECK'
import json
from pathlib import Path
base = Path('benchmarks/results/experiment_a')
a = json.loads((base/'a11_observed_cells_full/acceptance.json').read_text())
print('A1.1 completed / passed:', a['completed'], a['passed'])
print(a['groups'])
r = json.loads((base/'a11_observed_sequence/summary.json').read_text())
print('Scan replay:', [(c['case']['id'], len(c['events']), c['all_passed']) for c in r['cases']])
CHECK
```

Independently rerun the existing scan pilot, not the unimplemented full A1.2:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
mkdir -p outputs/a12_scan_replay
cp benchmarks/results/experiment_a/a11_observed_sequence/protocol.json outputs/a12_scan_replay/protocol.json
$PY -m benchmarks.a_observed_sequence --out outputs/a12_scan_replay
```

Use the local `/opt` environment and actual `V₀` assets; see [07 environment/reproduction](07_reproduction_and_deployment.md#a12-reproduction). No new mars-14 primitive solve is required. Independent `outputs/` preserve frozen records. `observation_time_s` is replay time, not wall-clock real-time execution.


<a id="a12-mars13"></a>
## 2.7 mars-13 native baseline, GPU scheduling and asynchronous replay

**P0.** The historical Mac artifacts retain their original status. On Linux the second Burger A09 ideal face has a one-ULP length difference, affecting its half-width and center. The native runner checks the stored rectangles against the original ideal `ell` hash and separately records native placement. It retains the old assertions in the historical runner. The 24 map and occupied-cell `ell` hashes match. All 24 placed-face and raw-initializer hashes differ. Rechecking the 28 saved Mac certificate fields with Linux coefficients gives positive residuals up to `3.553e-15`. The Mac coefficient arrays are unavailable, leaving the cause unresolved. Keep these checks separate from native acceptance.

The new runner saves the actual binary64 coefficient arrays and hashes, including `cx`, `cy`, `bt`, `bv`, `center_upper` and `L`. The native CPU run starts with actual cached V₀ and passes 15 unique full solves with independent upper/lower references and 9 reuses. The new problem key includes the stored coefficient hashes. The observation times, occupied-cell target, dynamics, fixed domains, boundary, global CFL and strict tolerances match §2. Each GPU arm starts from the corresponding native method field.

**P1 and P2.** The optional CUDA implementation keeps the order of binary64 operations, disables FMA contraction and uses the same `nextafter` operations. Each Jacobi step reads a fixed input buffer. A dense first sweep covers all initial residuals. If fewer than 10% of nodes changed, the next sweep checks each node's stencil inputs against the previous change flags. This computes the reverse frontier by gathering flags, including self, periodic heading and constrained speed. It still visits the entire grid to check flags. The evaluation count covers stencil proposals. CPU checks cover the entire field before and after descent.

The paired run passes 24 replay events and four forced deletion controls. All 11 additions inherit the certificate. Deletion max sweeps are 289, 402, 1577 and 1510 in table order. Dense and frontier executions agree bitwise on B and W for the updated problems in each arithmetic path. The independent CPU audit gives zero positive certificate residual, zero sign discrepancies, maximum value discrepancy `5.660e-10` and maximum original residual `9.734e-12`.

Single replay on Ryzen 9 5950X and RTX 3080. Times are solver medians in seconds over changed scans with transfers and internal checks. Exclude initialization, sensing, independent evaluation and storage. The last two columns divide frontier evaluations and actual changes by full interior nodes summed over the same min sweeps.

| Case | Cold GPU | Warm GPU frontier | Inherit GPU dense | Inherit GPU frontier | Evaluated | Changed |
|---|---:|---:|---:|---:|---:|---:|
| Burger A09 | 0.044 | 0.083 | 0.082 | 0.075 | 57.2% | 10.4% |
| Burger A15 | 0.174 | 0.314 | 0.317 | 0.299 | 58.7% | 15.2% |
| Forward-only QBot A04 | 1.004 | 1.387 | 2.284 | 1.623 | 30.4% | 8.1% |
| Forward-only QBot A15 | 1.096 | 1.521 | 2.464 | 2.031 | 57.4% | 17.3% |

Cold starts directly at `ell` with ordinary descending arithmetic and is fastest here. Its final field has no automatically inherited certificate. Preserve the negative bit-operation result in §2.6. The CPU probe combines precomputing `up(W-L)` with nested speed/heading indexing. Monotonicity allows max of transformed neighbors. The ten alternating single sweeps per first addition include building the shifted array, keep results and changed indices identical, and reduce median time by about 27–36%. This probe has no production effect.

**Paired min benchmark.** Starting at the same certified B on the first addition in each case, the converged CPU sparse and CUDA frontier results are bitwise equal. This measures one CPU core against a GPU path with CPU checks, including transfers and solver checks, excluding the preceding inheritance. Methods rotate order after warmup. The first three cases use medians of three runs. QBot A15 is a single pair. These are case-specific comparisons on mars-13.

| Case | Event | CPU sparse (s) | CUDA dense (s) | CUDA frontier (s) | CPU / frontier |
|---|---|---:|---:|---:|---:|
| Burger A09 | e03 | 1.758 | 0.056 | 0.051 | 34.7× |
| Burger A15 | e02 | 10.034 | 0.221 | 0.204 | 49.3× |
| Forward-only QBot A04 | e02 | 12.816 | 1.743 | 0.929 | 13.8× |
| Forward-only QBot A15 | e02 | 168.653 | 2.139 | 1.676 | 100.6× |

**P3.** One worker processes immutable observations with at most one running and one replaceable pending job. Every solve compares with its actual predecessor. Queries require the current problem key and a verified observation age of at most 100 ms. Track field origin separately when unchanged geometry permits reuse. The first run exposed a 6.02 s A09 publication and control jitter above 100 ms on QBot. We retained that run, explicitly warmed the read-only signature and released the GIL during the same complete certificate scan.

The warm trial uses 100 ms frozen scans, a 50 ms query period, 200 ms of additional queries, precomputed initialization and a final drain. It includes 10 publications after initialization, eight late, and two superseded pending jobs. Maximum observed query jitter was 0.161 ms, yet only 9/44 queries could use a field. Of the other queries, 31 had a different problem and four were expired. None returned a stale value. The nine available queries all precede the first change in their respective problems. Replay uses the most recent sampled state. It excludes live sensing, control decisions and startup costs. **Real-time feasibility remains open.**

Reproduce with [07 §1.1a](07_reproduction_and_deployment.md#a12-native). The original personal run is under `nav_core/outputs/a12-mars13-mHxQmlVe/`. Keep `async/` and `async_warm/` separate. Next, profile the repeated full CPU checks, compare equivalent GPU checks against the CPU audit, and measure longer streams including the sensing pipeline before considering controller integration.

<a id="a12-resident"></a>
## 2.8 GPU-resident local update, reverse dependencies and certificate repair

**Protocol.** The [reproduction commands](07_reproduction_and_deployment.md#a12-resident) use the §2.7 numerical contract and native method seeds. Four variants each passed 24 replay events and four synthetic deletions. Every final field passed the original CPU full-grid and query checks with zero certificate positive residual and zero full-state sign discrepancies. Maximum absolute discrepancy against the full reference was below `5.661e-10`, and the original operator residual was below `9.734e-12`. GPU maxima and violation counts matched CPU checks for the clipped seed, B and final W. All three direct certificate-preserving variants reproduced the previous B and W bit for bit. Split follows its own certified predecessor and may produce different bits.

**Device state.** A private CUDA session retains W, scratch, coefficients, flags and the current terminal field. A new observation transfers one XY plane. For additions, the last successful full audit establishes the old certificate. Preparation checks pointwise terminal ordering, clamps and audits the new field. Any increase disables inheritance. The original GPU sweep kernel with 10% switching is the resident gather control. A final GPU reduction checks finite values, anchor, cap, XY boundary, both shifted residuals and the original operator residual. Only audited W is downloaded in timed runs. A separate validation run also downloads B. A failed update closes the session.

**Scheduling.** Each (x, y, v) tile encodes its 30 headings in a mask. The first sweep is dense. On compact sweeps the mask gathers from the coefficient-selected XY neighbors, both periodic heading neighbors, valid adjacent speeds and itself. The queue stores tiles with a nonempty reverse frontier. Each active lane reads the old Jacobi buffer. An omitted node did not change in the previous sweep, so the second buffer already has its value. None of its stencil inputs changed, hence repeating the same update would leave it fixed. This induction relies on a fixed operator and terminal within each phase. At 10% the compact and gather evaluation and change counts agreed sweep by sweep. Switching below 50% changed nodes instead reduced total shifted min evaluations over 11 additions by 63.4% relative to 10%. The threshold only selects execution order and work. Mask construction still visits all tiles.

**Split descent.** For an inherited B with `T_L(B) ≤ B`, ordinary capped min produces a private X with `X ≤ B`. Require finite values in the anchor interval and the fixed boundary. Monotonicity gives `max(X, T_L(X)) ≤ B`. Repeating this projection produces a nondecreasing sequence bounded by B. In finite binary64 arithmetic with the fixed monotone operator and valid intermediates, it stabilizes at a supersolution. This argument gives no bound of 30,000 sweeps. Exceeding the budget aborts. Require a full strict check before final shifted min and another at completion. All 11 ordinary candidates failed the initial check, with maximum positive residual `1.954e-14` rounded up. Repair took 107–681 max sweeps followed by one shifted min sweep. Count this work separately from the zero max sweeps for inheritance. Synthetic deletions use the usual strict projection.

**Matched timing in ms.** Rerun the previous GPU path with CPU checks and each variant on the same machine. Rotate execution order and take the median of three runs per addition followed by the case median. Include transfers and internal checks, exclude setup, sensing, independent CPU evaluation and disk I/O. Split includes the full repair. QBot has only two additions per case.

| Case | Previous | Gather 10% | Compact 10% | Compact 50% | Split 50% |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 71.9 | 19.4 | 19.2 | **16.2** | 19.2 |
| Burger A15 | 293.6 | 91.9 | 96.1 | 79.3 | **67.3** |
| Forward-only QBot A04 | 1623.1 | 687.5 | 616.1 | 541.1 | **452.0** |
| Forward-only QBot A15 | 2002.1 | 1106.8 | 1079.3 | 954.7 | **557.7** |

At 10%, compaction alone had mixed effects. Device residency and GPU checks account for most of the gain on Burger. Split won three case medians and lost on A09. The 50% setting is exploratory. These observations establish neither a universal threshold nor a real-time guarantee.

**Timed asynchronous replay.** Compact 50% and Split 50% each ran three times with the §2.7 bounded worker, 100 ms scans, 50 ms queries aligned with scans and a 100 ms freshness limit. Initialization preceded timing. The last scan was followed by 200 ms of queries and queue drain. Both methods served 36 of 132 ticks each. Nine of these 36 were after the first changed scan in their case, all on Burger A09. No mismatched or expired field was returned. All 12 changed Burger A15 publications per method met 100 ms, yet none reached the 50 ms query. A new scan takes priority at 100 ms, and the last field expires. The logs show 6/12 compact and 12/12 split A15 publications by 80 ms. This is a retrospective diagnostic, without changing query times. All QBot updates exceeded 100 ms.

Over the six timed additions per QBot case, median nearest and repair time were 221 and 230 ms for A04, 316 and 234 ms for A15. The original run is in `nav_core/outputs/a12-resident-GC7qx4nj/`. Next measure the QBot repair and nearest phases separately over longer streams, and test scan/query phase sensitivity with unchanged validity checks. The experiments exclude live sensing, control and startup. Production defaults are unchanged.

<a id="a12-open"></a>
## 2.9 Split diagnostics and online open-loop simulation

**Paper candidate.** Keep fast descent with strict repair as the primary experimental method, direct strict descent as its control and [one-sided error bounds](03_local_update.md#a12-candidate) as diagnostics. A raw primitive union is the minimum of placed cached value tables. On all four first frames, raw exceeded the terminal cap at some nodes. Even after clipping and imposing the XY boundary, every case failed the original outward check. Forward-only QBot A15 also had a clipped minimum of −1.158 below the shifted anchor −1. The legacy max uses the unshifted stencil. Run legacy max and ordinary min first, then convert that method field with shifted max and strict descent to obtain the first certified predecessor. Startup regenerated the raw union and legacy method field bit for bit against native data. Subsequent additions inherit B without initializer max. Retain the explicit GPU check of B as a diagnostic safeguard.

**Ordinary candidates.** Across 11 additions, zero full-grid sign mismatches against the same-problem numerical reference, maximum discrepancy below `5.655e-10`, yet 11 failed shifted certification. The largest history-based undershoot allowance was below `1.253e-11`. The largest bound from the post-repair witness was below `7.479e-13`. The worst-case residual-only factor had base-10 logarithms of about 57, 111, 157 and 157 in table order. All candidates met the downward tolerance before repair. All 11 final strict descents took one sweep and passed full audit. The algorithm retains the convergence loop.

**Online inputs.** Constant zero control from each prescribed initial state, exact dynamics evaluated at scheduled times, simulated ray casting, incremental occupancy, occupied-cell level update, immutable snapshots, one serial mapping worker, one bounded GPU worker, actual query-time pose. Per case run one deterministic sequence and three wall-clock sequences at each query offset, 0 and 30 ms. Scans every 100 ms, queries every 50 ms. There are five scans per Burger case and three per QBot case, with two query ticks per scan and no extra query tail. Simultaneous scan submission precedes query. Reject pending maps, mismatches and observations older than 100 ms. All runs matched native scan poses, map digests, versions and terminal planes. Every field was published, matched its deterministic counterpart bitwise and passed post-run checks, including fields published after the final query.

The first two numeric columns count clipped first-frame violations and shifted conversion sweeps. Remaining columns exclude initialization and reuse. They show median scheduled scan to publication latency including queueing, query availability on changed scans, and publications over 100 ms. Pairs give the 0 and 30 ms offsets.

| Case | Legacy violations | Conversion max | Published ms (0 / 30) | Available (0 / 30) | Late (0 / 30) |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 25,077 | 107 | 31.1 / 30.5 | 9/18 · 14/18 | 0/9 · 0/9 |
| Burger A15 | 314,550 | 150 | 89.7 / 89.1 | 0/24 · 3/24 | 0/12 · 2/12 |
| Forward-only QBot A04 | 589,267 | 387 | 648.6 / 645.1 | 0/12 · 0/12 | 6/6 · 6/6 |
| Forward-only QBot A15 | 719,151 | 500 | 884.4 / 892.3 | 0/12 · 0/12 | 6/6 · 6/6 |

A15 Burger missed two deadlines even though the frozen split run in §2.8 was always under 80 ms. Startup from the first scan through initialization was timed separately with simulation paused. Warm trial medians were about 0.12, 0.56, 2.49 and 2.80 s respectively, excluding setup and asset loading. These short, noiseless prescribed trajectories do not establish sustained throughput, closed-loop feasibility or safety. No controller or fallback was applied. [Reproduction](07_reproduction_and_deployment.md#a12-open) uses a fresh root. This run is under `nav_core/outputs/a12-open-vClirxWQ/`.

<a id="a12-motion"></a>
## 2.10 What do primitives, previous fields and faster kernels contribute?

**IROS study design.** Evaluate the roles of a placed primitive union, the certified local update, and usable closed-loop decisions separately. In the first two startup columns the same legacy outward max, ordinary descent and shifted conversion start from either the union or ell. Legacy max starts at the clipped initializer with fixed boundary and ends only when the full outward audit has zero violations. Direct ell starts strict descent at the terminal field, already a supersolution. All three use the original GPU library and include setup from prepared arrays. They exclude sensing and placement, so the union already gets its inputs for free.

The next two columns compare 11 additions on the new GPU variant, with device buffers prepared for both paths. Restart performs strict descent from ell. Split uses its actual certified predecessor and includes repair, checks and download. Three measured repeats after warmup, rotating order, first taking medians per event then per case. All timings in ms. The final columns count feasible decisions with current fields over attempted ticks in the 20-scan trials.

| Case | Union | Matched ell | Direct ell | Restart | Split | CPU original → JIT | Shadow | Feedback |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Burger A09 | 102.3 | 78.9 | 30.2 | 24.6 | 18.2 | 3.17 → 0.62 | 40/40 | 40/40 |
| Burger A15 | 405.9 | 311.8 | 116.3 | 97.6 | 63.0 | 7.91 → 1.05 | 20/40 | 2/3 |
| Forward-only QBot A04 | 2196.7 | 1512.5 | 1199.2 | 1016.7 | 434.6 | 4.38 → 0.87 | 2/40 | 2/3 |
| Forward-only QBot A15 | 2336.4 | 1622.7 | 1414.3 | 1215.7 | 558.6 | 7.35 → 1.03 | 2/40 | 2/3 |

The union saved 1, 91, 8 and 0 ordinary min sweeps against matched ell but cost 273, 366, 919 and 966 additional legacy max sweeps. It slowed all four first solves. Previous-field Split beat strict restart on all 11 additions, with case median ratios 1.35–2.34×. This comparison combines temporal reuse and a different descent algorithm. It cannot establish a primitive-specific speedup. Evaluate when primitive placement pays off before claiming a latency benefit.

**Kernel and numerical checks.** With gradual underflow and binary64, round-up addition of the smallest positive subnormal to a finite double produces its successor since the gap is at least that subnormal. Preserve negative zero from minus that subnormal and handle negative infinity explicitly. The [CUDA intrinsic](https://docs.nvidia.com/cuda/cuda-math-api/cuda_math_api/group__CUDA__MATH__INTRINSIC__DOUBLE.html) operates on the already rounded value. The experimental library matched nextafter bitwise on 1,012,076 non-NaN inputs. B, W and per-sweep work histories matched the original library for conversions, additions and synthetic deletions. Median repair time fell 11.5–15.1% and full Split time 5.6–6.7%. Retain the previous negative bit-manipulation result. For new scans a separate dense CUDA full-F evaluator starts at ell and at the lower field, matching the CPU reference arrays bitwise on each first frame. It shares stencil code. CPU validation checks every publication against both references and audits residuals. Superseded jobs have no published solution.

**Motion trials.** The optional Numba CPU implementation preserves NumPy trigonometry and compiles ray intersections, counts integration and occupied-cell levels. Compare one warmup and three alternating passes, excluding the first scan. The CPU column measures complete input preparation, including state, hashes and snapshots. All hit/pass arrays and terminal hashes matched. One 20-scan shadow run per case uses zero turn rate. Forward-only QBot brakes at −0.5 m/s² for 0.8 s then coasts. The initial continuous-braking experiment reached 0.09999999999999998 m/s on A04 and failed the speed-axis guard. Keep the failed run and original guard. The accepted experiment uses a separate trajectory.

Scans arrive every 100 ms. Query at offsets 40 and 90 ms with 100 ms validity. Startup pauses the simulation clock. These are experimental periods. The discrete HJ-CBF uses one 50 ms prediction, gamma 0.2, zero margin, nine turn rates and five accelerations in 4D plus nominal. Shadow decisions never affect motion. In feedback, apply feasible controls at simulated tick times with ideal sample and hold. Stop on missing data, expiry or infeasibility. No fallback, actuator delay or hardware. All four 20-scan shadow trials saw deletions. QBot superseded 15 and 16 pending jobs. In the short feedback trials A09 had no intervention, and the other three stopped at 140 ms on a version mismatch. No real-time guarantee follows.

**Longer A09 approach.** One additional 40-scan shadow trial had 51 feasible and 29 infeasible decisions. In feedback the filter changed four consecutive commands at 2.39–2.54 s to −0.25, −0.5, −0.5 and −0.75 rad/s. The trial stopped at 2.59 s on its 52nd decision. The matching reference gave the same control or failure at every tick. At that state, h was 0.095349 in model units. Even 4,097 evenly spaced rates gave a best successor of 0.073738 against a required 0.076279. The positive successor fails the discrete rate condition. This sample establishes neither collision nor continuous-control infeasibility. Next isolate rate feasibility from staleness by comparing the exact same poses, horizons and reference fields.

[Reproduction](07_reproduction_and_deployment.md#a12-motion) uses a fresh directory. Original personal run under `nav_core/outputs/a12-motion-Qu4rla4g/`, with the failed experiment under `motion/`, source snapshot `brake_snapshot.py`, accepted trials under `coast/` and `approach/`.

<a id="a12-pause"></a>
## 2.11 A1.2 checkpoint and next research question

**Decision on 2026-12-26.** Pause solver optimization and navigation integration. Retain the fixed-grid max/min solver and independent full-grid checks for future comparisons. The 24 replay events and four deletion controls passed numerical checks. The original bit-operation replacement for nextafter did not improve timing. Split with a previous field beat strict restart on all 11 additions, while starting from the placed primitive union cost more than starting from $\ell$ in all four cases. The two comparisons measure different effects.

Real-time feasibility remains open. Three short feedback trials stopped on a geometry version mismatch. The longer A09 trial stopped with a current field and an infeasible sampled CBF constraint. Keep both failure modes when resuming. These simulations establish no online safety guarantee. A2, moving windows, Gazebo and hardware remain outside this checkpoint.

**Archived reports.** [Native CPU and CUDA](../nav_core/benchmarks/results/experiment_a/a12_mars13/mars/summary.json) · [Resident GPU](../nav_core/benchmarks/results/experiment_a/a12_mars13/resident/summary.json) · [Open loop](../nav_core/benchmarks/results/experiment_a/a12_mars13/open/summary.json) · [Ablation and feedback](../nav_core/benchmarks/results/experiment_a/a12_mars13/motion/summary.json) · [Ablation figure](../nav_core/benchmarks/results/experiment_a/a12_mars13/motion/ablation.png). These are compact copies from the four personal runs in §§2.7–2.10. Rebuilding the reports from the saved runs reproduced all four JSON files and three figures byte for byte. Raw arrays, libraries and failed trials stay in their original local directories. For fresh runs use [07 §§1.1a–d](07_reproduction_and_deployment.md#a12-native) with the pinned fast-brt revision.

**Resume with one straight face.** [SceneFilter](../nav_core/nav_core/safety/scene.py) skips corner windows with fewer than two faces. [A13](../nav_core/benchmarks/a_initializer_certificate.py) deliberately tests the placed field on a separate stationary world grid. Distinguish querying a finite-horizon primitive from certifying a supersolution on that grid. Use the [axis refinement](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/summary.json) and [grid compatibility](../nav_core/benchmarks/results/experiment_a/grid_compatibility/) controls before evaluating multi-face interaction. Hold the target fixed while varying source resolution. Measure value and sign errors near zero separately from the one-sided ordering deficit. Keep the same dynamics, horizon and boundary for comparisons of transfer accuracy.

<a id="m0m4"></a>
## 2.12 M0–M4 fixed-grid local update ablation on mars-13

These labels apply only to this solver study. The navigation study uses different method IDs. Each arm starts afresh on each distinct geometry. A1.0 uses 32 ideal cases, A1.1 uses 32 frozen observed cases and A1.2 uses 15 solved fields across 24 events (16 scans). Compare within a case and stage. Some initial snapshots overlap across stages.

**Protocol.** Keep the same binary64 grid, global CFL, dynamics, fixed XY boundary and terminal per snapshot. M0 runs dense $F$ from $\ell$ to a step change of $10^{-12}$, with a separate low-start solve. M1 samples the unclipped primitive union on the world grid, without propagation. M2–M4 start from the same $B^0=\min(U_{\rm raw},\ell)$ with boundary reset to $\ell$. M2 uses original outward max until no increase, then ordinary min. M3 uses min only. M4 applies $W^{k+1}=F(W^k)$, allowing increases and decreases. E runs the same full $F$ as M4 from $\ell$. M2 descent, M3, M4 and E use a $10^{-11}$ step tolerance and the same reverse dependency schedule (switch at 50% changed). M2's max also uses this schedule. No previous field or method output enters another solve.

**Numerical results.** M2, M4 and E matched M0 on all 79 problems with maximum absolute error at most $1.54\times10^{-9}$, full residual below $10^{-11}$ and no interior sign disagreements. The largest upper/lower difference was $3.40\times10^{-10}$. M2's post-max initializer passed the strict CPU check in all 79 problems. M4 has no corresponding initializer certificate. All 15 A1.2 M0, lower and M2 arrays matched the native CPU archive bit for bit. The frozen studies use native inputs. All 32 A1.1 occupancy and terminal hashes matched history. A1.0 terminal hashes matched in 18/32. The largest difference in rectangle parameters across both studies was $1.78\times10^{-15}$. [History checks](../nav_core/benchmarks/results/experiment_a/a12_m0m4/history.json) include raw or clipped hashes where available.

Across 131,846,730 interior state instances, using the closed unsafe set $V\le0$, M1 missed 2,638,201 M0 unsafe nodes and added 986,409. M3 missed none and added 1,426,599. The historical $V<0$ convention is also recorded (M3 adds 1,426,605). M3 matched the joint numerical criteria only twice. Its downward residual was below $10^{-11}$ but the full residual reached 4.2233. In exact arithmetic $G(W)=\min(W,F(W))$ implies $G^k(B^0)\le F^k(\ell)$ by induction. This only gives $W^\infty\le J_h$ at convergence. The discrete CBF compares two values, so a lower value at both states need not preserve the control inequality.

**Timing.** Each entry is the median across distinct geometries of three-run medians in ms. GPU calls include allocations and transfers. The last column adds separately measured median single-thread CPU grid sampling and clipping per geometry. It is an estimate. Sensing, face detection, terminal generation, independent audits, publication and control are excluded. M1 has no PDE solve. A separate point query comparison avoids world-grid sampling for M1.

| A1.2 | M0 | M2 | M3 | M4 | E | M4 + CPU |
|---|---:|---:|---:|---:|---:|---:|
| Burger A09 | 12.4 | 27.6 | 17.0 | 13.4 | 11.9 | 16.0 |
| Burger A15 | 54.3 | 132.3 | 70.7 | 60.4 | 53.0 | 73.5 |
| Forward-only QBot A04 | 586.3 | 877.9 | 543.1 | 490.0 | 547.3 | 722.4 |
| Forward-only QBot A15 | 654.5 | 985.2 | 610.2 | 621.3 | 610.8 | 875.5 |

M4 beat M2 in 76/79 solver comparisons with median paired speedup 2.12×. M4 evaluated 108.13 billion nodes versus 67.94 billion for M2. E isolates initialization at matching precision and scheduling. M4 beat E in 35/79 solver comparisons and 0/79 estimates including CPU preparation. These timings apply to the tested implementation.

**One-step control.** Use the existing 50 ms discrete HJ-CBF ($\gamma=0.2$, zero margin, 9 turns, 5 accelerations for 4D, nominal included). Record failure without fallback. Use zero nominal commands at scan states and stress probes. Use the stored action on each frozen reference path. Exclude out-of-domain queries and candidate sets (20/64 frozen starts and 544/1,482 frozen path probes). All 24 A1.2 events were covered. Stress probes jitter each coordinate by up to 0.45 grid cells around up to 64 interior nodes per problem with $\ell>0$ and $|M0|\le0.1$ before jitter. Two problems contributed no stress probes.

M2, M4 and E reproduced every M0 decision including failures. M3 differed on 4/24 A1.2 events (3/16 scans), 66/938 valid path queries and 1,139/4,928 stress probes. Of the latter, 733 lost feasibility, 13 gained feasibility and 393 changed feasible commands. In 13 of 2,098 stress probes with both current margins nonnegative and a feasible M3 action, the action failed the M0 rate test. The M0 next value remained nonnegative. These are paired queries on fixed states, without feedback, collision testing or a safety guarantee.

[Summary](../nav_core/benchmarks/results/experiment_a/a12_m0m4/summary.json) · [Per-field metrics](../nav_core/benchmarks/results/experiment_a/a12_m0m4/metrics.csv) · [Timing plot](../nav_core/benchmarks/results/experiment_a/a12_m0m4/timing.png) · [Event decisions](../nav_core/benchmarks/results/experiment_a/a12_m0m4/events.json) · [Trial timings](../nav_core/benchmarks/results/experiment_a/a12_m0m4/details.json) · [Protocol](../nav_core/benchmarks/results/experiment_a/a12_m0m4/protocol.json) · [Reproduction](07_reproduction_and_deployment.md#m0m4-run)

## 3. Separate A1.2 acceptance criteria

- **Set decisions:** count full-state `miss/extra` and robot-query signs against a trusted reference for the same problem. Zero disagreements can be a practical set-agreement metric; unsampled states, different geometry and unknown space are not automatically covered.
- **Solver correctness:** retain strict certificate, residual, reference bracket and value discrepancy. Sign agreement is not convergence. Current A1.1 A11 passes strict checks without relaxed thresholds; the rectangle A11 practical-agreement record remains separate.
- **HJ-CBF:** uses values and gradients, not only signs. Check filter decisions, CBF feasibility, control changes and per-step collision/clearance separately.
- **Computation/publication:** include raw query, max, min, queue and audit costs and observation-to-publication latency. Asynchronous execution avoids blocking the controller but does not itself reduce PDE work.

## 4. Fixed research settings and remaining work

| Item | Current contract |
|---|---|
| Primitive | Actual cached canonical `V₀`; length reuse = value shift + placement transform |
| Geometry | Inward placement; unknown=free; current A1.1 defines `ell` using occupied cells plus one footprint inflation |
| Dynamics | Burger / forward-only QBot; normal-QBot zero-speed nodes are outside the current certificate proof |
| Navigation comparison | M0/M4/M5 with the same shifted MPPI/settings and an external HJ-CBF |
| Production defaults | `run_sim.py` still defaults to `hj_backup`, speed boundary to `legacy`; select research settings explicitly |
| Current focus | [P2.5–P2.6](04.3_experiment_a1.3.md#p25) complete locked-input and blocking feedback comparisons. Keep AdaptiveOrdered as a matching reference and Cap50 as the bounded alternative. P3 still needs fixed-clock version and end-to-end latency checks. |
| TODO | [Evaluate detection independently](04.3_experiment_a1.3.md#detection-todo) on identical observations. This is separate from the critical path. |

Physical conservatism and primitive acceleration benefits require separate evaluation. Retain `epsilon=adaptive`, Local CFL and deadline-aware scheduling as research ideas, not replacements for correctness conditions. Triangle/joint investigations, reference accuracy and previous navigation outcomes remain in [A1.1](04.1_experiment_a1.1.md) and [06 navigation](06_navigation_experiments.md); do not mix configurations.
