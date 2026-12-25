# 08 Roadmap: A1.2 conclusions, commands and implementation order

Updated: 2026-12-25.

> **Execution mode: current A1.2 is blocking replay, not online real-time.** The `0.1 s` interval is simulated scan time; each frame waits for its solve. Two workers run different cases in parallel, not an asynchronous controller/PDE pipeline.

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
| Next stage | A2 after A1.2: 120 feasible pairs per dynamics across three maps, then ROS2/Gazebo |

Physical conservatism and primitive acceleration benefits require separate evaluation. Retain `epsilon=adaptive`, Local CFL and deadline-aware scheduling as research ideas, not replacements for correctness conditions. Triangle/joint investigations, reference accuracy and previous navigation outcomes remain in [A1.1](04.1_experiment_a1.1.md) and [06 navigation](06_navigation_experiments.md); do not mix configurations.
