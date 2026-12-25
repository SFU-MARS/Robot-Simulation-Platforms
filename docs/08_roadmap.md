# 08 Roadmap: A1.2 conclusions, commands and implementation order

Updated: 2026-12-24.

**Conclusion: A1 and current A1.1 both pass 32/32 strict checks; first relax the single-scan frozen-map condition.** Retain actual cached `V₀`. Validate each changing-observation snapshot's `ell`, initializer and matched `J_h`, then restore sparse/warm starts, asynchronous publication, moving windows and controller integration. Certified max/min is not yet integrated into production navigation.

**Separate the existing A1.2 evidence:** rectangle-`ell` sparse scheduling is execution-equivalent in 32/32 cases; occupied-cell Burger A09/A15 accumulated-scan replay passes 14/14 events. Neither is complete online acceptance of the new configuration. The A15 replay robot query lies outside the original detail grid; the next stage must remove that limitation.

## 1. Reproduction commands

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

## 2. Reading and acceptance order

Read [02 detection](02_online_detection.md) → [03 operator/certificate/scheduling](03_local_update.md) → [A1.1 complete results](experiment_a1_1_detection.md#observed-full32) → [07 commands](07_reproduction_and_deployment.md#a12-reproduction), then follow the A1.2 sequence below. The [Project Progress Report](../docs_zh/project_progress_report.md) provides the overview.

<a id="experiment-stages"></a>
## Experiment route: A1 → A1.1 → A1.2 → A2

| Stage | Changed condition | Acceptance and current status |
|---|---|---|
| A1 | Ideal represented geometry; actual cached V₀ → max certificate → complete min | Strict numerical validation of the core theoretical pipeline; 32/32 strict passes |
| A1.1 | Actual LiDAR detection; occupied cells + footprint define ell, cached V₀ initializes; frozen complete max/min | 32/32 strict PASS closes frozen observed-geometry solver correctness; complete physical coverage and conservatism remain separate |
| A1.2 | Successive scans/map revisions first, then sparse/warm starts, asynchronous publication, moving windows and real-time budgets | Compare each snapshot with complete baseline; earlier rectangle sparse results do not validate the current ell |
| A2 | General online navigation after the preceding pipeline works | 120 feasible pairs per dynamics across three maps, paired M0/M4/M5; new baseline not yet run |

`length reuse` means **length-dependent value shift + placement coordinate transformation**, not uniform spatial or dynamics scaling. A1.1 closes frozen observed-geometry solver correctness; A1.2 separately validates changing observations and online execution without claiming full physical coverage. Previous targeted closed-loop A2 and general-navigation B records retain their names as **legacy A2 / legacy B**. Artifact paths, frozen configurations and historical outcomes stay unchanged and do not count as new A2 results.


<a id="a12-online-order"></a>
## Proposed A1.2 order: observations change as the robot moves

A1.1 freezes `ell` after one scan. Relax that condition first. This is a proposed implementation order for discussion, not completed online integration. Retain actual cached `V₀`, the occupied-cell `ell`, and the same dynamics/operator/CFL, with comparable complete-solve baselines throughout.

| Order | Added online condition | Retained controls | Acceptance |
|---|---|---|---|
| 1 | Robot follows a fixed reproducible short trajectory; successive scans accumulate occupancy and produce per-frame `ell` | Fixed PDE grid, complete max/min, no deadline, blocking replay; no MPPI/CBF | Each snapshot matches its complete reference; identical problems reuse correctly, changed problems do not inherit a falsely current solution |
| 2 | Reduce updated nodes on the same snapshots; evaluate previous-field warm starts | Same grid/boundary and complete acceptance; full solves remain evaluators | Cover all initial residuals and reverse dependencies; additions and deletions both re-establish the certificate; compare total cost against `ell`-start cold solves |
| 3 | Asynchronous worker with fixed scan/control periods | Initially keep a fixed grid and immutable job snapshots | Record observation/submission/completion/publication/query versions and times; old solutions cannot be labeled current; measure backlog, field age, publication latency and missed budgets |
| 4 | Moving/local spatial windows and controller integration | Complete-domain references for the same observations | Check boundaries, missing dependencies, switching and query coverage before A2 closed-loop comparisons |

The fixed grid in step 1 must cover the specified robot replay path, query points and validation region. The existing Burger A15 replay has the robot outside the original detail window; it validates field revisions, not current-state queries. New replays must check `inside_grid` and never silently extrapolate. If needed, predefine a larger domain and regenerate its matched baseline; this is distinct from an online moving window.

Record `map_version`, `ell_hash`, faces/raw-initializer hashes, grid/operator/boundary contract, strict certificate, full residual and matched sign counts for each snapshot. Reuse depends on the entire discrete problem, not just faces or physical obstacle motion. The existing 14-event A09/A15 replay is preliminary evidence: unchanged faces can accompany new occupied cells, and occupied classifications can also disappear.

**Obstacle deletion cannot use descending min updates alone.** The old field may lie below the new problem's `J_h`, requiring a reconstructed/certified initializer. Additions also require the new terminal cap and certificate; arbitrary previous fields are not assumed valid.

**Test primitive reuse benefits with a separate equal-accuracy ablation.** Compare actual cached `V₀` against `ell`-start cold solves on the same snapshots, including raw query, max, min, queue and final audit time and node evaluations. Existing 32-case sparse scheduling equivalence used rectangle `ell`; it does not validate the new occupied-cell configuration. Quantify efficiency before choosing the sparse/window/asynchronous combination; do not loosen correctness thresholds for speed.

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

Physical conservatism and primitive acceleration benefits require separate evaluation. Retain `epsilon=adaptive`, Local CFL and deadline-aware scheduling as research ideas, not replacements for correctness conditions. Triangle/joint investigations, reference accuracy and previous navigation outcomes remain in [A1.1](experiment_a1_1_detection.md) and [06 navigation](06_navigation_experiments.md); do not mix configurations.
