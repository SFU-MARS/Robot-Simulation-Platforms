# Experiment A1.1: Detection and geometry coverage

Updated: 2026-12-24.

This page holds A1.1 results and figures. Original JSON/PNG records, unknown policies and acceptance flags are unchanged. The ideal represented-geometry A1 remains in [04](04_experiment_a1.md) and [05 gallery](05_experiment_a1_gallery.md).

**Stage conclusion: the frozen-observation geometry + complete-update correctness stage can be wrapped up.** One LiDAR scan builds the occupancy map; detected C-space boundaries and actual cached `V₀` reuse produce `U_raw`, while occupied cells + robot footprint define `ell`. Freeze `ell`, cap the initializer, pass the strict max certificate, and run complete min. For the specified positive-speed monotone operator and common grid/boundary, a successful certificate establishes `J_h <= B <= ell`; complete min converges to the discrete `J_h` for that same `ell`. This does not guarantee that max passes within a finite online budget or that observed geometry equals the full physical obstacles.

**The full batch is complete: 32/32 strict PASS.** Burger and forward-only QBot each pass 16/16, with maximum matched discrepancies `8.45e-11` / `1.53e-09` and zero interior full-state miss/extra counts. Includes A13–A16 negative controls for each dynamics; six pilots were reused after input/source hash checks and 26 solves were added. Acceptance thresholds are unchanged. [Complete results and all 32 figures](#observed-full32). The separate Burger A09/A15 replay passes 14/14 events but is not a real-time closed-loop test. Normal-QBot remains outside the positive-speed certificate scope.

**Reading order:** start with the complete 32-case results and reading guide, then the Burger A09 `ell` walkthrough for intuition and the QBot/successive-scan section for preliminary revision tests; there is no need to restart from the triangle/joint investigations. Blue in the new four-panel plots is physical C-space boundary, not a BRT reference. Assess solver agreement with matched discrepancies, strict certificates and full-state sign counts; assess geometric conservatism separately through physical-safe witnesses and passage clearance. Acceleration benefits, conservatism optimization and online deployment remain unaccepted follow-up work.

## Reproduction commands: inspect records, then choose a fresh solve

Reading saved JSON needs no local `.npz`. Full recomputation writes a fresh directory and preserves frozen records. Complete the [07 environment/asset checks](07_reproduction_and_deployment.md) first.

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

$PY -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 4 \
  --out outputs/a11_observed_cells_repro
```

The replot/audit commands below require complete local arrays; see [07](07_reproduction_and_deployment.md#a12-reproduction) for fresh-checkout prerequisites.

- [Complete 32-case acceptance and gallery](#observed-full32)
- [Computing ell from observed obstacles](#observed-collision-target)
- [QBot comparisons and successive scans](#observed-qbot-sequence)
- [Triangle terminal: fixed rule and generality checks](#triangle-terminal-ablation)
- [Joint-aware placement prototype and results](#joint-placement-prototype)
- [Complete-sensing scope gate](#sensing-scope-gate)
- [Current geometry diagnosis](#endpoint-diagnosis)
- [Frozen-detection baseline and acceptance](#detection-followup)
- [Four-panel gallery and historical controls](#detection-gallery)
- [Independent safe / unsafe gap audit](#gap-certificates)
- [Reproduction and artifacts](#reproduction)


<a id="observed-full32"></a>
## Complete A1.1 32-case results and reading guide (2026-12-24)

Only the case inventory expands: retain one scan, unknown=free, actual cached `V₀`, occupied-cell `ell`, each original grid/operator/boundary and complete max/min. The **frozen-observation geometry solver-correctness stage can close**. This does not establish complete physical coverage, arbitrary continuous-state safety or real-time operation.

| Dynamics | Strict PASS | Max value discrepancy | Max reference bracket | Max full-F residual | Full-state miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16/16 | 8.45e-11 | 9.99e-12 | 8.40e-12 | 0 / 0 |
| forward-only QBot | 16/16 | 1.53e-09 | 3.40e-10 | 9.93e-12 | 0 / 0 |

`miss=count(interior AND W>=0 AND J_h<0)`; `extra=count(interior AND W<0 AND J_h>=0)`. These count full discrete state-sample sign disagreements, not collisions. Strict acceptance checks the max certificate, all three solve convergence flags, method residual ≤1e-10, reference bracket/value discrepancy ≤1e-8, initializer lower bound and zero sign differences. Saved initial slices additionally satisfy `W<=ell` with no positive values on observed-obstacle nodes.

[Protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/protocol.json) · [Acceptance](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/acceptance.json) · [Solver summary](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/summary.json) · [Geometry/witness analysis](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/analysis.json)

**Read each four-panel figure as:** A original rectangle geometry; B current occupied-cell + footprint geometry; C the same cached primitive union capped by the new `ell`; D the completed max/min BRT. Blue is physical C-space boundary, not a BRT. Pale orange is `ell<=0`; purple is a BRT slice. Plotted heading/speed slices are not the entire state space; use the table/JSON for full-state acceptance.

| Case | Burger figure / max discrepancy | forward-only QBot figure / max discrepancy |
|---|---|---|
| A01 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A01_observed.png) / 4.12e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A01_observed.png) / 3.76e-10 |
| A02 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A02_observed.png) / 3.81e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A02_observed.png) / 1.38e-09 |
| A03 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A03_observed.png) / 5.77e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A03_observed.png) / 3.69e-10 |
| A04 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A04_observed.png) / 3.93e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A04_observed.png) / 3.75e-10 |
| A05 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A05_observed.png) / 4.62e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A05_observed.png) / 4.05e-10 |
| A06 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A06_observed.png) / 3.98e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A06_observed.png) / 8.70e-10 |
| A07 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A07_observed.png) / 3.88e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A07_observed.png) / 3.61e-10 |
| A08 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A08_observed.png) / 3.85e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A08_observed.png) / 4.32e-10 |
| A09 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A09_observed.png) / 4.15e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A09_observed.png) / 3.61e-10 |
| A10 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A10_observed.png) / 4.29e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A10_observed.png) / 4.67e-10 |
| A11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A11_observed.png) / 3.91e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A11_observed.png) / 1.15e-09 |
| A12 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A12_observed.png) / 5.12e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A12_observed.png) / 3.07e-10 |
| A13 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A13_observed.png) / 3.96e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A13_observed.png) / 3.87e-10 |
| A14 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A14_observed.png) / 8.45e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A14_observed.png) / 4.04e-10 |
| A15 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A15_observed.png) / 4.74e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A15_observed.png) / 3.73e-10 |
| A16 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A16_observed.png) / 7.05e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A16_observed.png) / 1.53e-09 |

**Are matching signs enough?** For sampled safe/unsafe classification against a trusted reference for the same problem, zero `miss/extra` can be a practical set-agreement criterion. It does not establish fixed-point convergence, off-grid classification or physical safety. HJ-CBF also depends on values and gradients, requiring separate control validation. Current occupied-cell A11 already passes strict checks; preserve the rectangle A11 practical record without lowering thresholds.

**Toward A1.2:** first replace the single frozen scan with successive scans and `ell` revisions, retaining a fixed grid, complete max/min and per-frame matched references. Then evaluate sparse/warm starts, asynchronous publication and moving windows separately. See the [proposed roadmap](08_roadmap.md#a12-online-order). The earlier rectangle configuration retains its 31/32 strict and A11 records; those are not results for the new `ell`.

**Resume / replot with complete local artifacts:** these commands require `.npz` in the frozen output and rectangle-baseline directories. Fresh checkouts should use the new-directory solve above. Resume only with matching input/source hashes. Original pilot directories remain unchanged. Mixed imported/new parallel timings do not establish a speedup.

```bash
PYTHONPATH=.:../fast-brt OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 4 \
  --out benchmarks/results/experiment_a/a11_observed_cells_full
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_collision \
  --out benchmarks/results/experiment_a/a11_observed_cells_full
PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_acceptance
```

<a id="observed-collision-target"></a>
## Computing `ell` directly from observed obstacles: pilot (2026-12-24)

**All three preselected Burger pilots pass matched-target strict solves. A01's omitted point is included and A15's passage stays open. However, all seven archived physical-safe A09 samples become negative: this is a correctness baseline, not an accepted physical-safety or online default.** No complete single-scan reconstruction or per-case triangle tuning is required.

### What exactly is separated?

Use the existing terms **obstacle region** and `ell`. “Collision target” names the same object, not an additional algorithm. `ell` is a **level-set function**: negative inside, zero on the boundary, positive outside. It may be constructed from distance, but the earlier `max(|x′|, sqrt(alpha)|y′|)-L/2` is not an exact Euclidean signed distance.

| Quantity | Earlier: both derived from detected-face rectangles | Current comparison: `ell` from occupancy |
|---|---|---|
| Raw initializer `U_raw` | Detected C-space faces → length/pose → actual cached `V₀` → `min_i V_i` | **Exactly the same path** |
| Obstacle function `ell` | Same rectangles → individual `ell_i` → `min_i ell_i` | Current `OCCUPIED` square cells → signed cell distances minus robot radius → minimum |
| Update | Terminal cap, max certificate, min update | Same stages with the new `ell` and corresponding boundary |

This **changes the obstacle region described by the PDE while retaining the cached primitive initializer**. It does not replace the primitive with an occupancy-grid BRT and is not merely a rename. An identical `U_raw` hash does not imply identical `U=min(U_raw,ell)`: the new `ell` caps previously omitted rectangle-gap nodes at nonpositive values and supplies the common XY boundary. The max certificate reestablishes initializer conditions for that problem before complete min iteration.

`ell` depends on XY geometry; `V` still depends on the full dynamics state. A gap in initializer-support rectangles need not remain in `ell` when occupied-cell evidence already covers it. Unobserved geometry is not filled in.

**Difference from online execution:** this validates complete updates, not corner-only windows. Changes in `ell` can occur away from corners; restoring sparse/windowed execution requires covering those changes and their propagated dependencies, rather than retaining a corner-only trigger unchanged. Speed and conservatism require separate measurements.

### Burger A09: why does the answer change at the same point?

This compares the original rectangles against occupied cells + footprint, keeping the scan, detected C-space boundaries, raw cached `V₀`, grid and operator unchanged. It is not the triangle-versus-rectangle patch comparison.

![Burger A09 ell walkthrough](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A09_ell_walkthrough.png)

All four panels share world-coordinate limits. Pale orange in the top row is the PDE obstacle region `ell<=0`; solid orange denotes detected C-space boundaries and dotted orange denotes `ell=0`. Purple in the bottom row is the completed BRT slice. Blue always denotes the physical C-space boundary, not a physical BRT.

The red point `P=(0.06423,0.11280) m` has physical clearance **−13.57 mm**: a robot centered there already overlaps a physical obstacle. This illustrates an omission in the immediate collision region, rather than a leaking corner caused only by future dynamics.

| Quantity at P (model units) | Original rectangles | Occupied cells + footprint |
|---|---:|---:|
| `ell` | +0.184178 | −0.336084 |
| `U=min(U_raw,ell)` | +0.184178 | −0.336084 |
| Completed `W`, heading −132° | +0.176915 | −1.220363 |

The original rectangles leave P outside the obstacle region. The PDE does not consult physical obstacles to correct that definition. The new `ell` is negative there, so the initial cap already makes the value negative; subsequent max iteration cannot exceed `ell`. Magnitudes are not directly comparable distances; the signs explain this example.

**Where was `ell` used already?** The original online [solve_window](../fast-brt/fast_brt/corner.py) names it `l` and constructs it with `rectangles_terminal(...)`. The complete [runner](../nav_core/benchmarks/a_detection_certificate.py) uses `ell`: first `U=min(U_raw,ell)`, then an `ell` cap in every max step, followed by `W_next=min(W,ell,S_h(W))` in every complete min step. `S_h` propagates the dynamics; `ell` keeps the obstacle constraint in each step. This protocol also prescribes XY boundary values from `ell`.

The change separates only the sources of `U_raw` and `ell`. Cached primitives still initialize the solve; the obstacle region enforced by the PDE changes. This complete-update pilot has not replaced production online defaults.

To reproduce the figure, run `PYTHONPATH=.:../fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a09_ell_walkthrough` from `nav_core`. It reads existing results without rerunning the PDE. [Point values](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A09_ell_walkthrough.json).

### Computing the current `ell`

Let `Q_c` be the **entire closed square** of a current `state == OCCUPIED` cell, `r` the robot radius, and `d_Q` its signed Euclidean distance:

$$
K_{\mathrm{obs}}=\left(\bigcup_{c:\,\mathrm{state}(c)=\mathrm{OCCUPIED}}Q_c\right)\oplus B_r,
\qquad
\ell_{\mathrm{obs}}(p)=\min_c d_{Q_c}(p)-r.
$$

Evaluate this function directly at XY queries, then divide by `profile.units.length`. In real arithmetic its nonpositive set equals the occupied-cell disk-inflation union, avoiding the lossy face-to-rectangle conversion for this explicitly defined target. The minimum is not necessarily an exact signed distance to the union inside overlaps, but has the correct sign set. Unknown/free cells contribute nothing; there is no convex hull, unknown-backside closure, center-only inflation, or duplicate footprint offset.

Keep the original detected faces and actual cached `V₀` placement/length reuse as the raw initializer. All three cases match the baseline raw initializer and scan/map-state hashes. Apply `U=min(raw,ell)`, common XY boundary, strict max certificate, complete min, and matched upper/lower numerical references. Physical obstacles and references are evaluators, not target inputs.

**Scope:** preservation of current occupancy classification does not establish complete physical coverage. Finite sensing, map resolution/noise, PDE grid/interpolation and online revisions remain separate. The continuous target identity is not a continuous safety guarantee for finite-grid queries.

### Preselected cases and results

The [pre-run protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/protocol.json) selects A01's residual gap, A09's connected-face endcap gap and A15's passage control. Grid/operator/CFL, tolerances and the 30,000-sweep budget are unchanged; one worker, no outcome-dependent thresholds.

| Case | Strict solver | Max discrepancy against matched `J_h` | Full-state miss / extra | Measured max + min time |
|---|---|---:|---:|---:|
| Burger A01 | PASS | 4.12e-11 | 0 / 0 | 1.439 + 0.692 s |
| Burger A09 | PASS | 4.15e-11 | 0 / 0 | 2.110 + 0.741 s |
| Burger A15 | PASS | 4.74e-11 | 0 / 0 | 3.621 + 1.113 s |

`miss = count(mask AND V_method >= 0 AND J_h < 0)` compares matched discrete fields only. No interior initial-slice node has `ell<=0 AND W>0`. Independently sampled inflated-cell boundaries have no omission; the continuous inclusion follows from the target definition, not finite samples.

- **A01:** the physical C-space boundary point omitted by the triangle now has `ell=-23.368 mm`; **5/5** archived observed-corner unsafe samples are negative.
- **A09:** **4/4** unsafe and **7/7** safe samples are negative. Exact circle-to-cell checks show that the seven archived safe circles have physical clearance **+1.7 to +18.5 mm**, but observed-target clearance **−21.7 to −4.9 mm**. The 2 cm cell representation excludes these physical-safe witnesses. This neither proves all controls unsafe for that target nor excludes additional numerical conservatism; those circles simply no longer certify safety for the new target.
- **A15:** whole start-goal segment clearance lower bounds are **+26.3 mm** for the observed target, **+35.2 mm** physically, and **−14.2 mm** for baseline rectangles. The 5,001 samples use a 1-Lipschitz half-step deduction. This is a geometry certificate, not closed-loop dynamics feasibility.
- Detection plus target construction takes **18–31 ms** here. Total wall times including references are **4.43 / 4.82 / 7.85 s**. These single full-grid runs include first-use compilation/cache differences; they are not online latency or controlled acceleration measurements.
- Baseline rectangles omit **2383 / 2134 / 1538** observed-target interior XY nodes over the whole window, including obstacle interior/backside target; these are not leaking-corner collision counts. New physical-free target counts are **161 / 163 / 166**, versus baseline **249 / 214 / 374**. Reduced total area does not rule out blocking important safe trajectories.

### Figures and next step

Panels show **A original rectangle target; B observed-cell target; C identical cached `V₀` capped by the new target; D complete update**. Blue is physical C-space geometry, **not a BRT**; orange fill is target geometry, purple is computed BRT, dotted orange is observed-target boundary. The A15 green segment is the audited start-goal line.

![Burger A09 observed collision target](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A09_observed.png)

[View A01](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A01_observed.png) · [View A15](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A15_observed.png) · [Detailed analysis](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/analysis.json) · [Solver summary](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/summary.json)

**Progress:** QBot comparisons and the first fixed-path accumulated-scan replay are complete; see [results below](#observed-qbot-sequence). MPPI remains unintegrated. Verify unchanged-target reuse, changed-target invalidation, publication latency and old/new field queries. Counts-based occupancy can change classification; occupied sets are not assumed monotone. A09 motivates an explicit map-resolution/observation-uncertainty conservatism budget, rather than per-corner triangle tuning or deleting occupied cells to recover particular safe circles.

Implementation: [collision level](../nav_core/nav_core/mapping/collision.py), [runner](../nav_core/benchmarks/a_detection_certificate.py), [audit/plots](../nav_core/benchmarks/a_observed_collision.py). The opt-in `--collision-target observed_cells` is not a production navigation default. Results use a separate directory; the triangle runner is archived without overwriting earlier numerical outcomes.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 1 \
  --cases burger_A01 burger_A09 burger_A15
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_collision
```

<a id="observed-qbot-sequence"></a>
### Forward-only QBot comparisons and successive scans (2026-12-24)

Use the same `ell` formula with unchanged robot map resolutions: Burger 2 cm and forward-only QBot 4 cm, without per-case tuning. Preselect QBot A04 (connected-face gap), A09 (existing safe witness) and A15 (passage). Scan and raw cached `V₀` hashes match each case's baseline.

| Forward-only QBot | Strict solver | Max discrepancy for matched `ell` | Full-state miss / extra | max + min time |
|---|---|---:|---:|---:|
| A04 | PASS | 3.75e-10 | 0 / 0 | 92.93 + 48.87 s |
| A09 | PASS | 3.61e-10 | 0 / 0 | 75.73 + 65.79 s |
| A15 | PASS | 3.73e-10 | 0 / 0 | 99.46 + 55.97 s |

All strict max certificates pass, with no checked interior XY node satisfying `ell<=0 AND W>0`. A09's one archived unsafe sample becomes negative; A04 has no such unsafe certificate, so no proven collision correction is claimed. All three archived physical-safe samples in each of A04/A09 become negative. Rechecking their exact circles or prefix-circle trajectories shows all six intersect the occupied-cell obstacle representation. This rejects those trajectories, not every admissible control. A15 whole-segment geometry clearance lower bounds are **28.65 mm** for observed obstacles, **49.32 mm** physically and **−12.74 mm** for baseline rectangles.

These are complete-grid correctness runs, **not real-time local-window timings**. Total QBot time including upper/lower references is 255–286 s, with two workers and possible overlapping Burger replay; it is not an isolated acceleration comparison. Full-grid max+min is not shown faster than cold solving. With fixed `ell`, operator and boundary and convergence to the same `J_h`, face fitting/initializer changes primarily affect initialization and computation; obstacle-representation conservatism must be addressed in how `ell` is constructed.

[QBot protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/protocol.json) · [Solver summary](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/summary.json) · [Geometry/witness analysis](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/analysis.json) · [A04](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/qbot_forward_A04_observed.png) · [A09](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/qbot_forward_A09_observed.png) · [A15](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/qbot_forward_A15_observed.png)

**Successive scans:** Burger A09/A15 accumulate one occupancy map along a preselected zero-turn-rate path, using exact physical dynamics from the original initial state for 0.4 s. Observation timestamps are `t=[0,0,0.1,0.2,0.3,0.4,0.4] s`. Repeated timestamps test repeated scan inputs, not stopping a constant-speed Burger. Reuse a checked field only when the complete sampled `ell` and fixed grid/operator/boundary agree. Otherwise initialize from actual cached `V₀`, run complete max/min, and independently compute cold upper/lower references.

| Replay | Checked events | Full solves / reuse | Max discrepancy | Full method time | Reuse time |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 7/7 PASS | 4 / 3 | 4.15e-11 | 2.99–3.39 s | 21–22 ms |
| Burger A15 | 7/7 PASS | 6 / 1 | 5.46e-11 | 4.98–5.10 s | 42 ms |

All 14 events have zero matched-field sign disagreements. Changed-`ell` solves each have their own strict certificate; reuse is checked by exact problem hash, full residual and array equality. Timing excludes cold evaluators and hindsight stale-field diagnostics, but may include contention with QBot work. Four reuse events meet this experiment's 100 ms scan period; all ten full solves miss it. **This is offline blocking replay, not asynchronous or closed-loop navigation acceptance.**

Three findings:

1. At A09 `t=0.1`, free observations change the map but occupied cells and `ell` stay unchanged: reuse is valid. At `t=0.2`, one occupied cell is added while faces stay unchanged; `ell` changes and an update is required. Another faces-unchanged / `ell`-changed event occurs at `t=0.4`. Face equality alone cannot validate the PDE cache.
2. Despite static physical obstacles and zero sensing noise, A09/A15 respectively have 1/2 occupied-to-nonoccupied classifications. A15's last repeated scan at the identical pose adds two occupied classifications. Accumulated hit/pass classification is not monotone; identical pose/scan inputs need not produce an identical accumulated map.
3. A09 `t=0.2` has **62 full discrete state samples** satisfying `ell_new<0 AND W_old>=0`. This is not 62 actual collisions; it demonstrates that blindly reusing the old field misrepresents newly observed obstacles. Asynchronous publication needs explicit map/`ell` version checks rather than labeling an obsolete field a verified solution of the current problem.

The grid stays at the original A1 detail window. A09 records interpolated values at the actual robot state. A15's robot remains outside that window: `inside_fixed_grid=False`, with no extrapolation. Thus A15 checks the window field's response to observations, not filtering at the robot position. Moving windows, sparse propagation, asynchronous scheduling and MPPI remain unintegrated.

![Burger A09 successive scans](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/burger_A09_sequence.png)

[A15 successive scans](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/burger_A15_sequence.png) · [Fixed protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/protocol.json) · [All event results](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/summary.json)

Run from `nav_core`:

```bash
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 2 \
  --cases qbot_forward_A04 qbot_forward_A09 qbot_forward_A15 \
  --out benchmarks/results/experiment_a/a11_observed_cells_qbot
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_collision \
  --out benchmarks/results/experiment_a/a11_observed_cells_qbot
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_sequence
```

Next, connect `ell` additions/removals and cache invalidation to sparse/windowed updates, then asynchronous publication, with complete results as the comparison at each step. Assess conservatism separately through observation/map-resolution comparisons; retain cached `V₀` instead of further per-corner patch tuning.

<!-- TRIANGLE_ABLATION_START -->

<a id="triangle-terminal-ablation"></a>
## Triangle terminal ablation: one rule, no per-case tuning (2026-12-24)

**Separate two conclusions: decoupling terminal geometry from the cached primitive initializer reduces conservatism; the current endcap triangle is still not a general physical-coverage guarantee.** All preselected outcomes and the A01 counterexample are retained. No online default is changed. The enclosing-rectangle prototype below is the paired control.

### What changes?

The triangle is still constructed from shared endpoint `P` and the two parent rectangles' inward endcap points `A,B`, labeled in the figure. There is no triangle primitive and no new `V₀` computation. The enclosing rectangle supplies a cached initializer; the collision target is the union of base rectangles and the exact triangle.

`g_T` is the maximum of three outward supporting-line signed distances: negative inside and positive outside, **not Euclidean signed distance**. For one patch (multiple patches combine by the same minimum):

$$
\ell_R=\min\{\ell_{\mathrm{base}},\ell_{\mathrm{patch}}\},\qquad
\ell_T=\min\{\ell_{\mathrm{base}},\max(\ell_{\mathrm{patch}},g_T)\},
$$

$$
\ell_R\le\ell_T\le\ell_{\mathrm{base}}.
$$

The algebraic ordering is checked at every grid node, without physical geometry or a reference. After changing `ell`, the pipeline remains actual `V₀ → terminal cap/common XY boundary → strict max certificate → complete min`, with independent upper/lower references for the **same triangle target/operator**. The final BRT is not geometrically clipped. A09 / QBot A04 raw cached initializer hashes match the enclosing-rectangle controls exactly; terminal capping and boundary data change with the new target.

### Avoiding case-by-case tuning

- One shared-endpoint / same-component / inward-joint rule, fixed `alpha`, assets, grids, CFL, tolerances and iteration budget. Placement reads no case ID, physical geometry or reference field.
- **All 32 frozen scans receive geometry checks.** Sixteen have patches; sixteen do not. No-patch terminals remain exactly identical, including all 8 A13–A16 negative controls.
- The PDE group was saved in `protocol.json` before solving: existing `G_range` pass plus a constructed joint, **11 cases = 5 Burger + 6 forward-only QBot**. Normal angles span approximately **56.24°–107.89°**, with different world rotations and lengths. `G_range` does not establish `G_observation` or complete closed-obstacle observation.
- The other 5 patched, out-of-range cases retain geometry diagnostics outside the complete-sensing primary group. No case is excluded based on its outcome.
- Tests cover triangle winding, rigid transforms, 25 varying joint angles/lengths, pointwise terminal ordering and no-joint identity: 25 kernel/query tests and 8 existing gap-certificate tests pass.

### Geometry results

Across all 32 archived XY grids, added target nodes decrease **640 → 205**, while physically free added nodes decrease **34 → 33**. These are discrete geometry samples, not continuous area or BRT-state counts. Much of the removed target lies inside physical obstacles or related existing geometry; node reduction is not a safety/conservatism improvement percentage.

No primary-group case loses a physical-boundary sample covered by the enclosing rectangle in the original 1 mm audit. **This is not continuous coverage:** A01's narrow residual gap below escaped that sampling. Outside the range-selected group, Burger A02 / QBot A01 lose 17 / 58 boundary samples; both remain in the JSON. QBot whole-corner ROIs still contain unrepresented boundary and cannot be treated as failures restricted to fully observed geometry.

![Base / rectangle / triangle target geometry](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/geometry_three_way.png)

### Complete solves and independent state checks

The archived unsafe/safe columns use independent trajectory/unavoidable-collision certificates in the **observed-corner initial heading/speed slice**, all originally nonnegative in the baseline. They are neither navigation rates nor all physically safe states. The final column expands evaluation to every observed-corner, physical-free interior slice node: admissible constant-turn circles must remain inside the original PDE domain and have positive clearance to the full physical scene, without preselecting numerical-reference disagreements. This expands the node set but uses only constant-speed circles; archived braking/prefix-circle witnesses remain separate. `0/0` means no such in-domain circle witness was found, not a safety pass.

| Case | Solver | Max discrepancy vs matched `J_h` | Archived unsafe now negative | Archived safe now negative | Expanded circle audit: new negatives / safe |
|---|---|---:|---:|---:|---:|
| Burger A01 | PASS | 6.73e-11 | 4/5 | 0/0 | 0/0 |
| Burger A05 | PASS | 4.06e-11 | 8/8 | 0/5 | 1/32 |
| Burger A06 | PASS | 5.88e-11 | 6/6 | 0/0 | 0/0 |
| Burger A09 | PASS | 3.80e-11 | 4/4 | 0/7 | 0/28 |
| Burger A10 | PASS | 3.79e-11 | 3/3 | 0/9 | 0/34 |
| forward-only QBot A04 | PASS | 4.73e-10 | 0/0 | 0/3 | 0/0 |
| forward-only QBot A05 | PASS | 1.39e-09 | 0/0 | 0/2 | 0/60 |
| forward-only QBot A07 | PASS | 1.56e-09 | 1/1 | 0/3 | 0/0 |
| forward-only QBot A08 | PASS | 6.85e-10 | 0/0 | 0/2 | 0/0 |
| forward-only QBot A09 | PASS | 5.93e-10 | 1/1 | 1/3 | 0/16 |
| forward-only QBot A12 | PASS | 1.02e-09 | 0/0 | 0/3 | 0/0 |

- **Burger A09:** retains 4/4 unsafe corrections while reducing archived safe-negative classifications from the rectangle's 7/7 to **0/7**. Among 28 safe states in the expanded circle audit, negative counts are baseline **14**, rectangle **23**, triangle **14**.
- **forward-only QBot A04:** archived safe negatives change from rectangle **1/3** to triangle **0/3**. No independently unsafe samples exist in this subset, so this is not a proved collision correction.
- **Five Burger cases:** **25/26** archived unsafe identified; **0/21** archived safe negative. The expanded circle audit finds **1** new negatives versus baseline; A09's recovery does not describe every case.
- **Six forward-only QBot cases:** **2/2** archived unsafe identified; **1/16** archived safe negative. Expanded circle audit: **0** new negatives. QBot physical-reference acceptance limitations remain; independent certificates are interpreted separately.
- Matched-geometry strict solver passes: **11/11**. This validates the discrete solve for the specified target, not physical coverage.

![Complete-update BRT with the three targets](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/brt_three_way.png)

Blue is physical C-space boundary; purple is complete-update `W<0` / `W=0`, not physical BRT ground truth. Green open circles have independent physical-safe witnesses; red crosses are independently unsafe. World coordinates, heading and speed are shared across columns.

### A01 prevents a general-coverage claim

At `(−0.115491, −0.170254) m`, physical clearance is approximately zero: a physical C-space boundary point, not a strictly physical-free initial state. The triangle target remains positive there, `ell = W = 0.00348110` model units, a **0.34811 mm** positive level. The target excludes the point; the max/min solver has converged correctly. This level is not the whole gap width.

The point also lies inside an observed occupied cell inflated by the robot footprint, with clearance **−23.368 mm**. The scan therefore already contains collision evidence that the downstream face/rectangle/triangle representation does not preserve. This does not certify that occupancy geometry equals physical geometry.

The closest original 1 mm boundary sample is **0.52855 mm** away and misses the narrow gap. A local **10 μm** audit finds **86 uncovered points out of 2000**. Only diagnostic sampling was refined; no case-dependent triangle resizing, epsilon or experiment parameter change was made.

![A01 residual target gap](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/burger_A01_residual_geometry.png)

**Next direction:** retain triangle as a conservatism ablation, without tuning an A01-specific patch size. A more general construction should retain the detector's filled observed collision geometry (e.g. occupancy/polygons with explicit observation scope and footprint), use it for `ell`, and use cached primitives as initializers with certificates/local updates. Coverage should be defined against that observed target, rather than indirectly through primitive rectangle length/thickness. Relating finite scans to full physical-obstacle coverage still needs explicit sensing/geometry assumptions.

### Reproduction

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
export OPENBLAS_NUM_THREADS=1
export NUMBA_NUM_THREADS=1

/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_terminal

/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --joint-patches --joint-target triangle --workers 3 \
  --cases burger_A01 burger_A05 burger_A06 burger_A09 burger_A10 \
  qbot_forward_A04 qbot_forward_A05 qbot_forward_A07 \
  qbot_forward_A08 qbot_forward_A09 qbot_forward_A12

/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_terminal --analyze-pde
```

Results: [preselected protocol](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/protocol.json), [32-case geometry](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/geometry_summary.json), [11-case paired analysis and safe-circle samples](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/paired_summary.json), [A01 residual](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/burger_A01_residual_geometry.json). Code: [triangle terminal](../fast-brt/fast_brt/joint_terminal.py), [benchmark / figures](../nav_core/benchmarks/a_joint_terminal.py). The rectangle runner source is separately archived; historical results were not overwritten.


<!-- TRIANGLE_ABLATION_END -->

<a id="joint-placement-prototype"></a>
## Joint-aware placement prototype: close the joint and measure conservatism (2026-12-24)

**An opt-in prototype is implemented, with complete max/min comparisons for Burger A09 and forward-only QBot A04.** It changes connected detected C-space faces → primitive rectangles, retaining all base faces, actual cached `V₀`, length-dependent value shift and pose transform. Neither physical geometry nor a BRT reference determines the patch. Online navigation defaults are unchanged.

### Construction

1. Match only original faces in the **same occupancy component with a shared endpoint**, using `1e-9` model-unit tolerance. Each ray leaving the endpoint must lie on the other face's free side. Skip convex/collinear joints, separated observations and different components; do not recursively join new patches.
2. For endpoint `p`, outward normals `n_i,n_j` and full inward rectangle thicknesses `d_i,d_j`, define the endcap triangle `T_ij`. Cover it with one additional cached primitive rectangle.
3. Its front edge passes through `p`, its normal is the normal bisector `n`, and `t` is its unit tangent. The length below accommodates both tangential extent and the primitive length/thickness relation. Code adds a floating-point outward margin, checks the `L_ref` thickness cap and verifies all three vertices are contained.

$$
T_{ij}=\operatorname{conv}\{p,\ p-d_i n_i,\ p-d_j n_j\},
\qquad n=\frac{n_i+n_j}{\|n_i+n_j\|}.
$$

$$
d=\max_{z\in T_{ij}}[-n^\top(z-p)],\qquad
L=\max\left\{2\max_{z\in T_{ij}}|t^\top(z-p)|,\sqrt{\alpha}\,d,L_{\min}\right\}.
$$

The **rectangle target and primitive union gain the same patch**. Updating `ell` alone does not justify retaining an uncertified initializer: the prototype performs the complete `U → max certificate → complete min` pipeline.

The local guarantees are retention of every base rectangle and containment of `T_ij`. The patch lies in `nᵀ(x−p) ≤ 0`, so it cannot enter the parents' **common strict free wedge**: `n_iᵀ(x−p)>0` and `n_jᵀ(x−p)>0` imply `nᵀ(x−p)>0`. This is **not** full physical-obstacle containment, preservation of all physical free space, or a guarantee against additional BRT conservatism.

### Results

| Check | Burger A09 | forward-only QBot A04 |
|---|---:|---:|
| Added cached primitive rectangles | 1 | 1 |
| Physical C-space corner  rectangle signed clearance | +12.571 → **−28.886 mm** | +51.341 → **−54.609 mm** |
| Strict initializer certificate | Passed, 284 sweeps | Passed, 1017 sweeps |
| Complete min sweeps | 239 | 2686 |
| Maximum value discrepancy against each new target's discrete reference | 4.01e-11 | 4.73e-10 |
| Matched-geometry discrete sign disagreement `miss / extra` | 0 / 0 | 0 / 0 |
| Independent reference bracket width | 7.38e-12 | 1.04e-10 |
| Measured total including both reference solves | 5.5 s | 397.9 s |

`miss / extra` compares against the discrete reference for the **new patched represented geometry and common operator**, not a physical BRT. Times are one local two-worker measurement, not an online speed benchmark. QBot physical-reference acceptance restrictions remain.

- **Burger A09:** all 4 independently physical-unsafe false-safe samples in the archived observed-corner audit now have `W<0`. The example state `(0.074232, 0.132796, θ=−132°, v=0.1)` changes **+0.059602 → −1.596990**. Uncovered 1 mm physical-boundary samples in that corner ROI decrease **26 → 0**.
- **Conservatism remains explicit:** all 7 physical-safe witness samples in the same A09 audit also become negative. Their stored safe circles already intersected baseline represented rectangles, so the patch's added area alone does not explain every conservative classification. The established result is 7 new physical false-unsafe classifications in the final field; fitting, patch geometry and PDE discretization have not been individually attributed.
- **forward-only QBot A04:** the marked corner geometry gap closes. Its baseline observed-corner audit has 3 safe / 0 independently proved unsafe / 3 unresolved states, so this is not evidence of fixing a proved navigation collision. One safe sample becomes negative while two remain nonnegative. Whole-ROI uncovered boundary samples decrease **1516 → 1407**, including regions absent from a single scan; these totals are not failure rates for fully observed faces.
- **32-case geometry audit:** 16 patches total (7 Burger, 9 QBot); all 8 A13–A16 negative controls receive none. Their geometry and checked start→goal straight-line clearances remain identical. This does not certify their baseline passages; existing A15 overblocking is unresolved.
- On the original XY grids, **34** added target nodes are physically free: **4** in A09 and **0** in QBot A04. These are geometry samples, not continuous area or BRT-state counts. Zero QBot grid nodes does not rule out continuous excess coverage.

![Joint placement geometry before/after](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/geometry_before_after.png)

![Complete-update BRT before/after](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/brt_before_after.png)

First figure: orange base rectangles, purple **added rectangle geometry, not BRT**, red physical C-space corner. Second figure: purple complete-update `W<0` fill / `W=0` contour; blue is only the physical C-space boundary, **not an unaccepted QBot physical BRT**. Red crosses are independently physical-unsafe states; green open circles have independent physical-safe witnesses. These are archived initial heading/speed slices, not navigation trajectories.

**Decision: retain opt-in, do not promote to default.** A09 validates the joint-completion direction against an independent counterexample, but a single rectangle covering the entire endcap triangle may be larger than necessary. Next compare tighter patches or multiple short primitives under an observed-corner coverage constraint, measuring the physical-safe samples and passage clearance explicitly. Do not tune patch size using these two ground-truth cases as an oracle. Cross-component joins, missing faces, global coverage and online cache/revisions are outside this prototype.

### Reproduction and implementation

Run from `nav_core`. Baseline artifacts remain unchanged; large NPZ files stay local, with JSON/PNG evidence retained.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
export OPENBLAS_NUM_THREADS=1
export NUMBA_NUM_THREADS=1

# All 32 frozen-scan geometry checks; this does not solve 32 PDEs.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_placement

# Two complete actual-V0 -> max certificate -> min update -> reference checks.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --joint-patches --cases burger_A09 qbot_forward_A04 --workers 2 \
  --out benchmarks/results/experiment_a/a11_joint_patches

# Before/after fields, independent state certificates and figures.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_placement --analyze-pde
```

Implementation: [joint placement kernel](../fast-brt/fast_brt/joint_placement.py), [geometry / paired analysis](../nav_core/benchmarks/a_joint_placement.py), [opt-in complete solver](../nav_core/benchmarks/a_detection_certificate.py). Results: [32-case geometry summary](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/geometry_summary.json), [paired PDE summary](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/paired_pde_summary.json). All 21 kernel/query tests and 8 existing gap-certificate tests passed.

<a id="sensing-scope-gate"></a>
## Updated scope: exclude incomplete observation first (2026-12-24)

**The primary A1.1 diagnosis concerns sufficient sensing scope and observed obstacle geometry.** With obstacles beyond LiDAR range or relevant boundaries occluded/unobserved, disagreement with the full physical-scene BRT under `unknown=free` is an expected information limitation. Such gaps are not detection-conversion/local-update failures and should not all be called leaking corners requiring correction.

The radius here is **LiDAR range `R_sensor`**, distinct from robot footprint radius `r_robot`. Separate three gates:

| Gate | Check | Purpose |
|---|---|---|
| `G_range` | The current sensing disk contains all physical scenario obstacles | Exclude range truncation; test `case.boxes`, not the enclosing room walls |
| `G_observation` | The physical boundary relevant to this comparison is unoccluded and supported by scan evidence; a full-obstacle claim requires complete observation evidence | Exclude unobserved/occluded geometry; in-range does not mean fully detected |
| `G_representation` | Detection → footprint offset → rectangles covers the claimed collision geometry | An **outcome to validate**, not a selection gate that hides conversion failures |

For boxes, full range containment is checked exactly at vertices, where the maximum distance is attained. All 32 snapshots now have `sensing_scope` records:

| Dynamics | `G_range` passes / 16 | Cases |
|---|---:|---|
| Burger | **6** | A01, A05, A06, A09, A10, A13 |
| forward-only QBot | **7** | A04, A05, A07, A08, A09, A12, A13 |

**Burger A04/A08/A11 and QBot A03 fail this range gate.** Retain their component-split/missing-face observations as historical structural diagnostics, but remove them from the primary complete-sensing failure group. They do not justify asking the detector to reconstruct physical obstacles outside sensing range.

Applying only `G_range` to the previous observed-corner unsafe samples leaves **26 Burger / 2 QBot** samples, replacing the unfiltered 208 / 4 as the range-selected counts. These are finite samples, not complete `G_observation` acceptance. QBot A13 lacks a physical field, and all earlier QBot physical-reference acceptance limitations remain.

### A09: a conversion gap that survives exclusion of range truncation

- The farthest physical vertex is **0.662049 m < R_sensor=0.8 m**, with **0.137951 m** range margin.
- Each of the two LiDAR-facing physical faces has **501/501** unoccluded, in-range geometry samples. Of the original 360 beams, **42 / 40** first returns hit these faces.
- This supports A09 as an **observed front-facing corner → representation** counterexample. Finite ray/geometry samples do not certify complete observation of a closed obstacle, particularly its backside; full physical-scene coverage has not passed.
- At that observed corner, detected C-space faces share an endpoint but their rectangles leave a **7.431 mm** endcap gap. The point is inward of both supporting lines yet beyond the finite endcaps. Neither inadequate thickness nor out-of-range obstacles explain that specific gap.

**If “complete coverage” means proven `K_physical ⊆ K_represented`, A09 does not satisfy it.** It demonstrates coverage loss in observation → represented collision geometry, not failure of local update after fully correct geometry was supplied. Actual target containment under common dynamics/horizon implies the corresponding continuous BRT inclusion. Discrete comparisons additionally require terminal ordering, a common monotone operator/boundary and convergence. Remaining sign gaps after those gates would motivate checks of discretization, boundary, initializer certificates and stopping rather than unobserved obstacles.

The revised order is **`G_range`, then `G_observation` for the comparison region; use A09 to validate observed-corner rectangle coverage; only then test physical inclusion with complete max/min on coverage-accepted geometry.** Do not yet advance cross-component patches based on incomplete-range cases. Historical results below remain available but must be interpreted through this scope.

<a id="endpoint-diagnosis"></a>
## Current diagnosis: not every gap is a disconnected detected face

This section records the baseline geometry diagnosis; the opt-in joint prototype above separately reruns two complete PDE comparisons without changing navigation defaults. The A1.1 batch, with `unknown=free`, one initial scan and complete max/min, is **A1.1 baseline 1**. Primary ideal represented-geometry A1 and its 32/32 strict passes remain separate.

**Detected line segments, their filled inward rectangles, and the physical C-space collision set are distinct objects.** A blue/purple discrepancy is not automatically a leaking corner. Locally outward fitted lines do not establish complete target containment.

```text
One LiDAR scan → occupancy components → fitted physical faces
    → footprint offset / line intersections within each boundary run
    → detected C-space faces → finite-length, finite-thickness inward rectangles
    → actual cached V₀ length/pose reuse → U → max certificate → complete min
```

The final stages solve for the rectangle target. Additional iterations cannot reconstruct missing physical geometry. With a correct represented target, joint-dynamics leakage from the primitive union is the distinct problem addressed by local update.

<a id="joint-construction-step"></a>
### QBot A04 versus Burger A09: where does the gap enter the pipeline?

**Both have the same local structure: connected offset faces, but their independently constructed inward rectangles do not cover the inward joint.** QBot here means forward-only QBot. The experiment is consistently named **A1.1**; `a1_detection_free` remains only as a stable artifact path.

![Burger A09 and forward-only QBot A04 joint comparison](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/burger_a09_qbot_a04_joint.png)

This comparison uses each **physical C-space corner point**: blue is the physical C-space boundary, orange lines are detected C-space faces, orange fill is the rectangles, and the cross marks the physical corner. World-coordinate scales differ; this is geometry, not a BRT/performance comparison.

| Check | Burger A09 | forward-only QBot A04 |
|---|---:|---:|
| Adjacent detected face indices (0-based) | 0 / 1 | 1 / 2 |
| Shared endpoint | `(0.088669, 0.147844) m` | `(-0.292128, 0.435211) m` |
| Endpoint gap between the two faces | **0** | **0** |
| Physical C-space corner distance to rectangle union | **12.571 mm** | **51.341 mm** |
| Point inward of both supporting lines? | Yes | Yes |
| Point beyond both finite tangent endpoint ranges? | Yes | Yes |

**A09's 12.571 mm and the earlier 7.431 mm refer to different positions.** This cross is the physical C-space corner; 7.431 mm is the saved witness's first physical boundary-entry point. Both measure distance to the rectangle union, not the total gap width.

The code path is:

1. **LiDAR → occupancy → contour runs.** The scan populates the grid; `extract_obstacles` extracts free/non-free contour runs assigned to obstacle components. The relevant faces in both cases belong to one component and meet at their endpoint; no missing relevant face is established here.
2. **Line fitting + outward support + footprint offset.** `_run_faces` shifts each fitted line toward free space using `shift = max(0, max(dev)) + offset`, with robot radius as `offset`. Adjacent shifted-line intersections become shared endpoints. Rasterization/fitting displaces the detected corner from the physical C-space corner; outward support is intended to enclose contour samples conservatively.
3. **The detector returns `(a, b, normal)` faces, not a fully filled collision polygon.** Connected edges do not supply a complete joint interior to the downstream PDE target.
4. **The region discrepancy enters at face → rectangle union.** `PrimitiveV0.place()` independently assigns each face `half_len=L/2`, `half_wid=min(L,L_ref)/(2√α)`, and an inward-shifted center. Tangent extent stops at the face endpoints. It neither constructs a neighboring-face joint completion nor verifies containment of their inward corner region.
5. **The PDE target already lacks this region.** A1.1 builds `ell` from those rectangles. Actual cached `V₀` reuse, max certification and complete min then solve that target; they do not reconstruct physical obstacles to add missing target geometry.

The precise issue is **outward-fitted connected faces → independent finite inward rectangles without preservation of joint-area coverage**. An existing filled polygon was not deleted: that joint region was never constructed. Fitting determines the corner displacement, while independent rectangle placement does not preserve local outward conservatism at the region level. This does not establish global detector correctness, but these two points require neither a missed face nor PDE numerical error to explain them.

This is a 2D geometry mechanism, not a consequence of QBot's extra speed dimension. QBot A04's six candidates in the observed-corner audit are **3 safe / 0 independently proved unsafe / 3 unresolved**. Its physical-reference overlay remains independently unaccepted; similar geometry gaps do not establish identical BRT failures or navigation collisions.

Code: [face fitting / offset / intersection](../nav_core/nav_core/mapping/obstacles.py), [faces → primitive placement](../nav_core/nav_core/safety/scene.py), [independent rectangle construction](../fast-brt/fast_brt/query.py), [A1.1 rectangle terminal](../nav_core/benchmarks/a_detection_certificate.py). This section explains the baseline; the prototype above separately tests joint completion without changing production defaults.

### 1. Burger A09: connected faces, uncovered region behind rectangle endcaps

![A01/A09 endpoint geometry details](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/endpoint_gaps.png)

This is a **geometry-only** figure: solid blue/light-blue fill is the physical C-space boundary/collision region, **not a BRT**. Thick orange lines are detected C-space obstacle boundaries; orange fill is the represented rectangles. Red crosses mark the audited physical boundary points. All coordinates are world meters.

A09's two detected faces share endpoint `(0.088669, 0.147844) m`, with exactly zero endpoint gap. Describing this example as two disconnected detected lines would be incorrect.

Follow the saved rectangle-safe witness from audited state `(0.074232, 0.132796, θ=-132°)`, `v=0.1 m/s`, initially applying `ω=-1 rad/s`. Initial physical clearance is **4.792 mm**, strictly positive. The first physical C-space entry is at **0.050372 s**, position `(0.070769, 0.129139) m`. Rectangle-union clearance there remains **+7.431 mm**.

For each face, define tangent coordinate `s=(p-a)·t` and outward-normal coordinate `d=(p-a)·n`. An A09 inward rectangle requires both `0 ≤ s ≤ L` and `-2h ≤ d ≤ 0`. Being inward of the infinite supporting line alone is insufficient.

| At A09's boundary-entry point | Face 0 | Face 1 |
|---|---:|---:|
| `L` | 459.695 mm | 467.426 mm |
| `s` | 467.126 mm | −16.488 mm |
| `d` | −24.800 mm | −19.961 mm |
| Endpoint overshoot | **7.431 mm**, beyond `b` | **16.488 mm**, before `a` |

The point is inward of both faces but outside both finite **endcaps**, leaving a wedge behind their shared corner. Increasing each rectangle's inward depth by 2 m while preserving its front edge and endcaps leaves A09's +7.431 mm gap unchanged. **Increasing thickness or changing α alone cannot fix this specific gap**; joint/endcap coverage must be addressed.

Physical unsafety is not inferred from a single failed rollout: the earlier independent all-control enclosure proves unavoidable physical collision at this query state. Conversely, a complete prefix plus perpetual circle has a **3.152 mm** clearance lower bound for the represented rectangles. Complete update gives `W=+0.05960166`, matching independent ODP for the rectangle target, while ODP for the physical target is negative. The two targets have different viability.

**These are saved query states on the initial-heading/speed slice, not the scenario's initial robot position or a navigation rollout.** They test field validity and must not be counted as A2 collisions.

A01 similarly has a shared-endpoint/endcap gap: its cross is **21.402 mm** outside the rectangle union. Its query state is already on the physical boundary, so it is a boundary-coverage counterexample; A09 is the strictly physical-free entry example. Thickening every remote rectangle can cover A01's cross via another rectangle, so the A09 depth result is not generalized to A01.

### 2. A04 / A11: separate occupancy components without a joint C-space connection

**Historical / incomplete-range diagnostics: A04/A08/A11 below fail the new `G_range` and leave the primary group. Their local gaps alone are not evidence of failure under complete sensing.**

![Component and missing-face diagnostics](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/detection_components.png)

Here `f` is face index, `c` is occupancy-component ID, and the red `+` is the scenario corner focus. Blue remains physical C-space geometry, not BRT. Colors follow the primary A1 gallery.

Reloading saved scan `hits/passes/state`, checking the map hash and calling current `extract_obstacles` reproduces **32/32 snapshots** with face-coordinate/normal discrepancies ≤ 1e-12.

| Case | Faces near the corner | Component IDs | Nearest endpoint gap | Verified issue |
|---|---|---|---:|---|
| Burger A04 | `f3 / f4` | `2 / 1` | **79.649 mm** | Separate runs, no corner join |
| Burger A11 | `f0 / f3` | `1 / 2` | **98.965 mm** | No cross-component C-space join |
| Burger A08 | Only `f0` near the corner | `2` | Nearest face **152.954 mm** from focus | Missing local face, not merely a thin joint |

`extract_obstacles` splits contour runs by occupancy component, then fits, offsets and intersects neighboring lines within each run. **Physical occupancy connectivity differs from footprint-inflated C-space connectivity**: separated components may have intersecting inflated collision regions. The current pipeline does not jointly reconstruct the C-space union/boundary across those separately inflated runs.

Setting `min_len=0` still produces 6, 3 and 4 faces in A04, A08 and A11. Their gaps therefore cannot be attributed to the final short-face rejection alone. This does not yet separate finite range, occlusion, rasterization and component-labeling causes for each split. A08's recorded local geometry is incomplete; changing fitting tolerance alone is not established as sufficient.

Forward-only QBot A03's main faces are connected in one component, yet show an endcap wedge like A09. QBot A07/A09 also have shared-endpoint local structures. **This is geometry evidence; an A09-style complete rectangle-safe witness has not been constructed for each of these cases.**

### 3. Which cases need work? Sign disagreement is not automatically physical danger

The following counts preserve the old gap audit: **observed robot-center + corner ROI + initial heading/speed slice**, with `W >= 0`, old physical numerical reference `< 0`, and physical clearance `>= 0`, counted at discrete state samples.

- `safe`: independent physical-safe trajectory found; the old reference is overly conservative at that state.
- `unsafe`: independent all-control enclosure proves unavoidable physical collision, without using the reference value's accuracy.
- `unresolved`: neither sufficient certificate succeeds; not a safe or unsafe classification.

| Case | Burger: safe / unsafe / unresolved | forward-only QBot: safe / unsafe / unresolved |
|---|---:|---:|
| A01 | 0 / 5 / 0 | 0 / 0 / 4 |
| A02 | 0 / 7 / 0 | 0 / 0 / 0 |
| A03 | 0 / 0 / 0 | 1 / 2 / 0 |
| A04 | 4 / 55 / 31 | 3 / 0 / 3 |
| A05 | 5 / 8 / 0 | 2 / 0 / 2 |
| A06 | 0 / 6 / 0 | 0 / 0 / 0 |
| A07 | 0 / 0 / 0 | 3 / 1 / 1 |
| A08 | 2 / 58 / 87 | 2 / 0 / 8 |
| A09 | 7 / 4 / 6 | 3 / 1 / 4 |
| A10 | 9 / 3 / 8 | 0 / 0 / 0 |
| A11 | 5 / 62 / 92 | Physical field missing |
| A12 | 0 / 0 / 6 | 3 / 0 / 7 |
| A13 | 0 / 0 / 0 | Physical field missing |
| A14 | 0 / 0 / 0 | Physical field missing |
| A15 | 0 / 0 / 0 | Physical field missing |
| A16 | 0 / 0 / 0 | Physical field missing |


Burger **A01/A02/A04/A05/A06/A08/A09/A10/A11** contain **208** independently confirmed physical-unsafe samples in this scope. Causes differ: nearest faces share endpoints in A01/A02/A05/A06/A09/A10; A04/A11 split components; A08 lacks a local face. Beyond A01/A09, the shared-endpoint group has structural inspection and boundary sampling, not a unique causal explanation for every state.

QBot's corresponding confirmed samples are **A03: 2, A07: 1, A09: 1**. All 11 available QBot physical fields remain independently unaccepted; A11/A13/A14/A15/A16 lack the field and are not zero-failure cases. Those four unsafe certificates themselves do not depend on reference convergence, but a reference-selected sample list is not exhaustive.

An additional geometry-only check samples exact disk-inflated box boundaries at spacing ≤1 mm, removes boundaries internal to another inflated box, and restricts to the archived corner ROI. Across all 32 cases, sampled points on every supplied detected face remain in the represented union (maximum numerical discrepancy **7.11e-16 m**). Placement is not generally deleting its supplied front edges. Physical boundary points nevertheless remain uncovered; see the [per-case JSON](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/summary.json).

**Boundary samples differ from the state samples above.** The boundary audit has no visibility filter and may include unseen backsides. Zero sampled gaps is not a complete-boundary proof, and global uncovered counts are not detector failure rates.

### 4. Repair order and acceptance

These are candidate technical directions, subordinate to the [sensing-scope gate](#sensing-scope-gate). Complete observation-scope screening first; incomplete-range A04/A11 do not impose an immediate repair requirement.

1. **Address represented joint/endcap coverage first.** Use A09 as a minimal counterexample for geometrically justified joint completion or overlapping rectangle placement while retaining actual cached V₀. Cover the relevant C-space joint without blind padding that blocks corridors. This completion is not yet implemented.
2. **Handle cross-component inflated geometry.** Determine which runs connect in C-space, then extract the merged region's boundary. Endpoint proximity alone must not bridge unknown space. A04/A11 are regression cases.
3. **Define sensing scope.** For missing-face cases such as A08, distinguish unobserved geometry from discarded observed evidence. Preserve `unknown=free`; require additional observation or explicitly limit the safety claim's domain. Max/min iterations cannot infer unseen geometry.
4. Change one geometry stage at a time; verify physical coverage and passage preservation, actual V₀ union, max certificate, then complete min against the new matched `J_h`. Expand from counterexamples to 32 cases before restoring A1.2 online budgets.

This preserves both core ideas: **cached primitive V₀** and **joint HJ local update**. The diagnosis concerns physical target mismatch, not a contradiction of fixed represented-geometry A1.

Reproduce this audit without ODP, V₀ queries or PDE solves; saved local scan NPZ and JSON inputs are required:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_boundary_coverage
```

[Source](../nav_core/benchmarks/a1_boundary_coverage.py) · [Result JSON](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/summary.json). Outputs use a separate directory and never overwrite the original baseline records. Existing results, reference controls, figures and limitations are retained below.


<a id="figures"></a>
## Frozen-detection baseline

<a id="detection-followup"></a>

**The following is a separate validation after adding detection, not primary A1 acceptance.** Pipeline: one LiDAR scan → current detection → inward rectangles → freeze geometry → actual cached V₀ → max certificate → complete min update. Unknown=free; Burger/QBot sensing ranges are 0.8/2 m and occupancy spacing 0.02/0.04 m. Matched solver agreement and physical coverage have separate acceptance criteria.

| Frozen setting | Burger | forward-only QBot |
|---|---:|---:|
| LiDAR range | 0.8 m | 2 m |
| Rays / noise std | 360 / 0 | 360 / 0 |
| Occupancy spacing | 0.02 m | 0.04 m |
| Footprint radius | 0.124 m | 0.285 m |
| `face_tol_cells` / physical tolerance | 1.5 / 0.03 m | 1.5 / 0.06 m |
| `short_face_support` | true | true |
| Unknown / placement | free / inward | free / inward |


### First A1.1 result: frozen-detection baseline

This is the A1.1 **unknown=free + complete max/min** baseline. Occupied/window-solver controls retain their distinct settings and acceptance scope. Separate matched-solver agreement from physical coverage: visually enclosing orange boundaries are not coverage acceptance. See the [sufficient inclusion conditions in 02 §6.1](02_online_detection.md#boundary-brt-inclusion).

<!-- DETECTION_FREE_RESULTS_START -->
**Progress: 32/32 complete, 31 pass solver acceptance, 0 pending.** Practical agreement: 32/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate. A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h. Not passed (no convergence claim): qbot_forward_A11.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

Counts cover all interior state samples for the same detected rectangles / grid / operator / terminal / boundary. Physical diagnostics are separate.

32/32 geometry/scan replays audited; independent numpy query maximum discrepancy 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).

[32-case detection gallery](experiment_a1_1_detection.md#detection-gallery) · [All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)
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



**2026-12-24 coverage audit:** Burger A01/A09 have zero same-geometry miss/extra but retain **46 / 58** physical-reference misses in collision-free XY slices at nearest initial heading/speed. Thirteen of the sixteen Burger cases retain such discrepancies. Practical agreement here is a solver-consistency result, not a physical-scene coverage pass. See [per-case counts and paired diagnostic plots](experiment_a1_1_detection.md#reference-scope-audit).

The [32-case detection gallery](experiment_a1_1_detection.md#detection-gallery) retains the four-panel layout and detailed per-case links:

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
### The physical numerical reference is not exact BRT: A01/A09 controls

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
### Independent optimized_dp control: 16/16 complete (2026-12-24)

All 16 sequential Burger A01/A09 jobs completed on mars-14 and were downloaded with archive and per-file checksum verification. The primary target uses full **physical obstacles plus robot radius**, initialized from the terminal rather than cached primitives. Settings: `uMode=max`, no disturbance, `minVWithV0`, periodic theta and native ODP XY derivative boundary. This differs from the original fixed-Dirichlet stationary problem. The [comparison summary](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/summary.json) records the ODP commit and actual source hashes.

These are **finite-horizon numerical BRTs**, not analytic ground truth or a direct error test of stationary M5. Each horizon starts independently from the original terminal. See [ODP visualization](experiment_a1_1_detection.md#odp-visualization) for figures and legends, and [07 §1.2](07_reproduction_and_deployment.md#odp-physical-reference) for remote commands.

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
### Independent safety knowledge audits both references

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

**The earlier 0/1 counts in [ODP control](#odp-reference-controls) used only 11/23 selected witnesses.** This audit searches the entire slice independently of numerical signs and uses denser control samples. All 4/8 remaining fine-ODP counterexamples are also negative in the old reference, which has another 58/76 errors. These are counts on the certified subset, not global error rates.

**Errors are not confined to grazing states.** Requiring whole-circle clearance $>5$ mm leaves 614/1639 safe states; the old reference misclassifies **32/41**, fine ODP **0/0**. At clearance $>10$ mm, the old reference still misclassifies **17/13**. Maximum proven clearance among remaining fine-ODP false-unsafe states is **1.439 / 4.130 mm**.

Two illustrative counterexamples:

| Case | `(x,y)` m; heading; control | Whole-circle minimum clearance | Original physical-reference value | ODP fine/medium T=4 value |
|---|---|---:|---:|---:|
| A01 | `(-0.145491,-0.390254)`; `60°`; `omega=+1` | 23.401 mm | -0.006154 | +0.174510 |
| A09 | `(0.074232,0.312796)`; `-132°`; `omega=+1` | 24.212 mm | -0.002248 | +0.183254 |

These certify neighborhoods, not merely isolated points: translate the initial position by $\Delta p$ while retaining heading/control, and the complete trajectory translates equally. By the 1-Lipschitz distance property its clearance is at least $\delta-\|\Delta p\|$. Every displacement with $\|\Delta p\|<\delta$ therefore remains safe. Small green disks show these start-position neighborhoods; large green circles show actual center trajectories. This argument does not depend on a PDE grid.

Two necessary checks also pass: all references classify **3111/3042** already-colliding interior states negative. Maximum positive terminal-cap discrepancy is about $1.14\times10^{-7}$ in ODP float32 exports. Neither check excludes free-space false-safe states. Safe controls also yield the continuous physical value bound $J_T\ge\delta/\text{length unit}$; both references violate this bound at some states, so **correct sign does not establish accurate value**. Full diagnostics are in the [JSON](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/independent_witness_audit.json).

**Interpretation and next step.** The old reference is not strict physical ground truth. ODP low behaves similarly on these witnesses; medium accuracy and refinement improve it, supporting numerical scheme/resolution as important contributors rather than choosing a library as truth. Fine ODP retains counterexamples and is not certified ground truth either. This known-safe set is a subset of the continuum safe set; other states remain unclassified. A future false-safe audit requires an independent unavoidable-collision upper bound or verified reachability enclosure, not failed circle searches. Cached primitives, max/min theory, navigation defaults and historical acceptance results remain unchanged.

[Independent safety-set figures](experiment_a1_1_detection.md#independent-safety-visualization). Reproduce without solving a PDE:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reference_witnesses
```

<a id="gap-certificates"></a>
### A1 uncovered states: independent safe / unsafe certificates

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

**Direct boundary-coverage check (2026-12-24).** The same represented-safe A09 witness starts with **4.792 mm > 0** physical clearance. Using the analytic constant-turn position and physical signed distance, its first entry is at `t=0.050371857 s`, `p=(0.070768702, 0.129139439) m`. This point lies on the physical C-space boundary but remains **7.431 mm** from the nearest represented rectangle. It is a concrete boundary point missed by the rectangle union, independent of any PDE reference. The check uses the original geometry and saved control without changing fields or acceptance flags. The selected A01 initial state lies on the physical boundary (floating-point clearance about `4e-17 m`), so it should not be described as a strictly positive-clearance start; A09 is the clearer exterior-start counterexample.

[Classification and geometry-counterexample figures](experiment_a1_1_detection.md#gap-certificate-visualization). Prioritize a `physical C-space → detected boundaries → rectangle union` containment/gap audit on these two cases, correcting the represented target while retaining cached $V_0$ and the max/min workflow. Then rerun the same certificates. Increasing horizon, iterations or a uniform epsilon cannot substitute for correcting this target discrepancy.

Reproduce without a PDE solve:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_certificates
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_diagnostics
/opt/miniconda3/envs/hj_nav/bin/python -m pytest -q tests/test_a1_gap_certificates.py
```

<a id="reproduction"></a>
## Reproduction and retained artifacts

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

<a id="detection-gallery"></a>
## First A1.1 result: frozen-detection baseline

This retains the A1.1 unknown=free + complete max/min batch: 32/32 practical agreement, 31/32 strict, physical coverage not accepted. Original records and plots stay unchanged. **Local outward fitting of orange faces is not complete containment by the rectangle union**; see the [inclusion conditions](02_online_detection.md#boundary-brt-inclusion) and A01/A09 counterexamples below.

All detection, physical-reference and gap-audit figures below retain their original results and are evaluated separately from primary A1.


<a id="gap-certificate-visualization"></a>
## A1 gap audit: numerical error does not explain every gap

The expanded audit checks both existence of safe paths and unavoidable collision for every control across all available A1 fields. See [A1.1 gap audit](experiment_a1_1_detection.md#gap-certificates) for per-case results. Eleven QBot physical fields remain unaccepted and five are missing; neither status counts as passing. These figures focus on confirmed Burger A01/A09 counterexamples.

First figure: purple is the updated negative set; green points have physical-safe witnesses, red crosses have all-control collision certificates, and yellow points remain unresolved. Blue dotted lines show physical C-space obstacle boundaries; orange outlines are represented rectangles. Bottom-row pink disks contain all positions reachable under every admissible control at the indicated time, entirely within physical C-space collision.

![A1 safe and unsafe certificates](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates/burger_counterexamples.png)

Second figure: **green trajectories are safe only for orange rectangles, not for gray physical C-space.** Their continuous rectangle-clearance lower bounds are 3.606/3.152 mm. This directly establishes differing viability between the targets: updated W nearly matches ODP's rectangle-target value, but neither represents the physical target. Physical unsafety follows from the all-control bound above, not merely a failed rollout.

![Represented geometry versus physical geometry](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates/represented_vs_physical.png)


<a id="independent-safety-visualization"></a>
## Independent safe-set audit: which reference is wrong?

A geometry-only search of the entire initial-heading slice finds **653/1703** A01/A09 states with indefinitely safe circles, all contained in the old PDE domain. The old reference misclassifies **62/84**; fine ODP at T=4 or 8 s misclassifies **4/8**. This expands beyond the previous 11/23 witnesses, so the earlier 0/1 counts do not describe this larger audit. See [A1.1 reference audit](experiment_a1_1_detection.md#independent-safety-audit) for proofs, clearance strata and numerical results.

In the first three panels, green means known-safe and numerical nonnegative; red means known-safe but numerical negative. Blue means numerical negative without a circle safety certificate, not proven unsafe. Colored cells display node samples, not whole-cell certificates. In the last panel, the small green disk is a continuous safe start-position neighborhood derived from clearance; the large circle is the actual trajectory. Background heading is fixed while trajectory heading varies.

![Burger A01 independent safety audit](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01_independent_witnesses.png)

![Burger A09 independent safety audit](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_independent_witnesses.png)

<a id="odp-visualization"></a>
## 2026-12-24 Independent ODP visualization: Burger A01 / A09

**This section shows newly returned mars-14 finite-horizon ODP results. Historical stationary-reference figures below are preserved and are different fields.** All 16 jobs completed. See [A1.1 ODP control](experiment_a1_1_detection.md#odp-reference-controls) for numbers, counterexamples and reproduction commands.

Legend: grey = **physical obstacles**; blue dotted line = **physical C-space obstacle boundary**, including robot radius; light blue fill = **ODP `V<0`**; teal solid line = interpolated **`V=0` contour**. Fill shows node signs directly, producing steps when magnified; the value-interpolated contour need not coincide pixel-for-pixel with that edge. Black star/arrow = initial position/heading. Main panels share a world-coordinate `Detail view`, not the full PDE domain. A01 fixes `theta=60°`; A09 fixes `theta=-132°`; the small difference from actual initial heading is noted in each footer.

Green circles and red crosses are states with existing safe-circle witnesses: green means ODP nonnegative, red means negative and hence numerical false-unsafe. They are a selected witness set, not all safe states.

### Scheme / grid at T=4 s

![Burger A01 ODP scheme/grid](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01.png)

![Burger A09 ODP scheme/grid](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09.png)

### Horizon and target geometry controls

The first three panels show physical-target BRTs at `T=2/4/8 s`. Bottom-right compares the physical-target BRT (blue) and detected-rectangle-target BRT (purple) at the same `T=4 s`. Orange outlines show frozen detected rectangle approximations; blended light purple/blue indicates overlap. **Purple is also an ODP terminal-start solve, not our cached-primitive update**; this is not an M4/M5 comparison. The two targets also use different terminal encodings.

![Burger A01 ODP horizon/geometry](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01_controls.png)

![Burger A09 ODP horizon/geometry](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_controls.png)

### Remaining A09 false-unsafe witness

The red cross marks the fine-grid counterexample; green is its safe periodic circle at `omega=-1 rad/s`. The right panel zooms around the state. Minimum physical clearance is approximately **0.163 mm**, whereas ODP gives `V(T=4)=-0.002734`. Heading changes along the green path; the background fixes the initial heading, so crossing the blue XY projection does not establish collision.

![Burger A09 remaining witness](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_witness_10.png)


<!-- REFERENCE_SCOPE_AUDIT_START -->
<a id="reference-scope-audit"></a>

## 2026-12-24 figure/count audit: the blue gaps are not zero

**The blue gaps in A01/A09 exist in the saved current arrays; they are not merely a plotting problem. The reported `miss=extra=0` checks the same detected-rectangle problem, not coverage of the physical-obstacle BRT.**

Distinguish three fields:

- $W$: actual cached $V_0$ → max certificate → complete min update.
- $J_{h,\mathrm{det}}$: numerical reference for the same detected rectangles, terminal, grid, operator and boundary. The zero-count table compares $W$ to this field.
- $J_{h,\mathrm{phys}}$: numerical reference for full physical obstacles plus a circular footprint. The teal dashed boundary and light-blue shading in the four-panel gallery compare $W$ to this field. It uses signed-distance encoding and its own XY boundary values. Discrete convergence does not certify continuum accuracy.

Each row below uses **the same $W$**, compared with $J_{h,\mathrm{det}}$ on the left and $J_{h,\mathrm{phys}}$ on the right. Grey cells are already in physical C-space collision; blue cells outside grey are the free-space discrepancies of interest.

![A01/A09: same update, different references](../nav_core/benchmarks/results/experiment_a/a1_detection_free/reference_scope_audit.png)

**Further audit: blue is not analytic ground truth.** At least 11 of A01’s 46 discrepancy states and 23 of A09’s 58 admit indefinitely repeatable safe circles: the physical reference is false-unsafe there. Of these, 11/20 stay wholly inside the PDE domain. Recomputing single-face initializers and completing joint updates produces the same result as the cached path. See [initializer/encoding/boundary controls and safe witnesses](experiment_a1_1_detection.md#physical-reference-controls). The table below retains raw numerical discrepancy counts, not true collision counts.

### All-case audit, beyond A01/A09

These are **counts of discrete state samples with inconsistent signs**: `miss = count(mask AND V_method >= 0 AND V_reference < 0)`. Each row uses the nearest initial heading/speed XY slice, excludes outer XY nodes and requires `physical_clearance >= 0`. `observed_center` does not certify whole-footprint or future-trajectory visibility. The corner ROI is the original rotated ROI, not the image crop.

| Burger case | Physical-free miss: union → update | Update: observed-center physical-free miss | Corner ROI physical-free miss: union → update |
|---|---:|---:|---:|
| A01 | 239 → 46 | 46 | 55 → 5 |
| A02 | 166 → 7 | 7 | 45 → 7 |
| A03 | 251 → 0 | 0 | 28 → 0 |
| A04 | 165 → 131 | 130 | 92 → 91 |
| A05 | 71 → 18 | 18 | 40 → 13 |
| A06 | 212 → 39 | 39 | 61 → 6 |
| A07 | 142 → 0 | 0 | 40 → 0 |
| A08 | 528 → 531 | 464 | 213 → 213 |
| A09 | 116 → 58 | 58 | 73 → 17 |
| A10 | 140 → 71 | 71 | 59 → 20 |
| A11 | 283 → 278 | 277 | 160 → 159 |
| A12 | 747 → 747 | 369 | 258 → 258 |
| A13 | 1 → 1 | 1 | 0 → 0 |
| A14 | 0 → 0 | 0 | 0 → 0 |
| A15 | 9 → 9 | 0 | 3 → 3 |
| A16 | 1366 → 1366 | 0 | 61 → 61 |

All 16 Burger physical references pass separate discrete convergence checks. **13/16** retain physical-free slice misses, and **11/16** retain misses in observed-center physical-free space. No forward-only QBot physical reference currently passes its separate acceptance checks; these cases are not counted as zero or passed here. The 32-case same-geometry result is separate.

A01 has 2,753 blue interior XY samples: 2,707 already in physical C-space collision and 46 in physical-free space. A09 has 2,514, 2,456 and 58 respectively. Thus the large blue regions are not all leaking corners, but the remaining free-space gaps matter. Same-geometry full-state maximum discrepancies are `6.94e-11` and `3.80e-11`, with zero miss/extra. Further iterations of the same detected-rectangle problem cannot be assumed to remove the physical-reference gaps.

**Located layer of the discrepancy:** complete update solves the represented rectangle problem, which still differs from the physical-scene problem. This audit alone does not isolate geometry coverage, terminal encoding, XY boundary values or numerical discretization, nor make the physical reference analytic ground truth. Next, use these specific A01/A09 gaps in controlled one-factor comparisons rather than treating them as resolved.

Current panels C/D now label physical-free slice miss/extra directly; the full-state header still explicitly refers to the same-geometry reference. Historical occupied/window plots are collapsed below and must not be paired with current counts. The historical renderer used `contourf` on categorical classes, which can introduce thin artificial color bands. This audit counts original array nodes; current plots use `pcolormesh`. That historical rendering issue cannot explain the 46/58 samples above.

[Machine-readable audit and input SHA256](../nav_core/benchmarks/results/experiment_a/a1_detection_free/reference_scope_audit.json). Reproduce from saved fields only, without a PDE solve:

```bash
cd nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a_detection_certificate
```

<!-- REFERENCE_SCOPE_AUDIT_END -->

<!-- DETECTION_FREE_GALLERY_START -->
## A1.1 detection gallery: unknown=free: detection + complete max/min update

**Progress: 32/32 complete, 31 pass solver acceptance, 0 pending.** Practical agreement: 32/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate. A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h. Not passed (no convergence claim): qbot_forward_A11.

These links are newly computed results, not relabeled historical plots. See [Detection follow-up protocol](experiment_a1_1_detection.md#detection-followup) for protocol and acceptance.

The primary pipeline is separate from physical diagnostics. New solver-only cases do not wait for a physical PDE or fabricate its overlay; existing diagnostics retain separate acceptance states.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

Panels: A physical scene; B true/detected C-space geometry; C terminal-capped primitive union; D complete max/min update. Colors remain orange detected boundaries, grey frontiers (observation only; excluded from BRT), purple method zero contours and teal dashed **stationary physical numerical reference**. B–D share world-coordinate Detail view and explicitly state nearest grid heading/speed. These may differ from the actual start; some Burger starts are outside the archived PDE domain and are shown fully only in A.

The physical overlay has different geometry, encoding and boundary values. Solver correctness is checked against the same-detected-geometry reference, so purple/teal mismatches do not all mean unconverged PDE updates. Historical finite-horizon/window plots are preserved below.

**Physical references that fail their separate convergence checks are hidden and marked `Physical overlay WITHHELD`. Method fields and same-geometry solver acceptance are unaffected; see [A1.1 acceptance](#detection-followup) for status.**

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

<!-- HISTORICAL_GALLERY_COLLAPSED -->
<details>
<summary>Historical occupied/window gallery (not the current max/min results)</summary>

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

**This is the historical `unknown=occupied` + old local-window solver result, not the current `unknown=free` + complete max/min update.** D records one queue-empty window, not the new complete-domain convergence certificate. Teal/pale blue is the finite-horizon numerical reference for full physical obstacles (requested T=3.2 s); purple uses single-scan detected rectangles, frontiers and the old local update. Geometry, horizon and solver differ, so uncovered blue regions cannot all be attributed to leaking-corner update failure. Use the detection-follow-up table for its A16 progress; this old image does not stand in for the new result.

**New physical-reference counterexample (2026-12-23): the gap admits a straight passage; the old blue set is not exact ground truth.** The physical gap is **0.760 m**, robot diameter **0.570 m**, and net C-space width **0.190 m**. At an actual stored XY plot sample `(0.304343, -0.390749) m`, with the plotted `theta=128.06 deg` and `v=0.758503 m/s`, the old reference is **−0.0185063**. Yet admissible constant control `a=0, omega=0` produces an exact straight trajectory with continuous-time footprint-clearance lower bound **+0.0784173 m** over the full **3.223820 s** physical horizon, including room walls.

Sampling uses `dt_sample≤0.0005 s`. Because signed obstacle distance is 1-Lipschitz, `min(sampled clearance) − v*max(dt_sample)/2` bounds clearance along the entire straight path; this is not merely a collision-free list of samples. The corresponding continuous value is at least `0.0784173/1.6=+0.0490108`, contradicting the negative numerical reference. Thus the old plot contains a demonstrable **false-unsafe / over-conservative numerical classification**. Failure to cover all old blue pixels cannot be counted automatically as true unsafe misses by our method.

The witness starts at the stated point before the gap, not at the original scenario start; retaining the original start and heading with constant controls collides. It certifies only the archived finite horizon, not infinite-horizon viability. The old bilinear reference query at the gap origin `(0,0)` is approximately **+0.0048676**, so not every point in the gap is negative. The archived reference uses **0.08 m** spatial spacing, 30 heading nodes (12-degree spacing), 11 speed nodes and the old LF/speed-boundary path. The follow-up controlled audit isolates a spatial-resolution effect: 8 cm → 4 cm refinement removes the negative sign at this witness, while speed-boundary correction, theta/speed refinement or a smaller time step alone do not. Direct PDE nodes also have false-unsafe classifications, before query interpolation. See [45: A16 reference audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/45_a1_reference_audit.md) for evidence and plots.

Convergence of max/min to a specified discrete `J_h` and approximation of the continuous physical BRT are different validations. This witness challenges the physical accuracy of the archived reference, not matched-grid/operator convergence, and does not assert that the new stationary reference has the same defect.

[Witness data](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [Reproduction script](../nav_core/benchmarks/a16_straight_witness.py)

![A16 safe straight passage versus archived numerical reference](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.png)

![forward-only QBot A16: physical scene, detected geometry, primitive-union and local-update BRTs](figures/a1_overlay/qbot_forward_A16.png)

[PNG](figures/a1_overlay/qbot_forward_A16.png) · [SVG](figures/a1_overlay/qbot_forward_A16.svg) · [Back to index](#case-index-and-all-32-figures)

</details>
