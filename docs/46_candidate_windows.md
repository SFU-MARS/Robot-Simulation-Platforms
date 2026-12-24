# Candidate corners and local windows: implementation walkthrough

Updated: 2026-12-22

**Runtime follow-up:** initialization now uses `W0=min(U_raw,ell)` before frozen nodes and 4D bounds. The worked arrays and figures below retain their pre-fix values, including §17.2's positive frozen nodes. See [47](47_deployment_correctness.md) for the fix, paired regressions and remaining correctness plan.

**Stopping follow-up:** [48](48_stopping_reactivation.md) supersedes the queue-only completion rule described in these archived examples. Current `converged=True` requires a full unfrozen-grid residual check; missed nodes are reactivated under one total budget. It does not certify window boundaries or value error.

This document freezes the detection output and explains **where local updates start, which states they update, when they stop, where their results are queried, and why reference-negative states can remain uncovered**. It describes the implementation, not a proof that its window/seed heuristics meet the sufficient conditions in [13](13_online_local_update.md). Existing numerical evidence is in [45](45_a1_reference_audit.md). Sections 14–17 add worked examples, figures, a three-sweep Jacobi replay and initialization checks; no runtime defaults or full benchmark are changed.

**Read the examples first:** [14: Burger A09](#walkthrough-burger) → [15: forward-only QBot A04](#walkthrough-qbot) → [16: differences between dynamics](#walkthrough-dynamics) → [17: theoretical and implementation gaps](#theory-gaps). Sections 1–13 remain the implementation reference.

**Palette matches the A1 gallery:** dark-gray physical obstacles `#45515c`; orange detected C-space boundaries / rectangle approximation `#d56b1c` (fill alpha 0.18); red robot `#b7313c`; gray frontier `#6d7781`. Algorithm-only marks use gold candidate crosses, blue-gray seed masks and dark-gray solid/dashed window/inset lines. The correction footprint uses gallery method purple `#8d329e` with a **dashed** line, distinct from its solid BRT zero contour. Both renderers share `a1_plot_style.py` to prevent palette drift.

## 1. Count definition and current priority

The original A1 Burger **13,954 → 16** and forward-only QBot **3,083 → 27** are **counts of sign disagreements on discrete state samples, in the reference-negative / method-nonnegative direction**:

```text
miss = count(mask AND V_method >= 0 AND V_reference < 0)
extra = count(mask AND V_method < 0 AND V_reference >= 0)
```

A sample is a complete state: Burger `(x,y,theta)` or forward-only QBot `(x,y,v,theta)`. Query samples need not coincide with native PDE grid nodes; values may come from interpolation. These are not collision counts, independent scenario counts, XY areas, or the total of both disagreement directions. `miss + extra` includes both directions. The original A1 mask, geometry and three heading slices differ from the gallery; its counts must not be relabeled as gallery measurements.

The priority is **freeze detected rectangles, then isolate local execution, stopping, boundary and discretization effects**. Retain the physical reference as an application-level diagnostic; defer detection-fitting optimization. Same-geometry comparisons already contain residual misses, so detection cannot explain every remaining discrepancy.

## 2. Complete pipeline after detection

```text
accumulated OccupancyGrid
  → detected C-space obstacle boundary
  → inward placed rectangles / primitive instances
  → append unknown-frontier primitives when unknown=occupied
  → face-pair distance test: candidate corners
  → group candidates into WindowSpecs
  → remove frontier pairs/faces from PDE problem
  → robot-distance gate; reuse / submit / publish
  → fresh U = min_i V_i, terminal ell = min_i ell_i
  → geometric seed band, broadcast over heading/speed
  → active-queue stationary PDE sweeps
  → retain usable inset; optional query extension
  → min(primitive margin, available window margins)
```

Entry points: [`SceneFilter.scene`, `corner_windows`, `_solve_window`](../nav_core/nav_core/safety/scene.py). A1/gallery forces a fresh synchronous solve; the frozen A2 manifest uses delayed FIFO. **A1 gaps cannot be attributed to unpublished asynchronous results.**

`V_0` is the offline primitive table; `V_i` is a placed instance. Detection already includes footprint offset. Each window uses the placed rectangles as its terminal geometry without inflating the footprint again.

## 3. Candidate detection

Code: [`face_segments`, `_segment_distance`, `find_corners`, `corner_concave`](../fast-brt/fast_brt/corner.py).

A rectangle is represented by `(center c, half_len h_l, half_wid h_w, beta)`. Its free-facing segment is

```text
t = (cos(beta), sin(beta))
n = (-sin(beta), cos(beta))              # free-facing normal
front = c + h_w*n
segment = [front - h_l*t, front + h_l*t]
```

All pairs `i < j` are tested using the shortest Euclidean distance between their segments:

- For nonparallel intersecting segments, distance is zero and the candidate is their intersection.
- Otherwise, project each endpoint onto the opposite segment, take the closest pair, and use its midpoint as the candidate position.
- Retain `(point,i,j)` when `distance<=gap`, with default `gap=0.3 model length units`.

Endpoint contacts, crossings, nearby parallel faces and convex corners can all qualify. **This test does not evaluate competing controls, full-grid BRT membership or PDE residual. It identifies geometric candidates, not verified leakage.** Nor has this threshold been proved to capture every possible leak.

| Setting | Burger | forward-only QBot |
|---|---:|---:|
| One model length unit | 0.1 m | 1.6 m |
| `gap=0.3` | 0.03 m | 0.48 m |
| Frozen `corner_convex` | `all` | `all` |

Optional `corner_convex=skip` retains only `corner_concave=True`: an endpoint farther than one quarter of its face length from the candidate lies on the other face's free side, with normal projection greater than `1e-3*length`. This is another geometry heuristic. `last` instead deprioritizes convex windows with the priority queue. Neither is active in the frozen A1/A2 settings.

## 4. Grouping candidates into windows

Set base half-width `h0=reach_size+extra` and base usable half-width `r0=h0-edge`. XY windows are **world-axis aligned**, regardless of obstacle rotation.

**Burger uses `cover`.** In candidate order, join the first group satisfying `norm(point-group_center)<=r0/2`; update the center to the mean of its members. Otherwise start a group. Half-width remains `h0`. This greedy procedure depends on order and does not recheck the original distance condition for old members after the center moves.

**QBot uses `cost`.** Start with one group per candidate. For a group's candidate bounding box `[lo,hi]`:

```text
center = (lo+hi)/2
h = max(h0, max(hi-lo)/2 + r0/2 + edge)
cost(h) = (2*ceil(h/dx - 1e-9)+1)^2
```

Repeatedly select the largest positive saving `cost(A)+cost(B)-cost(A∪B)`, subject to `h(A∪B)<=max_half`, default `max_half=2*h0`. Stop when no positive saving remains. This optimizes a proxy for XY node count, **not residual or safety importance**. Heading/speed counts are common factors within each dynamics and are omitted from the cost.

`WindowGrid.around` rounds half-width upward to a multiple of `dx`: `cells=ceil(h/dx-1e-9)`, `n_xy=2*cells+1`. Centers are not snapped to a global lattice; rebuilt windows can have different grid phases.

The PDE uses more than the triggering pair. A rectangle enters `spec.faces` when

```text
max(abs(rect_center-window_center)) <= h + hypot(half_len,half_wid)
```

This loose bounding-circle test can include a rectangle that does not actually intersect the square. **All selected faces contribute to U and ell, but only `spec.pairs` contribute geometric seeds.**

The actual order is **construct/group using all faces, including frontiers, then remove frontier pairs/faces**. Thus `corner_frontier=False` does not prevent frontiers from affecting group centers and sizes. A window with no remaining obstacle–obstacle pair is skipped. This is a verified implementation detail, not an established cause of a particular miss.

## 5. Three distinct radii

| Setting | Burger | forward-only QBot |
|---|---|---|
| XY spacing `dx` | 0.1 model = 1 cm | 0.05 model = 8 cm |
| Window-sizing `reach_size` | `v0.reach=2` model = 0.20 m | Positive-speed-floor braking heuristic: 0.8 model = 1.28 m |
| `extra` | 1.5 model = 0.15 m | 0.8 model = 1.28 m |
| Base half-width `h0` | 0.35 m | 2.56 m; cost grouping can enlarge it |
| Query inset `edge` | 1.2 model = 0.12 m | 0.6 model = 0.96 m |
| Base usable half-width `h0-edge` | 0.23 m | 1.60 m |
| Seed-circle `reach_seed` | `v0.reach` = 0.20 m | **`v0.reach` = 2.56 m**, not 1.28 m |
| Heading nodes | 30, 12° spacing | 30, 12° spacing |
| Speed nodes | None | 11, physical spacing 0.07 m/s |

For forward-only dynamics, `forward_reach` computes the sizing radius in model units:

```text
t_brake = min(T, (v_max-v_min)/a_max)
D = v_max*t_brake - 0.5*a_max*t_brake^2 + v_min*(T-t_brake)
reach_size = ceil(1.5*D/dx - 1e-9)*dx
```

The installed forward-only primitive was inspected in this update: `T=1.6`, `v_min=.125`, `v_max=1`, `a_max=1.25`. Thus `D=.50625`, `1.5D=.759375`, rounded to **0.8 model = 1.28 m**. Base half-width is **2.56 m**, usable half-width **1.60 m**. Section 11 lists the actual archived, grouped windows.

`reach_size` is a numerical-domain heuristic, not a bound on the stationary BRT's influence. Forward-only `_solve_window` explicitly passes the larger `v0.reach` as `reach_seed`. **The seed circle does not constrain later propagation**: activity can reach any unfrozen node in the window.

## 6. Submission, reuse and publication

The robot-distance gate in `SceneFilter.corner_windows` is

```text
max(abs(window_center-robot_xy)) <= v0.reach + window_half
```

This L-infinity gate uses the full window half-width; it is not a time-to-collision check.

Each spec seeks the nearest unused old slot, whose center must be within `(half-edge)/2` in L-infinity distance. Then:

1. Liang–Barsky clipping restricts the relevant free-facing segments to the current square.
2. Sample old and new clipped sets at spacing at most `corner_reuse/2`. Both sample-to-opposite-segment distance maxima must be `<=corner_reuse`.
3. Reuse the old solution if the check passes; otherwise request a fresh solve. Default tolerance is 1.5 map cells, Burger 3 cm / QBot 6 cm. This sampled Hausdorff-like test **does not compare full rectangle terminals, face normals or value errors**.
4. Normally wait for an already-running job; priority/deadline waiting jobs may receive the latest geometry. Until publication, use an old window if available, otherwise primitive union alone.

`sync` blocks and publishes immediately. `delayed` computes the solution, then defers its availability in simulation time by measured/model service time. `thread` uses one background worker. Frozen A2 uses FIFO construction/submission order, not distance ordering. Optional `priority` orders by nearest candidate; `deadline` combines reach distance, maximum speed, service estimate and CBF risk. These scheduling choices do not explain A1's static residual gaps.

## 7. Initialization and seeds

Code: [`solve_window`](../fast-brt/fast_brt/corner.py). For `spec.faces`:

```text
U(z) = min_i V_i(z)                  # fresh primitive-table queries, float32
ell_i(x,y) = max(abs(x_local)-h_l, sqrt(alpha)*(abs(y_local)-h_w))
ell(z) = min_i ell_i(x,y)             # broadcast to theta / v
```

`U` uses the raw primitive query path, not the final `Scene.primitive_extension` margin surrogate. An interpolated/exported-table `U` is not automatically the minimum of exact discrete single-obstacle fixed points assumed in an idealized argument.

For each pair `(p,i,j)`:

```text
near = hypot(X-p.x, Y-p.y) <= reach_seed
front = ((XY-c_i)·n_i >= h_w_i) OR ((XY-c_j)·n_j >= h_w_j)
switch_band = abs(ell_i-ell_j) < 1.5*sqrt(alpha)*dx
seed_xy |= near AND front AND switch_band
```

The switching test compares **terminal fields `ell_i,ell_j`, not `V_i,V_j`**. It does not require i/j to be the two smallest fields among all faces. Another face can dominate ell; this is a seed heuristic, not an exact active interface. The band threshold is a raw terminal-value difference, not a constant spatial width directly expressed in metres.

Broadcast `seed_xy` to **all headings and speeds**, dilate once along every state axis by ±1 neighbors (periodic theta), and exclude `ell<=0` and frozen XY boundaries. Seeds do not use only the current robot heading/speed.

`active_set` warm start retains fresh U and all cold seeds. It maps previous `U_old-V_old>tol` activity onto the new grid to prioritize overlapping seeds. It **neither inherits old low values nor adds seed coverage**. The first Jacobi batch reads the same field for all seeds; priority does not publish an earlier partial safe solution. Legacy `warm_start=value` instead takes `U=min(U,old_values)` and is not the frozen setting.

## 8. One PDE step

For each queued state, compute first-order left/right derivatives `D^-V,D^+V` from the same old field, average them into p, choose the avoidance Hamiltonian `H(z,p)=max_u p·f(z,u)`, add LF dissipation, and take an Euler step:

```text
S_h(V) = V + dt * [H(z,p) + 0.5*sum_d(alpha_d*(D_d^+V-D_d^-V))]
F(V) = min(V, ell, S_h(V))
```

The sign follows the code's positive look-back/pseudo-time convention. Burger controls turn rate; QBot controls acceleration and turn rate, with outward acceleration suppressed at speed limits. Theta is periodic; speed is not, and ghost derivatives use the implementation's extrapolation.

Global CFL step:

```text
3D: dt = 0.8 / (v/dx + v/dy + w_max/dtheta)
4D: dt = 0.8 / (|v|_max/dx + |v|_max/dy + a_max/dv + w_max/dtheta)
```

This is model pseudo-time, not wall-clock computation time. Nodes receive different numbers of updates, so `sweeps*dt` is not a uniform finite horizon across the field.

In 4D, global `dV/dv` derivative bounds are computed once from the initializer for the speed-dissipation control bounds: fresh U in the archived examples, terminal-capped W0 in the current code. Reference bounds handling must be aligned separately; sharing a kernel alone does not imply identical operators. In the three archived QBot cases, initial/final bounds straddle zero; a changed control-sign regime has not been shown to cause these gaps.

Numba accelerates the same active-queue algorithm. Frozen `corner_local_cfl=False`; experimental Local CFL and packed backend are not used. Compilation does not supply missing seed coverage or boundary conditions.

## 9. Frozen nodes, propagation and stopping

Two sets remain at their initial values (U in the archived examples, terminal-capped W0 in current code):

- Rectangle interior/boundary nodes with `ell<=0`; they are not repeatedly reset to ell.
- The outermost two XY grid layers on all four sides. This XY rule does not freeze heading or speed endpoints.

**Two frozen layers are not the query inset `edge`.** A Burger grid spans center±35 cm, with its outermost two layers frozen; the primary query domain is center±23 cm. The buffer between them contains PDE computation. Padding can reduce some boundary influence but does not prove frozen-U boundary values remain correct.

Each sweep performs

```text
new = F(V)[queue]                         # Jacobi: read old field first
changed = abs(new - V[queue]) > 1e-4
V[queue] = new                            # even sub-tolerance decreases are written
queue = dilate(queue[changed]) AND NOT frozen
```

Propagation can leave the seed circle but needs a chain of changes exceeding tol. Residual outside seed/neighbor coverage does not enter the queue by itself. Accumulated sub-tolerance changes can also affect nodes that should later be checked again.

Stop when the queue empties or the sweep cap is reached: Burger 2,000; forward-only QBot 8,000. **`stats.converged=True` means queue empty.** Raising the cap to 100,000 makes no difference once the queue is empty.

A separate full-window residual is

```text
r(z) = V(z) - min(V(z), ell(z), S_h(V)(z)) >= 0
```

Evaluate it over unfrozen nodes. Both `tol=1e-4` and the residual table use raw solver value units, not metres or residual/dt. The default completion path **does not scan for `max(r)<=tol`**. Even independently satisfying a residual tolerance is not a value-error bound or a certificate of zero-contour sign agreement. The conditional theory also needs appropriate initialization/order, matching operators, compatible boundaries, seed coverage and sufficient reactivation.

## 10. Query support and extension

`w.values` interpolates only inside `max(abs(xy-center))<=half-edge`, returning `+inf` outside. The frozen gallery enables `window_extension`: project XY onto the closed inset, keep heading/speed, and let d be Euclidean distance to that anchor:

```text
if d < edge:
    h_window = V_window(anchor)/max(1,sqrt(alpha)) + d*edge/(edge-d)
else:
    h_window = +inf
h_final = min(h_primitive, h_window_1, h_window_2, ...)
```

Inside, d=0. Outside, the penalty increases continuously and diverges as `d→edge`. It removes a hard query cutoff but **does not solve PDE outside the inset or prove complete BRT coverage**.

Multiple windows solve independently from fresh U without exchanging updated values or residuals; their fields are combined by a minimum afterward. That minimum does not itself solve a joint PDE over all faces. Each of the four audited cases has one final window, so this general limitation is not established as their cause.

For fixed geometry/state/query conventions, `h_M5<=h_M4`, so the M5 negative set contains the corresponding M4 negative set. That does **not** imply containment of the reference BRT, or fewer collisions after the controller changes the closed-loop trajectory.

## 11. Actual windows and stopping evidence

The following is archived evidence from [a1_audit.json](../nav_core/benchmarks/results/experiment_a/a1_audit.json), not a new experiment. Each case has one final window. Centers/half-widths are metres. Initial seeds are full-state region counts, not XY areas; the statistic is recorded before the final frozen-XY exclusion.

| Case | World XY center | Half / usable half | Grid | Obstacle faces / candidate pairs | Initial seeds | Sweeps | Unfrozen max residual / nodes above tol |
|---|---|---|---|---:|---:|---:|---|
| Burger A09 | (0.08867, 0.14784) | 0.35 / 0.23 | 71×71×30 | 2 / 1 | 5,430 | 228 | 0.006567 / 1,126 |
| forward-only QBot A04 | (−0.71449, 1.22750) | 3.52 / 2.56 | 89×89×11×30 | 6 / 4 | 412,500 | 1,448 | 0.014623 / 44,671 |
| forward-only QBot A05 | (−1.58152, 0.00000) | 3.52 / 2.56 | 89×89×11×30 | 4 / 2 | 232,980 | 3,169 | 0.018711 / 42,127 |
| forward-only QBot A06 | (−1.21945, −1.29700) | 3.36 / 2.40 | 85×85×11×30 | 5 / 3 | 301,620 | 4,411 | 0.012420 / 41,044 |

All four report `converged=True`; none hit the cap. Nevertheless, residual exceeds `1e-4`. The difference between the stopping flag and a full-window residual criterion is verified.

Candidate locations in metres and obstacle face indices:

| Case | `(x,y; i,j)` |
|---|---|
| Burger A09 | `(0.08867,0.14784; 0,1)` |
| forward-only QBot A04 | `(−1.13285,0.70271; 0,1)`; `(−0.29213,0.43521; 1,2)`; `(−0.22407,1.02049; 2,3)`; `(0.06342,1.49963; 3,4)` |
| forward-only QBot A05 | `(−0.45918,−0.00026; 0,1)`; `(−1.29507,0.88206; 1,2)` |
| forward-only QBot A06 | `(−2.68608,−2.70441; 0,4)`; `(−0.33006,−0.38723; 1,2)`; `(−1.15500,−0.49034; 2,3)` |

These are interactions of detected faces, not the scenario's single ideal L vertex. The JSON retains full precision. The gallery's black `Detail view` box is a display boundary, not one of these PDE windows.

## 12. Supported findings and remaining uncertainty

This section uses the [45 §4](45_a1_reference_audit.md) approach-side diagnostic mask, **not the original A1 headline counts**.

| Case | Frozen detected rectangles, M5 miss against coarse reference | Same rectangles, M5 miss after halving reference XY spacing only |
|---|---:|---:|
| Burger A09 | 37 | 74 |
| forward-only QBot A04 | 0 | 148 |
| forward-only QBot A05 | 17 | 132 |
| forward-only QBot A06 | 8 | 151 |

Geometry is fixed and sign disagreements remain. The fine reference is not certified ground truth either. **Zero misses against one coarse reference do not establish complete local-update correctness.**

- **Stopping/reactivation is incomplete but does not explain all displayed gaps.** Repeated full-window rescans/reactivation reached residual tolerance after 22 / 31 passes for Burger A09 / QBot A04. QBot A05/A06 still failed it after 200 passes. Physical-reference misses changed only 196→196, 378→375, 320→320, 102→102.
- **Window/query support matters, but enlargement is insufficient.** Increasing half-width by one model unit did not change the four physical-reference miss counts. Burger A09's same-rectangle miss decreased 37→19; originally 34 of those 37 misses lay outside the usable inset. All three QBot physical-reference miss sets lay inside usable insets.
- **Local numerical resolution has an observed effect.** QBot A04 local XY refinement 8→4 cm, with dt-scaled tol and preserved physical frozen-halo width, reduced misses against the same fine rectangle reference from 148 to 23. This is a coupled numerical refinement, not a pure single-variable dx experiment, and the remaining count is nonzero.
- **Expanding the negative set without limit is not a solution.** Burger A15 has an admissible safe-trajectory witness, yet the coarse local grid closes the passage. Heading/XY refinement restores it. Track `extra` alongside `miss` and retain the A15 safe-passage check.

## 13. Local-update acceptance sequence

1. **Freeze inputs:** rectangles, pairs, grids, fresh U, ell, frozen/seed masks, model and grid metadata. No detection/controller changes or asynchronous delay.
2. **Isolate execution error:** on identical window/U/ell/operator/frozen boundaries, compare the active queue with full-unfrozen-domain updates or residual-rescan completion. Record queue-empty, residual-passed and cap-hit separately; do not reinterpret the existing `converged` flag as global convergence.
3. **Check spatial truncation:** enlarge the domain while aligning overlapping grids, spacing, terminal, seeds and operator; compare a fixed interior query set. Mark query-only extension separately. The previous half-width experiment does not eliminate every boundary error.
4. **Check discretization:** refine XY/theta/speed separately and record the tol–dt scaling. Report same-geometry `miss/extra`, value magnitudes and zero-contour distances, retaining the physical reference as an application-level comparison.

This is an acceptance plan, not a completed fix or proof. Existing evidence supports prioritizing **local solver, stopping, query support and numerical resolution**. It does not require optimizing obstacle fitting first or adding an arbitrary epsilon to hide discrepancies.

<a id="walkthrough-burger"></a>

## 14. Worked example: Burger A09

### 14.1 Separate faces, candidates and windows

Three concrete meanings: **a candidate marks an XY location where multi-face interaction is suspected; a window allocates a finite numerical domain to those interactions; seeds are the state nodes actually sent to the first PDE kernel call.** None is the unsafe set itself. Local update addresses the possibility that F0 and F1 each admit an avoidance control in isolation, but those controls cannot satisfy both constraints together. The joint PDE puts both into one future control problem.

![Burger A09: detected faces, candidate and actual PDE window](figures/a1_windows/burger_A09_windows.png)

The left panel shows the initial scan: dark gray physical obstacles, orange **Detected C-space obstacle boundary**, translucent inward placed rectangles, and a red footprint circle, position dot and heading arrow. F0/F1 are obstacle-face indices; gold C0 is their candidate. On the right, the black square is the PDE window, the dashed dark-gray square its usable inset, and the gray frame schematically marks the two frozen outer layers. These are not the gallery's display-only `Detail view` box.

The actual world-coordinate face endpoints, rounded here, are:

| Face | Endpoint a (m) | Endpoint b (m) |
|---|---|---|
| F0 | (−0.13824, 0.54763) | (0.08867, 0.14784) |
| F1 | (0.08867, 0.14784) | (0.55485, 0.11373) |

They touch at `(0.08867,0.14784)`. Their segment distance is approximately zero, below `gap=0.03 m`, giving

```text
C0 = (point=(0.08867, 0.14784) m, face_i=0, face_j=1)
```

No PDE has been solved yet, and leakage has not been established. The scene also contains 16 frontier faces. All faces initially generate 16 candidate pairs; after grouping/frontier filtering and the remaining gates, this snapshot retains only the obstacle pair above for its local solve.

### 14.2 Build a concrete grid around C0

There is one retained obstacle pair, so `cover` needs no merger of multiple obstacle candidates. The final center is C0 and half-width is 0.35 m:

```text
PDE x ∈ [−0.26133, 0.43867] m
PDE y ∈ [−0.20216, 0.49784] m
dx = dy = 0.01 m
n_xy = 2*(0.35/0.01)+1 = 71
n_theta = 30
full state grid = 71*71*30 = 151,230 nodes
```

Subtracting `edge=0.12 m` gives a usable half-width of 0.23 m. **Computation propagates through unfrozen nodes inside the black square; direct queries primarily use the dashed square.** The buffer is intended to reduce fixed-boundary influence, not to exclude that region from PDE computation.

### 14.3 Seeds do not activate the whole window

![Burger A09: near, front, switching band and final initial seeds](figures/a1_windows/burger_A09_seeds.png)

Read the four panels in order. Their colored masks select computational locations; **they are not BRTs**.

1. **Top-left, near:** XY nodes within 0.20 m of C0. This is `reach_seed=v0.reach`, not the 0.35 m window half-width.
2. **Top-right, front:** the **OR** of two free-facing half-planes. A point need only lie in front of either face, not inside the small wedge between them. The test uses the infinite supporting lines without requiring the tangential projection to fall on the finite segment.
3. **Bottom-left, switching:** blue-gray means `abs(ell_0-ell_1)<band`. Cheap XY terminal geometry estimates where faces may compete without first scanning the full heading/speed field; this is a computational heuristic. These are complete rectangle terminal values, not distances to two infinite lines; the mask can have several branches. The gold outline additionally satisfies near, front and `ell>0`.
4. **Bottom-right, initial active set:** broadcast the intersection over headings, dilate by one stencil layer, then exclude `ell<=0` and frozen XY layers. The blue-gray mask contains **181 XY nodes**, each with 30 headings: **5,430 state nodes**.

Before dilation/final exclusions, the three-condition intersection has 112 XY nodes. Dilation and obstacle exclusion both change the count; it is not simply one added ring.

The purple dashed outline projects **final changes `U−V>tol` at any heading** onto XY. It is neither a BRT boundary nor the set of every visited node. It extends beyond the initial blue-gray seeds and close to the frozen boundary: seeds are only a starting set, and padding alone does not establish boundary independence.

### 14.4 Evaluate one actual seed node

Choose the grid node one cell directly above C0:

```text
p = (0.08866902, 0.15784353) m
distance(p,C0) = 0.01 m < 0.20 m        → near=True
In front of at least one face          → front=True
ell_0(p) = 0.22074710
ell_1(p) = 0.44602120
abs(ell_0-ell_1) = 0.22527410
band = 1.5*sqrt(20)*0.1 = 0.67082039   → switching=True
ell(p) = min(ell_0,ell_1) > 0          → not frozen as rectangle interior
```

Ell and band use **raw model value units**; 0.6708 is not 67 cm. This XY node initially enters the queue at all 30 headings. The PDE Hamiltonian and value change depend on heading, so later queues can retain only some of those heading states.

### 14.5 What happens after activation?

The first three actual Jacobi sweeps were replayed from archived fresh U with the same operator:

| Sweep | Current queue | Changes above tol | Next queue |
|---|---:|---:|---:|
| 1 | 5,430 | 2,088 | 4,253 |
| 2 | 4,253 | 3,147 | 5,697 |
| 3 | 5,697 | 4,168 | 7,134 |

Sweep 1 reads neighbors and computes `min(V,ell,S_h(V))`. Its 2,088 significant changes reactivate themselves and direct x/y/theta neighbors. Deduplication and frozen-node exclusion produce 4,253 entries. Activity expands in subsequent sweeps; queue size need not decrease monotonically.

The archived full solve stopped with an empty queue after 228 sweeps. Ultimately 65,172 state nodes decreased by more than tol relative to U; this is a final-change count, not unique visited nodes. Full-window residual remains, as listed in section 11. **Finding the relevant corner and propagating changes does not establish that every necessary state update was completed.**

<a id="walkthrough-qbot"></a>

## 15. Worked example: forward-only QBot A04

### 15.1 A scan is not represented by just two faces of one L

![Forward-only QBot A04: six faces, four retained pairs and the actual window](figures/a1_windows/qbot_forward_A04_windows.png)

F0–F4 are detected segments near the L-shaped obstacle. F5 is the upper room wall's detected C-space face and also contributes to the window terminal; it is not a frontier. The red circle and arrow show the initial footprint and heading. Gray dotted lines in the right panel are frontier segments excluded from the PDE terminal.

The scene contains **6 obstacle faces and 17 frontier faces**, initially producing 46 geometric pairs. This window retains four obstacle–obstacle pairs:

| Candidate | Faces | World position (m) |
|---|---|---|
| C0 | F0 / F1 | (−1.13285, 0.70271) |
| C1 | F1 / F2 | (−0.29213, 0.43521) |
| C2 | F2 / F3 | (−0.22407, 1.02049) |
| C3 | F3 / F4 | (0.06342, 1.49963) |

All four touch, with distance approximately zero. Although the QBot gap is 48 cm, **this case does not depend on that large threshold to admit these pairs**. Multiple candidates near one physical corner reflect segmentation and pairing, not proof of four distinct leakage regions.

### 15.2 Why is the actual half-width 3.52 m instead of the 2.56 m base?

The actual cost grouping yields

```text
center = (−0.71449, 1.22750) m
half = 3.52 m
usable half = 3.52 − 0.96 = 2.56 m
grid = 89*89*11*30 = 2,613,930 state nodes
```

The verified implementation order is **group candidates including frontiers, then remove frontier pairs/faces**. Excluding frontier PDE computation therefore does not exclude its influence on window size.

A grouping-only reconstruction, without another PDE solve, removes frontier faces first and groups the same six obstacle faces. It still yields one window containing all four pairs, centered at `(−0.53471,0.96742) m`, but with half-width **2.56 m** and **65×65×11×30=1,394,250 nodes**. The current XY node count is about 1.875 times that counterpart.

This establishes that frontier-processing order enlarges this numerical domain. **It establishes neither equal value accuracy for the smaller window nor an equivalent runtime speedup.** This is a grouping/computation issue, not evidence that the four retained candidates were missed.

### 15.3 C1 uses exactly the same seed formula as Burger

![Forward-only QBot A04: C1 seed conditions and the union over all pairs](figures/a1_windows/qbot_forward_A04_seeds.png)

The first three panels illustrate C1=`F1/F2`; the fourth combines **all four pairs**, then applies dilation/exclusion. The dotted gold circle has `reach_seed=2.56 m`, the full primitive-horizon travel, not the 1.28 m braking sizing reach.

Raw XY seed counts per pair are **204, 212, 421 and 212**. Overlap means their union has **886**, not their sum. Dilation and obstacle/frozen exclusion yield **1,250** initially active XY nodes.

Each point expands to `11 speeds × 30 headings`:

```text
initial queue = 1,250 * 11 * 30 = 412,500 state nodes
```

One actual grid node satisfies

```text
p = (−0.23449105, 0.42750000) m
distance(p,C1) = 0.05815074 m < 2.56 m
front = True
ell_1(p) = 0.03578870
ell_2(p) = 0.00062618
difference = 0.03516253
band = 1.5*sqrt(20)*0.05 = 0.33541020
```

All three tests pass, and the point remains eligible after excluding all rectangle interiors. These are raw model values. A numerically smaller band than Burger does not imply a narrower physical band because length normalization differs.

### 15.4 Why does the speed dimension matter?

The PDE includes `a*∂V/∂v`: each `(x,y,v,theta)` depends on adjacent speeds as well as adjacent position/heading nodes. Acceleration changes subsequent XY motion; solving a single 3D slice at the initial speed is insufficient.

| Sweep | Current queue | Changes above tol | Next queue |
|---|---:|---:|---:|
| 1 | 412,500 | 128,265 | 285,091 |
| 2 | 285,091 | 152,928 | 293,898 |
| 3 | 293,898 | 182,123 | 327,840 |

After one sweep, heading/speed combinations change by different amounts, so the queue is no longer a product of one XY mask with all slices. The archived solve empties its queue after 1,448 sweeps, with 900,832 final state changes above tol, but retains the residual in section 11.

**Both dynamics use the same candidate/seed/active-queue framework.** Dynamics, normalization, sizing heuristic, grouping, grid and stencil differ; the local-update theorem is not replaced for QBot.

<a id="walkthrough-dynamics"></a>

## 16. Why the three dynamics have different settings

| Property | Burger | normal-QBot | forward-only QBot |
|---|---|---|---|
| Physical dynamics | `xdot=v cos(theta), ydot=v sin(theta), thetadot=w` | Add `vdot=a`, constrained at speed limits | Same as normal-QBot, different lower speed bound |
| Speed | Constant 0.1 m/s | −0.2 to 0.8 m/s | 0.1 to 0.8 m/s |
| Controls | w, max 1 rad/s | a/w, max 0.5 m/s² / 0.5 rad/s | Same as normal-QBot |
| Can reach v=0? | No | Yes | No |
| Length / time units | 0.1 m / 1 s | 1.6 m / 2 s | 1.6 m / 2 s |
| Grouping | cover | cost | cost |
| Base sizing reach | 0.20 m, primitive-horizon travel | 0.96 m, 1.5×stopping distance | 1.28 m, positive-floor braking heuristic |
| Base half / usable half | 0.35 / 0.23 m | 2.24 / 1.28 m | 2.56 / 1.60 m |
| Seed radius | 0.20 m | 0.96 m | 2.56 m, full-horizon travel |

**Burger:** cannot stop, only turn. Minimum turning radius is `v/w_max=0.1 m`. Current sizing/seeds use 0.2 m travel over the 2 s primitive horizon, not a proved joint stationary influence bound.

**normal-QBot:** can brake from 0.8 m/s to zero. Straight stopping distance is `v²/(2a)=0.64 m`; the empirical factor 1.5 gives 0.96 m. Historical sizing/seeds exploit stopping ability, but remain heuristics for complex geometry.

**forward-only QBot:** maximum braking reaches 0.1 m/s after 1.4 s and 0.63 m. The remaining 1.8 s of the 3.2 s primitive horizon adds 0.18 m, totaling **0.81 m**. Multiplying by 1.5 gives 1.215 m, rounded upward to the 8 cm grid: **1.28 m**. Because the robot cannot remain stopped, this is not a stationary reach bound. Current seeds separately extend to `v_max*T=2.56 m`.

Distinguish physical requirements from computational choices:

- The speed axis, stopping/reversing ability, `a*∂vV` and speed-boundary handling are substantive dynamics differences.
- Cover/cost grouping, 30 headings, 8 cm spacing, the 1.5 factor and extra/edge are engineering choices. Four dimensions do not mathematically require cost grouping or an 8 cm grid.
- Larger QBot normalization turns the same `gap=0.3` into 48 cm; this does not prove interaction completeness.
- These two examples have `2,613,930/151,230≈17.28` times as many full-grid nodes, due to both XY sizes and 11 speed nodes. An extra dimension does not imply a universal 17-fold runtime increase.

<a id="theory-gaps"></a>

## 17. Potential theoretical problems and verified evidence

### 17.1 State the ideal theorem precisely: initialization ordering matters

Let `F(W)=min(ell,S_h(W))` describe one common discrete problem, and J be the stationary limit of full iteration from ell. The implemented descending update is `G(W)=min(W,F(W))`.

On a finite grid, suppose F is continuous and order preserving, full terminal-start iteration is bounded below, and **`J<=U<=ell`**. Then complete G iteration from U converges to J, because

```text
J <= W^k <= F^k(ell)
```

and the right side converges to J. This is the current Overleaf conditional proposition. **Fully stationary single-face fields are not necessary.**

A sufficient construction uses each `V_i` obtained by finitely many steps from `ell_i` under the **same grid/operator/compatible boundaries**, then takes their minimum. This preserves `J<=U<=ell`. Conversely, satisfying an arbitrary single-face fixed-point equation does not alone identify the terminal-start solution or imply `J<=U`. The older shorthand in [13 §13.4](13_online_local_update.md) has been aligned with this statement.

Online U comes from rotation, placement and exported-table interpolation; windows also impose changed boundaries and incomplete active queues. The proposition supplies conditions to verify, not certification of the current online output.

### 17.2 Newly verified: U can exceed ell, and wrong signs can be frozen

The archived fresh U and terminal ell on these two native state grids give:

| Check over state nodes | Burger A09 | forward-only QBot A04 |
|---|---:|---:|
| `count(U-ell>1e-4)` | 1,911 | 82,533 |
| `max(U-ell)`, raw value | 0.05010 | 0.02728 |
| `ell<=0 AND U>0`, subsequently frozen | **31** | **483** |
| Those nodes retaining positive final scene margin | **31** | **471** |
| Maximum positive final margin there | 0.263 mm | 2.208 mm |

All suspect nodes are inside the usable inset. Their archived final window values equal initial U **pointwise**. They are not unpublished, outside query support or stopped by a cap: `frozen=ell<=0` prevents any update. Final scene queries include both extensions and other scene contributions.

These are **native PDE state nodes on modeled rectangles**, not physical collisions or the gallery miss mask. Margins are small and do not explain every visible BRT gap. They do disprove the implementation assumption that rectangle-interior values are already negative and can safely be left untouched.

**Implemented follow-up:** initialization now applies `W0=min(U_raw,ell)` before freezing. This restores the upper ordering and preserves the lower bound if both `J<=U_raw` and `J<=ell` already hold. It **does not establish that the interpolated U_raw originally satisfies `J<=U_raw`**, or complete correctness. The table above remains the pre-fix archive; [47](47_deployment_correctness.md) records zero positive frozen nodes after the fix and the remaining reference misses.

### 17.3 Candidate and seed completeness remain unproved

Two potential omissions are distinct:

- **Candidate omission:** face segments farther apart than gap can still impose conflicting dynamic avoidance requirements. A geometric gap test does not evaluate that state-space interaction.
- **Seed omission:** even with a candidate, `ell_i≈ell_j` is a terminal switching band. Necessary changes can occur where `V_i≈V_j` for certain headings/speeds, or more generally where a Bellman/HJ residual is nonzero. These regions need not coincide.

These are **unexcluded theoretical possibilities**, not an attribution of all A09/A04 misses to absent seeds. Both examples retain the relevant candidates and propagate activity. Earlier residual reactivation barely changed physical-reference misses, so larger seeds are not an established universal solution.

### 17.4 Positive thresholds break equivalence with complete iteration

Exact stencil execution must revisit nodes affected by dependency changes. The current queue propagates only events with `abs(delta)>tol`; multiple sub-tolerance changes can accumulate, and an omitted residual component may be disconnected from current activity.

Burger A09 retains 1,126 unfrozen nodes above residual tolerance after its queue empties at sweep 228. Thus **the present stopping criterion cannot replace a full-window residual criterion**. More sweep budget or Numba cannot change that logic.

Downward residual checks `V-G(V)`, whereas the equation residual is `F(V)-V`. If `F(V)>V`, G clips it back to V: downward residual is zero without satisfying the F fixed-point equation.

A scalar logical example is `ell=2`, `F(w)=min(2,0.5*w+0.5)`, whose terminal-start limit is `J=1`. If initialization error gives `U=-0.2`, then `G(U)=min(-0.2,0.4)=-0.2` forever. This toy operator is not an empirical Burger PDE. It illustrates that **descending-only updates cannot correct an underestimated initialization or establish reference equivalence by themselves**.

### 17.5 Windows, frozen interiors and query extension change the problem

- Frozen outer XY layers impose boundary data. If the joint update would change them, the local and full solves use different boundary-value problems.
- Seed radius does not bound propagation time. A finite primitive-horizon travel distance cannot alone justify padding for stationary iteration.
- Even correctly negative frozen interiors can have different U and ell magnitudes, affecting neighboring numerical diffusion. Sign consistency is only the first check; value/boundary compatibility remains.
- Window extension is a continuous query surrogate, not a PDE extension theorem. Combining independent windows by a minimum does not automatically restore cross-window interactions.

These require operator/domain alignment, not abandonment of spatial windows. Compare aligned enlarged grids on fixed interior query states, rather than only checking whether a window contains the robot.

### 17.6 Numerical monotonicity and continuous BRT accuracy are different claims

The proposition requires an order-preserving F. CFL helps with interior-stencil stability but does not establish comparison for every speed/XY ghost rule, frozen 4D derivative bound, interpolation and composed query. Audit the actual discrete map, not only the continuous PDE expression.

Even an exact local execution yielding discrete J retains XY/theta/v resolution and interpolation error. A04's 8→4 cm comparison and A15's falsely closed passage show practical sensitivity. A small residual is not a uniform value-error bound; without such a bound, an arbitrary epsilon is not a safety certificate.

A2 further includes changing maps/geometry, asynchronous publication and sampled HJ-CBF feasibility. Those do not explain fresh synchronous A1 gaps and should be treated separately after local-field validation.

### 17.7 Priority order

1. **P0: terminal/initialization/frozen consistency.** Turn the 31 / 483 suspect nodes into regressions for `U<=ell` and nonpositive obstacle values before freezing. Address the verified inconsistency first.
2. **P0: separate stopping meanings.** On identical geometry/grid/boundaries, compare full updates and active queues; record queue-empty, downward residual, equation residual and cap-hit. Begin with offline acceptance, not additional work every online control cycle.
3. **P1: seed completeness and boundary/domain.** Change seed policy, frozen boundaries and window size separately. Filtering frontiers before grouping is a separate computation-optimization candidate and should not be mixed into correctness comparisons.
4. **P2: resolution and query.** Refine XY/theta/v separately and compare extension/native-grid classifications. Preserve the A15 feasible-passage check instead of reducing miss by allowing unbounded extra negatives.

No single cause is established for every A1 discrepancy. Beyond the known stopping issue, **fresh U and frozen obstacle-terminal sign inconsistency is now directly verified**, providing a concrete regression target instead of arbitrary epsilon/padding tuning.

### 17.8 Reproducing the figures and numbers

Script: [a1_window_walkthrough.py](../nav_core/benchmarks/a1_window_walkthrough.py). Data: [a1_window_walkthrough.json](../nav_core/benchmarks/results/experiment_a/a1_window_walkthrough.json). Existing local `outputs/experiment_a1_audit/` archives are required; the original A1 fields are not recomputed or overwritten.

```bash
cd nav_core
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
XDG_CACHE_HOME=/private/tmp/rsp-font-cache \
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_window_walkthrough
```

The script reconstructs detection/windows, checks archived grids/pairs/terminal arrays/initial-region counts, replays three Jacobi sweeps, audits frozen values and final queries, and renders four PNG/SVG figures. Final PDE fields remain archived data. The grouping-only comparison also performs no new PDE solve.
