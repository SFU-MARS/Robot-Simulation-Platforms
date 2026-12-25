# 02 Online detection: LiDAR scans to boundaries and ell

Updated: 2026-12-25.

**Detection accumulates obstacle evidence and fits boundaries for primitive reuse.** This chapter describes the method in execution order; experiment-specific settings and outcomes belong in experiment chapters.

![Method flow](figures/detection_flow.png)

<details>
<summary>Diagram source (Mermaid)</summary>

```mermaid
flowchart TD
  A["1. LiDAR scan + matching sensor pose"] --> B["2. Accumulate hits / passes into occupancy"]
  B --> C["3. Components + FREE/non-FREE contours"]
  C --> D["4. Fit lines, shift outward, join endpoints"]
  D --> E["Detected C-space boundaries: a, b, normal"]
  E --> F["5a. Inward placement + cached V0 queries → union U"]
  B --> G["5b. Occupied cells + robot footprint → ell"]
  F --> H["Local-update solver: U initializes; ell defines the obstacle region"]
  G --> H
  B --> I["6. Next scan: check map / geometry revisions"]
  I --> C
```

Redraw the PNG without a Mermaid plugin or PDE solve:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python nav_core/scripts/plot_primitive_geometry.py
```

</details>

Branches 5a/5b describe the current complete-update interface. Navigation `SceneFilter` still has its rectangle/window path: this diagram does **not** mean occupied-cell `ell` and certified max/min are already integrated into production navigation. See [execution status](03_local_update.md#local-execution).

<a id="scan-pose"></a>
## 1. Pair each scan with its sensor pose

Ray angles are relative to LiDAR and ranges are in metres. World integration needs the **sensor pose**, including the profile's mounting offset through `sensor_pose()`, rather than the robot center alone. Simulation uses the current state; ROS uses pose history at the scan timestamp. This is known-pose mapping, not a SLAM pose estimator; input pose errors propagate into the map.

Timestamp alignment and pose interpolation are in [conversions.py](../ros2/fastbrt_nav/fastbrt_nav/conversions.py); the scan callback is in [nav_node.py](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py).

| Reading | Integration |
|---|---|
| `range_min <= range < range_max` | Free evidence along the ray and a hit at its endpoint |
| `+inf` or `range >= range_max` | No return within range; free evidence without an artificial endpoint obstacle |
| `NaN`, `-inf`, below `range_min` | Skip the reading; do not mark the whole ray free |

<a id="mapping"></a>
## 2. Scans to occupancy

### 2.1 Grid and ray integration

Cells use `(row_y,column_x)` and centers `origin + (column+0.5,row+0.5)*resolution`. The implementation samples rays at half-cell spacing, stopping free samples about half a cell before the endpoint; hits are inserted separately. This rasterization is not an exact continuous ray/cell-intersection calculation.

A cell receives at most one hit or pass per scan, and **hits take precedence**. Multiple grazing rays in the same scan cannot immediately overwrite a newly observed surface hit.

### 2.2 Default counts model

Each cell accumulates `hits` and `passes`. With $N=\mathrm{hits}+\mathrm{passes}$ and default `tau=0.2`,

$$
\mathrm{state}=\begin{cases}
\mathrm{UNKNOWN},&N=0,\\
\mathrm{OCCUPIED},&N>0\ \text{and}\ \mathrm{hits}/N\geq\tau,\\
\mathrm{FREE},&\text{otherwise when observed}.
\end{cases}
$$

For example, one hit and three passes give 0.25 (occupied); one hit and five passes give about 0.167 (free). **A static physical obstacle does not imply monotonically growing occupied classifications.**

Default `graze=0.3` protects cells with obstacle evidence: a passing ray must pass near the cell center to count against that evidence; clipping its corner is insufficient. A clipped log-odds model also exists, but its parameters and interpretation differ from counts.

### 2.3 UNKNOWN versus unknown=free

UNKNOWN remains a map label. `unknown=free` means downstream geometry/planning does not automatically construct obstacles at unknown frontiers; it neither erases unknown evidence nor certifies unseen space. Explicit `unknown=occupied` can include frontiers, which may be sensing or occlusion boundaries rather than walls.

MPPI and HJ receive the accumulated observations, not a complete initial obstacle map. Simulator physical geometry supplies raycasting and evaluation. Implementation: [occupancy.py](../nav_core/nav_core/mapping/occupancy.py).

<a id="contours"></a>
## 3. Assign contours to obstacle components

### 3.1 Components

Dilate the occupied mask by `bridge` for 8-connected labeling, then remove labels outside the original occupied cells. **Dilation assists grouping; it does not permanently fill those extra cells.** Nearby objects can share an ID, which is not itself a complete polygon.

### 3.2 Contours and runs

Marching squares at 0.5 on the FREE mask gives FREE/non-FREE contours. Non-FREE includes occupied and unknown cells, so this is not a CAD boundary. The code associates contour points with occupied components behind them, forms consecutive runs, and fills short label gaps between parts of the same obstacle using `max_gap`. Unlabelled runs do not become ordinary obstacle faces. Closed contours are re-anchored to avoid splitting a straight edge at an arbitrary starting point.

<a id="fitting"></a>
## 4. Fit Detected C-space obstacle boundaries

### 4.1 Simplification and normal

Douglas–Peucker simplification, corner snapping and shallow-turn merging reduce the contour to segments. Probes on both sides of each midpoint select the normal toward free space. A curve generally retains multiple segments.

### 4.2 Enclosing shift and footprint

A simplified chord can cut through its samples. Assign each contour point to its nearest segment; for line anchor $a$, normal $n$, assigned samples $p_j$ and footprint radius $r$,

$$
\delta=\max\{0,\max_j n^\top(p_j-a)\}+r.
$$

Shift the line by $\delta n$. The first term encloses assigned samples on the obstacle side; the second adds the footprint. `offset=0` produces fitted physical faces; `offset=r` produces detected C-space boundaries. This is a local line-side property, not a proof that finite rectangles cover the occupied region or unseen obstacles.

### 4.3 Endpoints and short-face support

Consecutive shifted lines meet at intersections when they have a clear angle; nearly parallel/collinear joins use the prescribed midpoint rule. Open endpoints extend tangentially by `offset`. These joins can give square corners instead of the circular footprint's exact rounded boundary, introducing conservatism.

`short_face_support` refits a short chord from nearby contour support, checking that it does not reverse turns or create unsuitable nearly parallel joins. It differs from primitive minimum-length extension: one changes a fitted line, the other extends a face for cache queries.

### 4.4 Parameters and outputs

| Parameter | Detector default | Purpose |
|---|---:|---|
| `bridge` | 1 cell | Connect small evidence gaps for labeling |
| `max_gap` | 4 contour vertices | Fill short same-obstacle label gaps |
| `tol` | 1.5 cells | Simplification tolerance; caller may override |
| `min_turn_deg` | 20° | Corner/shallow-turn threshold |
| `min_len` | 1 cell | Remove shorter output faces |
| `offset` | 0, radius for C-space calls | Footprint offset |
| `short_face_support` | False, explicit option | Refit short chords |

Outputs include `Face(a,b,normal,obstacle)` and adjacent-face `Corner` records. Detector corners are not the full PDE candidate list: interactions can involve different runs or objects. See [obstacles.py](../nav_core/nav_core/mapping/obstacles.py). Distinguish cells from metres: 1.5 cells is 3 cm on a 2-cm map and 6 cm on a 4-cm map.

**Inspect polygon fitting:**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python scripts/detect_demo.py \
  --seed 0 --polygons 6 --shapes poly --views 30 --scans 5 \
  --range 1.5 --rays 360 --noise 0.01 --res 0.02 --offset 0.124 \
  --out outputs/detection/polygons.png
```

<a id="geometry-output"></a>
## 5. Two outputs for local updating

### 5.1 Boundaries → cached V₀ → union U

Place each detected face inward using its endpoints, length and normal, query the actual cache for $V_i$, and form $U_{\rm raw}=\min_iV_i$. [01](01_primitive.md#placement) gives the transforms. This provides dynamics-informed initialization. Connected segments do not imply a gap-free union of inward rectangles.

### 5.2 Occupied cells + footprint → ell

To avoid losing observed obstacle regions during face-to-rectangle conversion, the complete-update method defines `ell` from occupied closed square cells $Q$. Using each cell's signed distance $d_Q$, in physical units,

$$
\ell_{\rm phys}(p)=\min_{Q\in\mathrm{occupied}}d_Q(p)-r.
$$

Divide by the length unit and broadcast across heading/speed. The nonpositive set is the occupied-cell union inflated by the circular footprint **once**. Unknown cells are not filled, and no convex hull is added. See [collision.py](../nav_core/nav_core/mapping/collision.py).

`U_raw` starts the computation; `ell` specifies the obstacle region whose BRT is sought. A new `ell` needs a fresh initialization check. Within overlaps this level-set function need not equal the exact signed distance to the complete union.

<a id="geometry-revisions"></a>
## 6. What changes on the next scan?

Accumulated evidence is reclassified and faces refitted. `ObstacleTracker` uses occupied-cell overlap for IDs and reports new/merged/split/updated/removed events. Stable IDs do not fix endpoints, normals or `ell`. ROS tracking and `SceneFilter` C-space tracking are distinct.

Reuse depends on the problem defined by **`ell`, grid, operator and boundary**. Static objects, unchanged poses, or unchanged fitted faces alone do not guarantee an unchanged problem. If the problem is unchanged, it need not be solved again. Existing navigation-window reuse also has tolerance and usable-region requirements; see [03](03_local_update.md#local-execution).


### 6.1 What exactly counts as an unchanged discrete problem?

The certified benchmark hashes the complete `ell` array with SHA256 and combines it with the grid/operator/boundary contract. The contract includes shape, origin, spacing, theta/speed nodes, dynamics parameters, units, CFL/dt and boundary rule; the run protocol additionally fixes acceptance accuracy and checks implementation/asset source hashes. **This is not image similarity, stable obstacle IDs or face counts; no epsilon suppresses small changes.**

```text
problem key = hash(grid/operator/boundary contract, hash(ell array))
existing key with an accepted field → reuse that complete field
new key → solve and check the new problem
```

If fitting changes faces/endpoints while `ell` and the discrete configuration stay fixed, an already converged joint field remains reusable: the raw initializer changes, but the final problem does not. This applies to the certified complete-update path; M4 querying the raw primitive union does not automatically share this invariance.

Compare all `ell` values, not merely its nonpositive region: initializer bounds, boundary values and discrete value iteration use those values. Robot motion within the same fixed world grid changes the queried state, not this stationary field; moving grids, dynamics or boundaries are separate changes.

`ell` represents **observed occupied cells plus robot footprint**, not complete physical ground truth. With `unknown=free`, UNKNOWN→FREE or new hits/passes do not change this `ell` unless OCCUPIED membership changes. Continue integrating scans; do not discard evidence to preserve a cache.

<a id="geometry-reuse"></a>
### 6.2 Reusing unchanged observed geometry

The opt-in [OccupiedLevelCache](../nav_core/nav_core/mapping/reuse.py) compares the occupied mask and geometry configuration before rebuilding `ell`. It caches geometry only and is not integrated into production navigation:

| Change | Action | Reused work |
|---|---|---|
| Same occupied mask, map origin/resolution, query coordinates and footprint | Return cached `ell` | All observed-geometry computation |
| Only added occupied cells | Evaluate those cells and take `min` with old `ell` | Every existing cell's contribution |
| Removed cells, with or without additions | Rebuild `ell` | Do not retain an overly conservative old minimum |
| Changed query grid, footprint or map coordinates | Rebuild | No reuse across incompatible geometry configurations |

Compare the **accumulated occupancy map**, not just hits in the current scan. An obstacle leaving the LiDAR field of view does not automatically remove it from cached geometry; act only when accumulated classification changes. If noise causes occupied/free flicker, this cache follows those changes rather than hiding them with a tolerance.

For additions, this follows directly from the cell-minimum definition:

$$
\ell_{\rm new}(p)=\min\{\ell_{\rm old}(p),\min_{c\in C_{\rm added}}[d(p,c)-r]\}.
$$

No fitting tolerance or extra inflation is introduced. When a cell is removed, the old minimum may have come from that cell; another minimum cannot undo it. Rebuild first; finer component/tile caching remains future work.

**Geometry reuse and joint BRT reuse are different.** An unchanged obstacle's cells or primitive queries may be reusable, but another obstacle can introduce a joint leaking-corner interaction and change the surrounding BRT. Reuse a whole BRT only for an identical problem. Otherwise use the previous field as a warm initializer, renew its certificate and propagate updates; do not freeze PDE nodes merely because their nearby object is unchanged.

Stable `ObstacleTracker` IDs help track objects, but its endpoint-tolerance-based `updated` events cannot replace exact occupied-mask / `ell` checks. A future per-face primitive-query cache needs exact placement parameters, `V₀` identity, grid and query policy. The new implementation caches `ell` only; per-face caching is not yet implemented.

Check the geometry cache without PDE solves:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m pytest -q tests/test_observed_reuse.py
```

<a id="boundary-brt-inclusion"></a>
## 7. What does geometry coverage imply?

Distinguish outward fitted segments from inclusion of whole regions. Let $K_{\rm phys}$ be the physical obstacles inflated by the footprint and $K_{\rm rep}=\{p:\ell(p)\leq0\}$. With common dynamics, controls, horizon and compatible boundaries,

$$
K_{\rm phys}\subseteq K_{\rm rep}
\quad\Longrightarrow\quad
\operatorname{BRT}_T(K_{\rm phys})\subseteq\operatorname{BRT}_T(K_{\rm rep}).
$$

Inevitable entry into the smaller region implies inevitable entry into the larger one. Partial boundary coverage does not establish the premise. A complete closed barrier is another sufficient condition for continuous trajectories starting outside it; local open faces do not automatically form such a barrier.

Discrete **value ordering** additionally needs common monotone operators/grids, ordered boundary values and suitable encodings, for example $\ell_{\rm rep}\leq\ell_{\rm phys}$. Geometric inclusion alone does not order arbitrary encodings.

<a id="coverage-plan"></a>
### 7.1 How to check detection

First establish whether the surface was actually observed, then compare occupancy, contour samples, fitted boundaries and `ell<=0`. Measure missing/excess coverage and artificial passage closure. Separate out-of-range geometry from evidence lost after observation. Cases, metrics and images belong in [A1.1](04.1_experiment_a1.1.md).

![Curved contour and fitted faces](figures/detect_curve_zoom.png)

**Inspect curve fitting:**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python scripts/detect_demo.py \
  --seed 0 --polygons 6 --shapes curve --views 30 --scans 5 \
  --range 1.5 --rays 360 --noise 0.01 --res 0.02 --offset 0.124 \
  --out outputs/detection/curves.png
```

These noisy geometry demos are not safety proofs. Maintain current method details here; retain old settings/results with their experiment records and commit/hash provenance, rather than making historical documents prerequisites for understanding the present method.
