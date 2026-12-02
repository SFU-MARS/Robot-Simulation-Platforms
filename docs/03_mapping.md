# 03 Mapping: from LiDAR to obstacles

Code: [`nav_core/mapping/`](../nav_core/nav_core/mapping/)

This layer does known-pose mapping only, not SLAM. The input is one LiDAR scan and its pose; the output is three kinds of information: grid state, free region and obstacle geometry.

```
scan ──► ① OccupancyGrid          per cell: unknown / free / obstacle
           │
           ├──► ② free_region      region the robot may use (for safety)
           └──► ③ extract_obstacles obstacle faces, lengths, corners (for primitives)
                     │
                     └──► ④ ObstacleTracker  stable IDs + change events
```

To follow the code's data flow, read §3.1–3.4 first; §3.0 below is the mathematical definition of the same process, useful when checking formulas.

## 3.0 Mathematical formulation (optional reference)

§3.1–3.4 give the implementation details of each step; this section gives the whole detection algorithm in mathematical form.

### Notation

| Symbol | Meaning |
| --- | --- |
| $x_k = (p_k, \theta_k)$ | robot pose in period k, $p_k \in \mathbb{R}^2$ |
| $Z_k = \{(\varphi_j, r_j)\}_{j=1}^{m}$ | one 2D scan: ray angle relative to the heading, and reading |
| $R,\ r_{\min}$ | software cut-off range, sensor minimum range |
| $u(\phi) = (\cos\phi, \sin\phi)$ | unit direction |
| $\mathcal{C}$, $\delta$, $o_c$ | set of grid cells, cell size, centre of cell c |
| $c(q)$ | the cell containing point q |
| $r_{\text{fp}}$ | robot footprint radius |

### (1) Ray model

Valid rays: $\mathcal{J}_k = \{ j : r_j \ge r_{\min},\ r_j \ne \text{NaN} \}$ (REP 117: `nan`, `-inf` and too-close readings drop the whole ray).

Effective length $\rho_j = \min(r_j, R)$, ray direction $u_j = u(\theta_k + \varphi_j)$.

$$
H_k = \{\, c(p_k + r_j u_j) : j \in \mathcal{J}_k,\ r_j < R \,\}
\qquad\text{(hit cells)}
$$

$$
P_k = \{\, c(p_k + t\,u_j) : j \in \mathcal{J}_k,\ 0 \le t < \rho_j - \delta/2 \,\} \setminus H_k
\qquad\text{(traversed cells)}
$$

**Graze protection**: a cell c that already has hits ($h_c > 0$) stays in $P_k$ if and only if some ray j passes through c with the distance from $o_c$ to the ray's line $\le \gamma\delta$ ($\gamma = 0.3$).

### (2) Count update and cell state

$$
h_c \leftarrow h_c + \mathbb{1}[c \in H_k], \qquad m_c \leftarrow m_c + \mathbb{1}[c \in P_k]
$$

$$
s(c) =
\begin{cases}
\text{OCC}  & h_c + m_c > 0 \ \text{and}\ h_c \ge \tau\,(h_c + m_c) \\
\text{FREE} & h_c + m_c > 0 \ \text{and}\ h_c < \tau\,(h_c + m_c) \\
\text{UNK}  & h_c + m_c = 0
\end{cases}
\qquad \tau = 0.2
$$

$h_c / (h_c + m_c)$ estimates "how often a ray ends in c" (reflection map / counting model). A surface cell is only partly occupied, so this frequency is well below 1/2; hence the threshold 0.2.

### (3) Free region (configuration space)

$$
F = \{c : s(c) = \text{FREE}\}
\quad\text{(with `unknown="free"`: } F = \{c : s(c) \ne \text{OCC}\}\text{)}
$$

$$
F_r = \{ c \in F : \operatorname{dist}(o_c,\ \mathcal{C}\setminus F) > r_{\text{fp}} \}
$$

Cells outside the map also count as $\mathcal{C}\setminus F$. The region $\Omega_k$ is the connected component of $F_r$ that contains $p_k$; its boundary $\partial\Omega_k$ is the 1/2 level set of the indicator $\mathbb{1}_{F_r}$ (marching squares), simplified into polygons: one outer ring plus inner rings (obstacles surrounded by free space).

### (4) Obstacles = connected components of occupied cells

$$
O = \{c : s(c) = \text{OCC}\}, \qquad
O_1, \dots, O_n = \text{8-connected components}\big(\operatorname{dilate}_1(O)\big) \cap O
$$

Dilating by one cell before labelling keeps one or two unscanned cells from splitting a wall. Touching obstacles belong to the same $O_i$.

### (5) Faces: enclosing straight lines

Let $\Gamma$ be the 1/2 level set of $\mathbb{1}_F$ (the boundary of the free space), and give each point q on $\Gamma$ a label:

$$
\ell(q) = i \ \text{if the nearest non-free cell to q belongs to } O_i,\qquad \ell(q) = 0 \ \text{(unknown / outside the map)}
$$

Cut $\Gamma$ into maximal runs of constant label (short runs of at most g = 4 vertices between two parts of the same $O_i$ are relabelled i). For each run with $\ell = i > 0$:

1. **Polyline fit**: Douglas–Peucker (tolerance $\varepsilon = 1.5\delta$), restore convex corners, then drop vertices that turn by less than $\psi_{\min} = 20^\circ$ as long as every point stays within $2\varepsilon$ of the merged chord;
2. **Enclosing shift**: for each segment $[v_a, v_b]$ of the polyline, take its unit normal $n$ pointing into free space and the set $Q$ of boundary points assigned to it (nearest segment):

$$
s = \max\Big(0,\ \max_{q \in Q} (q - v_a)\cdot n\Big) + \text{offset}, \qquad
\text{line } \{\, x : (x - v_a)\cdot n = s \,\}
$$

3. **End points**: intersections of consecutive shifted lines (when the turn is $\ge \psi_{\min}$; otherwise the midpoint); the two ends of an open run are each extended by offset along the line.

This gives a face $f = (a, b, n, i)$ with length $L_f = \|b - a\|$. **Enclosing property**: $(q - a)\cdot n \le s$ for all $q \in Q$, i.e. every detected boundary point of the run lies on the obstacle side of the line. `offset = 0` gives the length estimate of the detected physical boundary; `offset = r_fp` gives a configuration-space face. The former is not the ground-truth object size; unobserved surfaces do not appear out of nowhere.

### (6) Corners

For two consecutive faces $f_k, f_{k+1}$ of the same run, with directions $d_k = (b_k - a_k)/L_k$:

$$
\text{corner} = a_{k+1}, \qquad
\psi = \arccos(d_k \cdot d_{k+1}), \qquad
\text{convex} \iff d_{k+1} \cdot n_k < 0
$$

Convex and concave are both relative to the obstacle. The union of primitives leaks most at **concave corners** (inside corners, such as the inside corner of an L-shaped wall), about one turning radius; convex corners (outside corners) leak only about 0.15 turning radius ([13](13_online_local_update.md)). The corners here only cover consecutive faces of the same run; the filter's corner repair finds every pair of faces that are close or cross, see [18 §18.11](18_obstacle_detection.md).

### (7) Tracking across periods

Let $L_k(c)$ be this period's raw label from (4) and $S_{k-1}(c)$ the stable label of the previous period:

$$
\operatorname{ov}(i, s) = \big|\{ c : L_k(c) = i,\ S_{k-1}(c) = s \}\big|, \qquad
\operatorname{owner}(s) = \arg\max_i \operatorname{ov}(i, s)
$$

Component i inherits $\min\{ s : \operatorname{owner}(s) = i \}$ (the earliest ID); if several s point to i, it is recorded as merged; if none, it gets a new ID (new). A change in the number of faces or of convex / concave corners, or a face end point moving by more than $2\delta$, is recorded as updated. Components with fewer than 4 cells are tracked but not reported.

### (8) Face → primitive

For a configuration-space face $(a, b, n)$:

$$
L = \|b - a\|, \quad \beta = \operatorname{atan2}(b - a), \quad
c = \frac{a + b}{2} - n\,\frac{L}{2\sqrt{\alpha}}
$$

$$
V_f^s(x) = V_0^s\big(g^{-1} x\big) - \frac{L^2}{4}, \qquad g = (c, \beta)
$$

The centre is moved **half a thickness into the obstacle** along the normal, so the rectangle's free-facing side lies exactly on the face: the thickness $L/\sqrt{\alpha}$ is entirely inside the obstacle, and how far the BRT reaches into free space is set by the length L alone.

> Inward placement has been the default since 2026-11-22 ([10 §10.2](10_primitive_alpha_accuracy.md)); the symmetric placement centred on the face (`placement="centered"`) is kept for comparison only. Measured lengths and accuracy are in [18](18_obstacle_detection.md).

## 3.1 OccupancyGrid: the accumulated map

Code: [`occupancy.py`](../nav_core/nav_core/mapping/occupancy.py)

The map is a fixed-resolution grid (2 cm cells for the Burger, 105 × 105). In simulation and in Gazebo the pose is known (odometry or ground truth), so **no SLAM is needed**; known-pose mapping is enough.

### Counting model

Each cell keeps two numbers:

- `hits`: a ray **ended** in this cell (the light was blocked);
- `passes`: a ray **passed through** this cell and went on.

Classification:

```python
occupied  if  hits / (hits + passes) >= tau      # tau = 0.2
free      if  observed but the ratio is below tau
unknown   if  never observed
```

**Why not classic log-odds?** Log-odds adds and subtracts: a hit +0.85, a pass −0.7, clipped to ±4. The problem is the cells on an obstacle surface:

A 2 cm cell lying on an obstacle surface is **partly obstacle and partly empty**. Far more rays graze its empty part than end exactly in it, so:

- log-odds: one hit (+0.85) and one graze (−0.7) = 0.15, below the 0.6 threshold, so the cell **falls back to unknown**, and faces and corners start to flicker.
- counting model: a 20 % hit rate is enough to call it obstacle; even with 20 grazes and only 5 hits it stays an obstacle.
- a noisy false hit in open space (1 hit, 50 passes = 2 %) still counts as free.
- counts are **not clipped**, so old evidence is never forgotten; log-odds caps at ±4, so a cell hit many times only reaches 4 and is cleared after 6 grazes.

### Graze protection `graze`

One more layer: **a cell that already has hit evidence only counts a `pass` from a ray that goes near its centre (within 0.3 cells)**; a ray that just clips its corner does not count.

### Effect

Occluded world, 3 routes, counting how often "the number of obstacle cells drops" (in a static world obstacles should only grow, so a drop is essentially flicker):

| Map model | no noise | 1 cm noise | 2 cm noise | deepest face cut into the true obstacle (1 / 2 cm noise) |
| --- | --- | --- | --- | --- |
| log-odds (old default) | 38 | 80 | 112 | 3.0 / 2.0 cm |
| log-odds + graze | 25 | 61 | 76 | 3.0 / 1.5 cm |
| **counts τ=0.2 + graze (current default)** | **2** | **15** | **27** | **0.3 / 0.6 cm** |

The old model is still available: `OccupancyGrid(..., model="logodds")`.

### Scan reading convention (REP 117)

`integrate_scan` follows the ROS `sensor_msgs/LaserScan` convention strictly:

| Reading | Meaning | Handling |
| --- | --- | --- |
| finite, in `[range_min, range)` | hit something | `passes` along the ray, `hits` at the end |
| `+inf` or ≥ range | no return within range | `passes` along the ray up to the range, no `hits` |
| `nan`, `-inf`, below `range_min` | **invalid reading** | **the whole ray is skipped** |

The last row matters. Invalid readings used to be treated as "no return", so the whole ray was marked free and **erased obstacles already in the map**. And when an obstacle is very close, a real LiDAR returns exactly these invalid values.

## 3.2 free_region: the region the robot may use

Code: `free_region` in [`boundary.py`](../nav_core/nav_core/mapping/boundary.py)

```python
outer, holes = free_region(grid, xy, footprint_radius=0.124, unknown_free=False)
```

It does three things:

1. **Shrink by the footprint** (`safe_free_mask`): cells closer than `footprint_radius` to any non-free cell are removed. After shrinking, **the robot can be treated as a point**, and all later geometry is in configuration space.
2. **Extract the boundary**: marching squares (`contourpy`) gives the level set, Douglas–Peucker simplifies it into polylines, and `snap_corners` restores the convex corners (marching squares cuts a little off every convex corner; without restoring them, lengths would be underestimated by about 2 cells).
3. **Inside vs outside**: return the **outer ring** (counter-clockwise) of the region containing the robot, and the **inner rings** (clockwise) of all free-standing obstacles inside it.

### Why inner rings

A pillar the robot has seen all round becomes a "hole" in the middle of the free region:

```
┌──────────────────┐
│      free        │
│      ┌──┐        │
│      │██│ ← pillar (solid)
│      └──┘        │
│      free        │
└──────────────────┘
free region = inside the outer boundary minus the pillar → a "ring"
```

FaST-BRT's original `SceneModel` only accepts **one simple polygon** (the paper uses a single-frame visibility polygon, which is star-shaped from the robot and never has holes). Handing it only the outer ring would put the pillar inside the polygon and treat it as free space, **which is unsafe**.

So `free_region` returns outer + holes, and `RegionScene` handles several rings (see [05](05_safety_filter.md)).

### The `unknown_free` switch

| | What the region means |
| --- | --- |
| `unknown_free=False` (`unknown="occupied"`) | known free cells; unknown is outside the region, the frontier is its boundary |
| `unknown_free=True` (`unknown="free"`) | every cell that is not detected-occupied; each detected obstacle is enclosed by its own ring |

In both modes **everything outside the region is obstacle**. So whether the obstacle is a whole pillar or a small piece seen from one side, one or two cells thick, growing it by the footprint gives a closed ring, and **the whole inside of the ring counts as obstacle**. Every detected cell is covered, not just the outline.

## 3.3 extract_obstacles: the obstacle layer

Code: [`obstacles.py`](../nav_core/nav_core/mapping/obstacles.py)

```python
om = extract_obstacles(grid, offset=0.0)
om.n          # number of obstacles
om.faces      # [Face(obstacle, a, b, normal), ...]; face.length is the side-length estimate
om.corners    # [Corner(obstacle, faces, point, convex, turn), ...]
```

Steps:

1. **`label_obstacles`**: 8-connected components of the occupied cells. Dilating by one cell first keeps one or two unscanned cells from splitting a wall in two.
2. **Walk the boundary**: take the level set between free and non-free space, find which obstacle lies behind each boundary point (nearest neighbour), and cut the level set into runs, one obstacle per run. Short frontier stretches of at most 4 vertices between two parts of the same obstacle are given to that obstacle (`_fill_short_gaps`).
3. **Fit faces** (`_run_faces`):
   - Douglas–Peucker simplification + `snap_corners`;
   - `_merge_shallow`: vertices that turn by less than 20° are removed as long as every boundary point stays within 2 × tol of the merged chord. Noise makes a straight wall jagged, and this step straightens it; a real curve keeps its vertices. This fixed walls breaking into several pieces under 1 cm noise.
   - **Enclosing**: each line is shifted along its normal towards free space by the largest deviation among the boundary points it represents. Then **every detected boundary point of the run lies on the obstacle side of the line**; that is what "enclosing" means.
   - Consecutive lines are intersected to get the vertices; the two ends of an open run are extended by `offset`.
4. **Corners**: intersections of consecutive faces, classified as convex / concave from the normals, with their turn angle.

### The offset parameter

With `offset > 0` (usually `footprint_radius`), the faces are pushed out by another `offset` and both ends are extended by `offset`. The result is the **configuration-space obstacle**, only with square corners instead of round ones (more conservative, the safe direction).

| Call | Use |
| --- | --- |
| `extract_obstacles(grid)` | estimates **true side lengths**, for leaking-corner work / logs |
| `extract_obstacles(grid, offset=footprint_radius)` | produces the **primitives** for the safety filter |

### Accuracy

`hj_reach_target`, no noise, after the robot has driven all round:

- 1 obstacle (two obstacles and the west wall touch, so by design they count as one), 12 faces;
- **the 4 convex corners are exactly the 4 outside corners of obstacles 1 and 2**;
- the four sides of obstacle 1 are estimated as 0.39 / 0.42 / 0.50 / 0.53 m (true 0.4 × 0.5 m);
- every face is at least 0.95 cm outside the true obstacle (enclosing holds);
- 1 cm noise, 10 scans per place: 13 faces, 5 convex corners, enclosing still holds (faces at least 0.86 cm outside the obstacle). Before the counting map, faces cut about 0.6 cm into the true obstacle under noise, covered by the 3 cm clearance.

### Touching obstacles count as one

This is an explicit design decision. In `hj_reach_target`, obstacle 1, obstacle 2 and the west wall touch and are treated as **one** obstacle. Faces and corners are still correct; only the IDs are merged. If needed later, the obstacle can be split at its concave corners.

## 3.4 ObstacleTracker: stable IDs and detection events

Code: [`tracking.py`](../nav_core/nav_core/mapping/tracking.py)

`extract_obstacles` relabels from scratch every period, so its IDs are **not stable**:

> second 1: the wall is 1, the box is 2
> second 2: a pillar shows up, the raster order changes, the pillar becomes 1 and the wall 2

Then there is no way to say "box 2 grew from 0.1 m to 0.2 m".

```python
om, events = tracker.update(extract_obstacles(grid), t, grid.res)
```

**Matching**: occupied cells essentially only grow (obstacles are seen more and more completely), so components are matched by **shared cells**. If an obstacle now occupies cells that an ID occupied a moment ago, it keeps that ID. No cross-frame data association is needed.

**Event kinds**:

| kind | Meaning |
| --- | --- |
| `new` | an obstacle is reported for the first time |
| `updated` | the number of faces or corners changed, or a face end point moved by more than 2 cells (usually more of it was seen) |
| `merged` | two reported obstacles joined; the older ID is kept, `merged_from` lists the absorbed ones |
| `split` | a part lost its original ID (noise) |
| `removed` | all occupied cells of an ID are gone (noise) |

**Noise suppression**: fragments smaller than 4 cells (stray grazing hits) are tracked but not reported until they grow or merge.

Each event carries the obstacle's faces (with lengths), corners and cell count; `to_dict()` serializes it to JSON.

**Wired into three places**:

| Where | Use |
| --- | --- |
| `run_episode(..., tracker=...)` | events go into `Episode.events`; `run_sim.py --events` prints them |
| `SceneFilter` | C-space faces carry stable IDs; this period's events are in `filter.events` |
| ROS node | every event is published as JSON on the `obstacle_events` topic |

The ROS topic lets outside modules know when the obstacle geometry changes. The local corner update in `SceneFilter` does not subscribe to these events; every period it finds corners among the placed faces and decides by a geometric tolerance whether to reuse or re-solve a window.

### A real example (occluded world)

```
t=0.0s   obstacle 3 new:     a wall, 0.91 m seen
t=0.2s   obstacle 3 updated: 0.95 m
  ... (the robot drives along the wall and sees more and more)
t=4.6s   obstacle 3 updated: 1.40 m          ← true length 1.4 m
t=8.6s   obstacle 4 new:     the box hidden behind the wall, 0.10 m seen at first
t=10.4s  obstacle 4 updated: two sides 0.23 / 0.20 m, 1 convex corner   ← true 0.2 × 0.2 m
```

This shows the chain "detect an obstacle → accumulate the map → update the length estimates". Overall, the more complete the observation, the closer the estimates get to the full geometry; but refitting can change the number of faces and individual end points for a while, so the growth is not guaranteed to be monotone period by period.
