# 18 From Occupancy Grid to Obstacle Faces (including Frontier)

**Unknown-policy update (2026-12-23): `unknown=free` is now the default.** The Python safety-filter API, `run_sim.py`, ROS2 node/launch and new detection-A1 runner use free. Occupancy maps retain UNKNOWN labels; only detected obstacle faces enter default primitive/BRT construction. A frontier is an observation boundary, not automatically a physical obstacle. MPPI already treats unknown as traversable. Free does not certify unseen space as safe; A2 must assess sensing range, occlusion and dynamics together. `--unknown occupied` remains available explicitly. Frozen `benchmarks/study.yaml` and existing scenario manifests retain their explicit occupied policy for historical reproducibility; the new A1 runner overrides policy on the same cases and writes a separate directory.


**Reading scope:** this document covers detection from LiDAR/occupancy to faces, not the complete PDE solve. See [46](46_candidate_windows.md) for candidates/windows/seeds, [48](48_stopping_reactivation.md) for the initial pass and stopping/reactivation, and [49](49_theory_first_a1.md) for the current static theory-first A1 protocol.

2026-11-30. This document explains how navigation turns the accumulated LiDAR map into the straight `faces` the safety filter uses. The focus is intuition: what the code actually outputs, how the three kinds of boundary differ, and why face lengths usually come out long.

The full mathematical definition is in [03 §3.0](03_mapping.md). The code is mainly in:

- [`occupancy.py`](../nav_core/nav_core/mapping/occupancy.py): LiDAR scan → occupancy grid;
- [`obstacles.py`](../nav_core/nav_core/mapping/obstacles.py): occupied cells → obstacles, faces, corners;
- [`boundary.py`](../nav_core/nav_core/mapping/boundary.py): safe free space and frontier edges;
- [`tracking.py`](../nav_core/nav_core/mapping/tracking.py): stable IDs and events across control periods.

## 18.1 Remember first: there are three different kinds of "edge"

They all come from the same `OccupancyGrid`, but serve different purposes:

| Output | Call | Geometric meaning | Use |
| --- | --- | --- | --- |
| **Physical faces** | `extract_obstacles(grid, offset=0)` | straight lines enclosing the detected obstacle boundary; no robot radius added | logs, obstacle events, side-length estimate |
| **C-space faces** | `extract_obstacles(grid, offset=r)` | the same fit, additionally shifted towards free space by the robot footprint radius `r`; open ends also extended by `r` | the safety filter places HJ primitives on these faces |
| **Frontier edges** | edges with `kind="frontier"` from `boundary_edges(grid, footprint_radius=r)` | the boundary between known safe free space and unknown space | also used as primitives with `unknown="occupied"`; not used with `unknown="free"` |

Here `r` is the footprint radius: `0.124 m` for the Burger, `0.285 m` for the QBot.

The whole flow, simplified:

```text
LaserScan + known pose
        ↓
accumulated OccupancyGrid
        ↓
UNKNOWN / FREE / OCCUPIED cells
        ├── extract_obstacles(offset=0) ──→ physical faces + length estimates
        ├── extract_obstacles(offset=r) ──→ C-space obstacle faces
        └── boundary_edges(radius=r) ─────→ frontier edges
                                                   ↓
                              C-space faces + frontier edges
                                                   ↓
                                          place HJ primitives
```

This is not semantic object detection, and it does not recognize "a table" or "a box" from a single point cloud. It only finds connected occupied components in the accumulated grid and encloses their free-space boundary with a few straight lines.

To see it in pictures first: §18.13 walks through the pipeline with one box and with five boxes; for a paper: §18.14 gives an algorithm-style description.

## 18.2 Input: what the OccupancyGrid stores

Each grid cell accumulates two counts:

- `hits`: a LiDAR ray ended in this cell;
- `passes`: a LiDAR ray passed through this cell.

The default counting model classifies them as follows:

```text
never observed                         → UNKNOWN
hits / (hits + passes) >= tau          → OCCUPIED
otherwise                              → FREE

tau = 0.2
```

`graze=0.3` also protects cells that already have hit evidence: a ray only adds a `pass` if it goes close to the cell centre; merely clipping a cell corner does not erase obstacle evidence. Implementation: [`OccupancyGrid.integrate_scan`](../nav_core/nav_core/mapping/occupancy.py#L77).

The obstacle detector does not read raw scans; it only reads the current `grid.state()`. So all faces describe "what the accumulated map has seen so far". An obstacle surface the LiDAR has not yet seen cannot appear in the physical faces.

## 18.3 What `extract_obstacles` outputs

Entry point: [`extract_obstacles`](../nav_core/nav_core/mapping/obstacles.py):

```python
om = extract_obstacles(grid, offset=0.0)

om.labels       # obstacle of each occupied cell; 0 means not occupied
om.n            # number of obstacle components
om.faces        # List[Face]
om.corners      # List[Corner]
```

A `Face` contains:

```text
obstacle    obstacle ID
a, b        the face's two end points, world coordinates
normal      unit normal pointing into free space
length      ||b - a||
```

A `Corner` is where two consecutive faces of the same obstacle boundary meet:

```text
faces       the two face indices
point       intersection point
turn        the turn angle between the two faces
convex      whether it is a convex corner relative to the obstacle
```

Note: `Face.length` is the detector's estimate of "the obstacle side seen so far", not the ground-truth object size.

## 18.4 How physical faces are obtained

Below in code execution order, with related operations merged into six stages.

### Stage A: split occupied cells into obstacles

[`label_obstacles`](../nav_core/nav_core/mapping/obstacles.py#L65) first dilates the occupied mask by `bridge=1` cell, then does 8-connected component labelling, and finally keeps only the originally occupied cells.

The point is to keep one or two missed cells from splitting one wall into two obstacle IDs. The cost is that two objects that are very close or touching may be treated as one obstacle.

### Stage B: extract the boundary between FREE and non-FREE

The code runs marching squares on the `FREE` mask and extracts the `0.5` contour. Think of it as:

```text
FREE cell centre  ── contour ──  OCCUPIED or UNKNOWN cell centre
```

The value `0.5` is not another map state. It is the contour threshold halfway between the binary samples `FREE = 1` and `non-FREE = 0`. Along a grid edge whose endpoint values are 1 and 0, marching squares linearly interpolates the scalar field; solving `I=0.5` places the crossing halfway between the two cell centres. It does this on all four edges of each 2-by-2 group of cell centres and connects the crossings according to that group's binary pattern. The result is an ordered polyline, rather than an unordered point cloud.

The contour is a dense string of points. It may close into a loop, or be an open run because one end meets unknown space.

### Stage C: decide which obstacle each part of the boundary belongs to

Every contour point looks at the nearest non-FREE cell behind it:

- the nearest cell belongs to occupied component `i` → label obstacle `i`;
- the nearest cell is unknown or outside the map → label `0`, i.e. frontier.

The contour is cut into runs by label. A short frontier gap of at most `max_gap=4` contour vertices between two parts of the same obstacle is given to that obstacle, so a small missed patch does not cut a wall.

`extract_obstacles` only continues with obstacle-labelled runs; the frontier goes through another pipeline, see §18.6.

### Stage D: simplify the dense contour into a few straight lines

Each obstacle run goes through, in order:

1. `Douglas–Peucker` simplification, default tolerance `1.5 cells`;
2. `snap_corners`: marching squares cuts a sharp convex corner into a short chamfer; the code restores it to the intersection of the two long edges;
3. `_merge_shallow`: if the turn is `< 20°` and the merged chord still represents all contour points within tolerance, the shallow vertex is removed.

The goal of this step is not to recover every CAD edge of the object, but to get a few stable, sufficiently conservative straight faces. So:

- a straight noisy wall usually becomes one face;
- a curved surface becomes several short faces;
- a 20-sided polygon, whose adjacent sides turn by only `18°`, may be merged into 8–9 faces.

### Stage E: push the fitted lines towards free space until they enclose every detected point

This is the step most easily misunderstood, and the most important one.

A simplified segment is only a least-detail approximation and may cut into some contour points. The code first assigns each contour point to its nearest segment, then measures along the free-space normal `n` how far those points stick out of the segment:

```text
shift = max(0, largest deviation toward free space) + offset
```

and translates the whole segment by `shift` along `n`.

Intuitively: fit a ruler to a noisy wall, then move the ruler towards free space until every detected boundary point lies on the ruler's obstacle side:

```text
free space
                  final enclosing face
                  ───────────────────
       ·   ·  ·   detected contour points
████████████████  obstacle side
```

So the face is enclosing / conservative with respect to the boundary detected so far. `offset=0` only compensates the fitting error; `offset=r` also expands by the robot radius.

### Stage F: compute end points, faces and corners

The intersection of two consecutive shifted lines becomes their shared end point. The two ends of an open run have no neighbouring line, so they use their own end points; with `offset>0` each end is also extended by `offset` along the face direction.

Finally:

- `face.length = ||b-a||`;
- faces `< 1 cell` are removed;
- a `Corner` is recorded where consecutive faces turn by `>= 20°`.

Main default parameters:

| Parameter | Default | Role |
| --- | ---: | --- |
| `bridge` | 1 cell | joins obstacle components across small occupied-cell gaps |
| `max_gap` | 4 contour vertices | fills short frontier gaps inside one obstacle |
| `tol` | 1.5 cells | Douglas–Peucker line-fit tolerance |
| `min_turn_deg` | 20° | shallow turns below this are merged when possible |
| `min_len` | 1 cell | removes shorter faces |
| `offset` | 0 or `r` | physical faces or C-space faces |

## 18.5 From physical face to C-space face

The same map is passed to `extract_obstacles` in two ways:

```python
physical = extract_obstacles(grid, offset=0.0)
cspace   = extract_obstacles(grid, offset=profile.footprint_radius)
```

The two calls each fit faces from the grid; the C-space faces are not copies of the physical faces made after the call, but get the extra `r` in the line-shift stage. The geometric relation:

```text
            free space
────────────────────          C-space face, offset = r
          ↑ r
────────────────────          physical face, offset = 0
████████████████████          physical obstacle side
```

In C-space the robot is treated as a point, and obstacles are expanded towards free space by the footprint radius `r`. Open ends are also extended by `r`, so corners are a square expansion, more conservative than the round corners of the true circular Minkowski sum.

[`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) uses the C-space faces and places the offline `V0` primitive on each face via [`place_faces`](../nav_core/nav_core/safety/scene.py#L143). Primitives use inward placement: the primitive rectangle's free-facing side coincides with the C-space face, and the rectangle's thickness lies on the obstacle side.

So the full relation is:

```text
detected obstacle cells
    → enclosing physical face
    → expand by robot radius
    → C-space face
    → place an HJ primitive
```

## 18.6 How frontier edges are obtained

### What the frontier is

The `frontier` is the boundary between known safe free space and unknown space. It does not necessarily correspond to a real wall; many frontier edges are just the LiDAR range limit or the occlusion shadow behind an obstacle.

In `unknown="occupied"` mode, unknown space is treated as blocked, so the frontier must enter the safety model too. In `unknown="free"` mode, no frontier is added.

### Extraction

[`boundary_edges`](../nav_core/nav_core/mapping/boundary.py#L166):

1. `safe_free_mask(grid, footprint_radius=r)` removes free cells closer than `r` to OCCUPIED, UNKNOWN or the map exterior;
2. marching squares on the safe mask;
3. each boundary point looks at the nearest blocked cell behind it: OCCUPIED → `obstacle`, UNKNOWN → `frontier`;
4. after splitting into runs, Douglas–Peucker and `snap_corners`;
5. edges `< 0.5 cell` long are removed.

The safe mask is already shrunk by the footprint radius, so the frontier gets no further `offset=r` shift.

### Frontier vs obstacle faces

| | C-space obstacle face | Frontier edge |
| --- | --- | --- |
| What lies behind | detected OCCUPIED cells | UNKNOWN cells / map exterior |
| Enclosing shift | yes | no; the safe mask is already shrunk |
| Shallow turns merged | yes | no |
| Stability | stabilizes as obstacle evidence accumulates | often moves outward with every scan |
| Enters the primitive union | yes | only with `unknown="occupied"` |

`SceneFilter` adds the C-space obstacle faces first, then appends the frontier edges, and hands both to `place_faces`.

The corner local update by default only repairs obstacle-face pairs, not pairs involving the frontier (`corner_frontier=False`). The frontier may move with every scan and would keep invalidating corner windows; frontier primitives always stay in the ordinary primitive union. In experiments, not repairing frontier corners saved 23–32 % of the corner computation with unchanged collision results, see [13 §13.7](13_online_local_update.md).

Where an obstacle face meets the frontier, the C-space open end is extended by `r`. Two faces from different runs may therefore cross inside a corner. `find_corners` now checks segment intersection first, so such crossings are recognized as corners; versions before 2026-11-29 missed them, see [13 §13.9](13_online_local_update.md).

## 18.7 Detection runs every control period; the tracker keeps IDs stable

The map is accumulated, but geometry extraction runs again every control period:

```text
current accumulated grid
        ↓
extract obstacles and fit faces from scratch
        ↓
ObstacleTracker matches new components to previous stable IDs
```

So there is no scan-to-scan data association of raw LiDAR points. `ObstacleTracker` only matches obstacle components after extraction, by occupied-cell overlap:

- a new component with the most shared cells with an old component → inherits the old ID;
- several old components join into one → `merged`;
- an old component splits → the main part keeps the ID, the others are `split`;
- the number of faces or corners, or the end points, change noticeably → `updated`;
- a component disappears → `removed`.

Components smaller than 4 cells are tracked but publish no events for now, so a single noisy hit does not produce a flood of logs.

A stable ID does not freeze face geometry. As the map sees more of an obstacle, the faces under the same ID can still grow, merge, split or move.

There are currently two similar but independent trackers:

- the ROS node tracks physical faces, for `/obstacle_events` and visualization;
- `SceneFilter` tracks C-space faces, keeping stable obstacle IDs and this period's diagnostic events.

The local corner update is not triggered by these events directly; every period it finds corners among the current placed faces and checks whether the face geometry changed enough to make an existing window stale.

## 18.8 What happens when only part of an obstacle has been seen

When the LiDAR has seen only a short stretch of a side, the detector can only produce a face for that visible boundary. As the robot moves and the map accumulates, the visible extent usually grows, but refitting can change the number of faces and individual end points for a while; do not assume every face grows monotonically period by period.

In the experiment below the robot observes a 6-sided polygon while circling it. True perimeter `1.71 m`, with one concave vertex; LiDAR range `0.8 m`, range noise `1 cm`:

| Viewing angle | −90° | −60° | 0° | 30° | 60° | 90° | 120° | fully seen |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| detected faces | 3 | 4 | 4 | 4 | 6 | 8 | 6 | 6 |
| sum of face lengths | 0.66 | 0.87 | 1.03 | 1.31 | 1.47 | 1.62 | 1.90 | 1.91–1.92 m |
| visible true boundary | 35% | 52% | 55% | 69% | 81% | 91% | 100% | 100% |
| nearby frontier edges | 4 | 7 | 4 | 5 | 5 | 2 | 1 | 0 |

Once fully seen, the 6 detected faces correspond to the 6 true sides; the true `0.50 m` bottom side is estimated as `0.56 m`. The total is about 11 % above the perimeter, mainly from the enclosing shift and corner end-point displacement.

This example also shows that the frontier is not an extra obstacle surface. While the obstacle is not fully seen, the frontier closes off the unknown side; once it is fully seen, these nearby frontier edges disappear by themselves.

## 18.9 How curved surfaces are represented

The detector always outputs straight faces, so a circle or an ellipse becomes an enclosing polygon. Marching squares first produces a dense, slightly stair-stepped contour around the occupied cells. Douglas--Peucker replaces consecutive arc samples by chords while their deviation stays within the fitting tolerance. The enclosing-shift step then pushes every chord towards free space until all contour samples assigned to it lie on the obstacle side. Adjacent shifted lines are intersected, so the final result looks like a tangent-like polygon outside the detected curve:

```text
              enclosing faces
             ____----____
          __/             \__
        /      detected       \
       |        curve           |
        \                       /
          --__             __--
              ----_____----
```

In experiments with diameters of `20–33 cm` and a map resolution of `2 cm`:

- each curve produces about 7–9 faces;
- the faces lie about 2–4 cm from the true curve;
- the length error of 46 faces is `+3.1 cm` on average, `+6.7 cm` at most.

Re-running the checked-in experiment with six circles / ellipses, 30 LiDAR viewpoints, five scans per viewpoint, 360 rays, `1 cm` range noise, and `2 cm` cells gives `46` physical faces: the six curves are represented by `8, 7, 8, 8, 7, 8` faces. For fully seen curve portions, the face-length error has mean `+3.1 cm`, median absolute error `2.9 cm`, and maximum absolute error `6.7 cm`. Compare geometry statistics across runs. The rendered PNG can differ between environments.

The larger the curvature, the more faces are needed under the same simplification tolerance. A larger tolerance uses fewer, longer chords but requires a larger enclosing shift; a smaller tolerance follows the curve with more, shorter faces. Since the final faces lie on the free-space exterior of the detected curve, they conservatively enclose the detected boundary. This does not imply that unseen portions of the physical object have been reconstructed.

![Curved obstacles represented by enclosing straight faces. The blue dashed curves are ground truth; the detected straight faces and their normals form an outer polygon.](figures/detect_curve_zoom.png)

Reproduce it with:

```bash
cd nav_core
PYTHONPATH=. python scripts/detect_demo.py \
  --seed 0 --polygons 6 --shapes curve --views 30 --scans 5 \
  --range 1.5 --rays 360 --noise 0.01 --res 0.02 --offset 0.124 \
  --out outputs/detect_curve.png
```

## 18.10 How accurate face lengths are

[`detect_demo.py`](../nav_core/scripts/detect_demo.py) simulates a 360-ray LiDAR on random straight-sided polygons, circles and ellipses, and estimates faces with exactly the same `OccupancyGrid` and detector as navigation.

Counting only faces whose true boundary has been fully seen:

| Scenario | faces | mean error | median absolute error | maximum absolute error |
| --- | ---: | ---: | ---: | ---: |
| 6 random polygons, 3 viewpoints | 15 | +1.9 cm | 2.1 cm | 9.4 cm |
| same polygons, 30 viewpoints | 25 | +3.6 cm | 4.5 cm | 12.1 cm |
| circles / ellipses, 30 viewpoints | 46 | +3.1 cm | 2.9 cm | 6.7 cm |

The errors are mostly positive, i.e. faces come out long. This fits the enclosing design, but note: "long" only says the detected boundary is conservatively enclosed; it does not mean unseen obstacle geometry is covered.

Main error sources:

1. **Grid discretization**: the cells an obstacle surface passes through are themselves about one cell thick;
2. **Largest-deviation shift**: the shift of a whole face is set by its outermost contour point, so one outlier can push the whole line out by 1–2 cells;
3. **Sharp corners**: the intersection of shifted lines amplifies the end-point error with the corner angle, more so the sharper the corner;
4. **Shallow-turn merging**: two true sides turning by `<20°` may merge into one longer face;
5. **Residual chamfers**: very sharp corners sometimes still leave a 6–9 cm short diagonal face.

### Closed contour seam fix

Douglas–Peucker must keep the polyline's first point. For a closed contour, that first point may happen to fall in the middle of a straight side, and the same side is then wrongly split into two faces.

Now [`_run_faces`](../nav_core/nav_core/mapping/obstacles.py#L142) first does a rough simplification, finds the real corner with the largest turn, and starts the closed contour at that corner. The regression test `test_closed_outline_does_not_split_a_side_at_its_seam` uses a saved real grid, [`closed_outline_grid.npz`](../nav_core/tests/data/closed_outline_grid.npz). After the fix, the 6-sided polygon above settles at 6 faces once fully observed.

## 18.11 Do not mix up the two kinds of corner detection

The system has two kinds of corner:

| Corner source | What it finds | Use |
| --- | --- | --- |
| `ObstacleMap.corners` | intersections of consecutive faces on the same boundary run | obstacle description, events, visualization |
| `fast_brt.corner.find_corners` | all placed face pairs whose end points touch, come close, or that cross | the local HJ corner update |

The second is broader: it finds neighbours across runs and across obstacle IDs, and also faces that cross internally. So the local update cannot rely on `ObstacleMap.corners` alone.

`convex` / `concave` are both relative to the obstacle geometry:

| Type | Example | Typical leakage of the primitive union |
| --- | --- | --- |
| convex obstacle corner | outside corner of a box | small, about `0.15 turning radius` |
| concave obstacle corner | inside corner of an L-shaped wall; free-space wedge `<180°` | large, up to about `1 turning radius` |

[`corner_concave`](../fast-brt/fast_brt/corner.py#L548) tells the two apart from face geometry; crossing faces count as concave. For corner-window grouping and the local update see [13](13_online_local_update.md) and [16](16_safety_conditions.md).

## 18.12 Reproducing and reading the figures

```bash
cd nav_core
PYTHONPATH=. python scripts/detect_demo.py
PYTHONPATH=. python scripts/detect_demo.py --views 30 --out outputs/detect_demo_full.png
PYTHONPATH=. python scripts/detect_demo.py --shapes curve --views 30 --out outputs/detect_curve.png
PYTHONPATH=. python scripts/detect_demo.py --noise 0.02 --range 0.8 --seed 2
```

`--shapes` can be:

- `poly`: straight-sided random polygons;
- `curve`: circles and ellipses;
- `mixed`: both.

Read the script's three-panel overview in this order:

1. occupancy map, ground-truth objects and LiDAR viewpoints;
2. physical faces, with `estimated / true` lengths and convex ▲ / concave ● corners;
3. C-space obstacle faces and grey dashed frontier edges.

In the zoomed figure, blue dashed lines are the true sides and red lines the detected faces, numbered as in the terminal table:

- [partial observation](figures/detect_partial.png)
- [fully observed polygons](figures/detect_full_zoom.png)
- [curved surfaces](figures/detect_curve_zoom.png)

When debugging obstacle detection in navigation, check in this order:

```text
1. does grid.state() classify cells correctly as UNKNOWN / FREE / OCCUPIED
2. are the physical faces of extract_obstacles(offset=0) reasonable
3. is the C-space expansion of extract_obstacles(offset=r) reasonable
4. does the frontier of boundary_edges(radius=r) match the unknown policy
5. are the ObstacleTracker events only ID / geometry updates, not map classification errors
```

This first separates whether a problem comes from mapping, line fitting, footprint expansion or tracking, instead of blaming everything on "obstacle detection".

## 18.13 A worked walk-through: one obstacle and several obstacles

The conclusions first:

- **The length of a C-space face is the length of its primitive**: the safety filter places one primitive on each C-space face (and each frontier edge); the primitive rectangle's length is `L = ‖b − a‖` (extended symmetrically when shorter than `L_min`), and its BRT is `V₀` translated and rotated, minus a constant that depends only on `L`. The length of a physical face is used only for logs and events.
- **The number of obstacles is set by connectivity, not by the number of objects**: objects that touch or are at most 1 cell apart merge into one obstacle.
- **The safety filter ignores obstacle IDs**: every face enters the primitive union; the local update uses `find_corners` among all faces, including neighbours across obstacles.

All three figures are generated by [`detect_examples.py`](../nav_core/scripts/detect_examples.py) (360-ray LiDAR, 1 cm range noise, 2 cm cells), using the same `OccupancyGrid`, `extract_obstacles` and `boundary_edges` as navigation.

### The pipeline step by step

![detection pipeline](figures/detect_pipeline.png)

From left to right, matching the stages of §18.4:

1. **OccupancyGrid**: white = FREE, black = OCCUPIED, grey = UNKNOWN; a connected patch of black cells is one obstacle (stage A).
2. **contour and labels**: the 0.5 contour of the FREE mask is a dense string of points; each point looks at the nearest non-FREE cell behind it, belonging to an obstacle (purple) or unknown (frontier, orange) (stages B, C). This box has been seen all round, so everything is purple.
3. **simplification**: Douglas–Peucker, `snap_corners`, merging turns `< 20°`, giving a few straight segments (green). They cut into some points (stage D).
4. **enclosing shift**: each segment is pushed towards free space until every point is on its obstacle side, giving the physical faces (red, the numbers are `Face.length`); adding the robot radius `r` gives the C-space faces (dash-dot), on which the primitives are placed (stages E, F and §18.5).

### Example 1: one 0.40 m × 0.20 m box

![example 1](figures/detect_example1_one_box.png)

**(a) Seen once, from the south**: 1 obstacle, 3 physical faces. The whole south side is in view, yet it is estimated as `0.32 m`, with a `0.08 m` diagonal face at each end: the boundary turns into the occlusion shadow at the two corners, and the turning parts are fitted as short faces. Together the three cover x ∈ [−0.23, 0.22], enclosing what was seen. The box's north side and ends have not been seen yet and are closed off by frontier edges (orange).

**(b) After circling it**: 6 faces, while the truth has 4 sides:

| True side | Estimate |
| --- | --- |
| east 0.20 m | 0.24 m |
| west 0.20 m | 0.21 m |
| south 0.40 m | 0.32 + 0.12 m (noise creates a 21° kink, just above the 20° merge threshold) |
| north 0.40 m | 0.39 + 0.10 m (a residual chamfer left at the north-west corner) |

These are exactly the error sources listed in §18.10: faces come out long (enclosing and grid discretization), a kink near the threshold, a residual chamfer. All in the conservative direction, but "one face per true side" does not always hold.

### Example 2: five boxes become three obstacles

![example 2](figures/detect_example2_five_objects.png)

The truth: A (0.30 × 0.30) and B (0.30 × 0.20) touch; C and D (0.20 × 0.20) have a 2 cm gap between them; E (0.20 × 0.20) stands alone. Five viewpoints scan once each:

| Objects | Obstacle | Faces | Notes |
| --- | --- | --- | --- |
| A + B | 2 | 7 | touching, merged into one; where B meets A there is a **concave corner** (green dot) |
| C + D | 1 | 6 | the 2 cm gap ≤ 1 cell is bridged by `bridge=1`; a `0.43 m` face on the west side spans C and D |
| E | 3 | 4 | `0.24–0.26 m`, all truly `0.20 m` |

What this shows:

1. After merging, a face length describes the outline of the merged body (e.g. C + D's `0.43 m`), not a side of a single object; but the outline is what the robot has to avoid anyway, so safety is unaffected.
2. Merging creates concave corners, exactly where the primitive union leaks most and the local update is needed (§18.11).
3. Small objects have larger relative errors: each side of E is 4–6 cm long, about 20–30 % relative, because the bias is a fixed amount measured in cells.

On this map `ObstacleTracker` emits 3 `new` events, one per obstacle.

## 18.14 Algorithm form (for a paper)

### Problem setting

The robot pose is known, and one 2D scan arrives per control period. The goal is to maintain a set of segments `F = {(a_k, b_k, n_k)}` (`n_k` pointing into free space) that is:

1. **enclosing**: every observed obstacle boundary point lies on a segment's obstacle side;
2. **compact**: few segments with stable geometry, ready to carry HJ primitives.

### Algorithm 1: occupancy update (each scan)

```text
Algorithm 1  OccupancyUpdate(grid, pose x_k = (p_k, θ_k), scan Z_k = {(φ_j, r_j)})
 1: for each ray j with r_j ≥ r_min and r_j ≠ NaN do
 2:     u_j ← (cos(θ_k + φ_j), sin(θ_k + φ_j));  ρ_j ← min(r_j, R)
 3:     if r_j < R then H ← H ∪ {cell(p_k + r_j u_j)}                  ▷ hit cell
 4:     P ← P ∪ {cell(p_k + t u_j) : 0 ≤ t < ρ_j − δ/2}                 ▷ traversed cells
 5: P ← P \ H;  drop from P every cell with hits > 0 that no ray passes within γδ of its centre   ▷ graze guard
 6: h_c ← h_c + 1 for c ∈ H;   m_c ← m_c + 1 for c ∈ P
 7: s(c) ← OCC if h_c ≥ τ (h_c + m_c) > 0;  FREE if h_c + m_c > 0;  else UNK      ▷ τ = 0.2
```

This is a known-pose counting model (reflection map): `h / (h + m)` estimates how often a ray is blocked in that cell.

### Algorithm 2: face extraction

```text
Algorithm 2  ExtractFaces(s, offset)                    ▷ offset = 0: physical, = r: C-space
 1: O ← {c : s(c) = OCC};  label ← CC₈(dilate₁(O)) ∩ O        ▷ obstacles = connected occupied components
 2: Γ ← MarchingSquares(1[s = FREE], level 1/2)              ▷ dense boundary polylines (closed or open)
 3: for each q ∈ Γ: ℓ(q) ← label(nearest non-FREE cell to q) ▷ 0 if UNK / outside: frontier
 4: split Γ into maximal runs of constant ℓ; give short 0-runs (≤ g vertices) between equal labels that label
 5: for each run ρ with ℓ(ρ) = i > 0 do
 6:     if ρ is closed then rotate ρ to start at the sharpest vertex of DP(ρ, ε)
 7:     V ← MergeShallow(SnapCorners(DP(ρ, ε)), ψ_min, 2ε)    ▷ a few straight segments
 8:     for each segment k = [v_k, v_k+1] of V do
 9:         n_k ← unit normal of the segment pointing into FREE space
10:         Q_k ← points of ρ whose nearest segment is k
11:         s_k ← max(0, max_{q ∈ Q_k} (q − v_k)·n_k) + offset    ▷ enclosing shift
12:         line_k ← {x : (x − v_k)·n_k = s_k}
13:     a, b ← intersections of consecutive lines; extend the free ends of an open run by offset
14:     emit faces (a_k, b_k, n_k, i) with ‖b_k − a_k‖ ≥ min_len, and a corner where turn ≥ ψ_min
15: return faces, corners
```

Parameters: `ε = 1.5 cells`, `ψ_min = 20°`, `g = 4`, `min_len = 1 cell`. Line 1 corresponds to step 1 of the pipeline figure, lines 2–4 to step 2, lines 6–7 to step 3, lines 8–14 to step 4.

### Algorithm 3: primitive placement

```text
Algorithm 3  PlacePrimitives(C-space faces F_c, frontier edges F_u, V₀)
 1: for each segment f = (a, b, n) ∈ F_c ∪ F_u do
 2:     L ← max(‖b − a‖, L_min);  g_f ← (centre behind the face by half the thickness, heading of b − a)
 3:     V_f(x) ← V₀(g_f⁻¹ x) − shift(L)                        ▷ BRT of a rectangle of length L
 4: V(x) ← min_f V_f(x);  repair V at corners by the stationary local update
```

### Property

> **Proposition (enclosing).** For every observed boundary point `q` of run `ρ` assigned to face `k`, `(q − a_k)·n_k ≤ s_k − offset`: all observed obstacle boundary points lie on the obstacle side of the face's line, and a C-space face keeps an extra margin `offset = r`.

This holds only for the **observed** boundary. Unseen surfaces are in no face; they enter the safety model through the frontier edges (`unknown="occupied"`).

### A paragraph to adapt

> We maintain a known-pose occupancy grid with a counting model: each cell accumulates the number of LiDAR rays that end in it (hits) and that traverse it (passes), and is classified as occupied when the hit ratio exceeds τ = 0.2. Obstacles are the 8-connected components of occupied cells after a one-cell dilation, so touching objects form a single obstacle. We extract the boundary of the free space as the 1/2-level set of the free-cell indicator, label each boundary point by the component of its nearest non-free cell (or as frontier when that cell is unobserved), and fit each obstacle-labelled run with a few straight segments (Douglas–Peucker with tolerance 1.5 cells, corner snapping, and merging of turns below 20°). Each segment is then translated along its free-space normal by the largest deviation of the boundary points it represents, so that every observed boundary point lies on the obstacle side; consecutive translated lines are intersected to obtain the face endpoints. Translating by an additional robot radius r yields configuration-space faces, on each of which we place a primitive whose length equals the face length.
