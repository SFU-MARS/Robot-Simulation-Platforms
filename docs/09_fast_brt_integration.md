# 09 fast-brt integration notes (historical design draft)

> Date: 2026-11-21. fast-brt version: `main@11ebc27` ("new structure"), added as a submodule in `fast-brt/`.
> This is a **historical design draft** from 2026-11-21 recording the interface gaps seen before integration. Many items have since been implemented, so do not read G1–G13 as a list of current defects. For the current call chain see [17](17_code_review_guide.md); for current progress see [11](11_roadmap.md).

## 9.1 The current result first

At the time we needed to migrate between the old `Hu-Hanyang/FaST-BRT` and SFU-MARS `fast-brt`. The migration is done and the old package is no longer a dependency. Today's boundary:

| Where | Current responsibility |
| --- | --- |
| `fast-brt` | offline export of 3D / 4D `V₀`, online numpy queries, primitive placement, stationary corner update |
| `nav_core` | profiles, mapping, nominal controllers, four filter modes, simulation |
| `ros2/fastbrt_nav` | ROS messages, timestamp alignment, timers and visualization |

Items of the original design that are implemented: lightweight import, arbitrary face length, point queries, local windows, 3D / 4D corner correction and the offline V₀ release. Still to be validated: the online deadline, ROS / Gazebo deployment, and the independent benefit of the local update relative to the same certificate.

### What the problem was

The key observation of the original design: for `backup` / `hj_backup`, which carry a backup certificate, the HJ result can be used as a proposal while the final decision still rests with the witness validation. The corner update can therefore finish asynchronously; until its result arrives, the old window or the primitive union is used and the backup fails closed.

This conclusion does not carry over to pure `hj` / `hj_cbf`: they have no backup continuation, so a stale or inaccurate HJ value directly affects safety behaviour. The gap tables below are kept as a historical record, to explain why the current API looks the way it does.

## 9.2 What fast-brt was on 2026-11-21

### What it did

Given a set of obstacles (each a primitive from the library plus a pose), compute **the value function of their union**, and in avoid mode **fix the leaking corners** with HJ_local_update:

```python
brt = FastBRT(Config.from_json("configs/dubins_3d.json"))     # loads the primitive library
result = brt.compute([{"primitive": "line_1m", "center": [0.5, 0.0], "angle": 0.0}, ...])
result.values      # values on the whole grid, time last, index 0 = t=0
```

`compute()` ([`api.py:85`](../fast-brt/fast_brt/api.py#L85)) in four steps:

1. **place**: each obstacle's center is **snapped to a grid cell** ([`api.py:79`](../fast-brt/fast_brt/api.py#L79)); angles that are multiples of π/2 rotate exactly, others interpolate the whole array ([`transforms.py:108`](../fast-brt/fast_brt/core/transforms.py#L108));
2. **union**: take the min;
3. **local update** (avoid mode with ≥ 2 obstacles): `get_leaking_set` finds the points where the smallest and second-smallest values meet, and a HeteroCL kernel corrects them there. The intermediate result is written to a temporary `.npy` file for HJ_local_update ([`local_update.py:42`](../fast-brt/fast_brt/core/local_update.py#L42));
4. **crop** back to the grid.

### Key constraints (all from the code)

| Constraint | Where | Impact |
| --- | --- | --- |
| `import fast_brt` immediately imports odp and HJ_local_update (HeteroCL) | [`config.py:12`](../fast-brt/fast_brt/config.py#L12), `core/hj_local_update.py` | **runs only in the Python 3.8 odp environment**; cannot be imported in the ROS 2 node (Python 3.10 / 3.12) |
| primitives are **named, fixed-length** (e.g. `line_1m`) | `configs/primitives.json` | each length must be precomputed separately |
| only multiples of π/2 are exact; other angles interpolate, about 0.2 s each in 3D and 2 s in 4D, with errors up to 0.16–0.26 | README "Known issues" | our faces have arbitrary angles |
| centers snap to grid cells | [`api.py:79`](../fast-brt/fast_brt/api.py#L79) | position error ≤ half a cell |
| fixed grid centred on the origin; obstacles must lie inside, **touching the grid edge raises an error** | [`api.py:109`](../fast-brt/fast_brt/api.py#L109), [`api.py:114`](../fast-brt/fast_brt/api.py#L114) | unusable when the map is larger than the grid |
| every `compute()` starts from scratch; no obstacle IDs, no cache | [`api.py:85`](../fast-brt/fast_brt/api.py#L85) | full recomputation every period |
| output is the whole grid array | `Result` | we need values and gradients at arbitrary states |
| HJ_local_update is not a package; it is put on `sys.path` via `HJ_LOCAL_UPDATE_PATH` (default `~/Documents/HJ_local_update`) | `core/hj_local_update.py` | the path must be set by hand at deployment |
| x and y need the same, odd number of points; θ points a multiple of 4 | [`config.py:199`](../fast-brt/fast_brt/config.py#L199) | configuration limits |

### Good news

- **units already agree**: the example config uses `v = 1, wMax = 1`, the same dimensionless convention as ours (turning radius = 1);
- **the primitive's mathematical form agrees**: both are `max(α_x x², α_y y²) − L²/4` (quadratic encoding, [`primitive.py:35-38`](../fast-brt/fast_brt/core/primitive.py#L35-L38));
- **Dubins 4D is there** (`x, y, v, θ`, with `aMax / vMin / vMax`), exactly what the QBot needs;
- a clear structure, complete tests, and a well-written README.

## 9.3 What our online navigation needs

Every control period (0.2 s for the Burger):

| Inputs we have | Source |
| --- | --- |
| obstacle **faces**: arbitrary end points `(a, b)`, arbitrary length and angle, already pushed out by the footprint | `extract_obstacles(grid, offset=r)` |
| a **stable obstacle ID** per face and this period's **change events** | `ObstacleTracker` |
| **corner** list (convex / concave) | obstacle layer |
| robot pose, map extent | |

| Outputs the filter needs | Use |
| --- | --- |
| `U(x)`: the combined value at any state | B&B pruning (`search="bnb_U"`), monotonicity diagnostics |
| sign of `∂U/∂θ` (or of the bound primitive) | `hj_switch` candidate control (first candidate of the witness search) |
| `U_s(x)`: the value with remaining horizon s | B&B |

Query volume: each witness search is about 18 candidates × 40 steps, plus loiter-circle samples, i.e. **a batch query of a few thousand points**, not the whole grid.

Scale: maps from 2.1 m (= 21 model units) to 4.2 m (42 units), larger later. But the BRT horizon is 2 model time units, during which the robot moves at most about 2 units, so **only obstacles within a few units of the robot affect the current decision**.

Time budget: the whole decision must finish within 200 ms (currently 15–35 ms).

## 9.4 Key observation: fast-brt can be asynchronous

Our gatekeeper ([05 §5.4](05_safety_filter.md)) separates two things:

| | Depends on | Decides |
| --- | --- | --- |
| `margin(xy)` | **region geometry** (everything outside the detected-free cells is obstacle) | **safety**: whether a witness holds |
| `U`, `hj_switch` | HJ value | **efficiency**: which candidate to try first, which branches B&B prunes |

So an HJ value that is **wrong, slow or stale cannot cause a collision**; it only makes the filter try more candidates or intervene more often. This means:

- fast-brt does not have to return within 200 ms; it can be **event-triggered** and update at a low rate (e.g. only recompute when an obstacle is `new` / `updated`);
- the online filter always uses **the latest available result**, the old one until a new one arrives, or falls back to pure transport (the current approach);
- fast-brt can run **in another process, in another Python environment**, without entering the ROS node at all.

What the local update might bring (to be tested): min-composition leaks at corners (counts states bound to collide as safe), so `hj_switch` gives the wrong escape direction near corners and B&B pruning weakens. With the correction: **better candidates, faster witness search, fewer interventions and timeouts**.

## 9.5 Gap list

Sorted by impact on online use. The "where" column is a suggestion: most changes fit better in fast-brt, because it owns the conventions (time-axis order, θ periodicity, α direction).

| # | Gap | What we need | Suggestion | Where | Effort |
| --- | --- | --- | --- | --- | --- |
| G1 | **every** `fast_brt.*` module needs HeteroCL: `fast_brt/__init__.py` immediately imports `api → config → core/hj_local_update`, so even `fast_brt.core.transforms` cannot be imported (tested) | at least "load library + place + union + query" without HeteroCL | keep her design of "HJ_local_update is imported only in `core/hj_local_update.py`", and only make that one import **lazy, on first call**; leave the other files alone | fast-brt | small |
| G2 | only named fixed-length primitives | arbitrary length L | with the quadratic encoding, length is only a constant shift: **solve the L = 0 kernel `max(α_x x², α_y y²)` once; any L is `V − L²/4`** (exact, no interpolation). Add a `"length"` field to the obstacle input | fast-brt | small |
| G3 | angles other than multiples of π/2 are slow and inaccurate | arbitrary angles | (a) solve one copy per angle for K angles at precompute time (the README mentions this) and pick the nearest angle when placing, leaving only translation; (b) point queries go through transport (see G6), and only the local-update region needs whole arrays | fast-brt | medium |
| G4 | fixed grid; obstacles touching the edge raise an error | a **local window** that follows the robot | `compute(obstacles, origin=robot_xy)`: translate obstacles to window coordinates before snapping; drop obstacles that cannot affect the window; allow obstacles touching the window edge (the edge is handled by the margin anyway) | fast-brt | medium |
| G5 | full recomputation every time | incremental updates | a stateful scene: cache placed arrays and the union by obstacle ID; re-place only changed obstacles; skip the local update if the leaking set did not change | fast-brt | medium |
| G6 | only whole arrays as output | `V`, `∂V/∂θ` at arbitrary states, chosen time slices | `Result.value_at(states, s=None)`, `Result.dtheta_at(states)`: trilinear interpolation handling θ periodicity and the time axis | fast-brt (or our side) | small |
| G7 | same-process calls only | usable from the ROS node (another Python) | `python -m fast_brt serve`: a resident process that loads the library once, takes `{obstacles, origin}` requests and returns arrays (shared memory or socket) | fast-brt | medium |
| G8 | unknown run time | how long it takes at our scale | measure on the odp machine: window ±4 units, 61–121 points per axis, θ 32–60, lookback 2.0, 10–50 obstacles | measurement | small |
| G9 | HJ_local_update relies on a `~/Documents` path | reproducible deployment | a submodule of fast-brt, or a pip-installable package, with a pinned version | fast-brt / HJ_local_update | small |
| G10 | conventions not aligned | an explicit interface convention | see §9.6 | both | small |
| G11 | package name clash | two `fast_brt` packages cannot both be on the path | see the choice in §9.7 | both | depends |
| G12 | `.claude/settings.local.json` was committed (with a `/localhome/cha198/...` local path) | — | add it to `.gitignore` | fast-brt | tiny |
| G13 | odp version not pinned: fast-brt calls `Grid(min, max, dims, pts, pDim)`, while the latest optimized_dp removed `dims` in `689548e` ("Remove dim from grid initializations") | a reproducible environment | state the odp commit (before `689548e`) in the README / pyproject, or switch to the new signature | fast-brt | tiny |

**G2 deserves a note**: both sides' primitives are `max(α_x x², α_y y²) − L²/4`, so length appears only as the constant `L²/4`. The HJ equation carries a constant shift of the terminal cost through exactly (the BRT takes the minimum along trajectories, and subtracting a constant subtracts it from the minimum too), so **one kernel value covers every length**. `Hu-Hanyang/FaST-BRT` did exactly this ("exact length shift"). The only caveat is to leave enough padding for the longest length.

## 9.6 Conventions to align (G10)

| Item | fast-brt now | ours now | Suggestion |
| --- | --- | --- | --- |
| primitive long axis | `alpha = [α_x, α_y]`; the example `[10, 1]` is **long along y, thin along x** | long along local x, `α` acts on y, `α = 20` | pick one: e.g. "at angle = 0 the segment lies along x"; face `(a, b)` → `center = (a+b)/2`, `angle = atan2(b−a)`, `length = ‖b−a‖` |
| aspect ratio | `[10, 1]` → half width = L/(2√10) | `α = 20` → half width = L/(2√20) | unify, or make it a library parameter |
| units | `v = 1, wMax = 1` | dimensionless, turning radius = 1 | already consistent; we handle the physical conversion |
| state order (4D) | `(x, y, v, θ)`, θ is the 4th dimension | the profile says `(x, y, θ, v)` | follow fast-brt; we adapt |
| value sign | avoid: V > 0 is safe | same | already consistent |
| time axis | last dimension, index 0 = t = 0 | `BaseValue.slices[j]`, j = s / slice_dt | use "remaining horizon s" in the query interface |
| coordinate origin | grid centre | world coordinates | converted via the `origin` parameter (G4) |

## 9.7 Package name clash: two choices (G11)

`Hu-Hanyang/FaST-BRT` contains all the code our online filter depends on (`BaseValue`, `WitnessGatekeeper`, `SceneModel`, `certify`), and fast-brt has none of it. Both packages are called `fast_brt`; with both on `sys.path`, whichever comes first wins and the other breaks.

**Option A (recommended): merge into SFU-MARS/fast-brt, in two layers**

```
fast_brt/
  core/, api.py, library.py     # existing: offline precompute + local update (needs odp / HeteroCL)
  online/                       # new: pure numpy, no odp import
    transport.py                #   point queries of the kernel value: V(g⁻¹x) − L²/4 (BaseValue from Hu-Hanyang/FaST-BRT)
    query.py                    #   interpolated queries of a Result (G6)
    scene.py                    #   RegionScene (currently in this repo's nav_core/safety)
    gatekeeper.py, witness.py   #   witness gatekeeper (from Hu-Hanyang/FaST-BRT)
  service.py                    # service mode (G7)
```

Benefits: one package, one convention, one place to maintain. Robot-Sim depends on a single submodule, SFU-MARS/fast-brt. The online process imports only `fast_brt.online` and never touches HeteroCL.

Cost: the online part of Hu-Hanyang/FaST-BRT has to be moved over (not much: the transport in `primitive.py`, `filter/gatekeeper.py`, `filter/scene_model.py`, `certify/witness.py` and their dependencies).

**Option B: keep both packages, rename one**

For example rename Hu-Hanyang/FaST-BRT's package to `fast_brt_online` and keep both as submodules. Small change, but two sets of conventions to maintain, which tend to drift over time.

## 9.8 Proposed overall architecture

```
┌──────────────── ROS 2 node / nav_core (Python 3.10+, pure numpy) ───────────────┐
│                                                                                 │
│  /scan → OccupancyGrid → extract_obstacles → ObstacleTracker ──events──┐        │
│                              │                                         │        │
│                              ▼                                         │        │
│                        region (geometry)                               │        │
│                              │                                         │        │
│  nominal (MPPI) → w_nom → gatekeeper ── margin: region geometry (safety)        │
│                              │      └── U / hj_switch: HJProvider       │        │
│                              ▼               ▲                         │        │
│                           /cmd_vel           │ latest value            │        │
└──────────────────────────────────────────────┼─────────────────────────┼────────┘
                                               │                         │
                                     shared memory / socket (async)      │
                                               │                         ▼
┌──────────────── fast-brt serve (odp environment, Python 3.8 + HeteroCL) ──────────┐
│  cache placed primitives by ID → union → local update (leaking corners) → window  │
└───────────────────────────────────────────────────────────────────────────────────┘
```

- event-triggered: requests only when an obstacle is `new` / `updated` / `merged`;
- the online filter gets values through an `HJProvider`: fast-brt's result when it has arrived, pure transport (the current approach) otherwise; neither affects safety;
- for 4D (QBot), fast-brt provides 4D values, and our side needs a 4D witness (the terminal set can be "stopped", no loiter circle needed).

## 9.9 Refactoring on our side (Robot-Sim)

| # | Content | Notes |
| -- | --- | --- |
| R1 | **`HJProvider` interface** | `RegionScene` computes `U` / `hj_switch` directly from `BaseValue`. Extract an interface `values(states, s)`, `dtheta(states)` with two implementations: `TransportProvider` (current) and `FastBrtProvider` (reads fast-brt results). The gatekeeper and margin stay unchanged |
| R2 | **face → fast-brt obstacle conversion** | `(a, b)` → `{length, center, angle}` per the convention of §9.6, converted to window coordinates, dropping faces that cannot affect the window |
| R3 | **asynchronous client** | subscribe to `ObstacleTracker` events, send requests to the fast-brt service, receive results in the background, with a timeout and a "freshness" flag |
| R4 | **comparison experiment** | on the same worlds, compare transport-only with transport + local update: intervention rate, timeouts, rollouts per witness search, B&B nodes. This is the experiment that shows the value of the local update |

R1 does not depend on any fast-brt change and can come first.

## 9.10 Phased plan

| Phase | Content | Depends on |
| --- | --- | --- |
| **P0** | measure `compute()` at our scale on the odp machine (G8); align conventions (G10); decide the package layout (G11) | discussion |
| **P1** | fast-brt: lightweight import (G1), arbitrary length (G2), point queries (G6), `.gitignore` (G12), odp version (G13), then the `origin` window (G4). Robot-Sim: `HJProvider` (R1), face conversion (R2) | P0 |
| **P2** | fast-brt: service mode (G7), incremental cache (G5). Robot-Sim: asynchronous client (R3), comparison experiment (R4) | P1 |
| **P3** | arbitrary angles (G3); QBot 4D: profile, 4D step for MPPI, 4D witness | P2 |

## 9.11 Reuse-first implementation

Principle: **extend her interfaces instead of building a parallel set**. Leave her files alone as much as possible and make only minimal changes where necessary; put new features in new functions or files that call her existing functions.

| Gap | New / changed | Her code reused |
| --- | --- | --- |
| G1 lightweight import | only `core/hj_local_update.py` changes: wrap the top-level import in a function run on first call | keeps the "HJ_local_update is imported in one place" design; no other file changes |
| G2 arbitrary length | `compute()` obstacles accept an optional `"length"`; after placement, add the constant `(L_lib² − L²)/4` to `values` and `initial` | `place()`, the library and the quadratic form of `primitive_2d` unchanged |
| G4 local window | `compute(obstacles, origin=...)`: subtract `origin` before snapping; `Result` records `origin` | `snap()`, `place()`, `crop()` unchanged |
| G5 incremental cache | extract "place one obstacle" in `compute()` into a method, cached by `(primitive, cells, angle, length)` | `place()`; the local update is called as before |
| G6 point queries | new file `fast_brt/query.py`: `value_at(result, states, t=-1)`, `dtheta_at(...)` | copy how `rotate()` handles θ periodicity (append a copy of the first θ slice, then interpolate with `map_coordinates`) |
| G3 arbitrary angles | add an `angle` parameter to `primitive_2d`; `precompute` solves one copy per angle for K angles | `precompute()`, `solve_hj`, the library format |
| G7 service mode | new file `fast_brt/service.py`, a `serve` subcommand in `cli.py` | `FastBRT`, `Config`, the existing CLI structure |

**What can be tested on a machine without HeteroCL**: after G1, G2 / G4 / G5 / G6 can all be unit-tested with "a fake library built on the spot with `primitive_2d`", without actually solving HJ. Tests that need HJ solves and the local update (her existing `-m slow` tests) still run on the odp machine.

**Suggested first batch** (small changes, no design decisions needed first): G1, G2, G6, G12, G13. G4 needs a discussion with her first about "how to handle obstacles touching the window edge" (she currently raises an error, because values near the edge are unreliable).

## 9.12 Questions for the discussion

1. **Role**: is fast-brt an offline tool, or should it run online? How many seconds does she expect one `compute()` to take at what scale?
2. **Where the local-update time goes**: the HeteroCL kernel is compiled once and cached, right? How long do kernel load + correction take per call? Can the temporary-file step be replaced by passing arrays directly?
3. **Arbitrary length**: does she agree with the `V − L²/4` length shift? Is leaving padding for the longest length a problem?
4. **Arbitrary angles**: "precompute several angles" or "point queries via transport"? Does the local-update region need whole arrays?
5. **Local window**: can the grid move with the robot (`origin` parameter), and can obstacles touching the window edge be kept?
6. **Incremental**: can the leaking set be reused when obstacles have not changed, and can the local update rerun only near the corners that changed?
7. **Conventions**: primitive long axis, value of α, 4D state order: which of the options in §9.6?
8. **Package layout**: option A (merge into fast-brt with online / offline layers) or option B (two packages, one renamed)?
9. **Versions of HJ_local_update and odp**: can HJ_local_update become a submodule of fast-brt or a package? Which odp commit does she use (the version whose `Grid` still takes `dims`)?
10. **4D**: are the QBot's dynamics parameters (`aMax`, `vMin`, `vMax`, `wMax`) settled?
