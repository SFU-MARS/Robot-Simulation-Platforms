# MPPI and local HJ update

**Can local corner repair reduce collisions on an unknown map?** We compare MPPI alone with three HJ filter families, then switch repair on and off within each family. M4/M5 was the original primary comparison. We added the other contrasts after seeing those results, so they are exploratory and reuse the same test cases.

## 01　Benchmark design

Each robot has 120 frozen start–goal pairs. Nine methods per pair give **2,160 closed-loop simulations**. Methods share the full initial state, goal and LiDAR and MPPI seeds within each pair. We report robots separately because their maps and initial-state distributions differ.

| Parameter | Burger · Dubins 3D | QBot · Dubins 4D |
|---|---|---|
| State / control | (x, y, θ) / ω | (x, y, θ, v) / (a, ω), starts at rest |
| Speed / max turn rate | 0.10 m/s fixed / 1 rad/s | −0.2 to 0.8 m/s / 0.5 rad/s |
| Body / goal radius | 0.124 m / 0.10 m | 0.285 m / 0.20 m |
| LiDAR range / map cell | 0.8 m / 2 cm | 2.0 m / 4 cm |
| Period / filter steps | 200 ms / 4 × 50 ms | 100 ms / 2 × 50 ms |
| Families, 40 pairs each | hj, occluded, gaps | arena, occluded6, gaps |
| Gap widths, 10 pairs each | 0.35, 0.45, 0.55, 0.65 m | 0.70, 0.85, 1.00, 1.20 m |

### How the cases were selected

The master seed is 42. The offline generator checks footprint and goal-disk clearance on the true map, tests connectivity on an inflated grid, then saves a dynamically feasible beam-search trajectory reaching the xy goal within the time limit. The online controller has no access to that path or the true map. Offline reachability does not ensure a feasible initial backup witness.

### What counts as an outcome

Every run starts with an unknown map, static obstacles, 360 LiDAR rays and no added noise. Stop at first sampled contact, entry into the goal disk or 100 s, with contact taking precedence at the same sample. Initialization and runtime errors stay in the denominator. Burger checks contact every 20 ms for plain MPPI and 25 ms with a filter. QBot uses 10 ms throughout. Cross-filter comparisons are subject to this sampling difference.

> **Reading guide**　Page 2 compares the filters. Pages 3–5 explain the local solver and scheduling. Pages 6–8 report timing and navigation outcomes. Page 9 gives reproduction commands and discussion points.

---

## 02　From LiDAR to control

Each period integrates a scan into the cumulative occupancy grid. MPPI proposes a control. The filter builds a scene from that grid and accepts or modifies the proposal. It submits repair windows while constructing the scene. No HJ query enters MPPI sampling.

### One map, two treatments of unknown space

MPPI can explore unknown in-map cells. It computes obstacle distance and grid cost-to-go from detected obstacles. The filters use `unknown=occupied`, adding the free-space frontier as a constraint. M0 has only the planner. Witness methods also check free-region geometry.

MPPI draws 256 sequences of 30 steps at 0.1 s, retaining the previous plan as one sample. J combines running cost-to-go, obstacle penalties and terminal cost-to-go. Weights are proportional to `exp(−(J−Jmin)/0.05)`. The first element of the weighted control sequence is the proposal. Noise scale σ is 0.6. Obstacle cost scales are 3 cm and 8 cm respectively.

| Arm | Action after MPPI | Repair |
|---|---|---|
| M0 | Apply the MPPI proposal directly | Off |
| M1 | Geometric backup without HJ search candidates | Off |
| M2 / M3 | HJ switching, zero threshold | Off / on |
| M4 / M5 | Strict discrete HJ-CBF, γ = 0.2, zero extra margin | Off / on |
| M6 / M7 | HJ switching at 2 cm, then backup validation | Off / on |
| B_hj | Validate MPPI directly, add HJ only to witness search | Off |

### How the decisions differ

**HJ switching** holds the proposal over one predicted control period. If any substep has HJ margin at or below threshold, it regenerates the whole period from the initial state using closed-loop HJ evasion. Otherwise it keeps the proposal.

**HJ-CBF** selects the closest candidate satisfying `h(next) ≥ 0.8 h(now)` at each substep. The grid has nine turn rates and, on QBot, five accelerations, augmented with nominal components. If none pass, select the largest next h and log `cbf_infeasible`. Warnings are observational. No backup intervenes.

**Backup** checks clearance over this period and seeks a safe continuation from its endpoint. On rejection it uses the prior committed plan. Burger searches 40 substeps ending on a free loiter circle. QBot brakes to rest within 80 substeps while testing turns. M1 vs B_hj isolates the search change. B_hj vs M6 isolates the proposal change.

---

## 03　Which corners need a solve?

**Avoiding each face separately may require conflicting controls.** One face may require a left turn and another a right turn from the same state. Taking the minimum of independent values can miss the conflict. A local solve considers the faces under one shared control choice.

### Step 1　Place primitives and find interacting faces

1. Extract faces from detected obstacles with a footprint offset. Rotate, translate and adapt an offline full-state backward reachable tube (BRT) to each 2D segment. Place the rectangle inward with no further cuts. The values retain three or four state dimensions.
2. Enumerate face pairs. Record a candidate point and both indices if free-facing sides intersect, touch or come within 0.3 model length units. This is 3 cm on Burger and 48 cm on QBot. Convex corners are also eligible.
3. Build geometric groups, then remove frontier faces and pairs involving them from each solve. The frontier remains in the primitive query. Skip empty groups and windows whose center differs from the robot by more than `V0.reach + half` in either coordinate.

### Step 2　Group corners into windows

Let the base half-width be H = reach + extra and the usable half-width R = H − edge. Distances below are physical. Merging can enlarge QBot windows.

| Window parameter | Burger | QBot |
|---|---:|---:|
| One model length unit | 0.10 m | 1.60 m |
| Local reach / extra | 0.20 / 0.15 m | 0.96 / 1.28 m |
| Base H / usable R | 0.35 / 0.23 m | 2.24 / 1.28 m |
| Local xy spacing | 0.01 m | 0.08 m |
| Base grid | 71 × 71 × 30 | 57 × 57 × 11 × 30 |
| Geometry reuse tolerance | 0.03 m | 0.06 m |

**Burger · cover**　In enumeration order, a point joins the first group with center within R/2. Recompute the mean center. If no group qualifies, start a new one.

**QBot · cost**　Start with one group per corner. Use the bounding-box center and the larger of H and half the longest box span plus R/2 + edge. Merge the pair with the greatest positive saving in xy nodes, subject to a 2H half-width cap. Repeat until no saving remains. The cost is `(2 ceil(half/dx) + 1)²`.

> **Grouping and priority are separate.** Cost decides which corners share a solve. Both robots submit the resulting windows in generation order to a FIFO worker. There is no distance-based reordering in this study.

---

## 04　Inside a local HJ solve

### Initialize from current geometry

Rebuild `U(z) = minᵢ Vᵢ(z)` and the geometric target ℓ from the current window faces. Burger uses (x,y,θ). QBot stores (x,y,v,θ) in the value grid. The linear encoding uses α = 20. Each grid has 30 headings and QBot adds 11 speed samples.

Seed nodes within the corner reach, in front of at least one face and near a tie between the two geometric values, `|ℓᵢ−ℓⱼ| < 1.5 √α Δx`. Extend across the other state axes and dilate one neighbor layer. Freeze ℓ ≤ 0 and the two outermost xy layers. The previous active mask, where U−V exceeded tolerance, only reorders current first-sweep seeds. Old V is never copied into fresh U.

### What global CFL means

The Courant–Friedrichs–Lewy condition limits explicit step size using grid spacing and maximum propagation speeds. **All nodes of one local window share a step.** It advances PDE pseudo-time, independent of the robot clock. In model units,

```text
3D   Δτ = 0.8 / (v/Δx + v/Δy + ωmax/Δθ)                    ≈ 0.03229
4D   Δτ = 0.8 / (|v|max/Δx + |v|max/Δy + amax/Δv + ωmax/Δθ) ≈ 0.01461
```

Starting at V = U, a first-order Lax–Friedrichs Jacobi sweep applies `Vnew = min(V, ℓ, V + Δτ Hnum)`. Each sweep reads the old field. Nodes changing by more than 10⁻⁴ and their neighbors form the next queue. Stop on an empty queue or after 2,000 sweeps and record convergence. This is solver tolerance, separate from CBF margin. Pointwise local CFL is disabled.

![Local HJ values on Burger 009](figures/repair_slice.png)

*The first local window submitted on Burger 009's first LiDAR scan. This is a state-value slice: hypothetically place the robot at each (x,y) with fixed θ = −36° (down-right). It is neither a trajectory nor a plot of physical obstacle boundaries. This heading was selected for the largest number of sign changes inside the dotted box: 293 nodes satisfy U > 0 and V ≤ 0.*

**Read A → B → C.**

- **A: primitive minimum `U`.** Placed instances `V_i` share the offline primitive `V₀`; the panel shows `U=min_i V_i`. Teal is positive, orange/red negative, near-white near zero; the black solid curve is `U=0`. These colors encode the predicted state-dependent margin, not occupancy labels.
- **B: `V` after local update.** Colors use A's scale. The black dashed curve is the old `U=0` boundary and the solid curve the new `V=0` boundary. Part of the region between the left-hand curves changes from positive to nonpositive, meaning a more pessimistic classification of those states.
- **C: decrease `U−V`.** Light colors mean little change, dark brown a larger decrease. Values can decrease without changing sign, so dark color alone does not label a state safe or unsafe.
- **Dotted rectangle: usable query domain.** PDE computation covers a larger window with padding. C colors only the decrease inside the box; white outside means not shown, not zero decrease. Contours outside the box do not imply that the filter uses all of those values; current query extensions have separate boundary rules.
- **Color units: scaled HJ margin, mm.** The conversion is `1000 × length_unit × value / √α`, not Euclidean robot-to-wall clearance. A/B saturate at ±30 mm and C at 30 mm.

There is no direct HJ or physical ground-truth BRT in this figure. The 293 sign flips establish a numerical classification change, not 293 independently verified corrected errors. Agreement with a joint reference requires a separate comparison; this deliberately selected slice also cannot establish aggregate navigation performance.

---

## 05　Queueing and publication

### Cache, recompute or wait

At each window refresh, first publish due jobs that still have a slot. Match a new window to the nearest unused old slot within half the usable half-width in max norm. Reuse a result if clipped face segments agree within 1.5 map cells.

Submit when the cached geometry is stale and no job is in flight. While waiting, use the last published window or fall back to primitives if none exists. A job may lose its matching slot. A due job also needs a scene refresh before use. The logged `ready_s` is an eligibility time, not a measurement of controller consumption.

### One simulated FIFO worker

```text
begin = max(submit, previous_ready)       wait = begin − submit
service = a P + b N + c                  ready = begin + service
latency = ready − submit                 P = point updates, N = grid nodes
```

P counts repeated updates across sweeps. N counts all state-grid nodes. The coefficients (a,b,c) in seconds are (6.02e−8, 8.63e−8, 0.0069) for Burger and (3.32e−8, 4.28e−7, 0.029) for QBot. A fixed historical fit makes simulated availability independent of machine load.

![First four FIFO jobs for Burger 000](figures/repair_fifo.png)

*Burger 000, first four M5 jobs. Orange dots show submissions, grey bars queue waits and green bars modeled service. On this FIFO clock decision t = 0 corresponds to tick 1 at 0.2 s. Compare elapsed intervals by subtraction.*

### A worked example

Three jobs arrive at 0.2 s. The first grid has 151,230 nodes and requires 5,518,171 point updates, giving 352 ms of modeled service. Jobs two and three wait. Job four arrives at 0.4 s, starts at 1.284 s and becomes eligible at 1.636 s. Its total delay is about 1.236 s. Timing just the solve would miss most of that delay.

Only the interior remaining after removing the edge participates in queries. For linear encoding take the minimum of the current primitive margin and all covering window values divided by √α. Windows return positive infinity outside their usable area. A stale result can still affect control. Fresh active-set initialization only addresses how the new solve starts.

---

## 06　How long does a repair take?

One update means one window solve. A window can cover multiple face pairs and a decision can submit multiple windows. All submitted solves count, including work that never influenced a control. Rows pool windows within each arm. Every duration below is in **milliseconds**.

### Measured work during the concurrent batch

| Arm | Jobs | Mean | p50 | p95 | Sweep p50 | Unconv. |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Burger M3 | 3029 | 458.1 | 423.8 | 774.1 | 416.5 | 0 |
| Burger M5 | 3117 | 454.1 | 419.1 | 768.4 | 412.4 | 0 |
| Burger M7 | 4238 | 460.6 | 418.8 | 789.2 | 412.4 | 0 |
| QBot M3 | 773 | 3,235.5 | 2,839.7 | 6,604.2 | 2,676.4 | 11 |
| QBot M5 | 770 | 3,214.3 | 2,801.8 | 6,380.4 | 2,642.2 | 9 |
| QBot M7 | 846 | 3,239.2 | 2,866.7 | 6,489.7 | 2,698.7 | 14 |

Wall time covers the full solve, including grid initialization and stationary sweeps. Sweep time is a subset. Runs include startup costs and CPU contention from five Burger and seven QBot processes, each using one Numba thread.

### Simulated availability under FIFO

| Arm | Service p50 | Wait p50 | Wait p95 | Total p50 | Total p95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Burger M3 | 393.8 | 369.5 | 2,025.1 | 779.1 | 2,490.6 |
| Burger M5 | 395.1 | 378.2 | 2,192.8 | 784.3 | 2,654.7 |
| Burger M7 | 387.9 | 63.4 | 1,794.2 | 558.2 | 2,257.8 |
| QBot M3 | 2,050.1 | 0.0 | 2,958.6 | 2,114.8 | 5,574.8 |
| QBot M5 | 2,044.1 | 0.0 | 2,749.2 | 2,115.6 | 5,482.6 |
| QBot M7 | 2,051.4 | 0.0 | 3,896.9 | 2,133.5 | 6,131.1 |

Total is submission to modeled eligibility, computed for each job before taking percentiles. Individual percentiles need not add up. No eligibility time measures actual ROS publication.

### Separate single-process timing check

After the batch, we replayed M5 case 000 on one process with one Numba thread. Warmed kernels, three repeats per window, median wall times in job order. **Burger** 186.4 / 191.9 / 196.4 / 190.0 ms. **QBot** 1,234.6 / 1,545.9 / 1,588.6 ms. Repeated fields matched exactly. These seven windows illustrate costs, not a system deadline.

---

## 07　Navigation outcomes by map

Each cell is **arrivals / collisions / timeouts / failed starts**. Each map family has 40 cases, with 120 total per row. No runs were excluded. No runtime or unsupported-mode errors occurred. M5 is highlighted as the prespecified repair arm.

### Burger

| Method | hj | occluded | gaps | All 120 |
| --- | ---: | ---: | ---: | ---: |
| M0 | 27 / 13 / 0 / 0 | 40 / 0 / 0 / 0 | 33 / 7 / 0 / 0 | 100 / 20 / 0 / 0 |
| M1 | 12 / 0 / 26 / 2 | 33 / 0 / 6 / 1 | 20 / 0 / 20 / 0 | 65 / 0 / 52 / 3 |
| M2 | 25 / 15 / 0 / 0 | 40 / 0 / 0 / 0 | 32 / 8 / 0 / 0 | 97 / 23 / 0 / 0 |
| M3 | 36 / 4 / 0 / 0 | 38 / 0 / 2 / 0 | 34 / 6 / 0 / 0 | 108 / 10 / 2 / 0 |
| M4 | 30 / 10 / 0 / 0 | 40 / 0 / 0 / 0 | 33 / 7 / 0 / 0 | 103 / 17 / 0 / 0 |
| M5 | 35 / 5 / 0 / 0 | 40 / 0 / 0 / 0 | 35 / 3 / 2 / 0 | 110 / 8 / 2 / 0 |
| M6 | 12 / 0 / 26 / 2 | 30 / 0 / 9 / 1 | 16 / 0 / 24 / 0 | 58 / 0 / 59 / 3 |
| M7 | 12 / 0 / 26 / 2 | 26 / 0 / 13 / 1 | 11 / 0 / 29 / 0 | 49 / 0 / 68 / 3 |
| B_hj | 12 / 0 / 26 / 2 | 33 / 0 / 6 / 1 | 20 / 0 / 20 / 0 | 65 / 0 / 52 / 3 |

### QBot

| Method | arena | occluded6 | gaps | All 120 |
| --- | ---: | ---: | ---: | ---: |
| M0 | 40 / 0 / 0 / 0 | 39 / 1 / 0 / 0 | 37 / 0 / 3 / 0 | 116 / 1 / 3 / 0 |
| M1 | 40 / 0 / 0 / 0 | 40 / 0 / 0 / 0 | 31 / 0 / 9 / 0 | 111 / 0 / 9 / 0 |
| M2 | 39 / 0 / 1 / 0 | 37 / 1 / 2 / 0 | 29 / 0 / 11 / 0 | 105 / 1 / 14 / 0 |
| M3 | 38 / 0 / 2 / 0 | 37 / 1 / 2 / 0 | 28 / 0 / 12 / 0 | 103 / 1 / 16 / 0 |
| M4 | 38 / 0 / 2 / 0 | 36 / 1 / 3 / 0 | 21 / 0 / 19 / 0 | 95 / 1 / 24 / 0 |
| M5 | 38 / 0 / 2 / 0 | 37 / 0 / 3 / 0 | 21 / 0 / 19 / 0 | 96 / 0 / 24 / 0 |
| M6 | 34 / 0 / 6 / 0 | 28 / 0 / 12 / 0 | 13 / 0 / 27 / 0 | 75 / 0 / 45 / 0 |
| M7 | 32 / 0 / 8 / 0 | 30 / 0 / 10 / 0 | 11 / 0 / 29 / 0 | 73 / 0 / 47 / 0 |
| B_hj | 40 / 0 / 0 / 0 | 40 / 0 / 0 / 0 | 31 / 0 / 9 / 0 | 111 / 0 / 9 / 0 |

**Burger**　Plain MPPI had 20 collisions. Switching alone had 23. Adding repair to switching reduced this to 10, and M5 had the most arrivals (110) with 8 collisions. All four witness arms had zero observed collisions, three failed starts each and at least 52 timeouts each.

**QBot**　Plain MPPI reached 116 goals with one collision. M1 and B_hj each reached 111 with no observed collision, compared with 96 for M5. Under the same witness search, adding the HJ proposal reduced arrivals from 111 to 75. Keep these baselines visible when evaluating generality.

---

## 08　What changes within a pair?

Only repair changes in the first three contrasts per robot. The fourth compares an MPPI proposal to an HJ-screened proposal with the same HJ-assisted witness search. For each outcome the two counts show **before only / after only**. A collision avoided can still end in a timeout.

| Contrast | Arrived | p | Collided | p | Both arrived |
| --- | ---: | ---: | ---: | ---: | ---: |
| Burger M2 → M3 | 4 / 15 | 0.019 | 15 / 2 | 0.002 | 93 |
| Burger M4 → M5 | 3 / 10 | 0.092 | 11 / 2 | 0.022 | 100 |
| Burger M6 → M7 | 12 / 3 | 0.035 | 0 / 0 | 1.000 | 46 |
| Burger B_hj → M6 | 9 / 2 | 0.065 | 0 / 0 | 1.000 | 56 |
| QBot M2 → M3 | 2 / 0 | 0.500 | 0 / 0 | 1.000 | 103 |
| QBot M4 → M5 | 0 / 1 | 1.000 | 1 / 0 | 1.000 | 95 |
| QBot M6 → M7 | 6 / 4 | 0.754 | 0 / 0 | 1.000 | 69 |
| QBot B_hj → M6 | 36 / 0 | <0.001 | 0 / 0 | 1.000 | 75 |

*Two-sided exact McNemar tests use discordant pairs only. With no changes, p is recorded as 1. Values are unadjusted across comparisons. An unchanged outcome does not imply identical trajectories.*

### Two examples from the matched cases

**Burger, M4 → M5**　Ten collisions became arrivals, one became a timeout, two arrivals became collisions (002 and 030) and one became a timeout (100). Six collisions remained. The median time change across 100 joint arrivals was 0 s. Fewer collisions coexisted with a higher strict CBF infeasibility fraction, from 1.76% to 2.66% of attempted substeps.

**QBot 058, occluded6**　MPPI alone, both HJ switching arms and M4 collided. M5 arrived at 26.29 s. M1 and B_hj arrived at 56.46 and 58.37 s. Both HJ-backup arms timed out. This was the only QBot case where M4 and M5 differed in terminal status.

### Why QBot timeouts need separate analysis

M4 and M5 timed out on the same 24 QBot cases. Nineteen came from gaps. Neither arm got 5 cm closer during the last 10 s in any of the 24. In 21, the filter modified at least half the periods during those 10 s. It modified none in 100, 104 and 112. This screens for planner–filter conflict without proving its cause.

> **Evidence boundary**　A decrease in collisions does not prove continuous-time safety. The map changes with each scan, repairs can be stale, candidate search is finite and a solver can reach its sweep cap. The study tests closed-loop behavior under those conditions.

---

## 09　Reproduction and discussion

Use the same V0 assets, initialized submodules and the navigation environment. Choose a new output directory. The original batch used Python 3.10.21 on Apple silicon. Run both robots concurrently to approximate batch load. Run the isolated probe only after both finish.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256
out=outputs/all_filters_repeat
run_matrix() {
  python -m benchmarks.run --robot "$1" --workers "$2" --split test \
    --config benchmarks/study.yaml --out "$out/$1" \
    --methods M0 M1 M2 M3 M4 M5 M6 M7 B_hj
}
run_matrix burger 5 & burger_pid=$!
run_matrix qbot 7 & qbot_pid=$!
wait "$burger_pid" && wait "$qbot_pid"
python -m benchmarks.filter_report "$out"
python -m benchmarks.filter_figures "$out" --out "$out/figures"
python -m benchmarks.window_probe "$out"
```

### Reading the data

Each window is keyed by `robot, id, method, job` in `window_times.csv`. Times in CSV are seconds. Use `tick` to group jobs in one decision. The table also includes xy center, grid shape, face pairs, sweeps, point updates and convergence. `episodes.csv` contains all runs. `outcomes.csv` and `comparisons.csv` include individual gap widths. `timing.csv` and `isolated_windows.csv` give timing summaries and repeated measurements.

The verifier checks all input pairs, logged state transitions, sampled clearances, first terminal events and FIFO accounting. All 480 M4/M5 trajectories and control sequences matched the earlier run exactly. The working tree had uncommitted changes. Source hashes and the frozen configuration identify this run.

### Questions for the desktop run

1. Replay Burger 009 and 002, where M5 respectively avoided and introduced a collision. At what scan did the active constraint change?
2. On QBot, log scan time, queue entry, completion, publication and first use. Can the repair arrive while the robot still has control authority?
3. Keep test outcomes fixed. Evaluate any scheduler or filter change on development cases or a new split.
