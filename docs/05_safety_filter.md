# 05 Safety filter: backup filter, witness and 2D primitives

## Can we see strict HJ-CBF feasibility disappearing?

The [study configuration](../nav_core/benchmarks/study.yaml) observes these quantities without changing commands. See [decision and experiments](25_solver_decision.md) and the [60-case warning audit](24_async_repair.md). All margins below use the current scene and physical millimetres. The code converts from model length units for reporting.

For each substep of the filtered proposal, let `z` be its predicted start state and `U` the finite control lattice augmented with the nominal axes. The scene includes the primitive union and any published corner corrections. Define

```text
h           = HJ_margin(z) - margin
best        = max over u in U of h(step(z,u))
target      = (1 - gamma) * h
slack       = best - target
forced_drop = best < h
```

The period log stores the first substep's `h_mm`, the minimum `best_slack_mm` over substeps and whether **any** substep has `forced_drop`. Their extrema need not occur together. A negative slack means the sampled strict constraint already failed. A positive slack can coexist with forced depletion. For example, with `h=10 mm` and `gamma=0.2`, the threshold is 8 mm. A best successor of 9 mm gives 1 mm slack but every candidate loses margin. At 7 mm the strict constraint fails even though the best successor is still nonnegative. The ordinary fallback maximizes the successor margin and counts the failure.

The [monitor](../nav_core/nav_core/safety/feasibility.py) uses the oldest available feasible sample from the last 0.3 s. For positive net depletion `r=(h_old-h_now)/(t_now-t_old)`, it reports `eta_s=h_now/r`. It clears history on missing, negative or strictly infeasible observations. It uses nominal decision periods. This extrapolation includes already observed map jumps and cannot forecast a new obstacle. It estimates loss of margin under the recent trend, not the first time that best slack becomes negative.

| Signal | Interpretation and use |
|---|---|
| `warning` | ETA at most one second on a currently feasible tick. Inspect the approach before the first failure. |
| `stale_warning` | Warning plus any stale window. Check `stale_here` for current XY coverage and compare old/new h at the same state. |
| `warning && forced_drop` | More selective diagnostic for lost control authority. The greedy intervention test worsened arrivals. |
| `best_slack_mm < 0` | Existing sampled infeasibility. Separate a rate violation, a negative successor and an already-negative state. |

The filter checks the current field only. Between decisions, `h_new(x_next) = h_old(x_next) + delta_scene(x_next)`. A negative scene jump can exceed the margin obtained by a strictly feasible command. Use the audit to locate those jumps before changing gamma or adding a buffer. A stale warning alone does not identify which window caused a jump.

---

[19 Simulation commands, baselines and QBot diagnostics](19_simulation_runs.md)

Code: [`nav_core/safety/backup_filter.py`](../nav_core/nav_core/safety/backup_filter.py) (`BackupFilter`, `Scene`, from map to faces) + [`nav_core/safety/witness.py`](../nav_core/nav_core/safety/witness.py) (way-out search). Primitive values come from the offline `V₀`, queried with fast-brt's [`fast_brt/query.py`](../fast-brt/fast_brt/query.py) (pure numpy).

> Moved over from Hu-Hanyang/FaST-BRT on 2026-11-22 (roadmap step 4); formerly called the witness gatekeeper / `FastBrtGatekeeper`. The old repo is no longer used.

The current choice first: the default runs **`MPPI + hj_backup`**. Its HJ part proposes avoidance controls from the reusable primitives; its backup part checks that a committable safe continuation still exists after executing the proposal. `hj` and `hj_cbf` are important research comparisons, but they do not have an equivalent backup certificate.

| mode          | Main role                                                                    | Current claim                                                                     |
| ------------- | ---------------------------------------------------------------------------- | --------------------------------------------------------------------------------- |
| `backup`    | checks the nominal command with the witness gate only                        | geometric backup certificate, but may be too conservative                         |
| `hj`        | classic switch on the HJ value                                               | no full guarantee; sensitive to corner leakage and numerical error                |
| `hj_cbf`    | discrete HJ-CBF condition, changes the nominal command as little as possible | experimental; no full formal guarantee                                            |
| `hj_backup` | HJ proposes, backup has the final say                                        | current default; the certificate comes from the backup, not from the local update |

## 5.1 How safety is defined

The robot drives at constant speed and **cannot stop**. So "safe" cannot mean "can still brake in time"; it can only mean:

> **There always exists a path the robot can keep driving forever without hitting an obstacle.**

The simplest "keep driving forever" is **circling on the smallest circle** (loiter circle): full turn, circling with radius R. That gives the backup filter's rule:

> Accept the nominal command if and only if, after executing it, a **witness** can be found:
> a rollout that keeps the clearance all the way and **ends on a completely free loiter circle**.
>
> If none is found, reject the command and execute the witness verified in the previous period.

Under a static environment, conservative mapping and a robot that does not deviate from its committed plan, this gives **recursive feasibility**: as long as a witness exists at the start, every later step either accepts a new command and commits a new witness, or keeps executing the old one. When a sensor interruption makes the robot stop, the ROS node drops the old commitment and re-certifies from the position where it resumes.

**Safety does not depend on how accurate the HJ value is.** The value only provides candidate controls and speeds up the search; whether a command passes is decided by the geometric check of the witness.

## 5.2 What the backup filter does in one period

`BackupFilter.__call__(x, w_nom, grid)`:

```
1. scene(x, grid)              build this frame's Scene (region + primitives)
2. first call: find a witness at the start; none → RuntimeError (the robot does not start)
3. simulate the nominal 0.2 s   arc_step over n_sub sub-steps, recording the lowest margin
4. find a new witness from the end state
      found     → pass w_nom, store the new witness
      not found → reject, return the first n_sub steps of the stored witness (then keep circling)
5. return n_sub turn rates (physical units)
```

`n_sub = ctrl_dt / sub_dt`, which is `0.2 / 0.05 = 4` for the Burger. So every control period outputs 4 zero-order-hold turn rates.

### Witness search (`witness.find_witness`)

From a given state, a batch of candidate control sequences is **rolled out together**, in priority order (`arc_step` integrates circular arcs exactly):

1. **HJ control**: `ω = w_max · sign(∂V/∂θ)` of the active minimum-value primitive or corrected window (`Scene.hj_control`, closed loop, re-queried every step);
2. constant left turn `+1`, constant right turn `−1`, straight `0`;
3. "straight for k steps, then full turn" (k = 5, 10, 15, …).

With the Burger configuration the horizon is 2.0 model time and `sub_dt = 0.05`, so K = 40 steps: **17 geometric candidates + 1 HJ candidate** in all.

Each rollout must satisfy:

- `margin > clearance` all the way (the margin comes from the scene, see §5.4);
- the **loiter circle** of the end state (tried left and right, 72 sample points) has `margin > clearance` all round.

The first candidate that satisfies both is the witness. If none does, the search returns `None`. The clearance must cover the sampling gaps (`witness_slack`: `dt/2` along an arc, `2R·sin(π/144)` on the circle), otherwise an error is raised.

The B&B search, prefix witnesses and deadline options of the old repo were not carried over (the experiments always used the dive).

## 5.3 2D primitives: one per face, values looked up in the same V₀

### Why they are needed

Solving the HJ value function for the whole scene directly is expensive, and the map changes every period. Instead:

> split the obstacles into **faces**, one primitive per face;
> the value of every primitive is **obtained from the same offline `V₀` by translation and rotation, without re-solving**.

### Standard primitive and length shift

A primitive of length L is a thin rectangle along the local x axis, `|p_x| ≤ L/2, |p_y| ≤ L/(2√α)`, with the **linear encoding**:

```
ℓ_L(p) = max(|p_x|, √α |p_y|) − L/2
```

L appears only as the constant `L/2`, so `V_L = V₀ − L/2` (`V₀` is the kernel for L = 0) holds exactly for any L; with the pose, `V(x) = V₀(g⁻¹x) − L/2`, `g = (c, β)`. The quadratic encoding (`max(p_x², α p_y²) − L²/4`) is kept as an option (`--encoding quadratic` when exporting, and `v0=` to pick the file in the filter) to compare the two encodings; its numerical error is large, see [10 §10.3](10_primitive_alpha_accuracy.md).

### Offline V₀

**Accuracy rule**: primitives that go into the local update must use `accuracy="low"` (the local-update kernel is a first-order scheme; if the two schemes differ, the corrected region spreads over the whole grid). The `medium` `V₀` is more accurate (mean front error 0.036 R in the linear encoding, vs 0.088 R for low) and is used only for point queries, not yet for the local update. The backup filter's safety does not depend on the accuracy of `V₀`; either works.

`V₀` is solved once with odp on mars-14 (fast-brt: `python -m fast_brt export-v0 --config configs/v0_dubins_3d.json`), keeping only the last time slice: linear encoding, `accuracy="low"` (default), 241 × 241 × 60 grid, [−6, 6]², α = 20, BRT, T = 2. The file is about 14 MB; its path is `base_value` in `robots/burger.yaml` (`fast-brt/results/v0/…npz`, not in git). α is fixed by `V₀`. Online there is only interpolation: 40 faces × 2000 states take about 7 ms.

### Inward placement (default)

For a face `(a, b, n)` (n pointing into free space), the rectangle's free-facing side coincides with the face and its thickness is entirely inside the obstacle: `c = (a+b)/2 − n·L/(2√α)`. How far the BRT reaches into free space is set by L alone, and long faces need no cutting ([10 §10.2](10_primitive_alpha_accuracy.md)). `fast_brt.query.PrimitiveV0.place` also does two things:

- **short-face extension**: faces shorter than `l_min = 2·dx·√α` (0.45 R, 4.5 cm on the Burger) are extended symmetrically to `l_min`;
- **long-face thickness cap**: faces longer than `l_ref` (the longest face the reliable part of the V₀ grid can hold, 4 R = 0.4 m) keep their length, but their thickness is capped at `l_ref/√α`, and the middle of the face takes the value at the centre of a face of length `l_ref`. This is exact for the capped rectangle; measured front errors for L = 8 and 16 R equal those for L = 4 R. The quadratic encoding converts from the reference face with `ℓ_q = ℓ_l(ℓ_l + L)` (strictly increasing), which is equally exact in the continuous sense; but its numerical error changes with L (longer faces are more accurate), and the conversion can only inherit the error of the L = 4 R reference face, so long faces are underestimated by about 0.04–0.06 R more than a direct solve (test on an 81 grid, first-order scheme). The linear encoding does not have this problem.

Values within vT of the grid edge are distorted by the boundary condition; points there return the lower bound `min_{reachable range} ℓ` (conservative, and ≥ 0).

The old placement (`placement="centered"`, centred on the face, with `cut=True` cutting faces into pieces of at most `2 h_max √α`) is kept as an option for comparison.

## 5.4 Scene: gluing region and primitives together

The free region of the accumulated map can have holes (free-standing pillars), so `Scene` carries both the region's rings and the primitives:

| Interface              | Source                                                                                             | Role                                               |
| ---------------------- | -------------------------------------------------------------------------------------------------- | -------------------------------------------------- |
| `margin(xy)`         | signed distance to the region boundary; in 3D by default also min'ed with the primitive rectangles | the witness's geometric clearance check            |
| `value(states)`      | **primitives**: `V₀` queries, min over faces                                              | HJ value (used by the`hj` / `hj_backup` modes) |
| `hj_control(states)` | sign of`∂V/∂θ` of the nearest primitive                                                       | HJ candidate                                       |
| `frames`             | primitive rectangles (center, half_len, half_wid, β)                                              | plotting, checks                                   |
| `clearance`, `T`   | 1.5 cells from the profile; horizon                                                                | sampling margin; rollout length                    |

The region is the basic geometry of the witness certificate. The Burger by default also adds the primitive rectangles to `margin`, which only shrinks the accepted area further; the QBot defaults to `rect_margin=False`, because with a large footprint the rectangles are too conservative. The HJ values drive the proposals and the search order.

## 5.5 Key parameters

```python
BackupFilter(profile,
             v0=None,               # PrimitiveV0 or V₀ file; None: the profile's base_value
             unknown="occupied",    # occupied | free
             primitives="faces",    # faces | rings
             placement="inward",    # inward | centered
             cut=False,             # only with centered
             horizon=2.0,           # model time units
             sub_dt=0.05,
             clearance=None,        # default 1.5 cells
             h_max=None,            # with cut: how far each piece may reach out, default 1 cell
             use_hj=True)           # HJ candidate first
```

| Parameter       | Burger value                       | Meaning                                                                                                          |
| --------------- | ---------------------------------- | ---------------------------------------------------------------------------------------------------------------- |
| `clearance`   | 1.5 cells = 3 cm = 0.3 model units | covers the grid-resolution error: the marching-squares level set can lie about 1 cell beyond the true free space |
| `horizon`     | 2.0 model units = 2.0 s            | witness rollout length, K = 40 steps                                                                             |
| loiter radius R | 1 model unit = 0.1 m               | equal to the turning radius                                                                                      |

The two values of `primitives`:

- **`"faces"` (default)**: primitives come from the faces of the obstacle layer (already pushed out by the footprint), plus the frontier edges with `unknown="occupied"`. `filter.obstacles` / `filter.events` carry stable IDs for the leaking-corner work.
- **`"rings"`**: primitives taken directly from the edges of every region ring (the early approach, kept for comparison).

## 5.6 Structural limit: narrow passages are off limits

Free space a loiter circle needs:

```
   circle diameter         2R = 0.2 m
 + body on both sides      2 × 0.124 m
 + clearance margin        ≈ 0.04 m
 ≈ 0.49 m wide
```

In `hj_reach_target`, the gap between obstacle 1 and the north wall is only **0.4 m**. The robot (a circle of radius 0.124 m) needs only 0.25 m, so it would physically fit, but inside there is no room for a loiter circle, the way out is lost, and **the backup filter never lets it in**. The robot then circles outside the entrance until it times out.

This is not a bug; it is the inherent conservatism of the constant-speed model with a loiter terminal set. **The Dubins 4D QBot, which can brake, does not have this problem**: its way out can be "just stop", which needs no room to circle.

Likewise, `unknown="occupied"` needs **the free space of the first scan to hold a loiter circle**, which puts a lower bound on the LiDAR range:

```
range ≳ footprint_radius + 2 × turning radius + margin ≈ 0.36 m (Burger)
```

With a 0.3 m range, all 23 runs of the occluded world end in `init_failed` (the robot does not start, which is a safe way to fail).

## 5.7 Failure states

| State            | Trigger                                                                 | Meaning                                                                   |
| ---------------- | ----------------------------------------------------------------------- | ------------------------------------------------------------------------- |
| `init_failed`  | no witness at the start in the first period (`backup`, `hj_backup`) | the start cannot be certified; the robot does not start                   |
| `filter_error` | the filter raises`RuntimeError` in a later period                     | e.g. the robot ended up outside the region                                |
| `unsupported`  | `NotImplementedError`                                                 | the profile uses dynamics not yet wired in (Dubins 3D / 4D are supported) |

None of these **degrades silently**; the episode stops and records the reason, so "not checked" is never mistaken for "safe".

## 5.8 Four filter modes

Code: `backup` in [`backup_filter.py`](../nav_core/nav_core/safety/backup_filter.py), `hj` and `hj_backup` in [`hj_filter.py`](../nav_core/nav_core/safety/hj_filter.py), `hj_cbf` in [`cbf_filter.py`](../nav_core/nav_core/safety/cbf_filter.py). All four share [`scene.py`](../nav_core/nav_core/safety/scene.py) and are built by `make_filter(profile, kind)`.

| mode          | What it does each period                                                                                                                                                                                         | Safety                                         |
| ------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------- |
| `backup`    | a witness exists after the nominal step → pass; otherwise execute the committed witness                                                                                                                         | guaranteed (geometric)                         |
| `hj`        | predict the n_sub sub-steps of the nominal period; all**distance margins** above `margin` → pass; otherwise execute `u* = w_max·sign(∂V/∂θ)` of the nearest primitive (re-queried every sub-step) | **not guaranteed**                       |
| `hj_backup` | first get this period's candidate from`hj` (nominal or `u*`), then hand it to backup: a witness exists after the candidate → execute it; otherwise execute the committed witness                            | guaranteed (backup as safety net)              |
| `hj_cbf`    | at every sub-step, among a finite set of control candidates, pick the one that meets the discrete barrier condition and is closest to the nominal                                                                | smoother in experiments, but no full guarantee |

**Distance margin** (`Scene.hj_margin`, fast-brt's `PrimitiveV0.margin`): each face's value is first converted back to the linear encoding (quadratic: `z = (√(L²+4V) − L)/2`) and divided by `max(1, √α)`, giving a length. The linear ℓ is √α-Lipschitz in position; under the same control, trajectories from two states that differ only by a translation differ by the same translation, so V is √α-Lipschitz too. A margin d therefore means: every state with the same heading within distance d is outside the BRT. Both encodings mean the same, and `margin` is given in metres.

- `hj` uses only the primitives and **builds no region** (leaving the region does not stop the run; it goes on until a real collision); with `unknown="occupied"` the frontier edges are primitives too. The default `margin = 0` (classic HJ filter).
- `robust=True`: the margin also adds the clearance (1.5 cells) and the sampling gap between sub-steps `(v + v·T·ω_max)·dt/2` (`|∂V/∂θ| ≤ √α·v·T`: under the same control, an initial heading rotated by Δθ gives a trajectory rotated by Δθ). On the Burger that is 3 cm + 7.5 mm.
- `hj_backup` uses a 2 cm margin by default (about 0.2 R). In early Burger experiments, with `margin = 0` the backup always stepped in first and the behaviour was the same as `backup`; only a positive margin lets the HJ proposal act early enough to be noticeable.

Margin sweep in the default Burger world (pursuit, (−0.8, −0.8, 0.2) → (0.7, 0.2)) (`hj`: outcome, interventions, minimum clearance; `hj_backup`: outcome, HJ interventions / backup interventions, minimum clearance):

| margin | `hj`              | `hj` + robust         | `hj_backup`                         | `hj_backup` + robust |
| ------ | ------------------- | ----------------------- | ------------------------------------- | ---------------------- |
| 0      | reached, 8, 1.3 cm  | **collision**, 55 | reached, 0 / 10, 4.3 cm (=`backup`) | reached, 53 / 14       |
| 1 cm   | reached, 33, 1.4 cm | timeout, 117            | reached, 20 / 16                      | timeout, 105 / 12      |
| 2 cm   | reached, 48, 1.3 cm | timeout, 123            | reached, 24 / 17 (default)            | reached, 98 / 7        |
| 5 cm   | timeout, 115        | timeout, 137            | reached, 83 / 19                      | reached, 106 / 10      |
| 10 cm  | timeout, 139        | timeout, 142            | reached, 109 / 9                      | timeout, 132 / 10      |

`hj_backup` had no collisions in this sweep; a larger margin makes HJ step in earlier, and too large a margin causes timeouts. A larger margin **does not make `hj` safe**: it stays in escape mode, and `u*` only avoids the nearest face and gets trapped at corners (diagnosis below).

Batch comparison (`experiments/filter_batch.py --filters backup hj hj_backup --nominals pursuit mppi`, unknown occupied, default `V₀`, default margins, **no corner correction**, robot radius 0.124 m, 2026-11-23); reached / collisions / timeouts, intervention rate in brackets; raw data [`figures/batch_filter_modes.csv`](figures/batch_filter_modes.csv):

| World              | nominal | `backup`          | `hj`                      | `hj_backup` (margin 2 cm) |
| ------------------ | ------- | ------------------- | --------------------------- | --------------------------- |
| hj (26 runs)       | pursuit | 15 / 0 / 11 (0.26)  | 17 /**9** / 0 (0.20)  | 15 / 0 / 11 (0.45)          |
|                    | MPPI    | 15 / 0 / 11 (0.080) | 19 /**7** / 0 (0.029) | 15 / 0 / 11 (0.34)          |
| pillar (28 runs)   | pursuit | 28 / 0 / 0 (0.072)  | 27 /**1** / 0 (0.069) | 28 / 0 / 0 (0.22)           |
|                    | MPPI    | 28 / 0 / 0 (0.015)  | 28 / 0 / 0 (0.003)          | 28 / 0 / 0 (0.19)           |
| occluded (23 runs) | pursuit | 19 / 0 / 4 (0.19)   | 20 /**3** / 0 (0.16)  | 13 / 0 / 10 (0.46)          |
|                    | MPPI    | 17 / 0 / 6 (0.048)  | 22 /**1** / 0 (0.019) | 15 / 0 / 8 (0.34)           |

- **`hj` collides**: in the hj and occluded worlds, and pursuit collides once even in the pillar world (a single free-standing obstacle). It never times out and is the fastest (6–20 ms/step, vs 19–35 ms for backup). This is the case the local update has to fix.
- **Both backup modes recorded zero collisions**: no collisions in any of the three worlds, and about as many arrivals as `backup` (2–6 fewer in the occluded world). Its intervention rate is high (0.19–0.46) because HJ starts avoiding 2 cm outside the BRT, and every HJ escape counts as an intervention.
- For the comparison with corner correction (local update), see [13](13_online_local_update.md) §13.7.

### Why `hj` collides (`experiments/hj_failures.py`)

For each collision of MPPI + `hj` in the hj and occluded worlds, find the period in which the robot **enters the true BRT** (from then on every control collides within T = 2; checked with 315 rollouts: keep w₁ for k steps, then switch to w₂, exact arcs), and look at that state:

| Class                           | Criterion                                                                                                       | margin 0           | margin 0 + robust |
| ------------------------------- | --------------------------------------------------------------------------------------------------------------- | ------------------ | ----------------- |
| **leaking corner**        | `U > 0`, and **every face alone** (only its rectangle) still allows an escape, but together they do not | **9**        | **27**      |
| single face (`V₀` too small) | `U > 0`, but one face alone already allows no escape                                                          | 1 (`U = +0.051`) | 0                 |
| filter already knew             | `U ≤ 0`, the escape came too late                                                                            | 1                  | 1                 |

- When the robot enters the true BRT, `U` is mostly between +0.05 and +1.8 (+0.2 to +2.8 with robust), so the filter thinks it is safe; the collision comes 4–12 periods (0.8–2.4 s) later;
- after entering, "the nearest face" switches between 2–6 faces: the robot is stuck in a corner, and `u*` only avoids the nearest face each time;
- robust keeps `hj` in escape mode earlier and longer, and the failures go from 11 to 28, almost all at corners;
- so the main cause of `hj`'s collisions is **the union `min_i V_i` leaking at corners, plus avoiding only the nearest face**, not the accuracy of `V₀` and not the margin. This is exactly what the local update fixes: re-solve the value near corners, so that `U` becomes negative before the robot enters the true BRT.

"No escape" is checked with a finite set of rollouts, so it is a lower bound (a missed escape counts as no escape); but "every face alone allows an escape" means a concrete escape was found, so that part is reliable.

## 5.9 How far does the backup look ahead?

[BackupFilter](../nav_core/nav_core/safety/backup_filter.py) stores a **specific executable plan**. At startup, `_start` must find one from the measured state or the robot refuses to start. Each period, `_gate` simulates the proposed controls for one period and requires `Scene.margin > clearance` after every sub-step. From the predicted endpoint, `_find` searches for a new continuation. Success replaces the old plan and permits the proposal. Failure executes the first `n_sub` controls of the old plan, shifts it and pads its tail with the terminal action. The next period tries again.

The proposal is the nominal command in `backup` and the output of [HJ switching](../nav_core/nav_core/safety/hj_filter.py) in `hj_backup`. In both, `use_hj=True` also places an HJ candidate first in the witness search. Setting it to false removes that candidate only. Neither search uses MPPI's sampled trajectories. The [witness code](../nav_core/nav_core/safety/witness.py) batches the candidates and takes the first feasible one by priority.

| [SceneFilter defaults](../nav_core/nav_core/safety/scene.py) | Burger        | QBot             |
| ----------------------------------------------------------- | ------------- | ---------------- |
| Control period / physical sub-step                          | 0.20 / 0.05 s | 0.10 / 0.05 s    |
| Proposal length`n_sub`                                    | 4             | 2                |
| Model time unit                                             | 1 s           | 2 s              |
| `horizon / sub_dt` in model units                         | 2 / 0.05      | 2 / 0.025        |
| `K = round(horizon / sub_dt)`                             | 40 (2 s)      | 80 (4 s maximum) |
| Default`clearance` (1.5 cells)                            | 0.03 m        | 0.06 m           |

- **Burger** — HJ feedback at each step, then constant maximum left, maximum right, straight, then straight for 5, 10, …, 35 steps followed by either maximum turn. These 18 plans each need a free terminal circle (left or right, 0.10 m radius, 72 samples per side). A clear 2 s segment ending in a dead end fails.
- **QBot** — All six plans use `a = clip(-v / sub_dt, -a_max, a_max)` in consistent units. Steering uses HJ feedback first, then `[1, -1, 0, 0.5, -0.5] * w_max`. The speed must reach zero within K steps. At 0.8 m/s and 0.5 m/s², straight braking takes 32 steps (1.6 s, 0.64 m). At rest the remaining controls are zero. This also handles reverse motion.

Tune `horizon`, `sub_dt`, `clearance` and `use_hj` through the Python factory below. The sub-step must divide the period and clearance must cover sampling slack. A longer horizon changes the search and cost, with no guaranteed gain. Candidate sets live in `candidate_controls` and `W_BRAKE`. A failed search only rules out the tested plans.

The witness argument assumes a static scene, persistent known free space, accurate state and model tracking, and adequate clearance. Mapping errors, delays and changed obstacles can break those assumptions. The geometric gate may veto a positive HJ proposal, especially when a Burger cannot fit a terminal circle. For evidence on this trade-off see [16 §§16.6–16.8](16_safety_conditions.md).

```python
from nav_core.robots import load_profile
from nav_core.safety import make_filter

gate = make_filter(load_profile("qbot"), "hj_backup", unknown="occupied",
                   placement="inward", horizon=2.0, sub_dt=0.025,
                   clearance=0.06, use_hj=True, corners=False)
assert (gate.n_sub, gate.K) == (2, 80)
```
