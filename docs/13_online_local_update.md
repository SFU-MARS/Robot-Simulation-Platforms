# 13 Online leaking-corner local update: the stationary solve

**Initializer ordering:** [49 §9.5](49_theory_first_a1.md) proves the common-grid/operator/boundary single-face construction and isolates spacing, phase, rotation and finite-boundary effects. Absence of rotation, finer primitives or integer spacing ratios do not guarantee `J_h<=U`.

**Speed-boundary option (2026-12-23):** `corner_speed_boundary="constrained"` forwards to the NumPy/Numba/packed 4D stencil through the shared window-solver entry. It removes speed sign-ghost / initializer-dependent dissipation, with one-sided legal speed endpoints; default `"legacy"` is retained. This requires maximizing control and grid speed endpoints matching the dynamics limits. [49 §9.4](49_theory_first_a1.md) separates this correction from actual-V₀ initializer incompatibility and documents full-domain A1 comparisons. This is a PDE change, not a new primitive interpolator.

```python
from nav_core.safety import make_filter

gate = make_filter(profile, "hj_cbf", v0, corners=True,
                   corner_speed_boundary="constrained")
```

**T0/T1/T2 reference validation:** [49](49_theory_first_a1.md) now contains explicit operator/active-set proofs and all 32 static A1 cases with tolerance refinement, plus seven tighter checks. This supports the specified complete-grid discrete theory; the production speed ghost, exported V₀ and finite windows are not certified by these results.

**Current implementation (2026-12-22):** the window initializer is now terminal-capped, `W0=min(U_raw,ell)`, before frozen nodes and 4D bounds are constructed. This repairs the upper ordering, not the unproved lower bound `J<=U_raw`. Historical experiments below retain their original arrays; see [47](47_deployment_correctness.md) for the change and paired regressions.

**Stopping follow-up:** [48](48_stopping_reactivation.md) requires a full unfrozen-grid downward residual check before setting `converged=True`, reactivating missed regions within the total budget. The original initial pass is preserved; during closure, proposals no larger than the activation tolerance are held so every write triggers neighbour checks. The Jacobi formula below describes the proposal; historical results use the older stopping rule.

See [46: candidate corners and local windows](46_candidate_windows.md) for the complete implementation: pairing, grouping, three radii, seeds, frozen boundaries, stopping, queries and residual-miss evidence.

**CFL in plain language.** CFL stands for **Courant–Friedrichs–Lewy condition**. It limits an explicit PDE step so that propagation is compatible with the grid and stencil. In one dimension, `dx=0.05 m`, propagation speed `1 m/s` and CFL factor `0.8` give a step of `0.04 s`; the multidimensional HJ bound below adds the rates along all state axes. The factor `0.8` is dimensionless. Here the step is pseudo-time, not the robot control period or solver wall time. Global CFL uses one conservative step throughout a local window; Local CFL uses state-dependent steps. Neither term specifies the map extent or synchronous/asynchronous execution, and numerical stability is not a closed-loop safety guarantee.

## Local CFL for discussion with collaborators

**Decision for the study.** Keep the global Courant–Friedrichs–Lewy (CFL) step. Retain [Local CFL](../fast-brt/fast_brt/corner_numba.py) as an opt-in acceleration of the stationary solve. See the [closed-loop and tolerance checks](25_solver_decision.md).

### What changes at a grid point?

The time variable here is artificial **pseudo-time**. A sweep moves the numerical field towards stationarity. It does not advance the robot or the simulated LiDAR. Query the newly placed primitive minimum `U_raw`, then initialize with `W0=min(U_raw,ell)` in cold/active_set mode. With the current field held fixed for one Jacobi sweep, a proposed update is

```text
V_i(next) = min(V_i, l_i, V_i + dt_i * F_i(V))
```

Here `l` is the obstacle terminal field. `F` includes the Hamiltonian and the Lax–Friedrichs dissipation. Neighbor values affect the increment. Smaller grid spacing or faster dynamics increase the allowed information transfer per unit of pseudo-time and tighten the explicit step bound.

For the 4D state order `(x, y, v, theta)`, the implemented rates are

```text
s_global = max_abs_v / dx + max_abs_v / dy + a_max / dv + w_max / dtheta
s_i      = |v cos(theta)| / dx + |v sin(theta)| / dy + a_max / dv + w_max / dtheta
dt_global = 0.8 / s_global
dt_i      = 0.8 / s_i
```

In 3D omit acceleration and use the fixed speed. The global rule reserves maximum motion in both XY directions simultaneously. The local rule uses the speed and heading at this state. The table of steps is shared by all XY columns.

For example, QBot in model units has `max_abs_v=1`, `a_max=1.25`, `w_max=1`. With `dx=dy=0.05`, `dv=0.125`, and 30 headings, the global step is approximately 0.01461. A stopped state can use 0.05415. The speed and heading terms for acceleration and turning still matter at rest. A moving state at `v=1, theta=0` uses 0.02301. The physical control period stays 100 ms.

### Why the same stationary condition can yield different arrays

For a positive step and an unchanged stencil, a node stays fixed exactly when `V_i <= l_i` and `F_i(V) >= 0`. This algebra alone establishes neither uniqueness nor convergence to the same array. The implementation only lowers values, clips to the terminal field, uses float32 and activates neighbors only after a sufficiently large decrease. Different step sizes can change when those neighbors are visited. Values skipped at one sweep can affect later updates and interpolation near zero.

Local CFL scales the activation threshold to `tol * dt_i / dt_global`. This compares the same residual rate for unclipped increments in exact arithmetic. It cannot undo clipping, rounding, a changed active set or a sweep limit. No epsilon is added to the safety decision.

For a claim of lossless replacement, check identical geometry, seeds, terminal field, padding and derivative bounds. Compare the full converged arrays, both sign directions in the usable domain, interpolated margins, candidate controls and strict infeasibility. Then hold publication ticks fixed and run closed loop. Equal signs alone do not establish equal actions. The current implementation fails the field equality check. A useful question for collaborators is whether the boundary treatment and stencil admit a comparison argument strong enough to bound the **interpolated** margin error at the stopping tolerance.

---

> Dates: 2026-11-22 / 23, updated 2026-11-29. Status: **wired into Robot-Sim** (`SceneFilter(corners=True)`, three modes sync / delayed / thread); corner leakage is much reduced, but after the Burger's footprint was enlarged, millimetre-level residual leakage is still observed; the ROS run is pending.
> Code: fast-brt `fast_brt/corner.py` (branch `robot-sim`). Dynamics: constant-speed Dubins 3D, model units (v = ω_max = 1, R = 1).

Read §13.1, §13.4 and §13.7 first: they answer "why the method changed", "what the stationary update computes" and "how it plugs into navigation". §13.2–13.6 are the numerical evidence; §13.8–13.9 are progress and the decision log.

The most important claim boundary: the local update fixes the composition error of `min_i V_i` near corners. The corrected value is more conservative than the primitive union, but that does not automatically solve sensing delay, suddenly appearing obstacles, sampled-time control or stale windows. Pure `hj` still has no backup certificate.

```text
independent face BRTs
        ↓  take min
primitive union U               may be too optimistic at corners
        ↓  stationary HJ update in a local window
corrected corner value          replaces only the lower parts inside the window
```

## 13.0 Terms

| Term | Meaning |
| --- | --- |
| R | turning radius v / ω_max; 0.1 m for the Burger. V₀ is solved in model units with v = ω_max = 1, where R = 1; lengths here are in R, multiply by 0.1 m for the Burger (0.01 R = 1 mm) |
| θ | heading, the third dimension of the state (x, y, θ). "θ 30 / 60" is the number of θ points of the corner-window grid (one every 12° / 6°); V₀ itself uses 60 |
| first-order step | one time step of the HJ equation on the grid: left and right derivatives from differences of neighbouring points (first-order ENO), optimal control from the derivative signs, Lax-Friedrichs dissipation, forward Euler: `V_new = V + dt·(H + dissipation)`. First order = only the nearest neighbours, matching odp's `accuracy="low"`, the same scheme as the local update and the low V₀ |
| vectorized | numpy array operations over tens of thousands of points at once instead of a Python loop point by point (the numpy version of HJ_local_update takes 14 µs per point, the vectorized one about 0.05 µs), with bit-identical results |
| frontier | with `unknown="occupied"`, the boundary between known free space and unknown space; primitives are placed on it too |
| corner involving the frontier | at least one of the two intersecting faces is a frontier edge (e.g. a wall meeting the boundary of unknown space). Repairing it keeps `hj` from slipping through a corner into unseen space; the cost is that the frontier moves outward with every scan, so these windows must be re-solved almost every period (about 60 % more re-solves) |

## 13.1 Conclusions

1. **The plan changed**: instead of copying HJ_local_update's "per-time-step local update", we use a **stationary local update**: in a small window near a corner, start from the union `U = min_i V_i` and repeatedly apply one step of the BRT operator `V ← min(ℓ, V + dt·H(V))`, updating only points whose values still change and their neighbours, until convergence. **Only the last slice of V₀ is needed**, no time history, and any corner angle works.
2. The direct solve (all window points, advanced for a fixed time) is kept as the **reference solution**, to check the accuracy of the stationary local update and compare run times.
3. **The ideal discrete argument is conditional**: the common discrete operator must be continuous and monotone, terminal-start full iteration bounded below, and initialization ordered as `J<=U<=ell`; single-face terminal-start fields on the same grid/operator can supply that ordering. Under these conditions, starting from `U` reaches the same stationary limit as starting from the joint terminal field (13.4). Section 13.3 provides evidence for selected Burger cases, not convergence for every dynamics. The current finite windows, interpolation, tolerances and active set do not automatically meet all assumptions; their output cannot be identified unconditionally with the true infinite-horizon joint BRT or a never-collide guarantee.
4. The shared core, a vectorized first-order step, is written and is **bit-identical** to HJ_local_update's `value_change_numpy` (i.e. odp `low`).
5. Risk: the online single-face instances are interpolated and may not satisfy the window scheme's single-face fixed-point conditions; the composition U may also fail F(U) ≤ U (13.5). The iteration only lowers values, so it is never more optimistic than the original primitive union; but this is only the monotonicity of the correction, not a safety proof of the whole navigation system.

## 13.2 Why it changed: HJ_local_update needs the whole time history

HJ_local_update's local update (`numpy_impl/growing_region.py`) **advances time step by time step**: step i recomputes one step in the leaking region from the corrected values of step i−1; outside the region it uses "the union's value at step i". So it needs each face's values at **every time step**, on **the same grid**. This has nothing to do with BRS / BRT; it is the structure of the algorithm.

Using it online has three problems:

| Problem | Details |
| --- | --- |
| time history too large | with the 241 grid and T = 2 about 125 steps, all time slices of one V₀ are about 1.75 GB (only the last slice is exported now, 14 MB) |
| must match the grid exactly | the local update decides where to correct by "differs from the union's value". Faces at arbitrary angles must be rotated by interpolation, and the interpolation error is taken as "needs correction", so the region keeps spreading. Only faces at multiples of 90° with whole-cell translations match exactly |
| speed | the numpy version is a Python loop over points, 14 µs each; one corner's leaking set of thousands to tens of thousands of points × 125 steps = 9–90 s. It also `import heterocl`s at the top of the file, so machines without HeteroCL (laptop, robot) cannot import it |

### For avoidance, the BRT is not the union of the BRSs over time

The lecture formula `V_BRT = min_u min_t ℓ(x(t)) = min_t V_BRS(t)` is about **reach** (the control wants to reach, and the two mins commute). Avoidance is `max_u`:

```
V_BRT = max_u min_t ℓ(x(t))  ≤  min_t max_u ℓ(x(t)) = min_t V_BRS(t)
```

The quantifiers are `∀u ∃t` (whatever the control, it hits at some time) vs `∃t ∀u` (there is one fixed time at which every control is in the obstacle). Example: a wall of thickness ε, heading straight at it from distance h (0 < h < 1 R). The straight trajectory is inside the wall only for t ∈ [h, h + ε]; the full-turn trajectory reaches the wall line only at t = arcsin h > h. For ε < arcsin h − h there is no common time, so the state is in no single BRS, yet it is in the BRT (details in [12](12_local_update_brt.md)). So the correction must use the BRT operator with `min(ℓ, ·)`; it cannot be stitched from BRSs.

## 13.3 Evidence: a single face converges, a corner takes longer

The numpy first-order solver of the old FaST-BRT, 101–121 grids, linear encoding, α = 20:

| Case | T | vs T = 6 (or 8): maximum difference near the zero level set | Points with a different sign |
| --- | --- | --- | --- |
| single face L = 1 R | 1.5 / 2 | 0.019 / **0.0004** | 0 / **0** |
| single face L = 4 R | 1.5 / 2 | 0.083 / **0.003** | 0.038% / **0** |
| L-shaped concave corner (two 6 R faces) | 2 / 3 / 4 | 0.77 / 0.048 / 0.0006 | 0.26% / 0.006% / 0 |

A single face has converged by T = 2 (consistent with the exact solution, where a horizon ≥ π/2 suffices); a concave corner needs T ≈ 4, because escaping from it requires turning around.

## 13.4 The stationary local update

**This is an ideal discrete result, not a certificate for the complete online implementation.** The statement below matches the current Overleaf conditional discrete proposition. Let `S_h` be a common propagation operator, `F(W)=min(ell,S_h(W))`, and `G(W)=min(W,F(W))` the descending operator used in code.

On a fixed finite grid with compatible boundaries, assume F is continuous and order preserving, and full iteration `Z^0=ell, Z^(k+1)=F(Z^k)` is bounded below. Since `Z^1<=ell`, monotonicity makes Z decreasing; its limit J exists and continuity gives `F(J)=J`.

**Conditional conclusion: if `J<=U<=ell`, complete G iteration from U converges to the same J.**

1. Set `W^0=U`. If `W^k>=J`, then `F(W^k)>=F(J)=J`, so `W^(k+1)=min(W^k,F(W^k))>=J`.
2. If `W^k<=Z^k`, then `W^(k+1)<=F(W^k)<=F(Z^k)=Z^(k+1)`.
3. Therefore `J<=W^k<=Z^k` at every step. Since the right side tends to J, the sandwich yields `W^k→J`.

One sufficient initialization is `V_i=F_i^(N_i)(ell_i)`, where `F_i(W)=min(ell_i,S_h(W))` uses the same grid, propagation and compatible boundaries, for any finite `N_i>=0`. From `J<=ell_i`, `J=F(J)<=F_i(J)` and monotonicity, `J<=V_i<=ell_i`, hence `J<=min_i V_i<=ell`. **Fully converged single-face fields are thus a sufficient construction, not a requirement.** In fact, descending terminal-start iteration already gives `F_i(V_i)<=V_i` for finite N_i. Therefore `F(U)<=F_i(U)<=F_i(V_i)<=V_i` for every i, so `F(U)<=U`; the additional descending cap changes no iterate of full F iteration in exact arithmetic.

The older shorthand needs this qualification: an arbitrary single-face fixed point does not alone imply `J<=V_i`. Identify it as the result of compatible terminal-start iteration, or establish that ordering separately. An arbitrary fixed point is not automatically the required BRT reference.

Active-set execution additionally requires initially omitted nodes to satisfy their update conditions and sufficient reactivation after dependency changes. Positive thresholds, frozen nodes, finite windows and sweep caps require separate checks. Without establishing `J<=U<=ell`, `G(W)=W` implies only `F(W)>=W`, not `F(W)=W` or `W=J`. Fixed 4D derivative bounds and ghost boundaries must also preserve comparison. Worked examples and terminal/frozen sign counterexamples are in [46 §17](46_candidate_windows.md#theory-gaps).

The explicit nonnegative-weight reference operator and a proof of fair active-set convergence are now given in [49 §§6–7](49_theory_first_a1.md). For the latter, a descending limit W* above J satisfies `W*<=F(W*)` under continuity and fair reactivation; `W*<=ell` then gives `W*<=F^k(ell)->J`, hence `W*=J`. This uses the same complete domain and compatible boundary. The offline reference deliberately replaces the production speed ghost and is not a certification of that production implementation.

Prototype (L-shaped concave corner, 101² × 48 grid, V_i from the same solver):

| | Result |
| --- | --- |
| points where the union is less safe than the joint BRT (leaking corner) | 2893 (0.59%) |
| stationary local update | converges in 324 sweeps; maximum difference from the joint BRT (T = 8) near the zero level set 0.0001 |
| point updates | 20.5 million, vs 246 million for the direct solve (T = 8), **12× fewer** |

## 13.5 Risk: interpolation can invalidate single-face fixed points and the composition supersolution condition

For the sufficient construction using converged single-face fields, `F_i(V_i)=V_i` implies `F(U)<=U`, without requiring U to be a joint fixed point. The more general result in 13.4 needs initialization ordering `J<=U<=ell`. Interpolating online U from V₀ does not automatically preserve that ordering or the single-face fixed-point property. Residual `U − F(U)` with the real V₀ (linear / low):

| Case | 99th percentile | Maximum |
| --- | --- | --- |
| single face (should be 0, pure interpolation error), dx = 0.05 | 0.022–0.028 | 0.054 |
| single face, dx = 0.1 | 0.026–0.029 | 0.081 |
| near a concave corner (real leakage) | 0.038–0.043 | 0.13–0.20 |

The interpolation error is mostly on the obstacle boundary (V₀ has a kink there, and linear interpolation overshoots), of the same magnitude as the real leakage, so a threshold alone cannot separate them.

- **Established numerical relation**: downward clipping keeps `W≤U`, so the predicted unsafe set cannot shrink at the same grid states. This does not prove containment of the true BRT or fewer closed-loop collisions. The roughly 0.05 extra decrease in the examples is an observed scale, not a general error bound; its scaled margin is not physical clearance or a certified distance.
- **Compute**: the correction might spread along the boundaries of all faces in the window, in the worst case close to the whole window (the same order as the direct solve).
- **Mitigation**: choose the initial region geometrically (the switching surface of the two faces near the corner, i.e. HJ_local_update's leaking set), and block very small changes with a threshold while spreading; measure the point counts and times.

## 13.6 Experiment: L-shaped concave corner, real V₀

Two 3 R faces meeting at the origin (free space in the first quadrant), V₀ = linear / low. Window centred at (1, 1), half width 3.5 R, 60 θ; the reference is a direct solve on the same window with the same step up to T = 4 (the concave corner converges at T ≈ 4); only states in the window's inner part (more than 1.2 R from the edge) and outside the obstacles are counted. The scripts are in the scratchpad (`corner_exp.py`, `corner_cross.py`); the conclusions follow.

**Against the reference with the same dx** (less safe = the result says safe, the reference says in the BRT):

| dx | Method | Less-safe points | Maximum difference near the zero level set | Point updates | Time |
| --- | --- | --- | --- | --- | --- |
| 0.1 | union U | **1852** | 5.19 | — | — |
| 0.1 | stationary, threshold 1e-3 | 0–2 | 0.02 | 5 M | 0.2 s |
| 0.1 | **stationary, threshold 1e-4** | **0** | 0.002 | 8 M | **0.3 s** |
| 0.1 | stationary, threshold 1e-2 | about 500 | 0.19–0.29 | 2.4 M | 0.1 s |
| 0.1 | direct solve T = 4 | — | — | 45 M | 1.4 s |
| 0.05 | union U | **8261** | 5.5 | — | — |
| 0.05 | stationary, threshold 1e-3 | 332–369 | 0.03 | 21 M | 1.0 s |
| 0.05 | **stationary, threshold 1e-4** | **44** | 0.003 | 32 M | **1.4 s** |
| 0.05 | direct solve T = 4 | — | — | 296 M | 9.5 s |

**Against the more accurate dx = 0.05 reference** (online use: `min(U, window value)`, the window value interpolated onto the fine grid):

| Method | Less-safe points | Worst difference (as a distance) |
| --- | --- | --- |
| union U | 8261 | 0.985 R (about 10 cm) |
| stationary, dx = 0.1 | 826 | **0.024 R** (2.4 mm) |
| stationary, dx = 0.05 | 44 | about 0.001 R |

- The stationary local update shrinks the concave-corner leakage from about 10 cm to millimetres, with 6–9× fewer point updates than the direct solve.
- The interpolation risk is not serious in practice: starting from the residual (including interpolation error) or from the geometric start gives almost the same point counts and accuracy, and the correction does not spread over the whole window.
- The threshold has to shrink with dt: 1e-4 is enough for both dx; 1e-2 is too coarse.
- The 2.4 mm left at dx = 0.1 is the resolution error of the window grid itself, smaller than the 3 cm clearance. Online the default is dx = 0.1 (0.3 s per corner), with dx adjustable.

## 13.7 Wiring into Robot-Sim: corner windows

Code: `find_corners`, `corner_windows`, `solve_window`, `CornerWindow` in fast-brt `fast_brt/corner.py`; Robot-Sim `nav_core/safety/scene.py` (`SceneFilter(corners=True, ...)`).

- **Finding corners**: the placed faces (including frontier edges) are compared pairwise; if their free-facing sides come within 0.3 R, that is a corner. Nearby corners share a window (half width reach + 1.5 R, usable part shrunk by another 1.2 R).
- **Correction**: inside the window, U = the min of these faces' values from V₀, ℓ = the min of their rectangles; the stationary update starts from the switching band of the two faces near the corner (HJ_local_update's leaking set).
- **Only the free side is corrected**: rectangle interiors (ℓ ≤ 0) are frozen, which separates the front of a face from its back. The backs of the two thin rectangles of a convex obstacle corner enclose a "notch" that is inside the obstacle in the real world and needs no correction.
- **Never raise a value**: every update takes `min(old, new)`. In theory U already satisfies F(U) ≤ U, but with an interpolated U or not fully converged single-face values, a few points can have F(U) > U, and raising them is the unsafe direction. With this, accuracy and speed improve at concave and 60° corners (table below).
- **Use**: `Scene.value`, `hj_margin`, `hj_control` take `min(union, corrected value)` in the usable part of a window; where the corrected value is lower, u* uses the window's ∂V/∂θ. All four filters can read the corrected values, but they benefit differently: `hj` / `hj_cbf` depend on them directly, while for `backup` / `hj_backup` the witness certificate still has the final say.
- **Local solves, reuse and warm starts.** Nearby windows match slots by centre. Reuse checks sampled distances in both directions between clipped segments. The current default `corner_reuse` is 1.5 map cells. New navigation solves prioritize previous activity on fresh U. The historical `value` mode starts from `min(U, interpolated previous window)`. Accumulating scans guarantees neither nested fitted rectangles nor an upper bound on the new solution. See the [three counterexamples](22_warm_start.md).

Free-side accuracy (against the dx = 0.05 direct solve, worst difference as a distance):

| Corner | union | corrected, θ 60 | corrected, θ 30 | per window (θ 60 / 30) |
| --- | --- | --- | --- | --- |
| concave L | 0.985 R | 0.009 R | 0.044 R | 0.59 s / 0.34 s |
| convex | 0.148 R | 0.009 R | 0.035 R | 0.59 s / 0.36 s |
| 60° concave | 1.156 R | 0.011 R | 0.028 R | 0.52 s / 0.29 s |

**The dangerous case is the concave corner** (the union leaks about 1 R); convex corners leak only 0.15 R.

Closed loop (hj_reach_target run 10, MPPI + `hj`, which used to collide in the concave corner between the west wall and obstacle 1): with the correction it **reaches the goal safely**, minimum clearance 1.5 cm. Cost (207 periods):

| Setting | Window re-solves | Total time | Mean per period |
| --- | --- | --- | --- |
| all corners, θ 60, cold start | 256 | 182 s | 0.88 s |
| all corners, θ 60, warm start | 256 (216 warm starts) | 105 s | 0.51 s |
| all corners, θ 30, warm start | 264 | 56 s | 0.27 s |
| only corners between obstacle faces + 5 cm tolerance + θ 30 + warm start | 58 | 15 s | 0.075 s |

Re-solves are frequent because the map changes every period, especially the frontier, which advances with every scan. Each re-solve needs a few hundred sweeps to propagate the change, about 1.4 ms per sweep, close to the limit of numpy vectorization. Online (0.2 s per period) this needs **asynchronous** computation: until a solve is ready, use the previous window (or the union only), with the backup as the safety net.

### Batch (MPPI + `hj`, unknown occupied, corner correction θ 30, robot radius 0.105 m, 2026-11-23)

`experiments/filter_batch.py --filters hj --worlds hj occluded --corners --corner-theta 30` (frontier corners were still corrected then). Reached / collisions / timeouts (numbers after the radius change to 0.124 m are at the end of this section):

| World | uncorrected | corrected | Minimum clearance | Corner-correction cost |
| --- | --- | --- | --- | --- |
| hj_reach_target (27 runs) | 20 / **7** / 0 | **25 / 0** / 2 | 1.2 cm | 192 ms per step (3684 window re-solves) |
| occluded (23 runs) | 19 / **4** / 0 | 19 / **2** / 2 | −0.1 cm | 516 ms per step (8973) |

- All collisions in the hj world are gone; arrivals rise from 20 to 25, more than `backup`'s 16: `hj` does not need a loiter circle, so it can enter the 0.4 m gap.
- Two collisions remain in the occluded world, **neither of them a leaking corner** (`hj_failures.py --worlds occluded --corners --corner-theta 30 --verbose`):
  - run 13: U jumps from +0.24 to −0.56 within one period, and the nearest face becomes a newly appeared face that alone allows no escape: when the obstacle appeared, the robot was already inside its BRT (the "box behind a screen" the occluded world was designed for);
  - run 16: the robot spends a long time in a region with U ≈ −1.3, where in the real world it could still escape (the corrected value is conservative here, possibly because of frontier treated as obstacle); classic `hj` inside U < 0 just turns hard by u*, and while avoiding face 1 it hits faces 9 and 10;
  - both are limits of the classic `hj` filter itself (no lead time for suddenly appearing obstacles, no safe recovery after entering the BRT), which is exactly why `hj_backup` adds the backup.
- The cost is too high: 0.2–0.5 s per step when synchronous, longer than the control period. Re-solves are frequent because the map (especially the frontier) changes every period.

### Asynchronous (2026-11-23, the user confirmed going asynchronous)

`SceneFilter(corners=True, corner_mode=...)`: each corner has a "slot" holding the latest solved window and at most one solve in progress. Every period: first move finished solves into their slots; when a window's faces have moved more than `corner_reuse` relative to the slot's solution and no solve is in progress, submit a new one (warm-started from the old solution); this period uses whatever solution the slot has (possibly stale), or the union only.

| `corner_mode` | Use | When a new solution becomes usable |
| --- | --- | --- |
| `sync` | comparison | solved and used immediately |
| `delayed` | **simulation** (reproducible) | solved immediately, but used only after the measured (or modelled) solve time has passed in simulated time; solves queue on one simulated background worker |
| `thread` | **online / ROS** | once the background thread has finished |

Until the new solution is in use, `hj` may leak slightly more than the synchronous version (a stale window does not include the part of the corner that just grew); for `hj_backup` and `backup` safety is still guaranteed by the backup.

### Asynchronous + whether to correct frontier corners (robot radius 0.105 m, 2026-11-23)

`filter_batch.py --filters hj hj_backup --worlds hj occluded --corners --corner-mode delayed [--corner-frontier]`, θ 30, MPPI, unknown occupied. Reached / collisions / timeouts, intervention rate in brackets; the last value is the mean corner-computation time per step:

| World | filter | uncorrected | sync, with frontier | delayed, with frontier | **delayed, obstacle faces only** |
| --- | --- | --- | --- | --- | --- |
| hj (27 runs) | `hj` | 20 / **7** / 0 | 25 / 0 / 2, 192 ms | 25 / 0 / 2, 117 ms | **25 / 0 / 2, 90 ms** |
| occluded (23 runs) | `hj` | 19 / **4** / 0 | 19 / 2 / 2, 516 ms | 20 / 1 / 2, 192 ms | **21 / 1 / 1, 131 ms** |
| hj (27 runs) | `hj_backup` | 16 / 0 / 11 (0.29) | — | 16 / 0 / 11 (0.41), 70 ms | **16 / 0 / 11 (0.42), 55 ms** |
| occluded (23 runs) | `hj_backup` | 14 / 0 / 9 (0.37) | — | 13 / 0 / 10 (0.41), 125 ms | **13 / 0 / 10 (0.40), 85 ms** |

- **Correcting frontier corners or not makes no safety difference** (identical collision counts); not correcting saves 23–32 % of the computation, with the same or one more arrival. **The default now corrects only corners between obstacle faces** (`corner_frontier=False`); correcting frontier corners stays as an option, to be compared again in worlds with shorter range and more occlusion.
- **delayed (latency counted honestly) is as safe as sync**. delayed re-solves far less (1582 vs 3684): until a solve is ready the old window is kept, and a corner whose geometry changed again in the meantime is solved only once more. Corner computation takes about 0.09–0.13 s per step: one background thread online would be busy about half the time, which is feasible.
- With corner correction, `hj_backup` keeps the same safety and arrivals (0 collisions anyway), with more HJ interventions (0.29 → 0.41): the corner values are more accurate and more conservative, so HJ avoids earlier.
- The one remaining `hj` collision is the same as diagnosed before: a limit of classic `hj`, not a leaking corner.

### Rerun after changing the robot radius to 0.124 m (2026-11-23)

The Burger's pose is at the wheel-axle centre, and the base's rear corners are 0.1237 m from it, so `footprint_radius` went from 0.105 to 0.124 (a circle enclosing the whole robot). All batches were rerun; raw data [`figures/batch_hj_corners.csv`](figures/batch_hj_corners.csv) (sync), [`figures/batch_corners_delayed.csv`](figures/batch_corners_delayed.csv) (delayed). One start in the hj world is too close to a wall and was filtered out, leaving 26 runs. MPPI, unknown occupied, θ 30, reached / collisions / timeouts (intervention rate), then the mean corner-computation time per step:

| World | filter | uncorrected | sync, obstacle faces only | delayed, with frontier | **delayed, obstacle faces only** |
| --- | --- | --- | --- | --- | --- |
| hj (26 runs) | `hj` | 19 / **7** / 0 | 22 / **2** / 2, 139 ms | 22 / **2** / 2, 123 ms | **22 / 2 / 2, 90 ms** |
| occluded (23 runs) | `hj` | 22 / **1** / 0 | 20 / 0 / 3, 228 ms | 19 / 0 / 4, 189 ms | **20 / 0 / 3, 118 ms** |
| hj (26 runs) | `hj_backup` | 15 / 0 / 11 (0.34) | — | 15 / 0 / 11 (0.43), 74 ms | **15 / 0 / 11 (0.43), 55 ms** |
| occluded (23 runs) | `hj_backup` | 15 / 0 / 8 (0.34) | — | 9 / 0 / 14 (0.41), 141 ms | **12 / 0 / 11 (0.41), 77 ms** |

- **`hj_backup` still has 0 collisions in every setting**; not correcting frontier corners is still cheaper with more arrivals, so the default stays.
- **`hj` with the correction collides twice again in the hj world** (0 with radius 0.105). `hj_failures.py --worlds hj --corners --corner-theta 30 --verbose` classifies both as leaking corners, but the leaks are tiny: in the period the robot enters the true BRT, the corrected U is only +0.121 and +0.052 (model units, i.e. 5–12 mm), and turns negative in the next period, too late for classic `hj`. This is the same magnitude as the corner-window grid (1 cm) and the mapping grid (2 cm); with the larger radius the passages are narrower and the robot hugs corners more often, so the earlier 0 was a close call.
- **A margin is not free** (`filter_batch.py --filters hj --worlds hj pillar occluded --corners --corner-mode delayed --margin 0.02`): hj world 24 / 0 / 2, pillar 26 / 0 / 2, occluded 12 / **1** / 10. The margin puts `hj` into escape mode earlier (intervention rate 0.41–0.46), it gets trapped near the corners of the occluded world, times out more often, and collides once more (with a 1 cm margin the hj world has no collisions, the occluded world 2). So `hj`'s default margin stays 0: classic `hj` has no margin for millimetre-level numerical error and no safe recovery, which is exactly why `hj_backup` adds the backup.

### Re-solve rules (2026-11-23)

With frontier corners not corrected (the default), frontier faces no longer enter the windows (neither the solve nor the reuse check looks at them; they stay in the union); the reuse check compares the geometry clipped to the window (Hausdorff distance), with a default tolerance of 1.5 map cells (3 cm on the Burger). 3D window solves dropped 2–4.6×; batch results and discussion in [16](16_safety_conditions.md) §16.5.

## 13.8 Plan and progress

| # | Content | Status |
| --- | --- | --- |
| 1 | vectorized first-order step `fast_brt.corner.Stepper` (arbitrary point sets, extrapolation beyond the window edge, θ periodic) | ✅ bit-identical to `value_change_numpy` (3006 points including the boundary, both uMode max / min) |
| 2 | stationary local update `stationary_update`: residual (or geometric) initial region + threshold spreading | ✅ validated on the L-shaped concave corner (13.6), threshold 1e-4 |
| 3 | direct-solve reference `direct_solve`: same step, advanced to T ≥ 4; compare accuracy, point counts and time with 2 | ✅ 13.6 |
| 4 | ✅ Robot-Sim: windows per corner (default dx = 0.1), `U = min(union, corrected value)` in a window, `hj_margin` / `hj_control` use the corrected value; reuse by geometric tolerance, warm start, asynchronous (13.7) | ✅ sync / delayed / thread |
| 5 | closed loop: `hj`'s leaking-corner collisions should disappear; `hj_backup` intervenes more accurately; cost | ✅ radius 0.105: hj world 7 → 0, occluded 4 → 1 (the rest are not corners); radius 0.124: hj 7 → 2 (millimetre residual leaks), occluded 1 → 0; asynchronous is feasible |
| 6 | run the `thread` mode in the ROS node ([14](14_ros2_desktop_test.md)); defaults: on for `hj`, off for `hj_backup` | pending desktop run / ✅ |

## 13.9 Decision log

- 2026-12-01: four new optional settings for corner windows (default behaviour unchanged): cost-based window merging, convex / concave classification (concave only, or convex last), queueing by time to reach, and a modelled solve time for `delayed`. On the QBot, cost-based merging cuts waiting 8–10×; details in [16 §16.9](16_safety_conditions.md). The same day the closed-outline seam was fixed ([18 §18.10](18_obstacle_detection.md)), and the Burger experiments of 16.6 and 16.8 were rerun with the modelled solve time: conclusions unchanged, fewer collisions with the correction under pursuit (`hj_cbf` 48 → 12, `hj` 35 → 15); `hj_backup`'s rejection rate in the occluded world still halves, but is no longer significant (p = 0.12). The 11-29 numbers in the next entry are superseded by this one.
- 2026-11-29: **fixed a corner-detection bug** (found in code review). `find_corners` used to compute only "end point of one segment to the other segment" distances, so when two faces crossed inside their segments (an X, or a T where one passes through the other) it returned an end-point distance instead of 0, and above `gap = 0.3` the pair was not a corner. Faces are pushed out by the robot radius and extended at their ends, so at concave corners two faces often cross each other by 0.1–0.2 m: e.g. at the inside corner of the room in the pillar world, the faces' end points are 1–2 model units apart, and **this concave corner was never corrected**. Now the code first checks whether the two segments intersect (the intersection is the corner point), and only otherwise computes end-point distances; test `test_corners_of_crossing_faces`. Counted over Burger episodes run with `backup` (6 per world), the missed corner pairs were 0.04 per period in the hj world (4 % of periods), 0.70 in pillar (66 %), 1.14 in occluded (70 %), 0.04–0.14 in the gap worlds; on the QBot only the occluded world had them (45 % of periods), all just above `gap` (0.31), and 4D does not correct corners by default. The corner-correction runs of the Burger in 16.6 and 16.8 were rerun (uncorrected runs reproduced episode by episode): conclusions unchanged, numbers changed slightly, mostly for the better. `hj_cbf` + MPPI is still 18 → 0; pursuit collisions `hj_cbf` 48 → 16 (was 21), `hj` 35 → 20 (was 22); `hj_cbf` + MPPI arrivals 81 (was 82); `hj_backup`'s rejection rate drops more in the occluded world (0.067 → 0.023, was 0.029), arrivals still do not improve. The re-solve-rule batch at the end compares the old and new reuse rules, is from before the fix, and was not rerun.
- 2026-11-23: corner windows default to 30 θ points (30 in simulation for now: worst error about 4 mm, within the clearance, twice as fast as 60); `corner_theta=None` uses V₀'s 60. Whether to correct corners involving the frontier: see the next entry.
- 2026-11-23: `hj` corrects corners by default (its safety depends on it entirely), `hj_backup` does not (safety unchanged, only more interventions); the ROS node defaults to `corner_mode="thread"`.
- 2026-11-23: after the Burger radius changed to 0.124 m, `hj` + corner correction collides twice in the hj world (the corrected value leaks only 5–12 mm). Margins of 1 / 2 cm were tried: the hj world stops colliding, but the occluded world gets more timeouts and collisions, so `hj`'s default margin stays 0, recorded as a limit of classic `hj`; use `hj_backup` for a safety guarantee.
- 2026-11-23: asynchronous computation for online speed (`corner_mode`: sync / delayed / thread).
- 2026-11-23: comparing correcting frontier corners or not showed no safety difference and 23–32 % less computation without them, so by default only corners between obstacle faces are corrected (the user already felt re-solving with every scan was too expensive).
- 2026-11-22: the user confirmed "do the direct solve first, then the local update"; in the following discussion about the time history, the user proposed "assume the primitive BRTs have converged", which led to the stationary local update (only the last slice of V₀), with the direct solve as the reference.
