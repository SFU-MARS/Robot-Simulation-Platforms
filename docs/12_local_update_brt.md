# 12 The BRT version of the local update: why HJ_local_update had to change

See [46: candidate corners and local windows](46_candidate_windows.md) for the complete implementation: pairing, grouping, three radii, seeds, frozen boundaries, stopping, queries and residual-miss evidence.

> Date: 2026-11-22. Code: HJ_local_update branch `robot-sim` at `843950e`, fast-brt branch `robot-sim` at `dddf771` (neither `main` touched).
> Dynamics: constant-speed Dubins 3D.

This document answers a narrow but essential question: why every step of an avoidance local update must use the BRT recursion, instead of computing a BRS and stitching the time slices together afterwards. It records a basic fix made before the stationary online update; for the current online architecture see [13](13_online_local_update.md).

Shortest explanation: a BRS asks "is the state in the obstacle exactly at the final time", a BRT asks "did it ever hit the obstacle during the whole interval". A thin wall can be passed through before the final time, so avoidance must use the BRT.

**Scope of the mathematics (2026-12-20).** This chapter justifies the BRT recursion for an avoidance objective; it does not prove equivalence of the later stationary online implementation to a full-domain solve. See [13 §13.4–13.5](13_online_local_update.md#134-the-stationary-local-update) for the conditional discrete argument and its implementation limits. The inequality below allows equality: combining BRS time slices can underestimate the BRT, but need not do so in every problem. A single trajectory crossing a thin wall explains why endpoint-only checking is insufficient; proving that a state belongs to the avoid BRT additionally requires showing that **every admissible control** hits an obstacle within the horizon.

## 12.1 Conclusions

1. **Avoidance must use the BRT** (t ∈ [0, T]), not the BRS (t = T). A BRS counts as safe a state that "hits the wall on the way and has passed through it by T". In the accuracy check, the BRS has height **0** right in front of a face ([10 §10.1](10_primitive_alpha_accuracy.md)).
2. **A finished BRS cannot be turned into a BRT afterwards**: the union of the BRSs over time, or replacing only the last slice, can give sets **strictly smaller** than the BRT, an error in the unsafe direction. `min(V, ℓ)` must be part of **the recursion at every time step** (odp's `minVWithV0`).
3. fast-brt's **whole pipeline used to be BRS**: the primitive library, the direct solve and HJ_local_update all used `TargetSetMode "None"`. The pipeline is self-consistent, but it cannot be used for avoidance.
4. Switching to BRT only needs a config change for the primitive library. But **the local update re-solves HJ step by step inside its own region**, so the kernel itself has to change: after every step, take `min(V, V(t=0))`.
5. In the numpy validation, the local update and the direct BRT solve **agree in sign everywhere**: for an L of two lines, the union misclassifies 74 cells, and 0 after the local update.
6. The new behaviour is off by default (`brt=False`, `target_set_mode="brs"`), so the labmate's results on `main` are unaffected.

## 12.2 How BRS and BRT differ

Let `ℓ(x)` be the obstacle's initial value (`ℓ < 0` inside the obstacle), and `ξ(t)` the trajectory from x under control u.

| | Definition | Value |
| --- | --- | --- |
| BRS (t = T) | whatever the control, the state is in the obstacle **exactly at time T** | `V_BRS(x, T) = max_u ℓ(ξ(T))` |
| BRT (t ∈ [0, T]) | whatever the control, the state hits the obstacle **at some time in [0, T]** | `V_BRT(x) = max_u min_{t ≤ T} ℓ(ξ(t))` |

**Example: heading straight at a thin wall.** The primitive is a rectangle of length L and thickness `L/√α`; with L = 1 R and α = 20 the thickness is about 0.22 R. A constant-speed robot heads straight at the wall:
- in the dynamics the obstacle does not stop the robot, so it "passes through" the wall in about 0.22 time units;
- by T (horizon ≥ π/2) the robot is behind the wall, `ℓ(ξ(T)) > 0`;
- so it is **not in the BRS** even though this trajectory hit the wall on the way. To put this initial state in the avoid BRT, one must additionally establish that every admissible control hits an obstacle within the horizon.

This is why the BRS has height 0 right in front of a face. The thinner the primitive, the worse this gets.

## 12.3 Why it cannot be fixed afterwards

A natural idea: we already have the BRS at every time, so take their union (the min over time) to get the BRT; or replace only the last slice. Neither works, because **the quantifiers are in a different order**:

$$
V_{\text{BRT}}(x) = \max_{u}\ \min_{t \le T} \ell(\xi(t)), \qquad
\min_{t \le T} V_{\text{BRS}}(x, t) = \min_{t \le T}\ \max_{u}\ \ell(\xi(t)) \ \ge\ V_{\text{BRT}}(x)
$$

- The left side requires **one control** that avoids the obstacle at all times.
- The right side allows **a different control for each time**: it only requires that "for each fixed t, some control keeps the state out of the obstacle at time t".

The right side is no smaller, so the set stitched from BRSs is a subset of the BRT and may be strictly smaller.

The correct way is to take the min with `ℓ` at **every step** of the HJ recursion, i.e. odp's `TargetSetMode "minVWithV0"`:

$$
V^{k+1} = \min\big(\,V^{k} + \Delta t \cdot H(V^{k}),\ \ \ell\,\big), \qquad V^{0} = \ell
$$

Then the value after each step's min already says "has the state hit the obstacle up to this step", and later steps propagate from there.

## 12.4 How the local update works, and why it had to change too

The pipeline of each fast-brt `compute()` ([09 §9.2](09_fast_brt_integration.md)):

1. **place**: one primitive per obstacle; values come from the library, which stores every time step.
2. **union**: the min over all primitive values gives `result_decomp` (one slice per time step). It is biased towards "safe" compared with the true joint solution: where each primitive alone can be avoided but not all together, it leaks, mostly at corners.
3. **leaking set**: the points where the smallest and second-smallest values meet.
4. **local update**: recompute step by step from t = 0.
   - each step recomputes one HJ step only inside a region: the leaking set plus the neighbours of the points corrected in the previous step;
   - outside the region, the values of `result_decomp` are used directly.

Step 4 is **HJ_local_update's own HJ time step** (numpy version and HeteroCL kernel); it does not call odp's solver. So:

- if the library is a BRT but the local update still advances by BRS steps, **the region computes a BRS**, and we are back at the problem of 12.2;
- values inside and outside the region also disagree: BRT outside, BRS inside, creating spurious differences at the seam. The region grows wherever "the difference > threshold", and these spurious differences make it grow further and further.

This is the same reason the schemes must match: the library uses first order (`accuracy="low"`), and so does the local-update kernel. Even a small difference between the two makes the corrected region spread over the whole grid. **BRT/BRS and the numerical scheme must be exactly the same for the library, the direct solve and the local update.**

## 12.5 Changes

Only one `min` line after each single-point update. `result_decomp[0]` is the min of all primitives' initial values at t = 0, i.e. the combined obstacle `ℓ`.

| Where | Change |
| --- | --- |
| [`numpy_impl/growing_region.py`](../fast-brt/HJ_local_update/numpy_impl/growing_region.py#L66) | `local_update_from_file(..., brt=False)`: `if brt: new_data[index] = min(new_data[index], result_decomp[0][index])` |
| [`hcl_impl/growing_region.py`](../fast-brt/HJ_local_update/hcl_impl/growing_region.py#L159) | `build_local_update_kernel(..., brt=False)`: `if brt: with hcl.if_(V[(0,) + idx] < new[0]): new[0] = V[(0,) + idx]`; `brt` is part of the kernel cache key, so BRS and BRT kernels are cached separately |
| [`compute/hj_solver_wrapper.py`](../fast-brt/HJ_local_update/compute/hj_solver_wrapper.py) | `solve_hj(..., target_set_mode="None")`: can pass `"minVWithV0"`, for the BRT library and direct solve |
| fast-brt [`config.py`](../fast-brt/fast_brt/config.py) | new fields `target_set_mode` (`"brs"` default / `"brt"`) and `local_update_impl` (`"hcl"` default / `"numpy"`), plus `solve_hj_options()` |
| fast-brt [`library.py`](../fast-brt/fast_brt/library.py), [`core/verify.py`](../fast-brt/fast_brt/core/verify.py) | library precompute and direct solve use the same `target_set_mode`; it is recorded in the library's `config.json`, and a BRS library cannot be used as a BRT (raises) |
| fast-brt [`core/local_update.py`](../fast-brt/fast_brt/core/local_update.py#L48) | passes `brt=True` only for BRT, so fast-brt also works with an upstream HJ_local_update without this parameter |

**How to turn it on:**

```python
config = Config.from_json("configs/dubins_3d.json")
config.target_set_mode = "brt"          # BRT for the library, the direct solve and the local update
config.local_update_impl = "numpy"      # optional: no HeteroCL
```

A BRT needs **a re-precomputed library**. Loading an existing BRS library with a BRT config raises an error, so it cannot be misused silently.

## 12.6 Validation at the time

**Done (laptop, numpy version):** Dubins 3D, an L of two lines, compared with "all obstacles together, BRT solved directly" (same first order, BRT):

| | Misclassified cells (sign differs from the direct solution) | Maximum error near the set |
| --- | --- | --- |
| union of primitive BRTs only | 74 | — |
| union + BRT local update | **0** | 2.7e-3 |

The plan at the time was to validate the per-time-slice HeteroCL implementation with these commands:

```bash
cd fast-brt
pytest -m slow -s -k tube                                   # test_avoid_local_update_matches_direct_tube
python experiments/local_update_timing.py                   # brs/brt × 2–4 lines × 3D/4D, timing + comparison with the direct solve
python experiments/local_update_timing.py --impl numpy --dims 3 --lines 2
```

This historical test plan checks three things:
- fewer misclassified cells than the union;
- errors near the set within a threshold;
- total time at most 25 % of the look-back length.

The threshold for BRT misclassified cells was to be set once the first results came in. `local_update_timing.py` also prints the total time relative to the Burger's 0.2 s control period.

## 12.7 How it was resolved later

The main problem then was that the filter wanted `medium` while the local-update kernel was first order only. Now everything uses **linear encoding + `accuracy="low"` + 241 grid**: primitive queries and the local update use the same `V₀`, with no second library to maintain.

The online pipeline did not keep this per-time-slice algorithm either. The current approach assumes the single-face `V₀` has converged and runs a stationary update inside a corner window; this needs only the last slice of `V₀` and supports arbitrary face angles. Details in [13](13_online_local_update.md).

Remaining limits:

- the first-order scheme has numerical diffusion and grid error;
- the stationary window's result is a local approximation, not an end-to-end certificate;
- 4D windows still have noticeable latency;
- sensing and compute deadlines must separately satisfy the conditions in [16](16_safety_conditions.md).
