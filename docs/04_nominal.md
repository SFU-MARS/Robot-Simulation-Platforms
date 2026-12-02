# 04 Nominal controller

Code: [`nav_core/nominal/`](../nav_core/nav_core/nominal/)

The current default nominal controller is `mppi`. `pursuit` is kept mainly as an easy-to-understand baseline and as a stress test for the safety filter. Neither gives a safety guarantee.

## 4.1 Role

The nominal controller only **drives to the goal** and gives **no safety guarantee at all**. Obstacle avoidance is entirely the safety filter's job.

Common interface:

```python
w = nominal.control(x, goal, grid)    # x = (x, y, theta), returns a turn rate (rad/s)
nominal = make_nominal(profile, "pursuit" | "mppi")
```

The benefit of this split is that the filter's intervention rate has a direct meaning: the better the nominal controller, the less the filter has to step in.

> FaST-BRT has its own `filter/nominal.py` (pursuit + 3D MPPI); that is the frozen version for the paper's E16/E17 experiments. The nominal controllers of this repo are a separate copy, because the 4D / 6D robots will need them too, and the dependency may only point from this repo to FaST-BRT.

## 4.2 Pursuit

Code: [`pursuit.py`](../nav_core/nav_core/nominal/pursuit.py)

The simplest controller: **always point the heading at the goal**.

```python
bearing = atan2(goal.y - x.y, goal.x - x.x)      # direction of the goal
err     = wrap_to_pi(bearing - theta)            # heading error
w       = clip(k_gain * err, -w_max, w_max)      # turn in proportion, saturated
```

It **does not look at the map at all**, so it drives straight into obstacles. It serves two purposes:

- a baseline, to see how much better MPPI is;
- a stress test for the filter: it keeps proposing dangerous commands, which forces the filter to act.

## 4.3 MPPI

Code: [`mppi.py`](../nav_core/nav_core/nominal/mppi.py)

Model Predictive Path Integral: sampling-based MPC. Every period:

1. **sample N = 256** turn-rate sequences of H = 30 future steps (3 s) around the previous plan;
2. simulate each forward **on the robot's own map** and compute its total cost;
3. average them with weights `exp(-cost / λ)` to get the new plan, and execute its first step;
4. shift the plan by one step as the starting point of the next period (warm start).

Default parameters: `H=30, dt=0.1, N=256, sigma=0.6*w_max, lam=0.05`.

### Cost function

```python
cost += 0.1 * c2g                                  # every step: how far from the goal
cost += 1e3 * (d <= footprint_radius)              # collision: heavy penalty
cost += 0.5 * exp(-(d - footprint_radius) / 0.03)  # too close: soft penalty
cost += 2.0 * c2g_terminal                         # final step: how far from the goal
```

- `d` is the distance to the nearest occupied cell (`distance_transform_edt`);
- `c2g` is the **cost-to-go**, explained below.

### CostMap: geodesic cost-to-go

This is what lets MPPI get around obstacles. With **straight-line distance** as the cost-to-go, the robot would keep being pulled towards the goal and get stuck against a wall (a local minimum).

`CostMap` uses **the length of the shortest path around obstacles** instead:

1. grow the map by the footprint to get the traversable cells;
2. build an 8-neighbour graph on them (diagonal weight √2), with real distances as edge weights;
3. run Dijkstra once from the goal to get each cell's **geodesic distance** to the goal.

```python
cm = CostMap(grid, goal, footprint_radius)
c2g, d = cm.lookup(points)      # (geodesic cost-to-go, distance to obstacles)
```

In free space it reduces to the octile distance; with a wall in the way it goes around automatically. Measured:

| Position | straight-line distance | geodesic c2g |
| --- | --- | --- |
| start (−0.8, −0.8) → goal (0.7, 0.2) | 1.803 m | 1.914 m (a detour around obstacle 2) |
| test with a wall in the middle | 0.6 m | > 1.2 m (around the wall's end) |

**Unknown space counts as traversable**, so MPPI is optimistic: it actively explores unseen areas. Safety is left to the filter.

CostMap is cached: Dijkstra is rerun only when the goal or the occupied cells change (`_costmap` uses `(goal, occupied.tobytes())` as the key).

### Effect

Rerun on 2026-11-23 with the migrated backup filter, the default `V₀` (linear / low), inward placement and the true robot radius 0.124 m (`experiments/filter_batch.py`, unknown occupied; with the larger radius one start in the hj world is too close to a wall and is filtered out, leaving 26 runs):

| World | Controller | no filter | with backup filter |
| --- | --- | --- | --- |
| `hj_reach_target` (26 runs) | pursuit | 8 reached, **18 collisions** | 15 reached, 0 collisions, 11 timeouts, intervention rate 0.26 |
| | **MPPI** | 19 reached, **7 collisions** | 15 reached, 0 collisions, 11 timeouts, intervention rate **0.080** |
| pillar world (28 runs) | pursuit | 17 reached, **11 collisions** | 28 reached, intervention rate 0.072 |
| | **MPPI** | 28 reached, 0 collisions | 28 reached, intervention rate **0.015**, minimum clearance 4.7 cm |

Two conclusions:

- **MPPI is clearly better**: far fewer collisions without a filter, and a much lower intervention rate with one (0.080 vs 0.26 in the hj world, 0.015 vs 0.072 in the pillar world).
- **MPPI still collides on its own** (7 times in the hj world), so the filter is still needed.

### The timeouts have nothing to do with the nominal controller

The 11 timeouts in `hj_reach_target` do not go away with MPPI. The cause is known: the top-left part of that world can only be entered through a **0.4 m wide** gap between obstacle 1 and the north wall, while a loiter circle needs about 0.49 m, so the filter never lets the robot in. Exactly 11 of the 26 runs need that gap, which matches the count. This is a structural limit of the constant-speed model, not a nominal-controller problem (see [05](05_safety_filter.md) §5.6).

## 4.4 Other dynamics

MPPI sees the dynamics only through `step`:

```python
MPPI(v, w_max, footprint_radius, step=my_step_fn)
# step(z, u, dt) -> z_next, z is a batch of states of shape (N, state_dim)
```

The QBot's Dubins 4D is wired in: MPPI samples `(a, w)` together, and `Pursuit4D` gives a desired acceleration and turn rate together. Both reuse the profile's `model`, so the nominal rollouts and the filter use the same dynamics.

The Crazyflie's 6D model is not wired in yet; `make_nominal` raises a clear `NotImplementedError` for dynamics that are not implemented.
