# 08 Results

This document records early ROS-free experiments, mainly to explain what the nominal controller, the unknown policy, the primitive source and the mapping model each contribute. The configurations in the tables come from different stages of development and should not be read as the final benchmark of the current default `MPPI + hj_backup`.

The paired experiments that bear more directly on the paper's claims are in [16 §16.6–16.8](16_safety_conditions.md) and `docs/figures/*paired*.md`. When reading this document, keep four stable conclusions in mind:

1. MPPI completes the task clearly better than pursuit, but the nominal controller is not a safety mechanism;
2. `unknown=occupied` fails closed and may refuse to start when the range is too short;
3. `unknown=free` needs an extra sensing assumption;
4. a safety evaluation must report collisions, arrivals, timeouts and `init_failed` together.

## 8.1 Nominal controllers compared

Worlds: random starts × several goals.

| World | nominal | nominal only | with the early backup gatekeeper |
| --- | --- | --- | --- |
| `hj_reach_target` (26 runs) | pursuit | 10 reached, **16 collisions** | 13 reached, **0 collisions**, 13 timeouts, intervention rate 0.26 |
| | MPPI | 19 reached, **7 collisions** | 13 reached, **0 collisions**, 13 timeouts, intervention rate **0.09** |
| walls + free-standing pillar (35 runs) | pursuit | 22 reached, **13 collisions** | 35 reached, **0 collisions**, intervention rate 0.08 |
| | MPPI | 34 reached, **1 collision** | 35 reached, **0 collisions**, intervention rate **0.00**, minimum clearance 6.7 cm |

Conclusions:

- in these runs the **backup gatekeeper had 0 collisions**;
- MPPI is the better nominal controller: far fewer collisions without a filter, and the filter barely needs to act with one;
- but MPPI still collides on its own, so the filter is still needed;
- compute cost: pursuit about 2–3 ms/step, MPPI about 5 ms/step, 18–35 ms/step with the gatekeeper, all far below `ctrl_dt = 200 ms`.

### The 13 timeouts in `hj_reach_target`

They do not go away with MPPI. The cause is known: the top-left part of the world can only be entered through a **0.4 m** gap between obstacle 1 and the north wall, while a loiter circle needs about 0.45 m. Exactly **13** of the 26 runs need that gap, which matches the count.

This is a structural limit of the constant-speed model, not a bug of the nominal controller or the filter. The Dubins 4D robot, which can brake, does not have it.

## 8.2 Two unknown modes × LiDAR range

World: `occluded_4x4.world` (3 screens, a box hidden behind one end of each; 3 free-standing pillars), MPPI nominal, 26 runs per row.

| LiDAR range | no filter | `unknown=occupied` | `unknown=free` |
| --- | --- | --- | --- |
| 0.3 m (3 × turning radius) | 22 reached, 4 collisions | **all 26 runs init_failed** | 21 reached, **5 collisions** |
| 0.5 m (5 ×) | 24 reached, 2 collisions | 19 reached, 0 collisions, 7 timeouts | 20 reached, 0 collisions, 6 timeouts |
| 0.8 m (8 ×) | 22 reached, 4 collisions | 20 reached, 0 collisions, 6 timeouts | 20 reached, 0 collisions, 6 timeouts |

Conclusions:

1. **With a short range, `unknown=free` is unsafe.** It treats unseen space as drivable, so the filter lets the robot onto a path that may hide an obstacle. With a 0.3 m range the boxes are seen too late to turn away.
2. **`unknown=occupied` never collides, but has a minimum range.** The free space of the first scan must hold a loiter circle, which needs about `footprint + 2 × turning radius + margin ≈ 0.34 m`. With a 0.3 m range it refuses to start, which is **a safe way to fail**.
3. **With a range ≥ 5 turning radii, both modes are safe**, and `free` is not faster.

So `occupied` is the default. `free` is kept for comparison and is only usable if one can show that "every obstacle is seen before it enters the BRT".

## 8.3 Primitive sources compared

`faces` (enclosing faces of the obstacle layer) vs `rings` (edges of the region):

| World | primitives | reached | collisions | timeouts | minimum clearance | time per step |
| --- | --- | --- | --- | --- | --- | --- |
| hj (26 runs) | rings | 13 | 0 | 13 | 3.4 cm | 14–18 ms |
| | **faces** | 13 | 0 | 13 | **5.5 cm** | 16–17 ms |
| pillar (35 runs) | rings | 35 | 0 | 0 | 2.5–3.1 cm | 27–30 ms |
| | **faces** | 35 | 0 | 0 | **4.8 cm** | 28–29 ms |

Safety and arrival rate are the same; `faces` keeps further from obstacles (enclosing faces, square corners, slightly conservative) at essentially the same cost. The conclusion holds in both unknown modes.

## 8.4 Map update models compared

World: occluded world, 3 routes. "Flicker" = how often the number of obstacle cells drops (in a static world obstacles should only grow).

| Map model | no noise | 1 cm | 2 cm | false obstacle cells in open space (2 cm) | deepest face cut into the true obstacle (1 / 2 cm) |
| --- | --- | --- | --- | --- | --- |
| log-odds (old default) | 38 | 80 | 112 | 0 | 3.0 / 2.0 cm |
| log-odds + graze | 25 | 61 | 76 | 0 | 3.0 / 1.5 cm |
| counts τ=0.1 | 0 | 6 | 23 | 31 | 0 / 4.5 cm |
| **counts τ=0.2 + graze (current default)** | **2** | **15** | **27** | 5 | **0.3 / 0.6 cm** |
| counts τ=0.3 | 6 | 19 | 35 | 0 | 3.0 / 1.0 cm |

Why τ = 0.2 + graze: flicker drops below a quarter of the old model's, faces cut into the true obstacle the least (the best for safety), and there are very few false obstacle cells in open space.

After switching the default model, all experiments of §8.1–8.3 were rerun: **every configuration still has 0 collisions**; only two cells of the occluded world changed, each by 1–2 episodes.

## 8.5 Side-length estimation accuracy

`hj_reach_target`, after the robot has driven all round:

| | Result |
| --- | --- |
| number of obstacles | 1 (two obstacles and the wall touch, so by design they count as one) |
| number of faces | 12 |
| convex corners | 4, **exactly the 4 outside corners of obstacles 1 and 2** |
| four sides of obstacle 1 | 0.39 / 0.42 / 0.50 / 0.53 m (true 0.4 × 0.5 m) |
| enclosing | every face is ≥ 0.95 cm outside the true obstacle |
| 1 cm noise (10 scans per place) | 13 faces, 5 convex corners, enclosing still holds (≥ 0.86 cm) |

An example from the occluded world where the length estimate improves as more is observed:

```
t=0.0s   obstacle 3 new:     0.91 m
t=4.6s   obstacle 3 updated: 1.40 m          ← true 1.4 m
t=8.6s   obstacle 4 new:     0.10 m (the box hidden behind the wall just came into view)
t=10.4s  obstacle 4 updated: 0.23 / 0.20 m   ← true 0.2 × 0.2 m
```

## 8.6 Reproducing

```bash
cd nav_core

# a single run + figure + events
PYTHONPATH=. python scripts/run_sim.py --nominal mppi --filter backup --events

# current nav_core tests
PYTHONPATH=. python -m pytest -q tests
```

The current batch runner is [`experiments/filter_batch.py`](../nav_core/experiments/filter_batch.py). Save per-episode results with `--episodes-out`, then do a paired comparison with [`experiments/paired_compare.py`](../nav_core/experiments/paired_compare.py). Do not only count collisions; report at least `reached`, `collision`, `timeout`, `init_failed`, minimum clearance, intervention rate and decision time together.
