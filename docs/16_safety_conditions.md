# 16 Safety conditions: range, speed and compute latency

2026-11-23. Discussion draft: when the robot maps an unknown environment while driving, "no collision" requires not only a correct filter, but also certain relations between LiDAR range, maximum speed and online compute latency. This document writes these relations down with the real numbers of the Burger (Dubins 3D) and the QBot (Dubins 4D), and lists the knobs that can be turned and the open questions. Section 16.5 records how far the 4D corner correction got and why it was still too slow.

For the decision-level conclusions, read these four points first, then the matching sections:

1. the backup certificate first needs a sensing range large enough to hold the safe continuation (§16.2);
2. the pure HJ modes also need the corner repair to finish before the robot enters the leakage region (§16.3);
3. under the same backup certificate, the local update does not currently improve task completion (§16.6);
4. the local update matters a lot for the Burger, which cannot stop, and little for the QBot, which can brake (§16.7–16.8).

So the current default is `MPPI + hj_backup`, and whether the local update is on is treated as an independent experimental variable, rather than writing "corners repaired" into an end-to-end safety guarantee by default.

## 16.1 Two kinds of guarantee, resting on different things

| filter | Where the guarantee comes from | Must satisfy |
| --- | --- | --- |
| `backup`, `hj_backup` | every period, a "way out" (witness) is found: a trajectory in known free space that ends safely stopped (4D) or circling (3D); if none is found, the previously committed way out is executed | condition 1 |
| classic `hj` | the union U = min_i V_i leaks at corners and the corner correction (local update) fills the leaks; no way out as a safety net | conditions 1 and 2 |

**Unknown as obstacle** (`unknown=occupied`, default): the way out can only be found in known free space, and everything unseen counts as obstacle. **Unknown as free** (`unknown=free`) is only safe if "an obstacle is always seen before the robot enters its BRT", which fails with occlusion (a box hidden behind a screen), so it is not the default.

## 16.2 Condition 1: room for the way out

When the robot drives towards unknown space, the edge of the known free space (the frontier) is roughly at the LiDAR range R. The way out must stop or avoid before hitting the frontier (grown by the robot radius):

**R ≳ d_stop(v) + v·τ + r + c + ε**

| Symbol | Meaning | QBot | Burger |
| --- | --- | --- | --- |
| d_stop(v) | braking distance v²/(2a); in 3D the robot cannot stop, so this becomes the space needed to circle | 0.64 m (0.8 m/s, 0.5 m/s²) | 2 × turning radius = 0.2 m |
| τ | one control period (plus the delay from scan to control) | 0.1 s → 0.08 m | 0.2 s → 0.02 m |
| r | robot radius | 0.285 m | 0.124 m |
| c | clearance (1.5 map cells) | 0.06 m | 0.03 m |
| ε | mapping and face-fitting error (about 1 cell) | 0.04 m | 0.02 m |
| **total** | | **about 1.1 m** | **about 0.36–0.4 m** |
| current range R | software cut-off | 2.0 m | 0.8 m |

- The QBot's LiDAR is 0.22 m in front of the robot centre, so it sees a little further when driving forward. 2.0 m is enough: in the batches MPPI drives at full speed, `backup` barely intervenes, and there are no collisions.
- The lower bound has been verified on the Burger: in the occluded world with a 0.3 m range, the robot with `unknown=occupied` does not start at all (no way out found), which is a safe way to fail; with `unknown=free` it collided 8 times ([05](05_safety_filter.md), README).
- The LiDAR is still 360° while turning, so this condition does not depend on the heading; but with a real LiDAR that is partly blocked (body struts) it must be checked again.

## 16.3 Condition 2: the corner correction must be in time

Only needed for classic `hj`. A corner is discovered when it enters the range, and its correction must be ready before the robot drives into the region where the union leaks:

**(R − d_leak) / v ≥ T_wait + T_solve**, i.e. **R ≥ d_leak + v·(T_wait + T_solve)**

| Symbol | Meaning | QBot | Burger |
| --- | --- | --- | --- |
| d_leak | radius of the region around a corner where the union leaks | about 1.0 m (L-shaped concave corner: all leaks within 0.65 model units of the corner) | about 0.2 m (L-shaped concave corner, real V₀: half the leaks within 0.12 m of the corner, 95 % within 0.19 m; the part further out is affected by the window boundary and not measured precisely) |
| v | maximum speed | 0.8 m/s | 0.1 m/s |
| T_solve | solve time of one window | 0.6–1.2 s (numba, 12 threads); numpy 1–13 s | about 0.4 s (numba, 30 θ cells; the 0.09–0.13 s in [13](13_online_local_update.md) is the mean per control period, not per window) |
| T_wait | queueing: when several windows appear at once, later ones wait for earlier ones | 5–7 windows appear together at the start, 3–4 s | small |

With the QBot's numbers:

- a single window in the queue: R ≳ 1.0 + 0.8 × 1.0 = **1.8 m**, just below the current 2.0 m;
- 5 windows queued at the start (about 3–4 s): R ≳ 1.0 + 0.8 × 4 ≈ **4 m**.

Burger: R ≳ 0.2 + 0.1 m/s × 0.4 s ≈ 0.24 m, far below the 0.8 m range, so the 3D corner correction works online ([13](13_online_local_update.md)).

This also shows that "online" does not mean finishing within every control period (0.1 s), but **having the correction ready before the robot reaches the corner**. Whether it works on the robot depends on whether R, v and T_solve fit together.

## 16.4 Knobs that can be turned

| # | Knob | Acts on | Benefit | Cost / risk |
| --- | --- | --- | --- | --- |
| 1 | **larger range R** | conditions 1, 2 | the most direct: relaxes both conditions at once | larger maps, more faces and windows, so T_wait goes up; the hardware range is to be confirmed (the datasheet only gives 16,800 points per second) |
| 2 | **queue windows by distance from the robot** | condition 2 (T_wait) | the nearest corner is solved first; cheap | far corners get their correction later (but the robot also reaches them later) |
| 3 | **speed limit from the latency** | condition 2 | near corners whose correction is not ready, limit the speed to v ≤ (R − d_leak) / (T_wait + T_solve), turning the condition into a filter rule | longer travel time; needs a reliable estimate of T_solve (the on-board computer is slower) |
| 4 | **keep reducing T_solve** | condition 2 | relaxes everything | see 16.5: Gauss-Seidel-style updates (no longer bit-identical to numpy), smaller windows |

## 16.5 4D corner correction: what was done, and why it was still too slow

**Method**: the stationary local update in corner windows ([13](13_online_local_update.md)) extended to 4D (`fast_brt.corner`). The numerical scheme is bit-identical to the labmate's 4D local update in HJ_local_update (`value_change_numpy`, `dubins_4d`); the per-time-step version is not used online because it needs each face's values at every time step, aligned exactly with the grid. Windows are sized by the braking distance (the 3D rule "half width = v·T + 1.5" carried over to 4D would be far too large to solve): half width 1.4 model units (2.24 m), dx 8 cm, about 1.07 million points.

**Effect** (L-shaped concave corner, real V₀, against a direct solve advanced to convergence on the same window): the union leaked 493 states (all at 0.3–0.8 m/s), 3 remained after correction, off by only 0.0002–0.006; mean error near the zero level set 0.003.

**Speed**:

| Version | L-shaped concave corner (2 faces) | Largest window in the arena (24 faces, 37 corner pairs) |
| --- | --- | --- |
| numpy | 1.1 s | 12.9 s |
| numba (optional dependency, 12 threads, bit-identical to numpy) | — | 0.95 s |

Speed-ups done: pruning of U (faces that cannot reach the minimum far away are not interpolated, `PrimitiveV0.min_value`, 4× faster); the initial region computed only on the x-y plane; numba compiles the stationary update and U into multithreaded code (13.6× faster). Coarser θ and v in the window are less than twice as fast with larger error, so not adopted.

**Re-solves too frequent**: the map changes every period, so windows keep going stale. Originally 185 re-solves in 60 periods, triggered by: the number of faces in the window changed (faces split or merged) 72 times, the frontier moved 55 times, obstacle faces moved 49 times. After (1) keeping frontier faces out of windows when frontier corners are not corrected (the default), and (2) comparing only the geometry clipped to the window with a tolerance of 1.5 cells, this dropped to 89; the remaining triggers are real geometry changes (median 9 cm, at most 62 cm), concentrated in the exploration phase at the start, about 0.3 per period afterwards.

**Closed loop** (QBot, `hj` + pursuit, from the L-shaped concave corner, `delayed` mode counting the solve time honestly): the numpy version took 17 solves totalling 142 s; the numba version 26 solves totalling about 28 s, reaching the goal with a minimum clearance of 4.7 cm.

**Conclusion (2026-11-23)**: the 4D corner correction works and fills the leaks, but by condition 2 of 16.3, the 2.0 m range at the QBot's top speed is only enough for one window in the queue, not for several windows appearing together at the start. So `hj` does not correct corners by default in 4D; for a safety guarantee use `hj_backup` or `backup` (no collisions in the batches, [15](15_qbot_dubins4d.md)). Cost-based window merging later addressed the queueing, see 16.9.

## 16.6 With the same certificate, does the local update help?

Question: under exactly the same way-out certificate (the same backup filter checking the way out), does adding the local update (corner correction) reduce backup rejections and search cost, raise the arrival rate, improve narrow-passage ability and trajectory efficiency, without breaking the deadline?

**Experiment** (2026-11-24): paired comparison, same start, goal and random seed in the same map, only the local update changes. MPPI; Burger: `backup`, `hj_backup` × off / `delayed` / `sync` × hj, occluded, 4 gap widths (97 episodes per group); QBot: `backup`, `hj_backup` × off / `delayed` × arena, occluded, 4 gap widths (123 episodes per group). A gap world is a wall with an opening in the middle, start on one side and goal on the other (Burger 0.35 / 0.45 / 0.55 / 0.65 m, QBot 0.7 / 0.85 / 1.0 / 1.2 m). `filter_batch.py --episodes-out` records every episode and `experiments/paired_compare.py` pairs them episode by episode: arrival rates with the exact sign test (only the discordant episodes count), continuous metrics with the Wilcoxon signed-rank test. Step times exclude corner solves (online they run on a background thread). All numbers: [`figures/paired_local_update.md`](figures/paired_local_update.md); per-episode data: [`figures/paired_local_update_episodes.csv`](figures/paired_local_update_episodes.csv). The Burger runs with correction were rerun twice: on 2026-11-29 after fixing corner detection missing crossing faces ([13](13_online_local_update.md) §13.9); on 2026-12-01 after fixing the closed-outline seam ([18](18_obstacle_detection.md) §18.10) and switching `delayed` to the modelled solve time (16.9, results no longer depend on machine load). The uncorrected and `sync` runs were identical episode by episode both times (the seam fix changed one trajectory and no outcome); the table shows the 2026-12-01 numbers.

| Question | `backup` | `hj_backup` |
| --- | --- | --- |
| backup rejection rate | unchanged (the local update only affects the first candidate) | **Burger, lower**: hj world 0.064 → 0.038–0.041 (p < 0.001), 0.35 m gap 0.028 → 0.012 (57 % lower, p = 0.001), 0.45 m `sync` 41 % lower (p = 0.03); occluded 0.067 → 0.034–0.035, halved but not significant (p = 0.11–0.12); QBot about 0 anyway (stopping almost never gets rejected) |
| search cost | higher share of successful HJ candidates (Burger hj 0.69 → 0.78, up to 0.84 → 0.98 in gaps; QBot always 1.00), but 2–6 ms more search time per step (querying corner windows) | same |
| arrival rate | identical in every map, episode by episode | **no improvement**; Burger occluded 15 → 11 (`delayed`, 6 / 2 discordant, p = 0.29), 15 → 12 (`sync`, p = 0.45), 0.55 m gap 8 → 10 / 9, 0.65 m 12 → 8 (p = 0.12); QBot ±1 |
| narrow passages | decided by the certificate: Burger cannot pass 0.35 or 0.45 m in any setting (circling needs about 0.49 m), passes 0.55 and 0.65 m; QBot passes 0.85 m and above, 0.7 m 1 / 12 | QBot passes 0.85 m only 1 / 12 (limited by HJ's 2 cm margin, not the certificate), with or without correction; Burger 0.65 m loses 4 episodes with it |
| trajectory efficiency | path and time identical episode by episode | Burger 0.65 m gap worse: arrival time +2.8 s (`delayed`, p = 0.02), +7.4 s (`sync`, p = 0.008); no other significant difference |
| deadline (the control loop itself) | slower: 95th-percentile step Burger occluded 57 → 176 ms (0.13 % of periods over 200 ms), QBot occluded 42 → 113 ms (**4.0 %** over 100 ms) | QBot occluded 40 → 100 ms (0.8 % over) |

Without the local update, only the first step of each batch overran (a one-time 1–3 s warm-up on the QBot, possibly building V₀'s gradient table on the first query, not verified), about 0.01 %; on the real robot, one warm-up before departure is enough. With it, steps get slower because the corner windows are queried at every step (`hj_margin`, `hj_control` for every sub-step and every candidate), and large maps have many windows.

**Conclusion**: with the same certificate, the local update makes the HJ proposal more consistent with the certificate (fewer `hj_backup` rejections, and the way out more often comes from the HJ candidate), but it **does not improve the arrival rate, narrow-passage ability or trajectory efficiency**, and is slightly worse in some maps (the corrected value is more conservative, so HJ escapes earlier and gets stuck more easily); it also slows the control loop on large maps. Its value is in making classic `hj` safer (16.5), not in improving `backup` / `hj_backup`, which have a certificate as their floor.

**Limits**: 12–40 episodes per cell; none of the arrival-rate differences is significant on its own (p ≥ 0.12), they only point the same way; MPPI only, one set of random seeds; QBot was not run with `sync`; timings measured on a 12-thread laptop.

## 16.7 Are the union and the corrected value valid safety certificates? (offline, 2026-11-24)

Without closed loops, test the value functions directly: two faces form a concave corner at the origin (angles 60° / 90° / 120° / 150°), 4000 random states near the corner (position, heading, and speed in 4D), and four values compared: the union U, U + local update (corner correction), the ground truth J solved to convergence on the same geometry (a window large enough that the robot cannot leave it within the horizon), and Euclidean distance (a baseline that knows nothing about the dynamics). For the states each value calls safe:

- **misjudged as safe**: the value says safe, but the ground truth J ≤ 0 (no control can avoid);
- **collides in closed loop**: choosing at every step the control that maximizes the value (the most conservative policy that value can give), does the robot hit the obstacle within the horizon;
- **discrete CBF condition**: does some control satisfy W(x⁺) ≥ (1 − αΔt)·W(x) (hj_nav's FI condition).

`fast-brt/experiments/corner_cbf.py`, full results in [`figures/corner_cbf.md`](figures/corner_cbf.md).

**Numerical drift of first-order schemes**: any value computed with a first-order scheme (the ground truth J included) slowly decreases along its own greedy trajectory, by about 0.01 per step, so states with very small margins collide whichever value is used, and the one-step CBF condition breaks near the zero level set for all of them (infeasible shares of 0.4–3.4 % for all three HJ values). This measures the scheme's accuracy, not leakage, so the conclusions look at states with an initial margin W ≥ 0.5 (in the linear encoding √α times the distance in front of the face: about 1 cm for the Burger, about 18 cm for the QBot).

**Burger (3D, constant speed)**, W ≥ 0.5, misjudged as safe / collides in closed loop:

| Angle | union U | U + local update | ground truth J | Euclidean distance |
| --- | --- | --- | --- | --- |
| 60° | **15.8% / 0.71%** | 0.00% / 0.00% | 0.00% / 0.00% | 26.6% / 20.2% |
| 90° | **2.47% / 1.63%** | 0.00% / 0.25% | 0.00% / 0.29% | 7.74% / 10.4% |
| 120° | 0.63% / **2.72%** | 0.00% / 0.16% | 0.00% / 0.23% | 4.58% / 6.73% |
| 150° | 0.00% / **1.38%** | 0.00% / 0.06% | 0.00% / 0.03% | 2.82% / 3.96% |

- **The local update brings misjudgements to 0 at every angle**, and its collision share matches the ground truth (the rest is numerical drift).
- **The sharper the corner, the more the union leaks**: at 60°, 15.8 % of the "safe" states actually cannot avoid.
- **The union's policy is also wrong**: at 120° and 150° the union misjudges few states, yet following its policy still collides 1.4–2.7 % of the time (0.06–0.16 % after correction). The union's optimal control only looks at the nearest face and picks the wrong direction where two faces meet. The local update fixes not only the value but also the policy.
- Euclidean distance is much worse at every angle.

**QBot (4D, can brake)**: the union barely leaks. Only near the zero level set (W > 0.01) are 0.1–0.6 % of states misjudged as safe, and 0 for W ≥ 0.5; the collision share equals the ground truth's (0.3–0.6 %, numerical drift). For a robot that can brake, the way out is "stop", which hardly needs the two faces to interact, so the union of single-face BRTs is already close to the joint BRT; a constant-speed robot can only turn while driving, and between two faces avoiding one means heading for the other, so the union badly underestimates the danger.

**Conclusion**: the local update makes the HJ value a valid safety certificate at corners again; the effect is strong for the constant-speed 3D robot (misjudged 15.8 % → 0) and small for the 4D robot that can brake. This also explains why adding corner correction barely changes the QBot in closed loop (16.5), and why it does not raise arrivals when a certificate is present in 16.6. The local update is most valuable for systems that cannot stop or whose minimum speed is positive (constant-speed vehicles, forward-only vehicles, fixed-wing aircraft); for a robot like the QBot, which can brake and reverse, the cost is high and the benefit small.

## 16.8 Discrete HJ-CBF filter (`hj_cbf`, 2026-11-24)

**Design** (`nav_core/safety/cbf_filter.py`): the barrier is HJ's distance margin h(x) = `hj_margin` − margin (the corrected value when corner correction is on). At every sub-step, among the nominal control and a set of candidates (3D: 9 turn rates; 4D: 5 accelerations × 9 turn rates, each plus the nominal control's own value), one sub-step is predicted with the exact dynamics, and among the candidates satisfying **h(x⁺) ≥ (1 − γ)·h(x)** (γ = αΔt, hj_nav's FI condition) the one closest to the nominal is chosen; if none satisfies it, the one with the largest h(x⁺) (so that the first-order scheme's drift cannot freeze the robot). With h < 0 the condition asks h to recover every step. Classic `hj` switches 0/1 between "nominal or full turn for the whole period"; `hj_cbf` makes a minimal change near the nominal. Like `hj`, it has no way out as a safety net.

**γ sweep** (`filter_batch.py --filters hj_cbf --gamma ...`, hj / occluded worlds and arena / occluded maps, MPPI and pursuit, Burger with corner correction; [`figures/cbf_gamma_sweep.csv`](figures/cbf_gamma_sweep.csv)), totals:

| | classic `hj` | γ = 0.05 | γ = 0.2 | γ = 0.5 | γ = 1.0 |
| --- | --- | --- | --- | --- | --- |
| Burger (98 episodes) collisions / arrivals | 10 / 86 | **5 / 89** | 9 / 86 | 16 / 80 | 21 / 74 |
| QBot (150 episodes) collisions / arrivals | 4 / 109 | **0** / 92 | 3 / 103 | 5 / 107 | 6 / 109 |

Smaller γ is safer and more conservative. γ = 1 only requires "still outside at the next step", so the nominal control hugs the boundary and the first-order drift accumulates across it, worse than classic `hj`; a small γ slows and turns earlier, leaving room for the drift. The QBot's value decreases with speed, so accelerating itself lowers h, and with γ too small the robot accelerates too slowly and times out more. Burger γ = 0.05, QBot γ = 0.1.

**Paired experiment** (same start, goal and random seed in the same map; Burger: `hj_cbf` and classic `hj`, each with corner correction on / off, plus `backup`; QBot: `hj_cbf`, `hj`, `backup`, without corner correction; MPPI and pursuit; hj, occluded, 4 gap widths. Per-episode data [`figures/cbf_paired_episodes.csv`](figures/cbf_paired_episodes.csv), paired table [`figures/cbf_paired.md`](figures/cbf_paired.md)). The Burger runs with correction were rerun as in 16.6 (most recently on 2026-12-01: after the corner-detection and closed-outline seam fixes, `delayed` with the modelled solve time); the numbers below are from the latest run.

**The local update for value-only filters** (Burger, collisions, paired by episode, exact sign test):

| filter + nominal (97 episodes) | uncorrected → corrected | episodes where only one collides (off / on) | p |
| --- | --- | --- | --- |
| `hj_cbf` + MPPI | **18 → 0** | 18 / 0 | 7.6 × 10⁻⁶ |
| `hj_cbf` + pursuit | **48 → 12** | 39 / 3 | 5.6 × 10⁻⁹ |
| `hj` + MPPI | 10 → 11 | 5 / 6 | 1 |
| `hj` + pursuit | 35 → 15 | 22 / 2 | 3.6 × 10⁻⁵ |

**Compared with the certified `backup`** (MPPI):

| | reached / collisions / timeouts | gaps 0.35 / 0.45 / 0.55 / 0.65 m (12 episodes, reached / collisions) | 95th-percentile step | median time and path ratio of arrivals |
| --- | --- | --- | --- | --- |
| Burger `backup` | 55 / 0 / 42 | 0/0, 0/0, 12/0, 12/0 | 53 ms | 15.4 s, 1.12 |
| Burger `hj_cbf` + local update | **81 / 0 / 16** | 0/0, **10/0**, 12/0, 12/0 | 95 ms (at most 176 ms, period 200 ms) | 20.4 s, 1.34 |
| Burger `hj` + local update | 83 / **11** / 3 | 4/8, 12/0, 12/0, 12/0 | 99 ms | 15.9 s, 1.17 |
| QBot `backup` | **106 / 0 / 17** | 0.7 / 0.85 / 1.0 / 1.2 m: 1/0, 12/0, 12/0, 12/0 | 41 ms | 11.7 s, 1.09 |
| QBot `hj_cbf` (γ 0.1) | 89 / 0 / 34 | 0/0, 6/0, 10/0, 11/0 | 22 ms | 12.9 s, 1.09 |
| QBot `hj` | 101 / 0 / 22 | 0/0, 10/0, 12/0, 12/0 | 20 ms | 11.8 s, 1.09 |

**Conclusions**:

1. **A robot that cannot stop (Burger)**: `hj_cbf` + local update has no collisions, like the certified `backup`, reaches the goal 26 more times (81 vs 55), and passes the 0.45 m gap that `backup` cannot (10/12); every step is within the period. The local update is decisive here: the same `hj_cbf` collides 18 times without correction and 0 times with it (p < 10⁻⁵). This is the main evidence for "our method + online update": a value-only filter reaches the safety of the certified method while keeping its ability to pass. The cost is longer detours in the arrivals (median 20.4 s vs 15.4 s, although the two groups did not arrive in the same episodes).
2. **A robot that can brake (QBot)**: stopping as the way out is simple and effective; `backup` is safe and reaches the goal most often; `hj_cbf` also has no collisions, but is more conservative. Consistent with 16.7: the advantages of corner correction and HJ are small for a robot that can brake.
3. **pursuit still collides**: `hj_cbf` + local update collides 11 times in the gap worlds (5 at 0.35 m, 4 at 0.45 m). pursuit does not look at the map and heads straight at the gap; still to be diagnosed. The 0.35 m gap (about 10 cm left after the robot width) is the limit: `hj_cbf` never passes it, and classic `hj` with correction collides 8 times.

**Limits**: 12–40 episodes per cell; the Burger's corner correction uses `delayed` (solve time counted honestly); `hj_cbf` has no formal guarantee (the discrete condition holds only at the sampling instants, the candidate controls are a finite set, the value has first-order error); zero collisions is an experimental result on these maps.

## 16.9 Corner windows: grouping, queueing and modelled solve time (2026-12-01)

The conclusions first:

- **Cost-based window merging is the key.** On the QBot, waiting windows drop 8–10× and the solve time per control period falls to 0.06–0.08 s, below the 0.1 s control period for the first time.
- **Do not shrink the cap on merged windows.** A few large windows beat many small ones: with a smaller cap the queue gets longer, and waiting grows 2–3×.
- **The priority queue, convex-last and skip-convex add nothing on the two current maps**; they are kept as options.
- **`delayed` now uses a modelled solve time**, so results no longer depend on machine load; the Burger numbers of 16.6 and 16.8 were rerun with it.

### Problem

A QBot corner window takes 0.6–1.2 s (numba), an obstacle needs 4–8 windows, and the queue at the start is 4–9 s, which violates condition 2 of 16.3.

### What was added

All optional parameters; the default behaviour is unchanged:

| Option | Where | What it does |
| --- | --- | --- |
| `corner_grouping="cost"` | fast-brt [`corner_windows`](../fast-brt/fast_brt/corner.py) (`grouping`), `SceneFilter` | the cost of a window ≈ its number of x-y grid points (the solve time grows roughly with the points); corners merge into one larger window when that is cheaper than separate ones. Every corner keeps at least the distance to the usable edge it had with the original grouping; a merged window's half width is at most `corner_max_scale` times the standard one (default 2) |
| `corner_convex` | fast-brt `corner_concave`, `SceneFilter` | `"all"` (default), `"skip"` (concave corners only), `"last"` (convex corners queue behind concave ones). Convex / concave relative to the obstacle, see [18](18_obstacle_detection.md) |
| `corner_queue="priority"` | `SceneFilter` | the single solve worker always takes the window the robot will reach first (the corner nearest the robot), instead of the order of discovery |
| `corner_delay="model"` | `SceneFilter` (only for `delayed`) | instead of the measured solve time, use a·point updates + b·window grid points + c, times `corner_delay_scale` |

### Why a modelled solve time

`delayed` decides when a repair becomes usable from the measured solve time, so its results depend on how busy the machine is. On 2026-12-01 one batch ran while Spotlight indexing used a core and jobs were scheduled on efficiency cores; every step was 1.2–2.2× slower, and the results were not comparable with the previous day's.

The model's constants were fitted on the development laptop (12 cores, numba 0.56.4, 12 threads) from the solves of short closed-loop runs:

| | solves | measured range | R² | relative error: median / 90th percentile |
| --- | --- | --- | --- | --- |
| Burger | 563 | 0.03–4.4 s | 0.995 | 3% / 11% |
| QBot | 1083 | 0.4–2.3 s | 0.941 | 5% / 12% |

Adding the number of faces does not improve the fit. `corner_delay_scale` can emulate a slower on-board computer.

### Offline: a single obstacle, fully seen

- QBot: one enlarged window per object is 2.7–5.3× faster than the original grouping. Against a 4D direct solve, sampled states where "the value says safe but it is not" go from 34 / 20 / 50 to 23 / 15 / 34 (three shapes; the union alone gives 75 / 44 / 82), so no worse than before.
- Burger: both groupings have the same error against the direct solve (all residuals within about 1 cm of the boundary), 0.7–2.6× faster.

### Closed loop: QBot

`hj` + MPPI, repair on, `delayed` + modelled solve time, same starts, goals and random seeds. Two maps (details in [15 §15.5](15_qbot_dubins4d.md)):

- **arena** (`arena`, 40 episodes): 3.6 m arena with an L in the middle, tests the concave corner;
- **occluded** (`occluded6`, 35 episodes): 6 m arena with boxes hidden behind screens, tests late detection, many corners, the longest queue.

Per-episode data [`figures/qbot_corner_settings_episodes.csv`](figures/qbot_corner_settings_episodes.csv), paired table [`figures/qbot_corner_settings.md`](figures/qbot_corner_settings.md). Each cell is "arena; occluded":

| Setting | reached / collisions / timeouts | waiting windows per period | solves | solve time per period (model) |
| --- | --- | --- | --- | --- |
| original (`cover`, `fifo`) | 34 / 0 / 6; 32 / 0 / 3 | 4.26; 7.59 | 802; 1354 | 0.128 s; 0.180 s |
| `cost` | 33 / 0 / 7; 30 / 0 / 5 | **0.55; 0.74** | **295; 313** | **0.056 s; 0.076 s** |
| `cost` + `priority` | 33 / 0 / 7; 30 / 0 / 5 | 0.55; 0.74 | 295; 298 | 0.056 s; 0.074 s |
| `cost` + `priority` + convex last | 33 / 0 / 7; 30 / 0 / 5 | 0.55; 0.74 | 295; 298 | 0.056 s; 0.074 s |
| `cost` + `priority` + skip convex | 33 / 0 / 7; 30 / 0 / 5 | 0.54; 0.78 | 289; 290 | 0.055 s; 0.074 s |
| `cost` + `priority`, cap 1.5× | 33 / 0 / 7; 28 / 0 / 7 | 0.55; 1.49 | 295; 413 | 0.056 s; 0.067 s |
| `cost` + `priority`, cap 1.25× | 34 / 0 / 6; 27 / 0 / 8 | 1.47; 2.31 | 372; 544 | 0.061 s; 0.063 s |

How to read it:

1. **Waiting and solve time**: `cost` alone gets almost the whole gain.
2. **Cap**: a smaller cap makes each window faster, but there are more windows and a longer queue; keep 2×.
3. **Queue and convex options**: after grouping there is hardly any queue; on these two maps almost every window contains a concave corner. Maps with more, more scattered corners may differ.
4. **Arrivals and collisions**: no collisions anywhere (QBot + MPPI rarely collides anyway). The more timely the repair, the slightly fewer the arrivals (occluded 32 → 30, 27 with the 1.25× cap, p = 0.06): the corrected value is more conservative, consistent with 16.6; the original setting waits a lot, so HJ often has not yet used the repair.
5. **Cost**: the control step itself (without solves) gets somewhat slower, occluded mean 47 → 57 ms, 95th percentile 125 → 204 ms, because large windows cover more states and every value query has to interpolate in them.

### Recommendation and limits

- When the QBot uses corner repair, use `corner_grouping="cost"` (cap 2×). The defaults stay unchanged for now, pending discussion.
- The Burger only has the offline comparison (0.7–2.6× faster, same accuracy); its closed loop has not been tested.
- The model's constants come from the development laptop with 12 threads; the robot's Jetson Orin Nano will be several times slower (emulate with `corner_delay_scale`); only `hj` + MPPI and two maps were tested.

## 16.10 Open questions

1. **On-board computer**: the QBot carries a Jetson Orin Nano (6-core Arm); the 0.6–1.2 s here was measured on a 12-thread laptop, and T_solve on the robot may be several times larger.
2. **How general is d_leak**: the 1.0 m was measured at one 90° concave corner. d_leak changes with the angle and the speed limit; it needs a sweep.
3. **Where to put the speed limit (knob 3)**: a filter rule (limit the speed while the correction is not ready), or the nominal controller (a speed cost in MPPI)? The former can give a guarantee, the latter only a tendency.
4. **Should classic `hj` aim for no collisions in 4D at all**: if the robot uses `hj_backup`, the corner correction only affects how accurately HJ intervenes, not safety; then the 4D corner correction can have lower priority.
5. **Frontier corners**: in the 3D batches, correcting them or not made no safety difference ([13](13_online_local_update.md)), so they are not corrected by default; with shorter range and more occlusion they may be needed, to be compared again in such a world.

**Batch** (2026-11-23, after the re-solve rules changed; run before the 2026-11-29 corner-detection fix and not rerun: it compares the old and new reuse rules, the old rule is no longer in the code, and rerunning only one side would make them incomparable; `delayed`, numba; raw data [`figures/batch_corners_reuse.csv`](figures/batch_corners_reuse.csv), [`figures/batch_qbot_corners.csv`](figures/batch_qbot_corners.csv)), reached / collisions / timeouts:

| Robot, world | filter / nominal | before (or uncorrected) | after | window solves |
| --- | --- | --- | --- | --- |
| Burger hj (26 runs) | `hj` / MPPI | 22 / 2 / 2 | 23 / **3** / 0 | 1463 → 318 |
| Burger occluded (23 runs) | `hj` / MPPI | 20 / 0 / 3 | 22 / 0 / 1 | 2104 → 953 |
| Burger hj | `hj_backup` / MPPI | 15 / 0 / 11 | 15 / 0 / 11 | 1740 → 470 |
| Burger occluded | `hj_backup` / MPPI | 12 / 0 / 11 | 14 / 0 / 9 | 2750 → 1258 |
| QBot arena (40 runs) | `hj` / pursuit | uncorrected 28 / 2 / 10 | 27 / 2 / 11 | 613, 112 ms per step |
| | `hj` / MPPI | uncorrected 34 / 0 / 6 | 33 / 0 / 7 | 746, 153 ms per step |
| QBot occluded (35 runs) | `hj` / pursuit | uncorrected 14 / 2 / 19 | 14 / 1 / 20 | 813, 86 ms per step |
| | `hj` / MPPI | uncorrected 32 / 0 / 3 | 32 / 0 / 3 | 1328, 238 ms per step |

- **3D**: 2–4.6× fewer re-solves, the same or more arrivals, `hj_backup` still 0 collisions; `hj` collides once more in the hj world (2 → 3). Two things changed at once here: the reuse rule was relaxed, and numba made solves faster (`delayed` counts the solve time honestly, so when the correction takes effect changed too), so this cannot all be attributed to the new rule; this kind of collision was diagnosed before, leaking only 5–12 mm, right around the reuse tolerance.
- **4D**: the corner correction barely improves `hj`'s safety (collisions 4 → 3). This matches condition 2: corner computation takes 86–238 ms per step on average, mostly over the 100 ms control period, so the correction is often too late. These collisions may also not be corner leaks; 4D has no diagnostic like 3D's `hj_failures.py` to tell them apart.

6. **Is the local update still worth enabling in certified systems**: 16.6 shows fewer rejections, but no improvement in arrival rate, narrow passages or efficiency, and a slower control loop. If the robot uses `hj_backup` / `backup`, should the local update be off by default and used only with classic `hj`? Can window queries be cheaper (query only windows covering the current states, caching)?
7. **Which systems to use the local update on**: 16.7 shows a large benefit for the constant-speed 3D robot and a small one for the 4D robot that can brake. Should a 4D model that cannot stop (e.g. a vehicle with v_min > 0, or a fixed-wing aircraft) be used later to show it? Should it simply be off by default on the QBot?
8. **The role of `hj_cbf`**: on the Burger it is as safe as `backup` and reaches the goal far more often, but has no formal guarantee. Should there be an `hj_cbf` + backup (with a way out as the safety net, like `hj_backup`), keeping the ability to pass while having a certificate? In narrow passages the certificate blocks the robot; how to trade the two off?
