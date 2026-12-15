# 15 QBot (Dubins 4D): from offline V₀ to online navigation

[19 Simulation commands, baselines and QBot diagnostics](19_simulation_runs.md)

Started 2026-11-23. Once the whole pipeline worked for the Burger (constant-speed Dubins 3D), the same method was carried over to the QBot: a robot that can accelerate, brake and reverse, with speed v as an extra state dimension.

The conclusion first: the QBot supports the offline 4D `V₀`, 4D MPPI, four filter modes and the stop witness. `backup` / `hj_backup` had no collisions in the recorded batches. 4D corner correction is implemented; with cost-based window merging ([16 §16.9](16_safety_conditions.md)) the solve time per control period is below 0.1 s, but the benefit is small for a robot that can brake, so it stays off by default. The ROS node drives the QBot too, with a simplified QBot model for Gazebo Classic (15.9); it has not run in Gazebo yet.

## 15.1 Robot and units

**QBot = Quanser QBot Platform** (the experimental platform of the hj_nav paper).

| Item | Value | Source |
| --- | --- | --- |
| base | hexagonal, 570 mm across flats, 227 mm high; differential drive + caster | Quanser datasheet |
| robot radius `footprint_radius` | 0.285 m (centred between the two drive wheels) | same; QLabs: the base frame is between the two drive wheels |
| wheel track | 0.390 m | QLabs QBot Platform documentation |
| LiDAR | 0.221 m in front of the base frame, 0.207 m above the floor; 16,800 points per second | QLabs, datasheet |
| acceleration a | [−0.5, 0.5] m/s² | hj_nav paper `sections/Simulation.tex` |
| turn rate ω | [−0.5, 0.5] rad/s | same |
| speed v | [−0.2, 0.8] m/s | same |

The profile is `robots/qbot.yaml`: software range cut-off 2.0 m, control period 0.1 s (10 Hz), map resolution 4 cm.

**Model units** (the dimensionless units fast-brt solves V₀ in): time unit 1/ω_max = 2 s, length unit v_max/ω_max = 1.6 m. Then ω_max = 1, v_max = 1, v_min = −0.25, a_max = 1.25. The speed unit is 1.6 m / 2 s = 0.8 m/s, so −0.2 m/s is −0.25 in the model (the first configuration had −0.125 by mistake; fixed).

**State order**: in nav_core the 4D state is (x, y, θ, v), so the first three dimensions are still the pose and mapping, LiDAR and ROS code need no changes; fast-brt's V₀ is (x, y, v, θ), and the order is swapped only when querying V₀ (`Scene._v0_states`). The control is (a, ω).

## 15.2 How the speed limits enter HJ

odp's `DubinsCar4D` has no limits on v at all. Two options:

| Option | How | Problem |
| --- | --- | --- |
| **dynamics saturation** (adopted) | at v_min the robot cannot decelerate further, at v_max it cannot accelerate further (HJ_local_update's `dubins_4d`); the v axis is exactly [v_min, v_max] | the only doubt is the extrapolated ghost points at the v boundary; checked, no effect |
| hj_nav's speed bands | widen the v axis, add the bands v < v_min − 0.05 and v > v_max + 0.05 as obstacles to the avoid set, multiplied by λ = 10⁴ | mixed units (taking the min of m/s and m²); with λ = 1 numerical error inflates the unsafe set by about 1 m (`~/Codes/hj_nav/BRT_payoff_fix_record.md`); also allows up to 0.85 m/s |

`fast-brt/experiments/speed_limits_4d.py` compares three settings (saturation, saturation with a widened v axis, λ speed bands) on a half-plane wall and a primitive segment, with rollouts (the best of a large set of simulated bang-bang control sequences) as ground truth: **the three values differ by < 10⁻⁴**. Saturation is the simplest, and V stays a length, so it is used.

The same experiment found that the first-order scheme (odp's `low`) is **optimistic** for a few states on coarse grids, concentrated on escapes at v = v_max that accelerate past the segment's end point:

| Grid (model units) | Share misjudged as safe | Median bias at v_max |
| --- | --- | --- |
| dx 0.05, θ 36, v 11 | 0.10% | +0.0073 |
| dx 0.05, θ 72, v 21 | 0.17% | +0.0075 |
| dx 0.025, θ 36, v 11 | 0.03% | +0.0017 |

The error mainly converges with the x, y grid; refining θ and v barely helps. Larger α gives larger error (α 5 / 10 / 20 / 40: misjudged 0.03 / 0.00 / 0.10 / 0.23 %), but the differences are small, so **4D also uses α = 20**, consistent with 3D.

## 15.3 Offline V₀

`fast-brt/configs/v0_dubins_4d.json`:

- **horizon T = 1.6** (3.2 s): measured in numpy, the value changes by < 10⁻⁵ at t = 1.6 and stops changing after 1.81 (2 in 3D). The robot can brake, so it converges quickly.
- **grid** 385 × 385 × 11 × 36: x, y ∈ [−4.8, 4.8], 3T wide, so that the long-face cap l_ref ≥ 2vT (only then is the value along the middle of a long face exact); dx = 0.025 (4 cm); faces shorter than l_min = 0.224 (36 cm) are extended to l_min.
- solved on mars-14 in 143 s, 192 steps, 235 MB file, in release `v0-2026-11-23` (`robots/v0_release.yaml`, `python scripts/fetch_v0.py --all`).

**Two checks**:

1. **odp and numpy agree**: on a small 97 × 97 configuration (`v0_dubins_4d_coarse.json`), the odp solve and `export-v0 --solver numpy` (`fast_brt.corner.Stepper4D`, bit-identical to HJ_local_update's `value_change_numpy`) differ by at most 1.9 × 10⁻⁶ (float32 rounding), and no point near the zero level set has a different sign.
2. **physically plausible**: heading straight at a wall at full speed, the closest distance from which the robot can still avoid it:

| Speed | V₀ | braking straight only needs |
| --- | --- | --- |
| 0.8 m/s | 0.636 m | 0.640 m |
| 0.6 m/s | 0.388 m | 0.360 m |
| 0.4 m/s | 0.192 m | 0.160 m |

At full speed, braking while turning avoids a little more; the extra 2–3 cm at low speed is the first-order scheme's error on the safe side. The optimal control u* is full braking plus turning.

## 15.4 Online: what changed in nav_core

| Part | 3D (Burger) | 4D (QBot) |
| --- | --- | --- |
| robot model (`robots/dynamics.py`) | constant-speed arcs | exact solution: v changes linearly up to the limits, position is the analytic integral of v(cos θ, sin θ) |
| pursuit | steer towards the goal | same, desired speed v_max·cos(heading error), slowing near the goal, acceleration tracks it |
| MPPI | samples ω | samples (a, ω); the decay distance of the soft obstacle cost widened to the filter's clearance + 2 cm (see below) |
| way out (witness) | enter a free loiter circle and circle | **brake to a stop**: each sub-step a = clip(−v/dt, ±a_max), so the speed reaches exactly 0; candidates differ only in steering (the HJ closed-loop turn rate, then ±1, 0, ±0.5). Stopped is safe forever (obstacles do not move, and the map only gains free space) |
| `hj` / `hj_backup` | HJ escape ω = sign(∂V/∂θ) | (a, ω) = (a_max sign(∂V/∂v), sign(∂V/∂θ)) |
| corner correction | yes ([13](13_online_local_update.md)) | implemented; needs numba. Off by default (small benefit); if turned on, use `corner_grouping="cost"` ([16 §16.9](16_safety_conditions.md)) |

**The way-out check models obstacles with the free region only** (`rect_margin`, False by default in 4D). When the backup filter checks a way out, the modelled obstacle used to be "outside the free region ∪ the primitive rectangles". The free region comes from a distance transform of the map (points farther than the robot radius from any non-free cell), which is already the true C-space with round corners and safe on its own; the rectangles only add conservatism. For the QBot, with a radius of 0.285 m, the rectangles are far too conservative:

- each face is extended by one robot radius at both ends (square corners);
- where a boundary run meets unknown space, its broken end is also extended by one robot radius;
- the rectangle's thickness reaches into free space beyond the face's end points.

Measured: the robot stopped 9.7 cm from a real obstacle; after a map update, the rectangle of the L's bottom side grew onto the robot (modelled margin −0.02 m), and it never found a way out again and stayed stopped forever. With the free region only, MPPI + backup barely intervenes in the arena. The 3D default is unchanged.

**MPPI and the filter must agree**: MPPI used to penalize heavily only within 3 cm of obstacles and planned paths hugging the edges, while the filter requires a clearance of 6 cm (1.5 cells); the 4D way out is to stop, and after stopping MPPI proposes the same path again, so the robot freezes. So the QBot's MPPI soft-penalty decay distance is clearance + 2 cm.

## 15.5 Maps

Generated by `nav_core/scripts/make_qbot_worlds.py` into `turtlebot3/turtlebot3_controls/worlds/`:

| world | Name in batches | Layout | Start, episodes | What it mainly tests |
| --- | --- | --- | --- | --- |
| **`qbot_arena.world`** (arena) | `arena` | modelled on Quanser's 3.6 m × 3.6 m arena. An L-shaped obstacle in the middle (concave corner facing the top left), a pillar near the north-west corner | north-west corner (−1.4, 1.4); 5 goals (the other three corners, inside the L's concave corner, along the north wall) × 8 = 40 episodes | **concave corners**: the inside corner of the L is where the primitive union leaks most, and what the corner repair mainly fixes |
| **`qbot_occluded.world`** (occluded) | `occluded6` | 6 m × 6 m. Three screens, a box hidden behind one end of each; two pillars | (−2.6, 2.6); 6 goals, 35 episodes | **late detection**: a box only becomes visible after rounding the end of a screen, so the repair must be ready in time; many corners, the longest queue |

All obstacles are 0.4 m high boxes; the LiDAR scan plane is at 0.207 m. There are also gap worlds `gap0.7`–`gap1.2` (a wall with an opening in the middle), generated by `filter_batch.py`.

The QBot is 0.57 m wide and obstacles are grown with square corners, so passages are either about 1 m wide or closed (below 0.75 m only in the pockets behind the screens and between a pillar and the walls of a corner). The first version used 0.75–0.8 m passages, which leaves only about 6 cm of room after the robot width and the clearance on both sides, and the filter blocked almost all the time.

## 15.6 Results

Batch (`filter_batch.py --robot qbot --filters none backup hj hj_backup --nominals pursuit mppi --t-max 60`, unknown occupied, goal radius 0.2 m, 2026-11-23); reached / collisions / timeouts, intervention rate in brackets; raw data [`figures/batch_qbot.csv`](figures/batch_qbot.csv):

| World | nominal | no filter | `backup` | `hj` | `hj_backup` |
| --- | --- | --- | --- | --- | --- |
| arena (40 runs) | pursuit | 14 / **26** / 0 | 20 / 0 / 20 (0.52) | 28 / **2** / 10 (0.24) | 14 / 0 / 26 (0.60) |
| | MPPI | 34 / 0 / 6 | 34 / 0 / 6 (0.0) | 34 / 0 / 6 (0.019) | 29 / 0 / 11 (0.099) |
| occluded 6 × 6 (35 runs) | pursuit | 8 / **27** / 0 | 11 / 0 / 24 (0.67) | 14 / **2** / 19 (0.36) | 9 / 0 / 26 (0.66) |
| | MPPI | 35 / 0 / 0 | 35 / 0 / 0 (0.0) | 32 / 0 / 3 (0.043) | 24 / 0 / 11 (0.15) |

- **Neither `backup` nor `hj_backup` collides**; `hj` collides with pursuit. These runs did not enable the 4D corner correction; it was implemented later and is still off by default, see §15.8.
- **MPPI does not collide on its own**, the filters barely intervene (`backup` intervention rate 0), and the arrivals equal those without a filter; the remaining 6 timeouts in the arena also happen without a filter: MPPI stops near the goal (the obstacle soft penalty balances the cost to the goal), not caused by the filter.
- **`hj_backup` times out more** (MPPI: 11 in the arena, 11 in the occluded world): HJ starts escaping (braking and turning) 2 cm from the BRT, as in 3D ([05](05_safety_filter.md) §5.8).
- **pursuit with a filter times out a lot**: see the first item of 15.7.
- Compute: 10–25 ms per step (without corner correction), control period 100 ms.

The first batch used the Burger's goal radius of 0.1 m, with one goal only 0.4 m from the north wall: MPPI stopped 0.13–0.31 m from the goal 17 times and was counted as a timeout. The table is the rerun with a 0.2 m radius and that goal moved to (−0.4, 1.2).

Single runs (`run_sim.py --robot qbot --x0 -1.2 0 0 --goal 1.2 -1.2`, arena, MPPI): `backup`, `hj`, `hj_backup` all reach the goal without collision; without a filter, pursuit drives into the L. `hj` with pursuit starting inside the L's concave corner collides: as in 3D, classic `hj` leaks at concave corners; this run used the default settings, without the 4D corner correction.

## 15.7 Known issues and next steps

- **pursuit freezes easily**: pursuit does not look at the map and keeps heading at obstacles; the 4D way out is to stop, and after stopping pursuit still points the same way, so the robot stays stopped (timeout). 3D does not have this, because its way out is circling and the robot keeps moving. This is a problem of the nominal controller.
- **latency of the 4D corner correction**: one window takes 0.6–1.2 s (numba), see 15.8; with cost-based window merging, waiting drops 8–10× and the solve time per period is 0.06–0.08 s ([16 §16.9](16_safety_conditions.md)).
- **ROS node**: 4D support and the Gazebo Classic model are done (15.9), to be run on the desktop ([14.8](14_ros2_desktop_test.md#148-qbot-dubins-4d-in-gazebo-classic)). Before the real robot:
  - the real LiDAR is turned 90° (`laser_joint` yaw 1.5708 in hj_nav_ws), while the node assumes scan angle 0 = robot heading: add the mounting yaw to the profile / node;
  - the Quanser ROS 2 driver: check that it takes `geometry_msgs/Twist` on `/cmd_vel` and publishes `/odom` from zero at the start, with the forward speed in the twist;
  - timing on the QBot's Jetson (`decide_s` against the 0.1 s period);
  - the real scan has about 1680 points per turn: check `decide_s` of the mapping step.

## 15.8 4D corner correction (2026-11-23)

**Relation to the labmate's 4D local update**: in HJ_local_update, the labmate finished (2026-11-16) a 4D "per-time-step" local update (`numpy_impl/local_update_4d.py`, `hcl_impl/local_update_4d.py`, `compute/direct_4d.py`). It needs each face's values at every time step, aligned exactly with the grid, so it is not used online (the decision of [13](13_online_local_update.md)). What we reuse is its numerical scheme: `fast_brt.corner.Stepper4D` is bit-identical to its `value_change_numpy` (`dubins_4d`). Online we still use the stationary local update in corner windows, now extended to 4D.

**Windows**: in 3D the window half width = reach (v·T) + 1.5. Copied to 4D, reach = v_max·T = 1.6 units (2.6 m), too large; and since the robot can brake, a single face's BRT reaches out only about 0.4 units (the braking distance). So 4D windows are sized by the braking distance (`fast_brt.corner.window_defaults`): range of influence 1.5·v_max²/(2a_max) = 0.6, half width 0.6 + 0.8 = 1.4, frozen edge band 0.6, dx 0.05 (8 cm), v and θ with V₀'s 11 and 30 points: about 1.07 million points per window. The bounds of dV/dv (which set the dissipation in v) are computed from U only once per solve.

**L-shaped concave corner** (two 3.2 m walls, real V₀, against a direct solve advanced to convergence on the same window):

| Window (θ, v, dx) | Points | Stationary update | States the union leaks | After correction | Mean / maximum \|V − joint\| near the zero level set |
| --- | --- | --- | --- | --- | --- |
| 30, 11, 0.05 (default) | 1.07 M | 1.1 s (direct solve 11.5 s) | 493 (0.19%), U at most 0.17 | 3 | 0.0032 / 0.069 |
| 20, 6, 0.05 | 0.39 M | 0.7 s | 320 | 8 | 0.0038 / 0.087 |
| 20, 6, 0.0625 | 0.27 M | 0.5 s | 182 | 4 | 0.0053 / 0.113 |

Leaks occur only at speeds of 30–80 cm/s, all within 0.65 units (1 m) of the corner, inside the usable region. After correction V ≤ U holds everywhere; the few remaining points differ by only 0.0002–0.006. Coarser windows are less than twice as fast with larger error, not worth it.

**The problem is speed**: windows on real maps took 5–6 s (one arena window contained 24 faces and 37 corner pairs; interpolating the union U and the 1271 update sweeps took half each). `PrimitiveV0.min_value` was added for this: faces are processed from near to far, and a face is not interpolated at a point where it cannot go below the current minimum (V₀ ≥ ℓ₀ − drop, drop = the maximum of ℓ₀ − V₀ on the grid); the result is bit-identical to `value()`, and U went from 11.1 s to 2.9 s. With the QBot's 0.1 s control period and 0.8 m/s top speed, a 5 s solve cannot keep up even on a background thread.

**Closed loop** (`hj` + pursuit, from the L's concave corner to (−1.3, 0.2)): without correction it reaches the goal, minimum 2.0 cm; with correction in `delayed` (solve time counted honestly) it reaches the goal, minimum 4.7 cm, 17 solves totalling 142 s; with `sync`, 276 solves totalling 1800 s, and it times out.

**numba compilation** (2026-11-23, the direction the user chose: same method, any angle): `fast_brt/corner_numba.py` compiles the stationary update's loop (the same Jacobi sweeps, the same 32-bit arithmetic) and the pruned interpolation of the window's initial U into multithreaded code, **bit-identical** to the numpy version (test `test_numba_backend_is_bit_for_bit_numpy`, 3D and 4D). numba is an optional dependency: used automatically when installed (`backend="auto"`), numpy otherwise. The rectangle cost of the initial region is also now computed only on the x-y plane. With `numba==0.56.4` on Humble's Python (3.10, numpy 1.21.5), 12 threads:

| Largest window in the arena (24 faces, 37 corner pairs) | numpy | numba |
| --- | --- | --- |
| whole window | 12.9 s | **0.95 s** |
| of which the stationary update (1271 sweeps) | 9.2 s | 0.77 s |
| of which the initial U and the rest | 3.6 s | 1.0 s single-threaded; parallel, the whole window minus the update is only 0.18 s |
| all 12 windows of the arena | — | 14.1 s |

Closed loop (`hj` + pursuit, from the concave corner): `delayed` 24 solves, mean 1.24 s, reaches the goal, minimum 4.7 cm (numpy version 145 s, now 34 s); `sync` 276 solves, mean 0.59 s.

**Two problems remained**:

1. **re-solves too frequent**: with `sync`, 276 re-solves in 300 periods. The faces extracted from the map jitter every period, and any change beyond `corner_reuse` (0.02 units = 3.2 cm in 4D) triggers a re-solve.
2. **about 1 s latency**: at the QBot's top speed of 0.8 m/s the robot moves 0.8 m during one solve, so the window the background thread delivers is always stale (with `delayed`, 1118 "corner × period" pairs used a stale window).

`hj`'s default stays on in 3D, off in 4D.

2026-12-01: the second problem (queueing and latency) is largely solved by cost-based window merging: one larger window per obstacle is cheaper than several standard windows, and waiting drops 8–10×; see [16 §16.9](16_safety_conditions.md).

For the batches after the re-solve rules changed (frontier faces kept out of windows, only the geometry inside the window compared, a tolerance of 1.5 cells) and the range / speed / latency analysis, see [16](16_safety_conditions.md).

## 15.9 ROS node and Gazebo (2026-12-01)

The conclusion first: `fastbrt_nav` drives the QBot with the same loop as the Burger; only the state (with v) and the conversion of the filter's (a, ω) into `/cmd_vel` are new. In the ROS-free emulation MPPI + `hj_backup` crosses the arena without collision; Gazebo runs are next ([14.8](14_ros2_desktop_test.md#148-qbot-dubins-4d-in-gazebo-classic)).

**Node** ([`nav_node.py`](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py)):

| Step | Burger (3D) | QBot (4D) |
| --- | --- | --- |
| state | pose from `/odom` | pose + forward speed v from the `/odom` twist |
| filter output per sub-step | ω | (a, ω) |
| `/cmd_vel` per sub-step | (constant v, ω) | (mean speed of the sub-step under a, ω), speed clipped to [v_min, v_max] |
| speed for the next period | — | odometry speed + (model end speed − commanded mean speed) |

Why the last row: a robot driven by speed commands follows the mean speed, so its odometry reports the mean speed, while the model's state is the speed at the end of the sub-step. When accelerating, the measured speed is lower by a·h/2 (1.25 cm/s at most), and the filter underestimates the braking distance by about v·h/2 (2 cm at 0.8 m/s). In the emulation this was enough for `pursuit + hj_backup` to touch the L (−0.5 cm) and for `pursuit + hj` to go 2.4 cm in; with the correction the minimum clearances are 7.6 cm and 1.4 cm. Commanding the end speed instead also removes the touches, but then the robot runs ahead of the model and every run timed out.

ROS-free emulation, arena, spawn (−1.2, 0, 0), goal (1.2, −1.2), radius 0.2 m, t_max 40 s:

| nominal + filter | Outcome | Time (s) | Interventions | Minimum clearance (cm) |
| --- | --- | --- | --- | --- |
| pursuit + none | collision (first contact 1.9 s) | — | 0 | −15.1 |
| MPPI + none | reached | 5.0 | 0 | 5.9 |
| MPPI + backup | reached | 5.0 | 1 | 6.9 |
| MPPI + hj | reached | 6.7 | 11 | 9.5 |
| MPPI + hj_backup | reached | 7.2 | 21 | 8.3 |
| pursuit + backup | timeout | — | 387 | 7.9 |
| pursuit + hj_backup | timeout | — | 371 | 7.6 |

The pursuit timeouts are the known freeze of 15.7 (pursuit keeps pointing at the obstacle after the stop), not a ROS problem.

**Gazebo model** (`turtlebot3_controls/models/qbot/`, Gazebo Classic only): cylinder base with the profile's footprint radius 0.285 m, `gazebo_ros_diff_drive` (track 0.390 m, wheel radius 0.04445 m, odometry from the wheel encoders, so it starts at zero at the spawn pose), `gazebo_ros_ray_sensor` LiDAR at (0.221, 0, 0.207) m facing forward, 360 beams at 10 Hz. Dimensions from `robots/qbot.yaml` and the hand-measured URDF of hj_nav_ws (`src/robot_utils/description`), which has no Gazebo plugins (their Gazebo runs used a TurtleBot3 Waffle). Launch: `ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot`.

**Burger fix found on the way**: `gazebo_ros_diff_drive` publishes the Gazebo world pose as odometry by default (`odometry_source` 1); the TurtleBot3 models keep that default, so in Gazebo Classic the node moved the Burger's pose by the spawn pose twice. The Burger's Classic launch file now spawns it with `odometry_source` 0 ([14.3](14_ros2_desktop_test.md#step-3-build)).

