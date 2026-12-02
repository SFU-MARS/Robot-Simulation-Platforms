# 17 Code review guide: checking in actual run order

Updated: 2026-11-30.

This is not an algorithm derivation but an implementation map. Start a review from the command-line entry and follow the actual call chain, so you do not misjudge the whole system's behaviour from one class alone.

Current defaults:

```text
nominal = mppi
filter  = hj_backup
unknown = occupied
```

The two core review questions:

1. does the implementation match the plan;
2. are safety, task completion and the online deadline each validated separately.

## 17.1 First fix the configuration under review

Different filters make different claims. Before reviewing, write down:

| Configuration | Main use | Certificate boundary |
| --- | --- | --- |
| `none` | nominal baseline | none |
| `backup` | witness-certificate baseline | geometric continuation |
| `hj` | classic HJ / corner-repair experiments | no backup certificate |
| `hj_cbf` | discrete HJ-CBF experiments | no backup certificate |
| `hj_backup` | current default | witness validation |

Do not write zero collisions of `hj` / `hj_cbf` in some batch as the same guarantee as `hj_backup`.

## 17.2 Offline: generating the reusable `V₀`

### Commands

```bash
cd fast-brt

# Burger / Dubins 3D
python -m fast_brt export-v0 --config configs/v0_dubins_3d.json

# QBot / Dubins 4D
python -m fast_brt export-v0 --config configs/v0_dubins_4d.json

# small local grid, no odp needed
python -m fast_brt export-v0 \
    --config configs/v0_dubins_4d_coarse.json --solver numpy
```

### Call chain

| Order | What to check | Code |
| --- | --- | --- |
| 1 | the config is BRT, linear, low, with correct dynamics parameters | [`config.py`](../fast-brt/fast_brt/config.py), [`configs/`](../fast-brt/configs/) |
| 2 | the canonical initial value `l0` represents a length-zero face | [`v0.py`](../fast-brt/fast_brt/v0.py), [`primitive.py`](../fast-brt/fast_brt/core/primitive.py) |
| 3 | the solver applies the BRT recursion at every step | [`solve_v0`](../fast-brt/fast_brt/v0.py) |
| 4 | the output meta records dynamics, alpha, encoding, accuracy and horizon | [`export_v0`](../fast-brt/fast_brt/v0.py) |
| 5 | the release hash matches the robot manifest | [`robots/v0_release.yaml`](../robots/v0_release.yaml) |

What is solved here is a full-state BRT: `(x, y, theta)` for the Burger, `(x, y, v, theta)` for the QBot. The online obstacle geometry is 2D, which is not the same as "a 2D BRT".

### Quick tests

```bash
cd fast-brt
python -m pytest -q tests/test_v0.py tests/test_query.py tests/test_corner.py
```

## 17.3 Online start-up

### Default command

```bash
cd nav_core
python scripts/fetch_v0.py --all
PYTHONPATH=. python scripts/run_sim.py
```

[`run_sim.main`](../nav_core/scripts/run_sim.py) creates, in order:

1. [`RobotProfile`](../nav_core/nav_core/robots/profile.py): robot, sensor, map, units;
2. [`World`](../nav_core/nav_core/sim/world.py): only for simulation raycasts / ground-truth collisions;
3. [`MPPI`](../nav_core/nav_core/nominal/mppi.py): the default nominal controller;
4. [`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py): the default safety filter;
5. [`OccupancyGrid`](../nav_core/nav_core/mapping/occupancy.py): the robot's own accumulated map.

Review checkpoint: `World` must not leak into the nominal controller or the filter. It may only generate scans, check real collisions and draw the ground truth.

## 17.4 Each control period

Main loop: [`run_episode`](../nav_core/nav_core/sim/loop.py).

| Order | Data change | Key code | Review question |
| --- | --- | --- | --- |
| 1 | robot pose → sensor pose | [`RobotProfile.sensor_pose`](../nav_core/nav_core/robots/profile.py) | is the LiDAR offset applied? |
| 2 | raycast / `/scan` → range data | [`World.raycast`](../nav_core/nav_core/sim/world.py) | do `nan`, `inf`, `range_min` follow REP 117? |
| 3 | scan → accumulated grid | [`OccupancyGrid.integrate_scan`](../nav_core/nav_core/mapping/occupancy.py) | is the current default counts `tau=0.2` + `graze=0.3`? |
| 4 | pose + goal + grid → `u_nom` | [`MPPI.control`](../nav_core/nav_core/nominal/mppi.py) | does the nominal controller only optimize the task, without posing as a safety layer? |
| 5 | grid → `Scene` | [`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) | are footprint, unknown policy and frontier consistent? |
| 6 | `u_nom` + Scene → executed controls | filter classes | where is the final gate? |
| 7 | dynamics integration | [`run_episode`](../nav_core/nav_core/sim/loop.py) | is collision / goal checked at every sub-step? |

The full geometric process of mapping is in [18](18_obstacle_detection.md).

## 17.5 `Scene`: from grid to HJ value

### A. Backup region

[`free_region`](../nav_core/nav_core/mapping/boundary.py) takes the connected component containing the robot from the footprint-shrunk free cells.

- `unknown=occupied`: unknown space is outside the region;
- `unknown=free`: only detected occupied cells are outside the region.

Review checkpoint: `unknown=free` needs an extra sensing assumption; it cannot be called safe just because the simulation did not collide.

### B. C-space obstacle faces

[`extract_obstacles(grid, offset=r)`](../nav_core/nav_core/mapping/obstacles.py) refits the C-space faces from the current grid every period. [`ObstacleTracker`](../nav_core/nav_core/mapping/tracking.py) only provides stable IDs and events; it does not freeze geometry.

With `unknown=occupied`, [`boundary_edges`](../nav_core/nav_core/mapping/boundary.py) also adds the frontier edges.

Review checkpoint: physical faces, C-space faces and the frontier must not be mixed up; see [18 §18.1](18_obstacle_detection.md).

### C. Primitive placement

[`place_faces`](../nav_core/nav_core/safety/scene.py) calls [`PrimitiveV0.place`](../fast-brt/fast_brt/query.py):

```text
face end points + free normal
        ↓
inward rectangle placement
        ↓
transform query state into local frame
        ↓
interpolate the same offline V₀
```

Review checkpoints:

- short faces are extended to `l_min`;
- long faces only have their thickness capped, their physical length is not shortened;
- the free-space normal points the right way;
- for QBot queries the state order is converted from `(x,y,theta,v)` to `(x,y,v,theta)`.

### D. Optional corner correction

With `corners=true`:

1. [`find_corners`](../fast-brt/fast_brt/corner.py) finds face pairs that are close, touching or crossing;
2. [`corner_windows`](../fast-brt/fast_brt/corner.py) groups nearby corners;
3. [`solve_window`](../fast-brt/fast_brt/corner.py) runs the stationary BRT update starting from the primitive union;
4. `Scene.value`, `hj_margin`, `hj_control` take the corrected value inside a window.

Frontier corners are not corrected by default. `sync` solves on the spot, `delayed` counts the solve latency honestly in simulation, `thread` is for the ROS background worker.

Review checkpoint: the local update only lowers the union value, but "more conservative" is not an end-to-end certificate; also check the repair arrival deadline and stale windows.

## 17.6 Filter decision

### `backup`

[`BackupFilter`](../nav_core/nav_core/safety/backup_filter.py):

```text
simulate nominal for one period
        ↓
trajectory has clearance and endpoint has a witness?
        ├── yes: accept and commit new witness
        └── no:  execute previously committed witness
```

The Burger's witness ends on a loiter circle; the QBot's ends braked to `v=0`.

### `hj`

[`HJFilter`](../nav_core/nav_core/safety/hj_filter.py) predicts the nominal sub-steps; as soon as the margin is entered, it switches to the HJ optimal control. It has no committed continuation.

### `hj_cbf`

[`HJCBFFilter`](../nav_core/nav_core/safety/cbf_filter.py) at every sub-step picks, among a finite set of candidates, the control that meets the discrete barrier condition and is closest to the nominal. With finite candidates, sampled time and an approximate value, it is still an empirical method.

### `hj_backup`

[`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py) first runs the HJ proposal, then hands it to the same `_gate` as `backup`. If the proposal has no safe continuation, the committed witness is executed.

This is the current default, and the most important call chain when reviewing the safety boundary.

## 17.7 How to review experiments

Runner: [`filter_batch.py`](../nav_core/experiments/filter_batch.py). Paired statistics: [`paired_compare.py`](../nav_core/experiments/paired_compare.py).

Check at least:

- same maps, starts, goals, random seeds;
- same profile, V₀ release, unknown policy;
- only one intended variable changes;
- report `reached / collision / timeout / init_failed`, not only collisions;
- report minimum clearance, intervention / rejection rate, decision latency;
- corner experiments report solve latency, queue wait and stale-window usage.

The most important controlled comparisons now:

1. `hj_cbf + MPPI` with / without local update: does the repair change pure-HJ safety behaviour;
2. `hj_backup` with / without local update under the same witness certificate: does the repair really improve task completion or efficiency;
3. the current default `MPPI + hj_backup` vs baselines: the overall safety vs completion trade-off.

## 17.8 ROS 2 path

Entry: [`nav_node.py`](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py).

```text
/odom history ─┐
               ├─ timestamp-align every /scan
/scan queue ───┘
        ↓
integrate accumulated grid
        ↓
nominal + filter
        ↓
sub-period timer publishes /cmd_vel
```

Review checkpoints:

- each scan uses the odometry interpolated at its timestamp, not the latest pose;
- on a sensor timeout, zero velocity is sent and the rest of this period's commands are dropped;
- after recovery the backup filter commits a new witness;
- `corner_mode=thread` does not block the control callback;
- the launch defaults match the CLI: `mppi + hj_backup + unknown occupied`.

Full desktop steps in [14](14_ros2_desktop_test.md).

## 17.9 Suggested reading order

1. `run_sim.py` and `run_episode`: the whole loop first;
2. `SceneFilter.scene`: region, faces, frontier and primitives;
3. `HJBackupFilter.__call__` → `BackupFilter._gate`: the default decision boundary;
4. `PrimitiveV0.place/value/query`: the reusable primitive;
5. `find_corners` → `solve_window`: the online local update;
6. `filter_batch.py`: check that the evaluation does not look only at safety and ignore task completion;
7. `nav_node.py`: finally check ROS timing and frame conversion.
