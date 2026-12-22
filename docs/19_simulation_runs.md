# 19 Running and comparing navigation simulations

Navigation uses `active_set` when repair is enabled. Frozen benchmark v1 keeps `value`. Use `--corner-warm active_set` or `--corner-warm cold` for development comparisons. See [P0.1 results and commands](22_warm_start.md).

## 19.1 Setup and controls

Start at the repository root with Python 3.10+ in an active environment. Initialize the submodules on a fresh checkout. The downloader checks the release assets for the profiles. Use `--check` alone with the script if already provisioned. Run all subsequent Python commands from `nav_core/`.

```bash
git submodule update --init --recursive
cd nav_core
python -m pip install -e . matplotlib pytest
export PYTHONPATH=".:../fast-brt:${PYTHONPATH:-}"
python scripts/fetch_v0.py
python scripts/fetch_v0.py --check
mkdir -p outputs/runs
python -m pytest -q tests
(cd ../ros2/fastbrt_nav && PYTHONPATH=.:../../nav_core python -m pytest -q test)
python scripts/run_sim.py --help
python experiments/filter_batch.py --help
```

[make_nominal](../nav_core/nav_core/nominal/__init__.py) selects `mppi` or `pursuit`. [make_filter](../nav_core/nav_core/safety/__init__.py) selects `none`, `backup`, `hj`, `hj_backup` or `hj_cbf`. Robot YAML supplies the dynamics, sensors, map, world and offline value. The default controller, filter and policy are `mppi`, `hj_backup` and `occupied`.

| Entry | Controller / filter / unknown | Corner repair | Time limit / goal radius |
| --- | --- | --- | --- |
| [Single](../nav_core/scripts/run_sim.py) | `--nominal`, `--filter`, `--unknown` | Burger `hj` + `hj_cbf` only, sync | 30 s / 0.10 m (both robots) |
| [Batch](../nav_core/experiments/filter_batch.py) | `--nominals`, `--filters`, `--unknowns` | off unless `--corners` | 100 s / Burger 0.10 m, QBot 0.20 m |
| [ROS 2 launch](../ros2/fastbrt_nav/launch/fastbrt_nav.launch.py) | `nominal:=`, `filter:=`, `unknown:=` | `corners:=auto` as single, `corner_mode:=thread` | no CLI episode limit / Burger 0.10 m, QBot 0.20 m |

[run_episode](../nav_core/nav_core/sim/loop.py) itself defaults to 60 s and 0.10 m. CLI `--t-max` changes simulated time. Only batch exposes `--goal-radius` and `--placements`. Keep a separate output path per run or the default `outputs/sim_burger.png` gets overwritten.

## 19.2 Single episodes

Run either loop independently. The first world is Burger's `hj_reach_target`. The second uses the documented QBot arena start and goal. Each loop compares MPPI alone and all four filters.

```bash
for f in none backup hj hj_backup hj_cbf; do
  python scripts/run_sim.py --robot burger --nominal mppi --filter "$f" \
    --unknown occupied --t-max 30 --out "outputs/runs/burger_$f.png"
done

for f in none backup hj hj_backup hj_cbf; do
  python scripts/run_sim.py --robot qbot --x0 -1.2 0 0 --goal 1.2 -1.2 \
    --nominal mppi --filter "$f" --unknown occupied --t-max 30 \
    --out "outputs/runs/qbot_$f.png"
done
```

Additional Burger runs cover pursuit without a filter, noisy scans with tracking, occlusion and optimistic unknown space. For the two geometry demos see [18](18_obstacle_detection.md).

```bash
python scripts/run_sim.py --nominal pursuit --filter none --out outputs/runs/pursuit.png
python scripts/run_sim.py --noise 0.01 --events --out outputs/runs/noise.png
python scripts/run_sim.py --world ../turtlebot3/turtlebot3_controls/worlds/occluded_4x4.world \
  --x0 -0.9 -1.4 0 --goal 0.9 -0.3 --t-max 100 --out outputs/runs/occluded.png
python scripts/run_sim.py --unknown free --out outputs/runs/free.png
```

## 19.3 Reading a QBot run

The green cross marks the LiDAR origin. Its dotted circle shows the configured range without occlusion. QBot uses a 2 m range and a 0.221 m forward offset. Older figures centred the circle on the base. A blue diamond marks the start and a green star the goal. Black shows the trajectory and footprint, dashed red the true boxes, blue detected obstacles, orange frontier and purple the footprint-shrunk region. White, grey and black cells are free, unknown and occupied respectively.

Local check on 2026-12-15 with the QBot loop above (one trajectory per filter, 0.10 m tolerance). These are ROS-free integration checks. The node emulation in [15 §15.9](15_qbot_dubins4d.md) uses velocity commands and a 0.20 m tolerance.

| MPPI + filter | Status | Time (s) | Min clearance (m) |
| --- | --- | ---: | ---: |
| `none` | reached | 5.49 | 0.068 |
| `backup` | reached | 6.12 | 0.080 |
| `hj` | reached | 7.14 | 0.095 |
| `hj_backup` | reached | 7.14 | 0.095 |
| `hj_cbf` | reached | 7.11 | 0.091 |

**Unreachable goal diagnostic.** With just `--robot qbot`, the CLI retains Burger's start (−0.8, −0.8, 0.2) and goal (0.7, 0.2). The L's vertical wall ends at x = 0.60 m on its right side. Throughout the goal disk the centre is at most 0.10 + 0.10 = 0.20 m from that wall. QBot needs more than 0.285 m. Even the best point overlaps by at least 0.085 m. Increasing time cannot fix this case. Exclude it from feasible-goal comparisons.

At 120 s, MPPI alone and all four filtered versions timed out. With `hj_backup`, minimum clearance was 0.129 m, closest goal distance 0.481 m, with 28 interventions and zero backup rejections. For the same figure at two limits run

```bash
for t in 30 120; do
  python scripts/run_sim.py --robot qbot --nominal mppi --filter hj_backup \
    --t-max "$t" --out "outputs/runs/unreachable_$t.png"
done
```

## 19.4 Paired experiments

1. Hold MPPI fixed and compare each filter against `none`. Hold the filter fixed and replace MPPI with pursuit to isolate the nominal planner. Pursuit ignores the map. A different nominal changes the states visited.
2. For the primitive study, compare `hj_cbf` with repair off/on, then repeat under `hj_backup` for the same witness requirement. Use the same robot, release, worlds, episode IDs, seeds, goal tolerance, range, horizon and time limit. Batch starts use seed 1 and MPPI uses the episode index. Record the commit. A one-run success cannot establish safety.
3. Report collisions and minimum clearance alongside reached, timeout, `init_failed`, other errors, intervention and rejection rates. Compare time and path only on joint successes. Report solve time, stale windows and deadline misses separately. Inline solve time is excluded from the batch filter timing. Modelled delay is for repeatability, not hardware timing.

The first two commands produce aggregate tables. Add `pillar` to Burger for its extra world. `gaps` expands to four widths per robot. Full sweeps are expensive. For a quick command check use a single world and `--t-max 0.2`.

```bash
python experiments/filter_batch.py --robot burger --worlds hj occluded gaps \
  --nominals mppi pursuit --filters none backup hj hj_backup hj_cbf \
  --t-max 100 --goal-radius 0.1 --out outputs/runs/burger.csv
python experiments/filter_batch.py --robot qbot --worlds arena occluded6 gaps \
  --nominals mppi pursuit --filters none backup hj hj_backup hj_cbf \
  --t-max 100 --goal-radius 0.2 --out outputs/runs/qbot.csv
```

Run the loop below in Bash. Give each condition its own file and label. [paired_compare.py](../nav_core/experiments/paired_compare.py) pairs by world and episode, splitting labels as `robot_filter_mode`. The sign test in its table refers to arrivals. For earlier collision statistics see [16](16_safety_conditions.md).

```bash
for f in hj_cbf hj_backup; do
  for mode in off delayed; do
    label="burger_${f}_${mode}"
    extra=()
    if [ "$mode" = delayed ]; then
      extra=(--corners --corner-mode delayed --corner-delay model)
    fi
    python experiments/filter_batch.py --robot burger --worlds hj occluded gaps \
      --nominals mppi --filters "$f" --unknowns occupied --placements inward \
      --t-max 100 --goal-radius 0.1 "${extra[@]}" --label "$label" \
      --out "outputs/runs/$label.csv" --episodes-out "outputs/runs/ep_$label.csv"
  done
done
python experiments/paired_compare.py outputs/runs/ep_burger_hj_*.csv --base off
```

## 19.5 Geometry and scheduling

Use `occupied` for unknown-map navigation. Frontiers bound known free space. With `free`, hidden obstacles may invalidate a plan when revealed. Use this as a sensing ablation. MPPI remains optimistic in both cases. With `none` the policy has no filter to affect.

[Placement](../nav_core/nav_core/safety/scene.py) locates the primitive rectangle relative to the footprint-adjusted face. `inward` aligns the free-facing side and puts thickness behind it. `centered` puts the midline on the face, extending half the thickness into free space. For L = 0.40 m and α = 20 this would be 4.47 cm before cutting or size limits. Batch `centered+cut` also splits long faces, so it changes two settings. For a placement-only comparison use the Python factory with `cut=False` in both arms.

The first command sweeps sensing and placement. The second requests QBot 4D repair with cost-based grouping. Use `sync` for immediate results, `delayed` for simulated availability or `thread` to assess worker contention.

```bash
python experiments/filter_batch.py --robot burger --worlds occluded --filters hj_backup \
  --unknowns occupied free --placements inward centered+cut --ranges 0.8 1.5 \
  --out outputs/runs/geometry.csv
python experiments/filter_batch.py --robot qbot --worlds arena --filters hj_backup \
  --corners --corner-mode delayed --corner-delay model --corner-grouping cost \
  --out outputs/runs/qbot_repair.csv
```

## 19.6 Gazebo Classic

After the build and environment steps in [14](14_ros2_desktop_test.md), start one launch at a time. These commands target simulation. Desktop validation is pending.

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=burger gazebo:=classic \
  nominal:=mppi filter:=hj_backup unknown:=occupied log_path:=/tmp/burger.csv
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=burger gazebo:=classic \
  nominal:=mppi filter:=hj_cbf corners:=true corner_mode:=thread log_path:=/tmp/cbf.csv
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_backup unknown:=occupied log_path:=/tmp/qbot.csv
```
