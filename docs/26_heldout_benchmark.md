# 26 Held-out navigation benchmark · 2026-12-15

The [full MPPI comparison](27_filter_benchmark.md) covers M0–M7 and B_hj on the same 240 cases, totaling 2,160 runs. It explains global CFL, FIFO scheduling and 12,773 local solves, with outcomes by map.

**Burger had 9 fewer collisions and 7 more arrivals with local update.** Two previously successful cases collided, and two cases timed out. QBot changed outcome only on 058, from collision to arrival. Keep the frozen settings for the desktop comparison. Use the development set or new scenarios for further tuning.

All 480 runs are included. Each cell counts **arrivals / collisions / timeouts**. There were no initialization failures, filter errors or unsupported runs.

| Robot | Map family | M4 | M5 |
| --- | --- | ---: | ---: |
| Burger | hj | 30 / 10 / 0 | 35 / 5 / 0 |
| Burger | occluded | 40 / 0 / 0 | 40 / 0 / 0 |
| Burger | gaps | 33 / 7 / 0 | 35 / 3 / 2 |
| **Burger** | **all** | **103 / 17 / 0** | **110 / 8 / 2** |
| QBot | arena | 38 / 0 / 2 | 38 / 0 / 2 |
| QBot | occluded6 | 36 / 1 / 3 | 37 / 0 / 3 |
| QBot | gaps | 21 / 0 / 19 | 21 / 0 / 19 |
| **QBot** | **all** | **95 / 1 / 24** | **96 / 0 / 24** |

### Paired outcomes

**Burger**. Ten collisions became arrivals (009, 011, 015, 016, 017, 021, 038, 088, 101, 114). One became a timeout (116). Two arrivals became collisions (002, 030) and one became a timeout (100). Six collisions remained (007, 012, 022, 096, 111, 112). In 100 joint arrivals the median change in travel time was 0 s and in path length less than 0.001 m in magnitude.

Only M4 collided in 11 pairs and only M5 in 2 (two-sided exact McNemar p = 0.0225). Only M4 arrived in 3 pairs and only M5 in 10 (p = 0.0923). These unadjusted tests describe this set of maps. The arrival comparison is less conclusive than the collision comparison.

**QBot**. The 95 joint arrivals had median paired differences of 0 s and 0 m. Only 058 changed from collision to arrival. Both tests gave p = 1.0. The same 24 cases timed out in both arms, 19 of them in `gaps`. At widths 0.70, 0.85, 1.00 and 1.20 m, both arms reached 0, 5, 10 and 6 of ten goals respectively. Starts and goals differ by width, so this does not isolate the effect of width.

**Timeout check**. For all 24 QBot timeout pairs, neither arm got 5 cm closer to the goal at any point in the last 10 s relative to the start of that interval. In 21 pairs, both filters modified at least half the periods in those 10 s. Review these for planner–filter conflict. In the other three (100, 104, 112) neither filter modified any controls in that interval. The post-hoc `tail10_*` check and the preset `conflict_review` test over any 5 s window flagged the same 21 pairs. These flags do not establish causality. There is little evidence that simply extending the timeout would resolve the stalls.

**Solver convergence**. All 3,117 Burger repairs reported convergence. Nine of 770 QBot repairs did not converge, on `occluded6` cases 044, 053, 055, 060, 066, 068 and 072. All seven reached the goal. None of those cases overlapped the timeouts.

### CBF and timing diagnostics

| Robot | Method | Infeasible / attempted substeps | % | Affected runs | Median episode p95 (ms) |
| --- | --- | ---: | ---: | ---: | ---: |
| Burger | M4 | 879 / 50036 | 1.76 | 113 | 28.9 |
| Burger | M5 | 1633 / 61460 | 2.66 | 113 | 538.8 |
| QBot | M4 | 201 / 74222 | 0.27 | 35 | 36.9 |
| QBot | M5 | 285 / 74720 | 0.38 | 40 | 187.0 |

An infeasible substep means the filter found no candidate passing its discrete test. Failure counts depend on the number of substeps and how soon an episode ends. Burger recorded a larger infeasible fraction with repair even as collisions decreased. The p95 column measures elapsed time for mapping, planning and filtering, including work done to simulate delayed publication. Measure the threaded controller separately in Gazebo.

[summary_by_map.csv](../nav_core/benchmarks/results/heldout_20261215/summary_by_map.csv) · [paired_by_map.csv](../nav_core/benchmarks/results/heldout_20261215/paired_by_map.csv) · [case_pairs.csv](../nav_core/benchmarks/results/heldout_20261215/case_pairs.csv) · [provenance.json](../nav_core/benchmarks/results/heldout_20261215/provenance.json)

## What changed between M4 and M5?

Both arms used MPPI on the accumulated LiDAR map, followed by strict HJ-CBF on inward face primitives. M5 alone enabled local corner repair. The [selected configuration](../nav_core/benchmarks/study.yaml) fixes `unknown=occupied`, `gamma=0.2`, zero extra CBF margin and zero sensor noise. Warnings only log events. M5 uses fresh `active_set`, global CFL, full padding, 30 heading samples and FIFO. Burger groups windows with `cover`, QBot with `cost`. The [solver decision](25_solver_decision.md) explains the choices.

Each robot has 120 [frozen test cases](20_benchmark.md), 40 per map family. The gap family contains ten pairs per width, 0.35/0.45/0.55/0.65 m for Burger and 0.70/0.85/1.00/1.20 m for QBot. Within each pair the full start state, xy goal, LiDAR seed and MPPI seed match. The master seed is 42. Only offline feasibility checks and scoring use ground truth. The goal radius is 0.10 m for Burger and 0.20 m for QBot. Each run stops at first sampled contact, arrival or 100 s of simulation time.

## Cases to replay

![Burger 009 and 002, with and without local update](figures/heldout_burger_pairs.png)

- **Burger 009**. M4 collided at 2.775 s. M5 arrived at 26.925 s despite 34 infeasible CBF substeps. M4's last decision started at 2.6 s with `h=+0.75 mm`. That sampled value did not rule out contact later in the period.
- **Burger 002**. M4 arrived at 32.65 s. M5 first logged infeasibility in the period starting at 4.8 s and collided at 8.95 s. Its first warning came at 5.4 s, after the first infeasible period.
- **QBot 058**. M4 collided at 11.08 s. M5 arrived at 26.29 s with 0.125 m minimum sampled clearance. Both arms recorded infeasible substeps.

These are paired observations. They isolate the effect of enabling repair on outcomes, but do not identify the responsible PDE window or prove a general safety guarantee. A small negative minimum clearance measures overlap at the first detected contact. It says little about collision severity.

## Reproduce and verify

Use a fresh output directory, both V0 assets and the environment in [19](19_simulation_runs.md). The original run used Python 3.10.21 with four Burger and eight QBot workers concurrently. Each process runs independent episodes. Use `--workers 1` to run serially. Publication follows the deterministic work-based delay model. Parallel wall times include CPU contention and cannot establish real-time performance.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256
shasum -a 256 benchmarks/study.yaml
out=outputs/heldout_reproduction
python -m benchmarks.run --robot burger --split test --config benchmarks/study.yaml \
  --methods M4 M5 --workers 4 --out "$out/burger"
python -m benchmarks.run --robot qbot --split test --config benchmarks/study.yaml \
  --methods M4 M5 --workers 8 --out "$out/qbot"
python -m benchmarks.study_report "$out"
python -m benchmarks.study_plot "$out/burger" --out "$out/burger_pairs.png"
```

The working tree included uncommitted changes over `19d3ff7` and fast-brt `be51247`. The local run directory `nav_core/outputs/heldout_20261215/` retains the source snapshot, `pinned.sha256`, per-robot metadata, resolved YAML, manifests, episodes and all trajectories. The study YAML SHA-256 is `78f50c691eb6e9d9bbc04d47045fd1edb4f9520e039398aba855fe3ab0b9b37c`. A checkout of the two commits alone omits changes used here.

The report checks matched case IDs and inputs, then replays logged commands against each sampled state transition. It recomputes clearance, first event, path, timing and conflict flags. Collision checks sample every 25 ms for Burger and 10 ms for QBot.

## Desktop handoff

After [ROS 2 setup](14_ros2_desktop_test.md), run one launch at a time, stopping Gazebo between runs. Repeat each command with `false` for M4. These commands transfer the map, pose and goal. The ROS node uses real worker timing and does not expose the scenario MPPI seed. Treat this as a geometry and timing check. Gazebo was not run in this benchmark.

```bash
run_burger_pair() {
  ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=burger gazebo:=classic \
    nominal:=mppi filter:=hj_cbf unknown:=occupied corners:="$2" corner_mode:=thread \
    corner_grouping:=cover corner_queue:=fifo cbf_monitor:=true \
    x_pose:="$3" y_pose:="$4" yaw_pose:="$5" goal:="$6" \
    log_path:="$HOME/burger_${1}_corners_${2}.csv"
}
run_burger_pair 009 true 0.15131884275980878 -0.2664453826238745 2.078768297054527 '[-0.7000867223324756, 0.46253988657882583]'
run_burger_pair 002 true -0.14288231905885307 -0.6033984860237804 3.1071407288352813 '[0.48272602534064746, 0.7478290353534404]'
```
