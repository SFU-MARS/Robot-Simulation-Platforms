# 24 Asynchronous repair, PDE work and early CBF warnings

See [25 Solver and safety-filter decision](25_solver_decision.md). Use global CFL, active_set, FIFO and strict HJ-CBF. Log warnings without intervening.

Keep MPPI followed by strict HJ-CBF, with a fresh global-CFL `active_set` solve when repair is enabled. No new epsilon, backup or controller action. The results below use development data only. [Frozen v1](20_benchmark.md) retains its original delay model and initialization.

## What met the deadline?

[The paced runner](../nav_core/benchmarks/async_repair.py) uses one real worker with `corner_mode=thread`, `corner_queue=priority`, QBot cost grouping and one Numba thread. The compiled sweeps and placement release the GIL. Waiting jobs use the newest geometry. The controller reads completed windows at decision boundaries and otherwise retains an older window or just the primitives. Only shutdown drains the worker. A separate initial tick warms the kernels.

The trial covers the first 10 s of QBot 021, 001 and 017 per arm. Each 100 ms release precedes simulated raycasting. Response time includes wake-up jitter, sensing, mapping, MPPI, filtering and command clipping. It excludes post-decision plant simulation, ROS transport and actuation. The short cutoff is not a navigation timeout result. Wall-clock scheduling changes trajectories even with fixed seeds.

| Arm | P95 / max response | Misses / 300 | Stale ticks here | Solves started | Strict infeasible substeps |
|---|---:|---:|---:|---:|---:|
| Global CFL | 39.69 / 52.17 ms | 0 | 286 | 18 | 5 |
| Local CFL | 41.22 / 56.76 ms | 0 | 285 | 29 | 62 |

The table shows the isolated run. All infeasible substeps occurred on 021. Two other runs gave 4 / 45 and 3 / 24 for global / local. Across 1,800 decisions in three runs, no deadline was missed and the worst response was 97.37 ms. Both publication times and the numerical solution changed, so these runs do not isolate either cause.

A tick with `corner_stale_here > 0` has at least one stale requested window whose usable XY area contains the robot. That does not establish that the missing correction would change the minimum. Submitting more solves can still leave a continuously moving geometry stale. The result supports asynchronous control in this simulation. It gives no worst-case bound or guarantee that a repair arrives in time.

[Fixed-publication replay](../nav_core/benchmarks/publication_replay.py) reconstructed both 100-tick 021 episodes from their seeds, verifying window work, h and best slack at each tick. On each source trajectory a shadow filter saw the same geometry, publication ticks, state and MPPI proposal with the other numerical solver. On the global trajectory both filters counted 5 failed substeps, with commands differing on 7 ticks. On the local trajectory both counted 62, with commands differing on 6 ticks. Maximum absolute h differences were 0.066 and 0.070 mm respectively. A field swap at fixed states did not reproduce the gap. The shadow controls never moved the robot, so timing and feedback still need a closed-loop comparison. Replay rejects schedules with unidentifiable dropped jobs.

## Which changes reduce PDE work?

The [paired audit](../nav_core/benchmarks/repair_work.py) reuses the geometry and grids of [22 recorded QBot windows](22_warm_start.md). Historical `value` mode is used only to reconstruct the inputs. Each arm starts from fresh primitives, retains its own activity mask, and alternates order. `unique_nodes` counts distinct state indices evaluated per solve, summed across windows. `point_updates` counts all visits. Times include placement and instrumentation, excluding compilation. Compare against the paired reference within each row because machine load varied.

| Variant | Distinct sites | Evaluations | Whole solves vs paired global | Negative to nonnegative inside query domain |
|---|---:|---:|---:|---:|
| Global reference | 17,300,054 | 751,742,392 | reference | — |
| Local CFL | 17,547,312 | 368,331,111 | 23.60 vs 41.02 s | 6 |
| 4-cell halo | 12,678,081 | 585,028,683 | 29.12 vs 37.23 s | 23 |
| 8-cell halo | 15,706,210 | 690,991,087 | 33.33 vs 36.47 s | 5 |

* **Local CFL** uses `dt_i = 0.8 / (|v cos θ|/dx + |v sin θ|/dy + a_max/dv + w_max/dθ)` for stationary sweeps. Omit acceleration in 3D. The queue threshold is `tol * dt_i / dt_global` to compare increments per unit pseudo-time. Neither the plant clock nor CBF substeps change. This removes 51.0% of evaluations but visits 1.4% more sites. The largest change at the six optimistic sign flips was 0.0003261 in model value units. There were also 3,237 opposite flips over the full grids.
* **Halo** freezes outer XY nodes at fresh U while keeping the original query domain, grid resolution and primitive placement. It saves 26.7% or 9.2% of sites. Boundary effects propagate back into the queried region. Keep this offline.
* The global reference hit 2,000 sweeps in two windows. The three variants reached the stopping rule in all 22. These are differences from a finite numerical reference, not ground-truth safety labels. Keep all approximations opt-in.

## Which warnings came early?

[FeasibilityMonitor](../nav_core/nav_core/safety/feasibility.py) observes only available margins. The CBF candidate search also records the smallest substep `best_slack_mm = max_u h(next) - (1-gamma) h(now)`. A negative value already indicates strict infeasibility on the sampled controls. `forced_drop` means at least one substep has no candidate that can preserve its current margin, even if strict CBF still passes.

On a feasible tick with nonnegative h, estimate `eta_s = h / depletion_rate` using the oldest available observation in the last 0.3 s. Require a positive net depletion. Reset history on missing, negative or infeasible samples. Warn at `eta_s <= 1`, using nominal control periods. `stale_warning` additionally requires any stale window. These are exploratory settings. A sudden map jump can defeat extrapolation.

On the [strict M5 dev runs](23_repair_and_cbf.md), all 60 trajectories and 13,102 decisions matched the earlier commands and audit events. Each consecutive run of failed decisions counts once. Count only alerts strictly before the onset and within one second. The separate crossing label requires a window change, a nonnegative primitive margin, and old and new scenes with opposite signs at the same state. A crossing need not cause a strict failure.

| Trigger | Onsets warned / 132 | Median lead among hits | Crossings warned / 5 | Alert ticks | No onset in next second | Right-censored |
|---|---:|---:|---:|---:|---:|---:|
| Trend | 104 | 0.6 s | 5 | 1,782 | 1,531 | 29 |
| Trend and forced drop | 97 | 0.6 s | 3 | 699 | 502 | 18 |
| Trend and stale | 54 | 0.8 s | 5 | 801 | 656 | 20 |

For QBot 021 at 5.0 s, h was 24.33 mm, best slack 4.35 mm and ETA 0.94 s. The first strict failure came at 5.5 s. At 6.2 s the warning was active again with h 3.02 mm and slack 0.33 mm. At 6.3 s the window change put h at −2.81 mm. A warning at 5.3 s also falls within the crossing's scoring horizon. This lead time does not establish an available escape. Keep alerts observational given the false alarms. The closed-loop publication experiment is reported in [25](25_solver_decision.md).

## Reproduce

Use the [simulation environment](19_simulation_runs.md), both V0 assets and fresh output paths. Run the paced trial separately from batch work. Use the [ROS launch options](14_ros2_desktop_test.md) for logging on the desktop.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

python -m benchmarks.async_repair --robot qbot --indices 21 1 17 --seconds 10 --out outputs/paced
python -m benchmarks.publication_replay outputs/paced/qbot_dev_021_global.json
python -m benchmarks.publication_replay outputs/paced/qbot_dev_021_local.json

python -m benchmarks.run --robot qbot --methods M5 --indices 1 17 21 \
  --corner-warm value --out outputs/history
python -m benchmarks.repair_work --run outputs/history --out outputs/cfl.json
for n in 4 8; do
  python -m benchmarks.repair_work --run outputs/history --halo-cells "$n" --out "outputs/halo$n.json"
done

for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --methods M5 --corner-warm active_set \
    --audit-cbf --out "outputs/audit_$robot"
done
python -m benchmarks.early_warning outputs/audit_burger outputs/audit_qbot --out outputs/trend.json
python -m benchmarks.early_warning outputs/audit_burger outputs/audit_qbot --forced-only --out outputs/forced.json
python -m benchmarks.early_warning outputs/audit_burger outputs/audit_qbot --stale-only --out outputs/stale.json
```

For ROS 2 Humble and Gazebo Classic, enable diagnostic CSV columns after rebuilding. This launch has not been exercised here. ROS defaults to cover grouping and the paced QBot runner uses cost grouping.

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf corners:=true corner_mode:=thread corner_queue:=priority \
  cbf_monitor:=true log_path:=$HOME/qbot_cbf.csv
```
