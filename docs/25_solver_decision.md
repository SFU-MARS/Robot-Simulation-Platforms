# 25 Solver and safety-filter decision

**Use [study.yaml](../nav_core/benchmarks/study.yaml) for the M4/M5 comparison.** Both arms run MPPI on the accumulated LiDAR map and then strict HJ-CBF. M4 uses the primitive union. M5 adds asynchronous local update. Keep inward faces, unknown occupied, the same seeds and `gamma=0.2`. For M5 use fresh `active_set` initialization, global CFL, the original padding, 30 headings and FIFO. Group windows by `cover` for Burger and `cost` for QBot. Use modeled delay for reproducible simulations and a real thread for online tests. Keep warnings observational.

This selects a research baseline. The [paired results](23_repair_and_cbf.md) do not establish that M5 always improves on M4 or that either guarantees safety. The [held-out evaluation](26_heldout_benchmark.md) is complete. Gazebo remains pending. Frozen v1 continues to use its historical initialization. Pass the selected file explicitly.

## P0. What changed when a window arrived sooner?

The [previous replay](24_async_repair.md) held the state fixed. The [closed-loop experiment](../nav_core/benchmarks/publication_ablation.py) now lets each command move the plant and regenerate scans and future jobs. A virtual worker releases only completed jobs at [specified scan ticks](../nav_core/benchmarks/publications.yaml). Six schedules came from three paced QBot 021 runs per solver. In all six original pairings, the reconstructed current margins, published work counts and per-tick failure counts matched the recorded run. Crossing schedules with solvers is an offline intervention. A slower worker may be unable to meet the imposed schedule online.

The table counts strict infeasible substeps in ticks 0–88 inclusive (8.9 s, 178 substeps). This is the common prefix with every requested publication matched. At tick 89 of `local2` with the global solver, no pending job was available. The script records planned, released and actually published ticks. It never fabricates a window.

| Recorded schedule | Global solver | Local solver |
|---|---:|---:|
| global1 / global2 / global3 | 4 / 3 / 5 | 4 / 3 / 4 |
| local1 / local2 / local3 | 46 / 24 / 48 | 45 / 24 / 48 |

**Timing matters on this case.** With global CFL and the full 10 s `local3` schedule, 68 of 70 failed substeps occurred in periods that already started with negative h. Moving just the 6.6 s publication to 6.5, 6.7 or 7.1 s gave 72, 64 or 60 failures. Moving the 7.1 s publication of `global3` to 6.6 s gave 4 instead of 5. Earlier history and the subsequent feedback matter. There is no evidence for deliberately delaying every repair. These short cutoffs are not navigation outcomes.

## P1. Is deadline scheduling worth enabling?

The [experimental scheduler](../nav_core/nav_core/safety/scheduling.py) ranks waiting jobs when the single worker becomes free. Its estimate in seconds is

```text
arrival = max(0, nearest_corner_distance - repair_radius) / max_speed
if window covers the robot and the last tick warned:
    arrival = min(arrival, max(0, eta_s - control_period))
if window covers the robot and the last tick had negative h or slack:
    arrival = 0
latest_start = arrival - estimated_service_time
```

Distances are converted to metres. For service time use fixed overhead plus grid volume times estimated seconds per site. Start with the volume coefficient of the existing delay model. Update from published solves only, weighting each new observation by 0.25 after the first. Smallest latest start goes first, with distance and submission time as tie breakers. No preemption. This geometric proxy ignores heading and does not certify time to collision.

Across 30 M5 dev cases per robot, all queues gave Burger 28 arrivals and 2 timeouts, QBot 24 arrivals and 6 timeouts, with zero collisions observed. The table sums strict failures over attempted substeps and counts stale window-period pairs.

| Robot | FIFO | Nearest priority | Deadline |
|---|---|---|---|
| Burger | 351 / 16,460 · 3,744 stale | 428 / 16,432 · 3,124 stale | 428 / 16,432 · 3,124 stale |
| QBot | 98 / 17,974 · 3,572 stale | 98 / 17,974 · 3,580 stale | 98 / 17,974 · 3,580 stale |

Deadline changed the nearest choice in 0 of 310 contested dispatches on Burger and 1 of 4 on QBot. All 60 trajectories matched nearest priority. Retain FIFO for simplicity and fewer Burger violations. In a separate paced FIFO check on QBot 021, 001 and 017 (10 s each), P95 response was 38.61 ms and maximum 52.84 ms. All 300 decisions met 100 ms, but a stale window covered the current position on 287 ticks. Worker latency remains an open issue.

## P2. How should we use alerts?

Use [margin, slack and forced drop](05_safety_filter.md) to mark the lead-in to a failure. Inspect the preceding second, including the pending windows, the old and new h at the same state, and whether the best candidate can still preserve margin. This distinguishes fading control authority from a scene jump. Alerts may be useful for collecting difficult replay cases.

An opt-in test used the previous tick's `warning && forced_drop` to maximize successor margin for the next period while preserving the strict constraint and fallback. On seven selected cases with the priority queue, the ordinary filter reached Burger 024, 028 and QBot 021. All seven timed out with the intervention. QBot 021 went from 85 failures and arrival at 16.77 s to zero failures and a 100 s timeout. Reject this greedy intervention. The selection was diagnostic and cannot estimate general success rates.

## P3/P4. What would reopen the solver choice?

Read [Local CFL and the stationary fixed point](13_online_local_update.md) before discussing equivalence. In the [22 matched windows](24_async_repair.md), the 4/8-cell halos produced 23/5 optimistic sign changes inside the usable region. Even excluding the two capped reference windows leaves 22/4. Keep full padding.

All six optimistic Local CFL flips came from four windows where the reference met its stopping rule. Retesting those windows with `tol=5e-5` and a 4,000-sweep cap gave zero optimistic flips but 18, 18, 20 and 390 opposite flips inside the usable domain (021 ticks 38, 50, 65 and 001 tick 457). Both solvers stopped within the cap. None of the four arrays matched exactly. These selected cases provide no general error bound. Do not switch based on timing alone.

## Commands

Use fresh output paths and the [simulation environment](19_simulation_runs.md). Run paced timing separately. Solver work is deterministic here, wall time is machine dependent.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p outputs/decision

# Selected development comparison. Leave the historical v1.yaml untouched.
for robot in burger qbot; do
  python -m benchmarks.run --config benchmarks/study.yaml --robot "$robot" \
    --methods M4 M5 --audit-cbf --out "outputs/decision/study_$robot"
done
python -m benchmarks.async_repair --robot qbot --indices 21 1 17 --seconds 10 \
  --queue fifo --global-only --out outputs/decision/paced

# P0. The schedule names refer to the recording, independent of the current solver.
for s in global1 global2 global3 local1 local2 local3; do
  python -m benchmarks.publication_ablation --schedule "$s" --out "outputs/decision/g-$s.json"
  python -m benchmarks.publication_ablation --schedule "$s" --local-cfl --out "outputs/decision/l-$s.json"
done
for s in local3_at65 local3_at67 local3_at71 global3_at66; do
  python -m benchmarks.publication_ablation --schedule "$s" --out "outputs/decision/g-$s.json"
done

# P1. Use the selected M5 rows above for FIFO.
for robot in burger qbot; do
  for q in priority deadline; do
    python -m benchmarks.run --config benchmarks/study.yaml --robot "$robot" --methods M5 \
      --corner-queue "$q" --audit-cbf --out "outputs/decision/${robot}_$q"
  done
done

# P2. Compare with the same priority cases.
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --methods M5 \
  --indices 21 24 27 --corner-queue priority --guard-on-warning --out outputs/decision/guard_qbot
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --methods M5 \
  --indices 24 28 13 20 --corner-queue priority --guard-on-warning --out outputs/decision/guard_burger

# P3/P4. Reconstruct the historical windows, then solve both arms from fresh U.
python -m benchmarks.run --robot qbot --methods M5 --indices 1 17 21 \
  --corner-warm value --out outputs/decision/history
for n in 4 8; do
  python -m benchmarks.repair_work --run outputs/decision/history --halo-cells "$n" \
    --out "outputs/decision/halo$n.json"
done
python -m benchmarks.repair_work --run outputs/decision/history --indices 21 1 \
  --periods 38 50 65 457 --tol 0.00005 --max-sweeps 4000 --out outputs/decision/tight.json
```

After rebuilding the ROS 2 Humble workspace, test M5 on Gazebo Classic. This launch has not been run here. Set `corners:=false` for M4.

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf unknown:=occupied corners:=true corner_mode:=thread \
  corner_grouping:=cost corner_queue:=fifo cbf_monitor:=true log_path:=$HOME/qbot_m5.csv
```
