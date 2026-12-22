# 23 Repair timing and CBF feasibility

**Decision.** Keep the optimized kernel and the strict HJ-CBF fallback. Leave `--relax-rate` experimental. The 30 development scenarios per robot use the [v1](20_benchmark.md) seeds and settings, including the original delay model. M4 uses external HJ-CBF after MPPI. M5 adds delayed local update with `--corner-warm active_set`. No epsilon was added. Held-out cases and ROS hardware were excluded.

## Matched timing

The [Numba kernel](../fast-brt/fast_brt/corner_numba.py) shares obstacle transforms across each XY column, precomputes heading and velocity interpolation indices and weights, and keeps frozen nodes marked during neighbor expansion. A fast path handles windows with frozen XY edges. The generic path still checks all boundaries. Jacobi order, tolerance, current seeds and the point-based simulated delay rule are unchanged.

For QBot 001, 017 and 021, replay the original [22 windows](22_warm_start.md) with their original faces and grid. Each mode carries its own history. Rotate the timing order and exclude compilation. The wall times below are sums of complete window calls and their stationary sweeps under concurrent CPU load. These are paired development measurements, unsuitable for a hardware deadline claim.

| Initialization | Total (s) | Sweeps (s) | Point updates |
| --- | ---: | ---: | ---: |
| Previous active_set | 98.070 | 67.095 | 751,742,392 |
| Optimized active_set | 66.635 | 62.416 | 751,742,392 |
| Optimized cold | 64.085 | 60.257 | 751,742,392 |
| Optimized value | 59.415 | 28.293 | 352,887,810 |

The optimized active solve took 32% less time (1.47× speedup). Most of the saving came before the sweeps. The old value cap cut point updates by 53%, but transferring a 4D field is expensive. It took 11% less total wall time than optimized active and can change the solution. Cold and active did identical work. Reordering seeds alone gave no measured advantage. All 45,990,780 grid values matched the previous active kernel and cold. Replaying the optimized value mode reproduced its own historical fields. With the other batches finished, a single-thread retest of each final window (001, 017, 021) took 1.55, 2.52, 1.54 s for optimized active, 2.52, 4.09, 2.26 s before optimization, 1.50, 2.74, 1.43 s for cold and 1.76, 1.33, 1.03 s for value. One measurement per window and mode. All exceeded the QBot 0.1 s period.

## P2 · Paired closed loops

The [audit](../nav_core/benchmarks/cbf_audit.py) runs after timed control. Both arms count every failure of the original rate condition, even when relaxed. The denominator is all planned substeps, including the last decision. Strict applies the maximum-h successor if the rate condition fails. The [relaxed variant](../nav_core/nav_core/safety/cbf_filter.py) selects the nearest-to-nominal control with nonnegative successor margin only if current h is nonnegative and the strict candidate set is empty. It keeps the strict fallback when no candidate clears zero or h is already negative.

| Robot | Method | Strict reached / collision / timeout | Relaxed reached / collision / timeout | Strict failures / substeps | Relaxed failures / substeps |
| --- | --- | --- | --- | ---: | ---: |
| Burger | M4 | 29 / 1 / 0 | 28 / 2 / 0 | 255 / 12,640 | 222 / 11,952 |
| Burger | M5 | 28 / 0 / 2 | 29 / 1 / 0 | 351 / 16,460 | 405 / 14,524 |
| QBot | M4 | 24 / 0 / 6 | 24 / 0 / 6 | 24 / 17,812 | 32 / 17,798 |
| QBot | M5 | 24 / 0 / 6 | 23 / 0 / 7 | 98 / 17,974 | 69 / 19,622 |

With strict M5, Burger 028 reached instead of colliding, while 013 and 020 timed out instead of reaching. QBot had the same six timeouts with M4 and M5. The strict M5 solves hit the sweep cap in 6/199 QBot windows and 0/819 Burger windows. Before and after optimization, all trajectories, commands, states, audit records and window counts matched over 120 strict episodes and 25,168 decisions.

Relaxation recovered Burger M5 013 but turned M5 020 into a collision, added a Burger M4 collision on 003 and turned QBot M5 021 into a timeout. The number of failed substeps alone would reward some worse outcomes.

### Why the strict condition failed

A rate-only failure has h ≥ 0 and best next h ≥ 0. A negative-next failure starts nonnegative and all candidate successors are negative. Already-negative failures start with h < 0. Separately, a scene crossing compares the previous and current scenes at the same period-start state. A primitive crossing has a negative current primitive margin. A window crossing needs the repair to make the margin negative. Crossings can occur without a strict failure.

| Strict arm | Rate only | Negative next | Already negative | Episodes affected | Scene crossings, primitive / window |
| --- | ---: | ---: | ---: | ---: | ---: |
| Burger M4 | 172 | 3 | 80 | 28 | 2 / 0 |
| Burger M5 | 223 | 7 | 121 | 28 | 2 / 2 |
| QBot M4 | 10 | 1 | 13 | 4 | 2 / 0 |
| QBot M5 | 8 | 0 | 90 | 5 | 3 / 3 |

A denser one-step search at each failed substep recovered the strict rate in only 1/728 cases (Burger M4 013, 21.2 s, substep 2, zero-based). It used 201 turn rates on Burger or 33 accelerations × 65 turn rates on QBot, plus the original grid and nominal axes. This is finite candidate evidence. It cannot prove continuous-control infeasibility or inevitable collision.

### QBot 021

Strict M5 had three rate-only failures and 82 already-negative failures. At 6.3 s the previous scene gave +1.948 mm at the current state. The new primitives gave +2.265 mm and the new window reduced the result to −2.813 mm. In [offline replay](../nav_core/benchmarks/transition.py) the new scene first gave a negative margin on the recorded approach at 6.1 s, after +0.182 mm at 6.0 s. Of the 3,600 two-substep sequences on the 6.2 s candidate lattice, 1,093 satisfied the old rate conditions, and none ended nonnegative under the new scene. The best final margin was −1.914 mm. These checks use the recorded future geometry only for diagnosis. Alternative actions could produce different scans.

Changing only modeled delay scale gave 16.77 s / 85 failures at 1.0, 14.33 s / 9 at 0.75 and timeout / 3 at 0.5. Earlier publication can change the closed loop in either direction. Test intervention before the scene crossing, accounting for outstanding solve time and a feasible continuation. Avoid giving the online controller access to unfinished solves.

## Reproduce

Use fresh directories with the [simulation environment](19_simulation_runs.md), Numba and both V0 assets. The report also accepts multiple disjoint shards for one robot and arm. Timing output covers the current three modes. The previous-kernel row above is a historical measurement.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --methods M4 M5 --audit-cbf \
    --corner-warm active_set --out "outputs/strict_$robot"
  python -m benchmarks.run --robot "$robot" --methods M4 M5 --relax-rate \
    --corner-warm active_set --out "outputs/relaxed_$robot"
  for arm in strict relaxed; do
    python -m benchmarks.cbf_report "outputs/${arm}_$robot" --out "outputs/${arm}_$robot/report.json"
  done
done
python -m benchmarks.transition --run outputs/strict_qbot --index 21 --period 63
python -m benchmarks.run --robot qbot --methods M5 --indices 1 17 21 \
  --corner-warm value --out outputs/timing_value
python -m benchmarks.repair_timing --run outputs/timing_value --out outputs/timing.json
```

For the delay check, copy `benchmarks/v1.yaml` and set `repair.corner_delay_scale` to 0.75 or 0.5. Run `python -m benchmarks.run --config COPY.yaml --robot qbot --methods M5 --indices 21 --audit-cbf --corner-warm active_set --out outputs/scale_test` with a new output path for each scale.
