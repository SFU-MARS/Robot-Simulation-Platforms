# 31 Spatial window entry and strict HJ-CBF

Follow-up experiments on the [second spatial boundary and future feasibility](32_primitive_feasibility.md) include the regressions in 021, 108 and dev 020.

**Burger 002 and 030 first diverge from M4 when a candidate successor enters a published window.** Both were M4 arrivals and M5 collisions in the [frozen study](26_heldout_benchmark.md). The nominal successor still has positive HJ margin in both cases. The strict rate condition fails for every sampled control.

![Margins on the same 50 ms nominal arcs, with and without the entering window](figures/window_entry.png)

Green shows the actual query along a hypothetical nominal arc within one frozen scene. The shaded portion lies in the usable window. The dashed curve removes only this window. Orange is the target at the end of the substep. These are HJ margins in mm, distinct from physical footprint clearance.

| Burger | Time | Entry after | Outside → inside at the same boundary (mm) | Strict target (mm) | Range over candidate successors (mm) | Nominal → applied ω (rad/s) |
|---|---:|---:|---:|---:|---:|---:|
| 002 | 4.80 s | 6.25 ms | 144.65 → 53.04 | 116.12 | 51.10–52.98 | +0.200 → +1 |
| 030 | 1.90 s | 8.90 ms | 100.05 → 32.24 | 79.98 | 31.23–32.02 | −0.250 → −1 |

[CornerWindow.values](../fast-brt/fast_brt/corner.py) returns infinity outside the inset rectangle. [Scene.hj_margin](../nav_core/nav_core/safety/scene.py) takes the minimum over primitive and available window margins. The PDE padding does not enforce equality at the inset. Bisection along each exact nominal arc locates the boundary, then both branches are evaluated there. For 002 the full substep drop is 92.92 mm, with **91.62 mm** attributable to switching at the edge. For 030 the edge jump is **67.81 mm**. No scan, publication or motion between the two one-sided evaluations is required.

[Strict HJ-CBF](../nav_core/nav_core/safety/cbf_filter.py) requires h(next) ≥ 0.8 h(now). If infeasible, the controller maximizes next h. This can saturate ω although all sampled successors have positive h. A lower pointwise value alone does not order closed-loop outcomes.

## Fixed-state audit

We used all M5 traces from the [nine-method comparison](27_filter_benchmark.md), original inward geometry, active-set warm start, global CFL and delayed FIFO. Replay reconstructs scans and slot matching, checks submissions against the log, uses recorded ready times and solves required windows and ancestors on demand. At each possible crossing the selected command must match the log to 1e-9. Burger used NumPy in the cohort audit, QBot used Numba. The closed-loop probes and plotted sections used Numba.

An entry means at least one candidate goes from outside to inside in one predicted substep. An exit uses the reverse direction. The logged action need not cross. Remove only entering windows, keeping the same state, nominal, map and all other windows. Compare the selected action and feasibility. For exits, remove exiting windows from both endpoints as a sensitivity check. Three Burger substeps have both directions. The count includes planned commands in the final period, even if termination cuts it short.

| Substeps / distinct episodes | Burger (120) | QBot (120) |
|---|---:|---:|
| Strict failures / planned substeps | 1,633 / 61,460 | 285 / 74,720 |
| Candidate entry | 282 / 102 | 3 / 3 |
| Entry changes the action | 137 / 76 | 0 / 0 |
| Entry makes a feasible decision infeasible | 132 / 74 | 0 / 0 |
| Both feasibility loss and action change | 130 / 74 | 0 / 0 |
| Candidate exit | 454 / 114 | 11 / 8 |
| Removing exiting windows changes action | 9 / 8 | 0 / 0 |

Of those 130 Burger decisions, all sampled successors had positive h in 124, mixed signs in 2, and negative h in all candidates in 4. Only 132 of 1,633 strict failures were isolated this way. The QBot results leave changes between scans and delayed publication as separate questions.

## One-command closed-loop check

Select all failed Burger M5 episodes with a decision that both lost feasibility and changed control on entry. First reproduce every logged state, nominal and command. Then replace only the first such 50 ms command with the shadow action without the entering windows. In all eight it equals the nominal. Keep the remaining commands of that period and resume ordinary M5 feedback at the next scan, including new observations and replanning with the original seeds.

| Case | Changed at (s) | Original | One replacement | New minimum sampled clearance (mm) |
|---|---:|---|---|---:|
| 002 | 4.80 | Collision | Reached | 8.03 |
| 007 | 8.75 | Collision | Reached | 25.50 |
| 030 | 1.90 | Collision | Reached | 24.05 |
| 096 | 20.55 | Collision | Collision | −0.28 |
| 100 | 5.35 | Timeout | Reached | 17.36 |
| 111 | 4.30 | Collision | Reached | 14.03 |
| 112 | 18.60 | Collision | Reached | 7.29 |
| 116 | 23.25 | Timeout | Timeout | 15.51 |

Cases 012 and 022 collided without a qualifying intervention. The eight probes were selected after observing failures. They establish sensitivity to that command, with no estimate of regressions among successes. Keep the original benchmark counts.

## Next experiment

As a diagnostic, also query the entering window at the current state using the padding, keeping all successor queries unchanged. This restores strict feasibility in 127/130 affected decisions. Padding is outside the validated query region. Before using this idea online, test a common current/successor domain against larger reference solves and check whether the jump simply moves to a different edge. Preserve the successor sign check, separate negative-next events and test regressions on successful episodes. A blanket relaxation has already caused [regressions](23_repair_and_cbf.md). No controller or Gazebo default changed.

## Reproduce

Use the [simulation environment](19_simulation_runs.md) with both V0 assets and the full saved trajectories including FIFO repair traces. The audit writes diagnostics under the run's boundary directory. The summary lists substeps followed by distinct cases.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
d=outputs/all_filters_20261215
for robot in burger qbot; do
  python -m benchmarks.window_boundary "$d" --robot "$robot" --workers 4
done
python -m benchmarks.window_summary "$d"
python -m benchmarks.window_section "$d" "$d/boundary/section.png"
python -m benchmarks.window_counterfactual "$d" burger_test_{002,007,030,096,100,111,112,116}
```

## Closed-loop follow-up · two opt-in policies

**Keep the original M5 configuration as the comparison baseline.** Both alternatives introduced collisions. Neither is enabled by default or selected for Gazebo. The single-command experiment above and these full closed-loop runs answer different questions. Here the policy operates on every substep, with new predictions even later in the same control period.

### What changed

1. **`entry`** replaces only the maximum-margin fallback after the strict test fails. Require positive current h, a successor inside at least one newly entered window, and full successor h at least one substep's maximum travel (5 mm on Burger). The primitive union with previously active windows must still satisfy the old rate. For each entering window, project the current xy onto its usable rectangle, keeping heading and speed. Its margin at that point must be nonnegative and the successor must reach at least 0.8 times that margin plus 0.8 times the projection distance. Use the nearest qualifying control to nominal. Keep the strict failure in the log and count changed commands in `entry_events`. This changes a fallback, leaving the original field discontinuous.
2. **`extension`** changes the margin used at both ends of every strict CBF comparison. Let P be the same projection, d its Euclidean distance and b the inset width. For d < b, use the following window contribution before subtracting the configured CBF margin. For d ≥ b omit the window.

   ```text
   m_ext(z) = m_window(Pz) + d b / (b − d)
   m_scene  = min(m_primitive, m_ext,1, ..., m_ext,N)
   ```

   Inside, d = 0 and each window keeps its original value. Outside, the added distance starts at zero and tends to infinity, so the finite primitive branch takes over before the outer cutoff. For a fixed scene this removes the inset jump and never raises the original margin. It can lower the rate target and change the action. The outside continuation is a surrogate, with no PDE accuracy claim. Both policies use existing solutions, with no extra PDE solve per query. A changed trajectory can still change future solves.

![Same-scene positions normal to the usable window edge](figures/window_extension.png)

The horizontal axis is signed displacement at fixed heading, positive inside. At the original nominal substep, the extended margin goes from 53.69 to 52.23 mm on 002 and 33.04 to 31.73 mm on 030. Strict nominal slack becomes +9.28 and +5.30 mm. The step near −121 mm on 002 appears in both curves. It is a separate change between V₀ interpolation and the outside lower bound in [query.py](../fast-brt/fast_brt/query.py). Neither policy addresses that switch or map changes between scans.

### Paired Burger results

| Split / policy | Reached | Collision | Timeout | Strict failures / planned substeps |
|---|---:|---:|---:|---:|
| Test · original | 110 | 8 | 2 | 1,633 / 61,460 |
| Test · entry | 113 | 6 | 1 | 1,585 / 62,100 |
| Test · extension | 112 | 7 | 1 | 1,705 / 62,120 |
| Dev · original | 28 | 0 | 2 | 351 / 16,460 |
| Dev · entry | 28 | 1 | 1 | 370 / 16,156 |
| Dev · extension | 28 | 1 | 1 | 430 / 15,332 |

- Entry changed 54 commands across 40 test cases. Collisions 002, 030, 096, 111 and 112 became arrivals. Arrivals 021 and 108 and timeout 100 became collisions.
- Extension recovered 007, 030, 096, 111 and timeout 100. It lost 021 and 108 to collision, 070 to timeout and timeout 116 to collision. On 002 it fixed the 4.8 s intervention but diverged from entry again in the 5.6 s period and collided at 8.975 s.
- Both first depart from the original commands at 18.55 s in 021 (+1 to +0.146 rad/s) and 14.95 s in 108 (−1 to −0.357 rad/s). Both change dev 020 from timeout to collision. Prioritize checking future feasibility after these earlier turns before changing deployment settings.

These are exploratory comparisons on previously inspected cases. They reuse the original test baseline, with 240 new test episodes and 90 dev episodes. Seeds, profile, MPPI, geometry, PDE and modeled delay settings match. QBot was not rerun. See the verified [test transitions](../nav_core/benchmarks/results/window_entry_20261215/test.json) and [dev transitions](../nav_core/benchmarks/results/window_entry_20261215/dev.json).

### Run from the repository root

Use a new output directory. Omitting `--window-policy` preserves the original M5. The policy is stored under `methods.M5` and `selected.M5` in the resolved YAML. The simulation script accepts the same option with `--filter hj_cbf`.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=outputs/all_filters_20261215
d=outputs/window_policy_repeat
for split in dev test; do
  for mode in entry extension; do
    python -m benchmarks.run --config benchmarks/study.yaml --robot burger --methods M5 \
      --split "$split" --window-policy "$mode" --workers 4 --out "$d/${split}_$mode"
  done
done
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --methods M5 \
  --split dev --workers 4 --out "$d/dev_original"
python -m benchmarks.window_comparison "$d/dev_original" "$d/dev_entry" "$d/dev_extension"
python -m benchmarks.window_comparison "$base/burger" "$d/test_entry" "$d/test_extension"
python -m benchmarks.window_section "$base" "$d/window_extension.png" --compare
```
