# 36 · Choosing simulation settings and checking scenario coverage

[Section 37](37_replication.md) reports the completed seed-43 runs. This page preserves the earlier protocol and decisions.

The frozen [study](../nav_core/benchmarks/study.yaml) and ROS defaults remain unchanged. All navigation results below use inspected seed 42. Counts are reached / collision / timeout. Seed 43 has only been checked offline.

## Decisions for the next comparison

- **QBot fitting.** Use `short_face_support: true` with the existing 1.5-cell tolerance (6 cm at 4 cm resolution) as the lead candidate. Under shifted MPPI, original M5 scored 96/0/24. The 4 cm and support alternatives both scored 110/1/9 with identical paired outcomes. Support needed 8.2% fewer PDE point updates and recorded 173 versus 531 strict failures relative to 4 cm. Both lost 058. [Noisy dev 024](30_qbot_fit.md) still timed out with every fit. Burger cells are 2 cm, so the same 1.5-cell rule means 3 cm there.
- **Burger queries.** Use `window_extension` on repaired queries and `primitive_extension` on both M4 and M5 as the next paired candidate with zero extra reserve. They address two measurable spatial artifacts without another PDE solve. M5 went from 110/8/2 to 112/7/1 with window extension, then 112/6/2 with both. The latter recovered 030, 111 and 112, moved 096 to timeout and lost 100 and 108 to collision. The last step measures primitive extension conditional on window extension. It does not isolate primitive extension alone. Keep the original arms for reproducibility. [Boundary formulas and limitations](35_qbot_feedback.md) apply even when a spatial section looks smooth. QBot needs its own combined check.
- **MPPI.** Retain the shifted nominal sequence as the control arm. P1-D and P1-D_mean overwrite all 30 future slots with the last executed command or the mean of the two equal-duration commands after a completed modified period. The two variants feed the next MPPI proposal. Neither modifies the current safety decision. Physical replanning state already reflects execution in all arms.

## QBot · separate fitting from feedback

[Ten closed-loop probes](../nav_core/benchmarks/results/coverage_20261215/isolate.jsonl) use the original seeds, zero noise, fixed planner cost, delayed FIFO and no spatial extensions. In the 4 cm timing probes, use D only after the first modified period, or after all modified periods except the first. Compare with the [previous complete-feedback trials](35_qbot_feedback.md). Times in seconds indicate arrival unless marked otherwise.

| Case | 4 cm D | 4 cm D_mean | D first only | D later only | Support shifted | Support D | Support D_mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| dev 024 | collision 16.14 | 11.99 | 11.70 | 12.59 | 11.56 | 14.87 | 11.64 |
| test 080 | timeout 100 | timeout 100 | 14.66 | 15.84 | 10.58 | 14.37 | 13.87 |

**024.** At 8.7 s, the same nominal acceleration produces [0.499, 0.250] m/s² at 4 cm and [0.250, 0.250] with support. With 4 cm and D, the closest decision state was 0.291 m from the goal at 11.6 s, outside the 0.20 m tolerance. By the last decision it was 1.341 m away. The trace contains 42 strict failures. Keep the sampled contact as a collision even though penetration at termination is small.

**080.** At 5 s the corresponding accelerations were [0.250, 0] and [0, 0]. With 4 cm, D reversed four times in the final 10 s without any strict failures in that interval. D_mean stalled with 200/200 failed substeps in the same interval. All six support runs in the table had zero strict failures. Removing either part of repeated D feedback changes both outcomes at 4 cm. Later states, observations and interventions also change, so this experiment cannot assign a unique cause to one acceleration sample.

### All 120 paired cases

[Checked comparison](../nav_core/benchmarks/results/coverage_20261215/support.json). All M4/M5 rows use 6 cm + support. Each feedback arm reran 44 M4 and 45 M5 episodes. Cases with no modification capable of changing a later decision reuse the checked shifted trajectory. The 480 feedback outcomes comprise 178 reruns and 302 exact reuses. Checks include the state, proposal and commands through the first intervention, plant transitions, termination and FIFO records.

| QBot · seed 42 | R/C/T | Modified periods | Strict failures / 1,000 | Min sampled gap (mm) |
|---|---:|---:|---:|---:|
| M0 | 116/1/3 | 0 | — | −2.84 |
| M4 shifted | 110/1/9 | 6,262 | 2.52 | −0.69 |
| M4 D | 116/1/3 | 391 | 3.62 | −0.69 |
| M4 D_mean | 116/1/3 | 372 | 3.62 | −0.71 |
| M5 shifted | 110/1/9 | 6,343 | 3.57 | −0.63 |
| M5 D | 117/0/3 | 507 | 4.03 | 35.92 |
| M5 D_mean | 117/0/3 | 408 | 3.61 | 41.61 |

Both M4 feedback arms match M0 case by case. The only outcome change with M5 feedback is 058, from collision to arrival in 68.05 s with D and 64.02 s with D_mean. All arms time out on 100, 104 and 112 without modifying a nominal command. Each M5 feedback arm has seven unconverged local solves. Favor D_mean for replication on the basis of fewer modified periods and lower strict failure rate. Total PDE updates were lower but average updates per tick were slightly higher. One discordant pair cannot establish lower risk. Zero observed collisions do not certify safety.

## Burger · which five collisions?

The original `hj` family alone had five collisions (002, 007, 012, 022, 030) out of 40. The other three original M5 collisions were 096, 111 and 112. Across 120 cases two [intervention experiments](33_repair_regressions.md) also ended at 113/5/2.

| M5 arm | Collisions |
|---|---|
| Original + rolling | 007, 012, 030, 096, 111 |
| Both extensions alone | 002, 007, 012, 022, 100, 108 |
| Both + fixed end | 007, 012, 022, 100, 108 |
| Both + rolling | 007, 012, 100, 108 |

Fixed end checks 1.8 s after the 200 ms plan. Only 002 triggered among the six collisions. Rolling checks 2 s after the plan, giving a 2.2 s replacement horizon. All six triggered and two recovered. The remaining four had strict options over 200 ms, yet zero constant turns cleared 2.2 s on the current fitted rectangles, even with 201 rates. The same limitation applied to all five residual original rolling collisions. The warning can arrive while the short CBF check still passes.

[Replay of all 8 original and 6 extended collision traces](../nav_core/benchmarks/results/coverage_20261215/burger.json). The two count columns below refer to the extended arm. Test nine rates from −1 to +1 rad/s with one change at a 200 ms boundary. Check the whole 2.2 s arc against frozen faces and require the first four 50 ms substeps to pass strict CBF. All counted paths also had positive offline world clearance after deducting 2.5 mm for sampling. Ground truth only labels paths. Consecutive rows within a trace can have different geometry.

| Case | Rolling alarm → impact (s) | One switch 0.2 s earlier → at alarm | Finding |
|---|---:|---:|---|
| 007 | 21.0 → 23.075 | 7 → 0 | No tested continuation remained at the alarm. The first sampled overlap was tiny. |
| 012 | 0.2 → 2.575 | 33 → 5 | A switch helps the short horizon. The fitted rectangle crossing at 2.30 s between clear endpoints happens after h becomes negative at 1.15 s. |
| 022 | 1.4 → 3.50 | 60 → 20 | A constant arc also passes. Rolling changes two periods and reaches. Fixed end misses the alarm. |
| 100 | 56.6 → 58.95 | 90 → 3 | Narrow 0.35 m opening. Extended M4 also collides. Synchronous repair does not save M5. |
| 108 | 16.2 → 18.475 | 47 → 0 | Same width. A much earlier fallback at 4.85 s changes steering for 0.013 mm of successor gain. A matched single-command swap reaches in [33](33_repair_regressions.md). |

For the four extended rolling failures, take a passing switch plan closest to nominal in its first rate, apply just 200 ms and resume ordinary M5. Test at the alarm when possible and separately one period earlier. All six reruns still collided. The six analogous original-arm reruns also collided. The earlier time uses hindsight. These are local sensitivity tests. They do not imply that following the full plan is safe, or that all control sequences fail. Test preservation of a continuation over multiple replans before promoting any intervention.

## Scenario coverage

[Seed 43 manifests](../nav_core/benchmarks/scenarios/seed43) and [audit with seed 42 outcomes](../nav_core/benchmarks/results/coverage_20261215/coverage.json). Each robot gets 40 cases per family. Burger uses hj, occluded and gaps of 0.35/0.45/0.55/0.65 m. QBot uses arena, occluded6 and gaps of 0.70/0.85/1.00/1.20 m. Each width has ten left-to-right crossings. The generator samples full starts with uniform heading and xy goals. QBot starts at rest. It checks endpoint geometry, grid connectivity and a bounded dynamics search, then replays the reference with a clearance allowance. A failed search is inconclusive. New pairs and each seed stream were checked against the old dev and test sets. Use (seed, robot, split, id) as the key because index labels repeat.

| Robot / seed | Clear and aligned | Blocked, facing away | Blocked, other heading | Other | Reference duration min / median / max (s) |
|---|---:|---:|---:|---:|---:|
| Burger 42 | 11 | 36 | 57 | 16 | 7.2 / 15.6 / 37.8 |
| Burger 43 | 2 | 46 | 51 | 21 | 7.8 / 16.8 / 43.8 |
| QBot 42 | 7 | 49 | 41 | 23 | 2 / 9 / 33.5 |
| QBot 43 | 8 | 33 | 49 | 30 | 2 / 7.5 / 42.5 |

Sample the straight xy chord at ≤5 mm spacing. Clear and aligned requires at least one cell of residual footprint clearance after subtracting half a sample interval and heading error ≤45°. Blocked means a sample touches or intersects a footprint-inflated obstacle. Facing away means initial error ≥90°. These proxies have no policy input. QBot can reverse. A reference time depends on search choices. On seed 42 original M0 and M5 both reached all 11 and 7 clear-aligned cases. In the blocked-away group Burger M0 reached 30/36 and M5 31/36. QBot reached 47/49 and 42/49 respectively. Difficulty is heterogeneous and unbalanced.

Keep seed 43 for a single frozen comparison. It changes the pairs and random streams on the same static layouts. It cannot establish unseen-map transfer or noisy deployment performance. Freeze the candidates, report paired changes within each seed, show collisions, timeouts, successes, strict failures and compute separately. For robustness to planner randomness alone, keep pairs fixed and vary only the MPPI seed in a separate experiment. Add a separately reported stress set with unseen geometry, reverse crossings, moving starts and noisy scans before making broader claims.

## Reproduction

Start at the repository root in the [simulation environment](19_simulation_runs.md) with a fresh output directory. Inputs are the full logs from [27](27_filter_benchmark.md), [32](32_primitive_feasibility.md), [33](33_repair_regressions.md) and [35](35_qbot_feedback.md). Substitute matching rerun paths as needed. The first command block checks seed 43 offline without evaluating any policy on it.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=outputs/coverage_repeat
base=outputs/all_filters_20261215
support=outputs/qbot_feedback_20261215/support
mkdir -p "$out"
python -m benchmarks.scenario_coverage --original "$base" > "$out/coverage.json"
python -m benchmarks.scenario_coverage --generate --directory "$out/seed43" > "$out/regenerated.json"
python -m benchmarks.qbot_feedback_isolate outputs/geometry_dev/tight \
  outputs/qbot_controller_20261215/onecell "$out/isolate" > "$out/isolate.jsonl"
python -m benchmarks.burger_warning_probe "$base/burger" outputs/feasibility_20261215/test_cone \
  outputs/paired_20261215 > "$out/burger.json"
for i in 4 5; do
  python -m benchmarks.qbot_feedback "$support" "$out/support$i" --split test --full-support "M$i" --workers 4
done
python -m benchmarks.support_report "$base/qbot" "$support" "$out" > "$out/support.json"
```

**Future replication commands, not executed.** Run after freezing the settings in the same nav_core shell. Standard commands still use seed 42. Keep separate output directories and avoid legacy seed-42 reports on the replication. The Burger cone config enables primitive extension on M4/M5 and adds window extension on M5.

```bash
rep=outputs/replication_43
mkdir -p "$rep"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
  --methods M0 --workers 4 --out "$rep/m0"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
  --methods M4 M5 --qbot-fit-study --short-face-support --workers 4 --out "$rep/support"
for i in 4 5; do
  python -m benchmarks.qbot_feedback "$rep/support" "$rep/support$i" --split test \
    --replication --full-support "M$i" --workers 4
done
python -m benchmarks.support_report "$rep/m0" "$rep/support" "$rep" --replication > "$rep/report.json"
python -m benchmarks.feasibility_comparison "$rep/configs" --prepare
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --split test --replication \
  --methods M0 M4 M5 --workers 4 --out "$rep/burger_original"
python -m benchmarks.run --config "$rep/configs/cone.yaml" --robot burger --split test --replication \
  --methods M4 M5 --workers 4 --out "$rep/burger_extended"
```
