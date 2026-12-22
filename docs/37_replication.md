# 37 · Seed 43 replication and Burger collision diagnosis

See [section 39](39_burger_feedback.md) for the full Burger fitting ablation and [section 38](38_qbot_forward_v0.md) for the new forward-only profile and offline job.

## What changed between experiments?

[Seed 42](36_defaults_coverage.md) was used for exploration. This replication keeps the three map families and the 40/40/40 allocation, with 120 previously unused pairs per robot from [seed 43](../nav_core/benchmarks/scenarios/seed43). Pair only inside the same seed and robot. This tests resampling on known layouts. The scenes remain static and noiseless. The results describe simulation with modeled FIFO publication delays, without a measured ROS latency claim.

The previously specified runs retain the historical differences. Burger starts with the original study and then both extensions. QBot uses support fitting with shifted, D and D_mean. A separate **common** run applies the same rule on both platforms. This comparison was added to investigate transfer, so keep it separate from the protocol in section 36.

| Setting | Burger | QBot |
|---|---|---|
| State and controls | x, y, θ with ω | x, y, θ, v with a, ω |
| Speed (m/s) | 0.1 fixed | −0.2 to 0.8, starts at rest |
| Max turning rate (rad/s) | 1 | 0.5 |
| Footprint radius / goal tolerance (m) | 0.124 / 0.10 | 0.285 / 0.20 |
| LiDAR range / longitudinal offset (m) | 0.8 / −0.032 | 2.0 / +0.221 |
| Scan / control rate | 5 Hz | 10 Hz |
| Grid / face tolerance at 1.5 cells | 2 / 3 cm | 4 / 6 cm |
| MPPI clearance cost scale | 3 cm | 8 cm |
| Commands per period | 4 × 50 ms | 2 × 50 ms |
| Local grouping / normalized xy spacing | cover / 0.10 | cost / 0.05 |
| Physical scales for normalized length / time | 0.1 m / 1 s | 1.6 m / 2 s |

Both planners use 256 samples and 30 × 0.1 s = 3 s prediction. The same seconds cover different physical distances. Both use accumulated LiDAR, optimistic MPPI, unknown occupied for HJ, inward faces, strict γ = 0.2, zero extra margin, global CFL, active-set initialization and delayed FIFO. See the [study](../nav_core/benchmarks/study.yaml) and [robot profiles](../robots). Numerical tables must match the dynamics and units.

The [shared comparison](../nav_core/benchmarks/run.py) enables short-face support with tolerance scaled by the map cell, primitive extension on both M4 and M5, and window extension wherever a window exists (M5). P1-D_mean overwrites all future MPPI slots with the arithmetic mean of the equal-duration applied commands after a completed modified period. Shifted MPPI is retained if nothing changed. The average is a planning seed. The plant executes each command separately. Both M4 and M5 use identical feedback within each comparison, including the previous seed-42 QBot study. Unfiltered M0 has no such modification.

## QBot results

[Support study](../nav_core/benchmarks/results/replication_43/support.json) and [common study](../nav_core/benchmarks/results/replication_43/qbot_common.json). Counts are reached / collision / timeout. M0 achieved 113/0/7. Both feedback modes match its outcome case by case in M4 and M5. Of 480 feedback outcomes, 164 required fresh runs. The other 316 reuse trajectories without a modification capable of affecting a later decision. Every rerun was checked through the first intervention. With support and D_mean fixed, enabling the applicable extensions changed **zero** nominal sequences, applied command sequences or plant trajectories in 240 direct comparisons.

| MPPI | M4 | M5 | M4 / M5 modified periods | M4 / M5 strict failures per 1,000 |
|---|---:|---:|---:|---:|
| shifted | 108/0/12 | 108/0/12 | 5,564 / 5,095 | 1.36 / 3.47 |
| D | 113/0/7 | 113/0/7 | 302 / 504 | 2.84 / 3.82 |
| D_mean | 113/0/7 | 113/0/7 | 578 / 1,389 | 2.28 / 4.27 |
| D_mean + extensions | 113/0/7 | 113/0/7 | 578 / 1,389 | 2.28 / 4.27 |

The seed-42 preference for D_mean does not replicate on M5. In 014, D took 18.35 s and modified 47 periods, while D_mean took 76.39 s and modified 466. In 023, the corresponding values were 30.51 s and 84 versus 91.59 s and 580. These two cases account for 915 additional modifications, offset by 30 fewer elsewhere. M5 had 9 unconverged solves with D and 11 with D_mean. M0 had no collisions on this seed, so it sets no positive baseline risk for measuring an absolute reduction here.

**Decision.** Keep a common geometry and query specification in the cross-platform comparison. Report the shifted and feedback arms separately. Retain shifted MPPI as the reproducible benchmark baseline. Keep D and D_mean as ablations. The QBot feedback benefit over shifted replicated for arrivals. The choice between last and mean remains sensitive to individual cases. Do not promote the full combination to deployment defaults or select a different planner per filter.

## Burger results

Each cell counts reached / collision / timeout at 100 s. M0, the common comparator, achieved 103/17/0.

| Setting | M4 | M5 | Collision → arrival / timeout | Arrival → collision / timeout |
|---|---:|---:|---:|---:|
| [Original](../nav_core/benchmarks/results/replication_43/burger_original.json) | 106/14/0 | 107/7/6 | 7 / 2 | 2 / 4 |
| [Two extensions](../nav_core/benchmarks/results/replication_43/burger_extended.json) | 106/14/0 | 107/6/7 | 7 / 1 | 0 / 6 |
| [Common](../nav_core/benchmarks/results/replication_43/burger_common.json) | 111/8/1 | 107/7/6 | 5 / 0 | 4 / 6 |

Arrows compare M4 to M5 within the same row. In common, one M4 timeout also became an M5 arrival. The two-extension comparison has eight M4-only collisions and zero M5-only collisions. Its net arrival gain is one. Comparing M5 across the first two rows, 036 went from arrival to collision and 092 from timeout to collision. The two comparisons answer different questions. Across the three rows all 7 + 6 + 7 collision traces showed a nonnegative-to-negative crossing with a negative best dense successor. Repeated IDs across policies are paired evidence.

### Does one warm start suit both robots?

[Post-hoc 2×2 replay](../nav_core/benchmarks/results/replication_43/interaction.json) on the four common M4 arrivals that became M5 collisions. Hold M5 with both extensions fixed, switch only the fit and feedback. Each historical endpoint was reproduced with its full state and command trace. Times are seconds.

| Case | Standard shifted | Standard mean | Support shifted | Support mean |
|---|---|---|---|---|
| 004 | reached 25.48 | collision 21.43 | reached 25.48 | collision 21.43 |
| 019 | reached 25.10 | reached 25.10 | reached 25.25 | collision 20.85 |
| 102 | reached 11.10 | reached 11.10 | reached 11.10 | collision 13.43 |
| 104 | timeout 100 | collision 20.03 | reached 18.03 | collision 38.20 |

On 019 and 102 only the combination fails. On 004 and 104 mean feedback collides with either fit. The full-horizon overwrite changes subsequent sampling, scans and filter decisions. A policy that helped a braking vehicle can be costly for a fixed-speed vehicle. The four cases were selected by failure. They cannot rank support alone on all 120.

## Time budget

All seed-43 reference paths fit within 43.8 s on Burger and 42.5 s on QBot. These are feasible paths computed with ground truth. A partially observed planner can need longer. QBot M0 arrivals had median 8.64 s, p95 37.46 s and maximum 59.23 s. Each of the seven timeouts gained less than 1.8 cm toward the goal over the final ten seconds. [Doubling the cap](../nav_core/benchmarks/results/replication_43/deadline.json) reproduced every initial 100 s trajectory and all seven still timed out. Keep 100 s as the common mission budget. The budget matters more for Burger. Original M5's slowest arrival took 98.525 s. [Replaying all six original M5 timeouts](../nav_core/benchmarks/results/replication_43/burger_deadline.json) through 200 s with matching prefixes changes 055 and 116 to arrivals at 110.3 and 127.8 s, and 092 to a collision at 140.2 s. Three remain timeouts. Original M5 therefore moves from 107/7/6 to 109/8/3. Original M0 and M4 have no censored runs, so their totals are unchanged. Do not extrapolate this sensitivity check to other policies.

## A forward-only 4D pilot

[Paired development results](../nav_core/benchmarks/results/replication_43/forward.json). Set both starts to 0.10 m/s and preserve pose, goal, robot dimensions, MPPI and LiDAR seeds. Change only the lower speed bound from −0.20 to +0.10 m/s. The latter still decelerates but cannot stop or reverse. Minimum turning radius at the floor is 0.20 m. Bounded search and replay validated 29/30 reversible and 23/30 forward-only pairs. On 23 jointly validated pairs, reversible M0 achieved 22/0/1 and forward-only M0 achieved 21/2/0. The latter collided on 003 and 004 and recovered 020. Unresolved pairs are excluded from both arms. This small selected subset is a dynamics pilot.

The [prototype](../nav_core/benchmarks/forward_qbot.py) clears the old V₀ reference. A matched new table needs normalized vMin = 0.125, vMax = 1, aMax = 1.25 and wMax = 1 with the corresponding speed grid. The current 4D window size assumes stopping distance. Re-evaluate its spatial extent against a larger-domain solution before testing repaired HJ on this plant.

## Why can Burger still collide?

For a fixed field h that represents a safe set, enforcing h(xₖ₊₁) ≥ 0.8 h(xₖ) at every step from a nonnegative h₀ implies nonnegative h at the sample times. Here the [discrete filter](../nav_core/nav_core/safety/cbf_filter.py) selects the action with largest successor margin when no sampled command satisfies the inequality. That fallback can still have a negative successor. A new scan or window publication can change the field between decisions. Even perfect sample-time satisfaction on a fitted model would require a separate argument about physical coverage and motion between samples. We do not claim a closed-loop collision-free guarantee.

[Original M5 replay](../nav_core/benchmarks/results/replication_43/burger_original.json). Check the last four seconds before the final decision on every collision, reconstructing the scans and FIFO releases. At the crossing below h was nonnegative, yet even a 201-rate search including the nominal command had a negative best successor after 50 ms. Each crossing occurred on a held field. Prior map changes can still affect the trajectory. Raw is the primitive-only margin, evaluated on the same fitted scene. Units for margins and gaps are mm.

| Case | Crossing step starts (s) | Raw | h | Best h_next | Impact (s) | Best sampled 2 s world gap |
|---|---:|---:|---:|---:|---:|---:|
| 011 | 2.85 | 32.15 | 0.050 | −0.753 | 4.200 | −9.27 |
| 024 | 4.20 | 14.65 | 0.00045 | −0.707 | 5.425 | −2.69 |
| 039 | 2.90 | 30.08 | 0.361 | −0.287 | 4.200 | −2.02 |
| 068 | 73.75 | 0.76 | 0.756 | −9.112 | 74.900 | 1.27 |
| 084 | 20.10 | 31.78 | 0.470 | −0.407 | 21.550 | 1.33 |
| 088 | 59.35 | 46.87 | 1.115 | −0.198 | 61.325 | 10.68 |
| 096 | 18.45 | 55.86 | 0.295 | −0.261 | 20.475 | 12.71 |

The [offline probe](../nav_core/benchmarks/loss_probe.py) tries 237 trajectories with rates from {−1, 0, 1} rad/s and at most one switch over 2 s, sampling every 50 ms. A sampled physical gap above 2.5 mm covers the nearest-sample distance at 0.1 m/s. Thus 088 and 096 have short physically clear continuations even though the strict one-step filter cannot keep h nonnegative on the tested controls. Smaller positive gaps are inconclusive. A negative search result does not prove inevitability. No future map or oracle control is used online. Establishing recursive feasibility for changing estimated sets would require a separate study.

## Reproduction

Run from the repository root in the simulation environment with a new output directory. [Checked results](../nav_core/benchmarks/results/replication_43) exclude the raw local traces under nav_core/outputs/replication_43.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
rep=outputs/replication_43_repeat
mkdir -p "$rep"
python -m benchmarks.scenario_coverage > "$rep/coverage.json"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
    --methods M0 --workers 2 --out "$rep/m0"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
    --methods M4 M5 --qbot-fit-study --short-face-support --workers 5 --out "$rep/support"
for i in 5 4; do
  python -m benchmarks.qbot_feedback "$rep/support" "$rep/support$i" --split test --replication \
      --full-support "M$i" --workers 5
done
python -m benchmarks.support_report "$rep/m0" "$rep/support" "$rep" --replication > "$rep/support.json"
python -m benchmarks.feasibility_comparison "$rep/configs" --prepare
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --split test --replication \
    --methods M0 M4 M5 --workers 5 --out "$rep/burger_original"
python -m benchmarks.run --config "$rep/configs/cone.yaml" --robot burger --split test --replication \
    --methods M4 M5 --workers 5 --out "$rep/burger_extended"
for robot in qbot burger; do
  python -m benchmarks.run --config benchmarks/study.yaml --robot "$robot" --split test --replication \
      --methods M4 M5 --common-study --workers 3 --out "$rep/${robot}_common"
  for variant in original common; do
    python -m benchmarks.replication_report "$rep" "$robot" "$variant" > "$rep/${robot}_$variant.json"
  done
done
python -m benchmarks.replication_report "$rep" burger extended > "$rep/burger_extended.json"
python -m benchmarks.burger_interaction "$rep" --workers 4 > "$rep/interaction.json"
python -m benchmarks.deadline_probe "$rep/m0" > "$rep/deadline.json"
python -m benchmarks.deadline_probe "$rep/burger_original" --burger > "$rep/burger_deadline.json"
python -m benchmarks.forward_qbot --simulate > "$rep/forward.json"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
