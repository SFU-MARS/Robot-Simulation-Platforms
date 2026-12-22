# 33 When a local HJ update changes the outcome

[Follow-up controller experiments](34_qbot_controller.md) include the 22.95 s change on Burger 116 and a QBot replay of the query boundary.

**Keep the study defaults.** The matched Burger comparisons show a net reduction in collisions and a small number of harmful interventions. We verified three different effects separately. A hard change in which field is queried can cause a spurious rate failure. Even smooth fields can change the action near a strict threshold. A finite set of controls can also lose feasibility before a geometric collision. [Measured cases and reruns](../nav_core/benchmarks/results/paired_20261215/report.json) include both gains and regressions.

## What can be guaranteed?

In the ideal fixed-geometry problem, the canonical V₀ length shift for a single linear rectangle is exact under the assumptions in [query.py](../fast-brt/fast_brt/query.py). “2D” describes obstacle geometry. The BRT lives in the full 3D or 4D state space. For the same horizon, dynamics and targets, let Jᵢ(u) be the minimum signed target value along one trajectory for obstacle i. Positive is safe. Then

```text
V_joint = max_u min_i Jᵢ(u) ≤ min_i max_u Jᵢ(u) = V_primitive
{V_primitive ≤ 0} ⊆ {V_joint ≤ 0}
```

An action avoiding one face may conflict with the action needed for another. The primitive union can miss unsafe states. This inclusion alone cannot order fitted LiDAR geometry and the physical world. Numerical interpolation, margins, finite windows and stale geometry can introduce errors in either direction. A plotted slice cannot prove inclusion across every heading, speed or scene.

For one fixed h, h₀ ≥ 0 and strict satisfaction of hₖ₊₁ ≥ 0.8 hₖ at every step imply hₖ ≥ 0.8ᵏ h₀ ≥ 0 at the sample times. Our implementation can run out of strict candidates and then maximizes the successor h. A newly published field can also change h at the same state. Neither the physical interpretation of the set nor intersample motion follows from this induction.

[M0](27_filter_benchmark.md) applies MPPI directly. M4 projects the same planner's proposal with primitive HJ-CBF. M5 adds corner repair. M0 has no safety filter and provides no upper bound. Measure collision, arrival and timeout separately. A lower value can tighten the successor test or lower its current-state target. The nearest admissible action and the future scan sequence can change in either direction.

## Padding and the two switches

![Burger PDE padding and the first changed action in each matched regression](figures/padding_decisions.png)

A standard Burger window has half-width 35 cm (20 cm reach plus 15 cm extra). The PDE grid is 70 cm across at 1 cm spacing. The outer two grid layers stay at the initial primitive minimum. The usable square is inset by 12 cm on each side, leaving 46 cm across. This **padding** limits exposure to imposed boundary values. It does not enforce equality at the usable edge or add physical obstacle clearance. The schematic shows a standard window. [Window construction and defaults](../fast-brt/fast_brt/corner.py) use model units.

- The original corner query returns infinity outside the usable square. At entry the scene minimum suddenly includes the repaired value. On 002 the measured marginal drop at the edge was 91.62 mm with a frozen map. The opt-in [window extension](31_window_boundary.md) continues the usable boundary value by adding d b / (b − d) outside the square for d < b, where b is the padding width. The primitive minimum takes over as this term diverges.
- At the independent V₀ reliable-box edge the lookup changes from interpolation to an analytical lower bound. The [primitive extension](32_primitive_feasibility.md) uses the normalized boundary value minus projection distance, combined with the old bound. On the 002 section a 20.94 mm adjacent-sample change shrank to 0.003 mm. Neither extension modifies the PDE or smooths changes between scans.

## P0 · matched causal checks

We ran the missing 120 Burger M4 episodes with the primitive extension enabled, keeping the same profile, seeds, maps, inward placement, unknown occupied and MPPI. Extended M5 adds local update with the window extension. Both use zero reserve. All four arms passed trajectory, input, terminal event and command checks. Other arms reuse [prior logs](32_primitive_feasibility.md).

| Burger, 120 per arm | Reached | Collision | Timeout |
|---|---:|---:|---:|
| M0 | 100 | 20 | 0 |
| Original M4 | 103 | 17 | 0 |
| Original M5 | 110 | 8 | 2 |
| Extended M4 | 103 | 17 | 0 |
| Extended M5 | 112 | 6 | 2 |

Original M5 rescued 10 M4 collisions to arrival. M4 arrivals 002 and 030 collided, and 100 timed out. Extended M5 rescued 12 matched M4 collisions to arrival and two to timeout. Two arrivals became collisions and one became a timeout. Extended M4 also collided on 100, so attributing that case solely to local update was incorrect. Historical QBot M0, M4 and M5 results were respectively 116/1/3, 95/1/24 and 96/0/24. All 24 QBot timeouts were shared by M4 and M5.

[First-command experiment](../nav_core/benchmarks/repair_regression.py) verifies matching states and proposals up to divergence, then reproduces the full M5 trace. Replace only that 50 ms command by the matched M4 command. Keep the rest of the planned period and replan from new scans. Values below use the M5 field for **both** actions. Slack is h(next) − 0.8 h(now) in mm.

| Extended case | t (s) | ω M4 → M5 (rad/s) | Slack M4 → M5 | Passing / tested | M5 → one replacement |
|---|---:|---:|---:|---:|---|
| 002 | 5.70 | −0.654 → −0.500 | −0.223 → +0.120 | 7/10 | Collision → reached |
| 108 | 4.85 | +0.081 → +1.000 | −1.767 → −1.754 | 0/10 | Collision → reached |
| 116 | 6.95 | +0.003 → +0.500 | −0.181 → +0.002 | 3/10 | Timeout → timeout |

On 002 the old 4.80 s entry was fixed. A later feasible projection now changes the outcome. On 108 the fallback gains only 0.013 mm for a large steering change. Both replacements violate the M5 strict target. These are sensitivity probes, unsuitable as an online override. All three original regressions reached after one replacement. On extended 116 the robot never got closer than 0.660 m in 100 s, modified 15% of periods and triggered no recorded conflict windows. [Doubling the time limit](../nav_core/benchmarks/timeout_probe.py) reproduced the entire prefix and still timed out at 200 s. Its navigation failure remains open.

## P1 · warning and intervention

On all 480 Burger M4/M5 traces, reconstruct the accumulated grid and current rectangles without future scans. Test nine constant turn rates from −1 to +1 rad/s against these rectangles. Trigger only if h starts positive, the whole current 200 ms plan passes strict CBF, at least one 2 s turn clears from the current state, and no tested continuation clears from the plan's endpoint. The continuation test ignores the prefix, which is checked separately. A blocked turn bank does not prove that all controls fail.

- **Rolling** uses a 2 s continuation, so it sees 200 ms farther than the current-state query. In extended M5 it warned on all six collisions, 1.175–2.375 s before sampled contact, and six arrivals.
- **Fixed end** uses 1.8 s from the endpoint. Only 002 and the same six arrivals triggered in extended M5. Five collision warnings depended on the extra lookahead. The rolling signal alone cannot attribute loss of maneuverability to this command.

The [experimental intervention](../nav_core/benchmarks/turn_intervention.py) searches the same rates in order of proximity to nominal. Require a clear constant arc over the entire horizon and all four strict HJ-CBF inequalities over the first 200 ms. Execute only that period and replan. Keep the existing plan if none passes. This adds geometric lookahead without a committed backup. No ground truth, MPPI cost change or HJ rate relaxation enters this policy.

| Arm | Rolling alarms, collision / arrival / timeout | Rolling result R/C/T | Fixed-end alarms, collision / arrival / timeout | Fixed-end result R/C/T |
|---|---:|---:|---:|---:|
| Original M4 | 16/8/0 | 101/19/0 | 3/5/0 | 102/18/0 |
| Original M5 | 8/3/1 | 113/5/2 | 2/3/0 | 112/6/2 |
| Extended M4 | 17/8/0 | 102/18/0 | 3/7/0 | 102/18/0 |
| Extended M5 | 6/6/0 | 114/4/2 | 1/6/0 | 113/5/2 |

We reran all 73 rolling and 30 fixed-end warning-positive episodes and verified the baseline prefix through the first intervention. Untriggered cases retain their original outcomes. The extended M5 rolling policy recovered 002 and 022 and introduced no new collisions here. Extended M4 lost 076. The comparisons reuse inspected test cases. Keep this diagnostic separate from the study until validated on fresh maps and seeds.

## P2 · continuous swept checks

[arc_bounds](../nav_core/nav_core/safety/swept.py) tests a Dubins chord against each oriented rectangle using separating axes. At unit model speed the distance between the arc and its linear interpolation is at most |ω| Δt² / 8. Expand each half-extent by this error to exclude contact, or shrink it to confirm contact. Anything between stays uncertain. At maximum turn and 50 ms the Burger bound is 0.03125 mm. Check only executed portions, including a terminating 25 ms half-step.

| Arm | Executed arcs | Confirmed rectangle contacts with both endpoints clear | Uncertain arcs | Collision episodes with confirmed contact | Arrivals with confirmed contact |
|---|---:|---:|---:|---:|---:|
| Original M4 | 49,853 | 10 | 2 | 17/17 | 12 |
| Original M5 | 61,285 | 3 | 1 | 8/8 | 16 |
| Extended M4 | 50,736 | 10 | 1 | 17/17 | 13 |
| Extended M5 | 63,526 | 4 | 2 | 6/6 | 17 |

All collision episodes had a confirmed rectangle intersection somewhere in the executed trajectory. Some successful episodes did too. The test concerns frozen fitted faces, including frontiers. It cannot equate a rectangle intersection with real impact or certify map coverage. In extended M5, 012 and 108 had hidden intersections and collided. 043 and 112 had hidden intersections and reached. These checks currently run in diagnostics only. QBot, Gazebo and online latency were not evaluated in this experiment.

## Reproduce

Start at the repository root in the [simulation environment](19_simulation_runs.md) with the full logs from sections 27 and 32. Adjust m5 to the generated test_cone directory if using the section 32 repeat commands. Use a fresh output path.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=outputs/all_filters_20261215/burger
m5=outputs/feasibility_20261215/test_cone
a=outputs/paired_repeat
python -m benchmarks.feasibility_comparison "$a/configs" --prepare
python -m benchmarks.run --config "$a/configs/m4_cone.yaml" --robot burger --methods M4 \
  --split test --out "$a/m4_cone" --workers 4
python -m benchmarks.repair_regression "$base" "$base" > "$a/changed_original.jsonl"
python -m benchmarks.repair_regression "$a/m4_cone" "$m5" --extension > "$a/changed.jsonl"
python -m benchmarks.timeout_probe "$m5" burger_test_116 --extension > "$a/timeout.json"
run_swept_comparison() {
  local folder="$1" method="$2" label="$3" action="$4"
  shift 4
  python -m benchmarks.swept_audit "$folder" "$method" "$@" --out "$a/${label}_audit.jsonl" &&
  python -m benchmarks.turn_intervention "$folder" "$method" "$a/${label}_audit.jsonl" "$@" > "$a/$action.jsonl" &&
  python -m benchmarks.turn_intervention "$folder" "$method" "$a/${label}_audit.jsonl" "$@" --fixed-end > "$a/${label}_fixed.jsonl"
}
run_swept_comparison "$base" M4 original4 action_original4
run_swept_comparison "$base" M5 original5 action_original5
run_swept_comparison "$a/m4_cone" M4 extended4 action4 --extension
run_swept_comparison "$m5" M5 extended5 action5 --extension
python -m benchmarks.swept_report "$a" > "$a/report.json"
python -m benchmarks.padding_figure "$a" "$a/padding.png"
```
