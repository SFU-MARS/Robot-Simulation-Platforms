# 34 Why QBot stalls with HJ-CBF

**Keep the study defaults and defer the Gazebo performance comparison.** The strongest improvement here comes from obstacle fitting, shared by M4 and M5. On these inspected cases the tighter fit also removes the only observed M5 collision rescue. No new setting has demonstrated a repair advantage on QBot. [Checked outcomes, trigger ticks and case probes](../nav_core/benchmarks/results/qbot_controller_20261215/report.json) are exploratory.

## Two boundaries on a fixed map

![Local PDE padding and usable window](figures/padding_decisions.png)

A local solution can agree with a full-domain calculation for the same target, model and horizon when all relevant dependencies are inside the domain or the imposed boundary data agree. Agreement with the physical world is a separate question. [Padding](33_repair_regressions.md) separates the usable edge from the PDE boundary. It cannot force the repaired and primitive margins to match at the usable edge. At entry the original query changes from the primitive minimum to the minimum including the repair. A jump occurs only if the newly included value is lower. The experimental window extension continues the edge value outward before falling back to the primitive. It does not solve on a larger grid.

![Frozen Burger 002, primitive lookup on the left and window entry on the right](figures/primitive_seam.png)

Even an exact V₀ inside the table need not equal a different formula outside. [PrimitiveV0.local](../fast-brt/fast_brt/query.py) checks each face's local xy after the long-face transform. The reliable box excludes a band of width v_max T by default. Inside, lookup interpolates the table at the actual heading and, for QBot, speed. Outside, the lower bound allows each coordinate to move toward the target by up to v_max T independently. A car pointing away cannot generally realize this motion. Convergence in horizon or grid resolution does not enforce matching traces at this interface. The edge is independent of the obstacle edge and the BRT zero contour. In this frozen Burger slice the 20.94 mm adjacent-sample change became 0.003 mm with [primitive extension](32_primitive_feasibility.md). This is a local measurement. Neither extension is enabled in the QBot comparisons.

## Matched QBot results

120 fixed starts, goals and seed pairs, 40 per family, 100 s, noise-free LiDAR, inward placement, unknown occupied. M0 applies MPPI, M4 projects it through primitive HJ-CBF, M5 adds delayed FIFO repair with active-set initialization and global CFL. The delay is modeled. The 4 cm setting changes only the contour fitting tolerance from 1.5 cells to 1 cell. Map resolution stays 4 cm and radius stays 28.5 cm. Values are reached / collision / timeout.

| Method and fit tolerance | Fixed MPPI | Adaptive MPPI |
|---|---:|---:|
| M0 | 116 / 1 / 3 | 119 / 1 / 0 |
| M4 · 6 cm | 95 / 1 / 24 | 98 / 1 / 21 |
| M5 · 6 cm | 96 / 0 / 24 | 96 / 0 / 24 |
| M4 · 4 cm | 110 / 1 / 9 | 113 / 1 / 6 |
| M5 · 4 cm | 110 / 1 / 9 | 113 / 1 / 6 |

The 6 cm M4 and M5 outcomes differ only on 058. At 4 cm both recover the same 15 timeouts, including 13 in gaps. M5 loses 058. M5 point updates increase from 29.46 to 30.96 billion (+5.1% across all trajectories). This is work, not wall latency. An [example opening](29_qbot_geometry.md) has 130 mm of physical room after the robot diameter. Offset fitted wall ends leave 0 mm of positive span at the measured section in 080, versus 95 mm at 4 cm.

For the 21 original M5 timeouts where M0 arrived, all 2,100 decisions in their last 10 seconds were modified, with zero strict failures and a median absolute speed of 3.58 mm/s. At those fixed states the minimum raw primitive lay inside the reliable box every time. Extending V₀ or treating unknown as free changed zero primitive-only command sequences. Removing local update did change 966 sequences. This rules out a simple table-edge explanation for the observed tails. It does not test earlier events or the effect of changing future scans.

![Two kinds of stalling and the substep where the fits diverge](figures/qbot_controller.png)

At 4 cm the nine remaining timeouts separate cleanly.

- **100, 104, 112** also stalled in M0. No M5 command was modified in their final 300 decisions combined. The adaptive MPPI trial recovered these three for M0 and both 4 cm arms.
- **022, 037, 065, 095, 101, 107** had 600/600 modified decisions and no strict failure in their final 10 s. Median requested acceleration per case was 0.482–0.499 m/s². Median applied acceleration averaged over the two substeps was near zero. All six still timed out. A feasible braking or stationary action does not provide a route around the obstacle.

[Adaptive trial](../nav_core/benchmarks/qbot_replan.py) uses only past decisions and the current pose. At 10 Hz, require every position over 5 s to stay within 5 cm of the first. For the next 30 decisions, change the MPPI soft distance decay from 8 cm to 12 cm if at least 25 of 50 decisions were modified, otherwise to 4 cm. Clear and refill history. Hard collision geometry and CBF thresholds stay fixed. All baseline traces are screened. Every triggered case is rerun from the start with its prefix checked through the trigger state. Others retain the identical policy. On 30 dev cases M0 / tight M4 / tight M5 went from 28 / 28 / 28 arrivals to 30 / 30 / 29, with no collisions. Using 4 cm for MPPI throughout instead gave M0 30 and tight M4 only 21 arrivals. No global parameter change is justified.

## 058 and the Burger controller probes

At 4.60 s both fits have h = 27.339 mm. For a = 0 at the proposed yaw rate, the raw successor is 22.245 mm in both. The published repairs give 22.178 and 21.300 mm against a 21.871 mm target. Slack changes from +0.307 to −0.571 mm. Both have strict alternatives. The first failed substep occurs later, in the 5.2 s period. Swapping only this first 50 ms command while keeping the second command unchanged turns the original arrival into a collision at 13.09 s. The reverse swap still collides at 12.75 s. This establishes sensitivity, without isolating a unique cause of contact or proving a boundary jump.

On [extended Burger M5](33_repair_regressions.md) we also tried an opt-in fallback. Only after strict failure with h ≥ 0 and a nonnegative successor, minimize normalized squared distance to nominal plus ((0.8h − h_next)/(γ dt))² over nonnegative successors in model units. Otherwise keep the default policy. Strict failures are still counted.

- 002 has identical commands and collides at 8.975 s. The earlier feasible projection needs separate investigation.
- 108 changes ω from +1 to +0.081 rad/s at 4.85 s. A single swap reaches at 31.125 s, and the ongoing policy reaches at 31.05 s.
- 116 first changes ω from −1 to −0.280 at 22.95 s. A single swap collides at 37.75 s. The ongoing policy reaches at 64.15 s. The earlier 6.95 s M4/M5 difference alone did not explain the timeout.

On 30 Burger dev cases the same change turns 020 from timeout into collision, moving 29/0/1 to 29/1/0. Keep this diagnostic disabled. Next, test whether a common planner can propose feasible detours in the six QBot conflicts and preserve clearance in 058. Freeze before collecting fresh maps and seeds. Evaluate paired M5 versus M4 for the repair effect and compare both with M0 for mission performance. Require separate evidence on collision, arrival, timeout and actual latency before deployment.

## Reproduction

Run from the repository root using a new output directory. Reuse the full traces from [27](27_filter_benchmark.md) and extended Burger M5 from [32](32_primitive_feasibility.md), or set the two input paths to matching reruns. The last command also builds a self-contained Chinese figure gallery in the output directory.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
q=outputs/qbot_repeat
base=outputs/all_filters_20261215
ref=outputs/feasibility_20261215/test_cone
mkdir -p "$q"
run_qbot_study() {
  python -m benchmarks.run --robot qbot --config benchmarks/study.yaml --workers 3 "$@"
}
run_qbot_study --split test --methods M4 M5 --qbot-fit-study --out "$q/onecell"
run_qbot_study --split dev --methods M0 --out "$q/baseline_dev"
run_qbot_study --split dev --methods M4 M5 --face-tol-cells 1 --out "$q/tight_dev"
python -m benchmarks.controller_variants planner > "$q/planner.yaml"
python -m benchmarks.run --robot qbot --config "$q/planner.yaml" --split dev \
  --methods M0 M4 --face-tol-cells 1 --out "$q/planner_dev" --workers 3
python -m benchmarks.qbot_stall "$base" --focus > "$q/seam.json"
python -m benchmarks.qbot_fit_switch "$base/qbot" "$q/onecell" qbot_test_058 > "$q/switch_full.json"
python -m benchmarks.qbot_replan "$base/qbot" M0 > "$q/test_M0.jsonl"
python -m benchmarks.qbot_replan "$q/baseline_dev" M0 --split dev > "$q/dev_M0.jsonl"
for arm in M4 M5; do
  python -m benchmarks.qbot_replan "$base/qbot" "$arm" --original-fit > "$q/orig_$arm.jsonl"
  python -m benchmarks.qbot_replan "$q/onecell" "$arm" > "$q/test_$arm.jsonl"
  python -m benchmarks.qbot_replan "$q/tight_dev" "$arm" --split dev > "$q/dev_$arm.jsonl"
done
python -m benchmarks.controller_variants extended_slack > "$q/extended_slack.yaml"
python -m benchmarks.run --robot burger --split dev --methods M5 --config "$q/extended_slack.yaml" \
  --out "$q/slack_burger" --workers 3
python -m benchmarks.controller_variants probe --reference "$ref" > "$q/burger_swap.jsonl"
python -m benchmarks.qbot_controller_report "$q" "$base/qbot" "$q/tight_dev" > "$q/report.json"
python -m benchmarks.qbot_controller_figure "$q" ../docs/figures
```
