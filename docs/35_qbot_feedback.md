# 35 QBot fitting and executed-action feedback

[Next study](36_defaults_coverage.md) expands 6 cm support with D and D_mean to both full test arms. The results below describe the earlier comparison.

**4 cm with P1-D is the strongest fully evaluated M5 candidate so far on these 120 inspected cases.** It matched the 116 arrivals of the fixed-cost M0 and M4 with feedback. Only two paired outcomes differed from either comparator. M5 reached in 058 where both collided, and timed out in 080 where both reached. The other three timeouts were shared. One event cannot establish lower collision risk. No dynamics, benchmark defaults or ROS controller changed. P2 is deferred.

![4 cm MPPI followed by M5, original and with last-action feedback](figures/qbot_feedback_routes.png)

[Results and paired changes](../nav_core/benchmarks/results/qbot_feedback_20261215/report.json) · [058 scan replay](../nav_core/benchmarks/results/qbot_feedback_20261215/contact.json) · [080 post-hoc diagnostics](../nav_core/benchmarks/results/qbot_feedback_20261215/080.json)

## What is fixed at the two spatial boundaries?

Both corrections are implemented as optional [CBF margin queries](../nav_core/nav_core/safety/scene.py). Keep them separate from the fitting and feedback experiments below. Neither changes the offline table or adds a PDE solve.

- **Local window.** Keep the padded PDE domain. For a point at distance d outside the usable square, project xy to P on its edge and keep heading and speed. Continue the window margin as m(P) + db/(b−d) for d < b, where b is padding. The primitive minimum naturally takes over before the term diverges. This removes the 91.62 mm cutoff jump in the [Burger 002 section](31_window_boundary.md). It does not recover the full-domain solution outside the window.
- **Primitive V₀.** At the reliable table boundary, keep the analytical bound B when negative. Otherwise take max(B, m(P)−d) in normalized length units. This [Lipschitz extension](32_primitive_feasibility.md) reduced the adjacent-sample change from 20.94 to 0.003 mm on the same frozen scene. The bound relies on ideal spatial regularity and a numerical boundary value. The branch preserving negative B can still switch. No global error or continuity guarantee follows.

Burger M5 reached / collided / timed out 110 / 8 / 2 originally, 112 / 7 / 1 with window extension and 112 / 6 / 2 with both. Use both as the next Burger comparison, with zero extra reserve. On the original 120 QBot traces only three candidate substeps entered a window and removing the entering windows changed zero actions. The [QBot stall replay](34_qbot_controller.md) found zero changes from primitive extension alone on 2,100 primitive-only decisions. There is no basis here to attribute QBot's stall rate to these boundaries. A new LiDAR fit or a newly published repair can still change the margin at a fixed state between ticks.

## P0 · Fitting

Three fixed map families, 40 paired cases each. Reuse full starts, xy goals, MPPI and LiDAR seeds from [the original comparison](27_filter_benchmark.md). No noise, 100 s, 4 cm cells, 28.5 cm radius, inward placement, unknown occupied for HJ-CBF. MPPI sees the accumulated grid and treats unknown optimistically. M4 and M5 share strict CBF with zero reserve. Only M5 adds active-set repair, global CFL, FIFO and modeled delay. Neither boundary extension is enabled in these QBot runs.

The [short-face variant](30_qbot_fit.md) retains the 6 cm tolerance and adjusts a short chord only with contiguous contour support. The 4 cm alternative tightens simplification and joining globally. Both share the same physical footprint. The fixed MPPI uses a soft distance scale of 8 cm throughout.

| Method | Reached / collision / timeout | Strict failures per 1,000 planned substeps |
|---|---:|---:|
| M0 | 116 / 1 / 3 | — |
| M4 · 6 cm | 95 / 1 / 24 | 2.71 |
| M5 · 6 cm | 96 / 0 / 24 | 3.81 |
| M4 · 4 cm | 110 / 1 / 9 | 3.42 |
| M5 · 4 cm | 110 / 1 / 9 | 10.93 |
| M4 · 6 cm + support | 110 / 1 / 9 | 2.52 |
| M5 · 6 cm + support | 110 / 1 / 9 | 3.57 |
| M4 · 4 cm + P1-D | 116 / 1 / 3 | 4.29 |
| **M5 · 4 cm + P1-D** | **116 / 0 / 4** | **11.29** |

The two new fits give identical outcomes case by case under shifted MPPI. Relative to 4 cm, M5 support reduces strict failures from 531/48,600 to 173/48,466 and total PDE updates from 30.96 to 28.42 billion (−8.2%). Both lose 058 under shifted MPPI. The dev evidence in [30](30_qbot_fit.md) includes noise and orientation tests. No fit wins every comparison.

With 4 cm + D the M5 intervention count drops from 6,393 to 769 periods, while total PDE work increases to 32.98 billion on different trajectories. Strict failures per thousand increase slightly. Zero observed contacts does not certify the filter. Total computation and exposure depend on the route and duration.

### Did the fitted geometry miss the contact in 058?

The [offline replay](../nav_core/benchmarks/qbot_contact.py) reconstructs the last three seconds from each run's original scans. It asks whether the **eventual center at first sampled contact** was already inside any inflated fitted rectangle. The probe uses future information only for evaluation and excludes frontier faces. In both runs the rectangles contained that point throughout the measured tail. During the same tail no raw margin changed from nonnegative to negative when comparing consecutive maps at the same current state.

| M5 fit | Contact time | Observed continuous coverage before contact | First failing period in tail | Speed | Footprint clearance then |
|---|---:|---:|---:|---:|---:|
| 4 cm | 13.31 s | ≥2.91 s | 12.70 s | 0.788 m/s | 264 mm |
| 6 cm + support | 13.17 s | ≥2.97 s | 12.40 s | 0.800 m/s | 273 mm |

At those decisions the initial raw and repaired margins agree, and the previous scene's raw margin at the same state agrees too. The observed contact point was already represented. This leaves earlier route choice, the quality of the value approximation and successor feasibility open. It does not establish inevitability or rule out earlier fitting effects.

At 12.10 s on the 4 cm trajectory, holding the state fixed, the previous and current maps give raw margins of 103.74 and 46.76 mm. The limiting obstacle face switches from 0° to 78.69°. Both queries are inside the reliable box. On the same scans, support gives 56.91 mm after the change. The drop does not cross zero or by itself explain the collision.

![Case 058 near contact and case 022 during feedback](figures/qbot_feedback.png)

The dashed line evaluates a fixed future position. The solid line evaluates the moving robot's HJ margin. Negative rectangle margin means the contact point was covered. The bottom panels plot the mean acceleration over each executed pair for readability. D feeds back only the last action.

## P1 · MPPI warm start

The [planner](../nav_core/nav_core/nominal/mppi.py) shifts its plan before the filter projects the first action. The next rollout always starts at the executed state. The previous action supplies only one control, while the planner needs a 30-step sampling center. Our [simulation callback](../nav_core/nav_core/sim/loop.py) receives both clipped, executed 50 ms controls after a complete period. It never feeds back a truncated terminal period. The [benchmark](../nav_core/benchmarks/qbot_feedback.py) changes the next center only after intervention. Unchanged periods keep the usual shift. No adaptive cost, extra HJ rollout cost or backup is used.

- A keeps the shifted sequence.
- B zeros the sequence.
- C adds 0.7ᵏ times the last executed action minus the nominal proposal to each shifted step k, then clips to input limits.
- **P1-D** repeats the last executed (a, ω) across the next sampling horizon. D_mean repeats the mean of the two equal substeps. The mean need not reproduce their state transition. In both variants MPPI samples and replans before the next command.

| 4 cm M5 policy | Dev 30 (R/C/T) | Six conflicts + 058 (R/C/T) | 080 post-hoc |
|---|---:|---:|---|
| A | 28/0/2 | 0/1/6 | reached |
| B | 28/0/2 | 5/0/2 | reached |
| C | 27/0/3 | 1/1/5 | timeout |
| D | 27/1/2 | 7/0/0 | timeout |
| D_mean | 28/0/2 | 7/0/0 | timeout |

Only D was expanded to all 120 paired M4 and M5 cases. 52 M4 and 55 M5 episodes needed feedback reruns. In the other 68 and 65, respectively, the proposal was never modified before another decision. M0 cannot trigger this feedback. The seven diagnostic cases are part of the 120, not additional evidence. Combining support with D on those seven also reached all seven, including 058 at 68.05 s. We have no full comparison of that combination.

- **058.** D on 4 cm M5 takes a longer route and arrives at 65.52 s with 175.2 mm minimum sampled gap. M4 under the same feedback still collides at 10.78 s. M5 alone does not rescue this case at 4 cm without feedback. This comparison supports an interaction between repair and the planner.
- **080.** Shifted M5 arrives after 2.626 m. D travels 18.53 m in 100 s without reaching the goal. In the last 10 s speed changes sign four times, 17/100 periods are modified and no strict substep fails. This is back-and-forth motion. The post-hoc zero reset reaches, but changing to the mean creates a stall with 200/200 failed substeps in the tail. Do not select a fallback by case ID.
- **Dev 024.** At 8.7 s the first modified pair has accelerations 0.499 and 0.250 m/s². D seeds all 30 future steps with the last action. It collides at 16.14 s with a sampled gap of −0.014 mm. We retain the collision under the fixed threshold. A and D_mean arrive with 58.2 and 62.8 mm minimum clearance. C loses dev 027 to timeout. Neither switching to the mean nor resetting to zero is universally better.

**Decision.** Keep D experimental. A simple candidate for later evaluation is a short prefix of executed-action feedback instead of conditioning the entire horizon on one sample. Preserve QBot as the 4D comparison for actuation, consistency and over-intervention. With one M0 collision, these cases provide little power to quantify risk reduction. Any new dynamics or safety-critical suite should be motivated and frozen separately, independent of the desired method ranking. The earlier adaptive-cost MPPI comparison used a different planner and is excluded from these fixed-cost comparisons.

## Reproduction

Use a fresh output directory. The inputs are full simulation traces from [27](27_filter_benchmark.md), [34](34_qbot_controller.md) and the 4 cm dev pair from [29](29_qbot_geometry.md). The regular runner still restricts free-form tolerances to dev. The dedicated test entry accepts only the fixed paired settings. The [feedback spec](../nav_core/benchmarks/qbot_feedback.yaml) lists the diagnostic cases and parameters. The report checks manifests, profile, V₀, scenes, inputs, plant transitions, first termination, clearance and FIFO records. Each triggered rerun must match the original through the first intervention. Reuse is exact when no feedback can affect a later decision. Do not interpret concurrent worker timings as real-time performance.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
d=outputs/qbot_feedback_repeat
base=outputs/all_filters_20261215/qbot
tight=outputs/qbot_controller_20261215/onecell
dev=outputs/geometry_dev/tight
mkdir -p "$d"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test \
  --methods M4 M5 --qbot-fit-study --short-face-support --workers 4 --out "$d/support"
python -m benchmarks.qbot_contact "$tight" "$d/support" > "$d/contact.json"
python -m benchmarks.qbot_feedback "$dev" "$d/dev" --split dev --workers 3
python -m benchmarks.qbot_feedback "$tight" "$d/focus" --split test --workers 3
for i in 4 5; do
  python -m benchmarks.qbot_feedback "$tight" "$d/last$i" --split test --full-last "M$i" --workers 4
done
python -m benchmarks.qbot_feedback "$d/support" "$d/combined" --split test --support-probe --workers 3
python -m benchmarks.qbot_feedback_regression "$tight" "$d/regression" > "$d/080.json"
python -m benchmarks.qbot_feedback_report "$d" "$base" "$tight" "$dev" > "$d/report.json"
python -m benchmarks.qbot_feedback_figure "$d/contact.json" "$tight" "$d/focus" "$d/figure.png"
```
