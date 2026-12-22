# 39 · Separating obstacle fitting from executed feedback

**On Burger, keep shifted MPPI for the main comparison.** With both spatial extensions held fixed, enabling short-face support reduced M5 collisions from six to four and timeouts from seven to five. Switching the warm start to the last or mean applied action then increased collisions to five or seven respectively. These are paired observations on [seed 43](37_replication.md), now inspected. No simulation or ROS defaults changed.

## What changes after an intervention?

[MPPI](../nav_core/nav_core/nominal/mppi.py) always replans from the state reached under the applied controls. It samples around a buffer of 30 controls and proposes the first control of its new weighted plan. M4 applies strict HJ-CBF to that proposal. M5 also uses local corner repair. [Executed feedback](../nav_core/benchmarks/executed_feedback.py) changes only the buffer for the next planning call. It leaves the sampling cost and current safety decision unchanged.

| Mode | Buffer after a completed period with a filter intervention |
|---|---|
| shifted | Drop the first nominal control, shift the remaining 29 and repeat the last. |
| P1-D (`last`) | Fill all 30 slots with the last applied control. |
| P1-D_mean (`mean`) | Fill all 30 slots with the componentwise mean over the equal-duration applied controls. |

For example, if Burger proposes ω = 0.4 rad/s and executes [0.4, 0.2, 0, −0.2] at 50 ms intervals, D seeds −0.2 and D_mean seeds +0.1. The vehicle executed all four commands. QBot averages two (a, ω) vectors. Without a modification the buffer stays shifted in every mode. M0 has no filter, so its single result per robot applies throughout.

## Paired outcomes

Counts are reached / collision / timeout in 100 s. Each robot has its own 120 fixed feasible pairs, 40 per map family. Compare within a robot. The static noiseless runs share accumulated LiDAR observations between optimistic MPPI and HJ with unknown occupied. MPPI uses 256 samples and a 30 × 0.1 s horizon. The filter uses inward placement, γ = 0.2 and zero extra margin. M5 uses active-set initialization, global CFL and modeled FIFO publication delays.

| Robot and fit | Extensions | Warm start | M0 | M4 | M5 |
|---|---|---|---:|---:|---:|
| Burger standard | on | shifted | 103/17/0 | 106/14/0 | 107/6/7 |
| Burger support | on | shifted | 103/17/0 | 111/9/0 | 111/4/5 |
| Burger support | on | last | 103/17/0 | 111/9/0 | 108/5/7 |
| Burger support | on | mean | 103/17/0 | 111/8/1 | 107/7/6 |
| Reversible QBot support | off | shifted | 113/0/7 | 108/0/12 | 108/0/12 |
| Reversible QBot support | off | last | 113/0/7 | 113/0/7 | 113/0/7 |
| Reversible QBot support | off | mean | 113/0/7 | 113/0/7 | 113/0/7 |
| Reversible QBot support | on | mean | 113/0/7 | 113/0/7 | 113/0/7 |

When enabled, M4 and M5 both use primitive_extension. Only M5 has windows and uses window_extension. The [QBot feedback study](../nav_core/benchmarks/results/replication_43/support.json) and [extended mean run](../nav_core/benchmarks/results/replication_43/qbot_common.json) matched every command and state for mean across 240 paired runs. This check covers mean only. QBot feedback recovered five arrivals over shifted in each filtered method. M0 already had zero collisions. [Forward-only QBot](38_qbot_forward_v0.md) requires its own primitive and is excluded.

## What the Burger pairs show

See the [checked outcomes and case transitions](../nav_core/benchmarks/results/replication_43/burger_support_shifted.json). The new shifted and last runs cover 480 episodes. The extension baseline and mean traces come from section 37. The [report code](../nav_core/benchmarks/fit_feedback_report.py) checks the configuration, scenario set, traces and feedback counts before pairing.

- **Fitting only.** The first two rows change only [short_face_support](../nav_core/nav_core/mapping/obstacles.py), which uses nearby contour evidence to orient short faces. Tolerance stays at 1.5 cells (3 cm on Burger, 6 cm on QBot). M4 recovered collisions 088, 092, 096, 097 and 116. M5 recovered collisions 088 and 092 and timeouts 042, 096 and 104, while 055 became a timeout. All collision improvements came from gaps. Two-sided exact paired collision p-values were 0.0625 for M4 and 0.50 for M5. This is preliminary evidence on these layouts.
- **Repair only.** With support and shifted fixed, M5 recovered M4 collisions 020, 023, 038, 098 and 105, introduced no collisions and lost arrivals 055, 062, 066, 068 and 073 to timeout. The four remaining collisions (011, 024, 036, 039) were all on hj. All five timeouts were on occluded. Arrival count stayed at 111.
- **Feedback only.** M5 modified 1,358 / 919 / 951 periods with shifted / last / mean. Strict failures per 1,000 substeps were 23.29 / 18.61 / 17.46. Fewer interventions or failures did not predict fewer collisions. Mean recovered 036 but introduced collisions 004, 019, 102 and 104 relative to shifted.
- **Computation.** With shifted, M5 PDE point updates fell from 24.41 to 21.83 billion (−10.6%) with support. All 3,217 support solves converged. Paths and episode lengths also changed, so the total does not measure per-solve speed. No collision-free guarantee follows from PDE convergence.

## Reproduce

Run from the repository root with both original V₀ files. Use the section 37 output directory containing configs/cone.yaml, burger_extended and burger_common. If using the existing local traces, set rep=outputs/replication_43. Choose new output directories for each run. The common study defaults to mean when the mode is omitted.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
rep=outputs/replication_43_repeat
for mode in shifted last; do
  python -m benchmarks.run --config benchmarks/study.yaml --robot burger --split test --replication \
    --methods M4 M5 --common-study --common-feedback "$mode" --workers 8 --out "outputs/support_${mode}_repeat"
done
python -m benchmarks.fit_feedback_report "$rep" outputs/support_shifted_repeat outputs/support_last_repeat > outputs/fit_feedback_repeat.json
```
