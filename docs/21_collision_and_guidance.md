# 21 Burger collision replay and archived soft-cost comparison

These [benchmark v1](20_benchmark.md) experiments use only development cases. Keep Option A as the main comparison. The two investigations below concern different robots and failure mechanisms.

## Burger 028 · what the robot could still do

In the 0.35 m gap world, M4 hits the left room wall near the lower-left corner at 4.025 s. With delayed repair, M5 avoids that encounter and hits the left side of the upper divider at 60.050 s. Neither collision happens while crossing the opening.

The [audit](../nav_core/benchmarks/collision.py) reconstructs the accumulated map from simulated scans at the logged poses. It runs the original filter in order, checks every command and infeasible count against the trace, and logs true clearance, nearest occupied-cell centre clearance, primitive rectangle margin, primitive HJ margin, corrected h, window coverage and CBF residuals. Ground truth enters the offline analysis and simulated sensor only. A negative residual means a control misses the discrete CBF condition. The dense check evaluates the first sub-step at 201 rates plus the proposed and applied rates. This is a finite search.

**Independent dynamics check.** At fixed speed 0.1 m/s and maximum turn rate 1 rad/s, the turning radius R is 0.1 m. For a heading toward a vertical wall, the minimum normal travel before becoming tangent is R × (1 − |sin θ|). Integrate the normal speed while turning at maximum rate toward the nearer tangent. Any slower turn advances at least this far by that time. Apply this bound only when the wall spans the possible y positions over that interval, accounting for the room boundary. Subtract the 0.124 m footprint radius from the wall distance. The times below are the first sampled violations of this sufficient collision condition, with 25 ms sampling. A positive distance surplus would not prove viability.

| Method | First violation | Available | Required | HJ h then | Collision |
| --- | ---: | ---: | ---: | ---: | ---: |
| M4 | 3.100 s | 90.378 mm | 92.452 mm | +4.013 mm | 4.025 s |
| M5 | 59.075 s | 92.369 mm | 96.675 mm | −0.090 mm | 60.050 s |

**M4.** At 3.0 s both adjoining wall faces are present. The primitive minimum is +3.752 mm. A fresh local solve on that same observation gives −1.776 mm. At 3.1 s the car can no longer turn away even though the primitive margin remains positive. At the first collision sample, true clearance is −1.819 mm, the placed rectangles give +0.923 mm and the HJ margin is +0.178 mm. This is consistent with corner leakage and finite primitive geometry. A positive primitive value cannot certify this maneuver.

**M5.** At 59.0 s a covering window is active, with no stale window reported. It lowers the primitive margin from +12.818 to +0.650 mm. A fresh solve at the same resolution also gives +0.650 mm. Even the best dense first-sub-step residual is −0.339 mm. Over the six decisions starting from 58.8 through 59.8 s, 20 of 24 sub-steps have no feasible candidate. The filter then maximizes the next margin. The car cannot stop and this fallback cannot guarantee recovery. The wall bound is violated just 75 ms after the 59.0 s decision.

### Controlled checks

| Change from v1 | Outcome on 028 |
| --- | --- |
| 81 turn rates, M4 | Collision at 4.050 s with zero infeasible sub-steps |
| 81 turn rates, M5 | Collision at 81.100 s |
| Synchronous repair, M5 | Collision at 45.225 s |
| 60 headings, M5 | Timeout at 100 s, minimum clearance 3.56 mm |
| 60 headings and 0.05 model-unit spacing, M5 | Collision at 4.025 s |

For the frozen 59.0 s scene, fresh solves at (spacing, headings) = (0.1, 30), (0.1, 60) and (0.05, 60) give +0.650, +0.020 and −0.154 mm. Resolution affects the sign near zero. In the last closed-loop variant, no window covered the robot at 3.0 or 3.2 s. The window was available by 3.4 s, after the 3.1 s turning bound. The delay is modelled. Changing resolution changes both values and availability, so this run cannot isolate numerical accuracy. Denser controls or instant repair alone did not prevent collisions. Keep this case as a regression before deployment. A useful follow-up is to test earlier intervention with an explicit uncertainty allowance and a verified continuation, recording any loss of passage through narrow gaps.

## QBot · archived Option C

The `--option-c` flag below exists for reproducibility only. It changes weights. The planned [DualGuard comparison](22_warm_start.md) filters controls within each rollout.

[Option C settings](../nav_core/benchmarks/option_c.yaml) are an exploratory choice. Both arms use 256 samples, a 30-step horizon, a 0.1 s rollout interval, matched random seeds and the same external HJ-CBF settings. The warm starts can diverge. Option A uses the ordinary occupancy cost. [Option C](../nav_core/benchmarks/guided.py) adds a soft cost before MPPI weights are normalized.

```text
h_k = length × Scene.hj_margin(x_k in model units) − cbf_margin_m
J_C = J_A + 0.5 × sum(max(0, 1 − h_k / 0.015 m)^2 for k in {3, 6, 9})
```

The three lookaheads are 0.3, 0.6 and 0.9 s after the current decision. The penalty acts on predicted states in one current scene with no future scan or repair prediction. MPPI still returns its weighted first control. The [external filter](../nav_core/nav_core/safety/cbf_filter.py) checks that proposal with the same scene and unchanged candidate grid, thresholds and fallback. M4 uses the primitive union and M5 includes available repairs. Preparing the scene once prevents a second repair-clock advance. Scene preparation is counted in planning for C and filtering for A. Compare total time, and use the separate hj_cost_s to isolate rollout scoring.

### Paired results on all 30 QBot development cases

All 120 episodes ended in arrival or timeout. There were zero collisions. Use the per-period intervention and per-sub-step infeasibility denominators separately.

| Filter | MPPI | Arrivals | Timeouts | Conflict flags | Modified periods | Infeasible sub-steps |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| M4 | A | 24 | 6 | 4 | 3798/8906 | 24/17812 |
| M4 | C | 23 | 7 | 2 | 1937/9770 | 11/19540 |
| M5 | A | 21 | 9 | 7 | 6576/11313 | 21/22626 |
| M5 | C | 22 | 8 | 2 | 1849/10655 | 3/21310 |

- M4 lost 021 with C. M5 gained 017, reaching in 34.41 s. Each comparison has only one discordant arrival pair (two-sided exact sign test p = 1). These data show no consistent improvement in arrival.
- On M4, 024 and 025 timed out without any intervention under C. The same happened on M5 for 001, 021, 024 and 025. The planner can stall on its own with the extra cost. A drop in conflict flags can therefore hide a persistent navigation failure.
- Under A, adding repair changed arrivals to timeouts on 001, 017 and 021. Under C, only 001 made this transition. No case switched from timeout to arrival by adding repair in either arm. These outcomes concern this development set and controller.
- Additional HJ scoring took 3.04/5.88 ms for M4 and 4.25/7.68 ms for M5 (pooled median/p95 per decision in parallel runs). These timings exclude scene preparation and do not establish real-time performance. The baseline M4 outcomes, paths, times, clearances, modification counts and infeasible counts matched the previous run.

### Reproduction

The [comparison tool](../nav_core/benchmarks/compare_guidance.py) also accepts lists of disjoint run directories on each side. It checks method settings, scenario contents, source and asset fingerprints, and rejects duplicate or unmatched cases. Use an explicit dev subset on both sides for a quick check, e.g. `--indices 10 17 21 24 25 27`. Option C is restricted to development MPPI with M4/M5.

```bash
# From the repository root with the V0 assets installed. Use fresh output directories.
conda activate hj_nav
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256

python -m benchmarks.run --robot burger --indices 28 --methods M4 M5 --out outputs/b028_replay
for m in M4 M5; do
  python -m benchmarks.collision outputs/b028_replay "$m" --probe
done

# Controlled variants in separate YAML files. Keep the v1 configuration intact.
python - <<'PY'
from pathlib import Path
import yaml
for name, patch in {
    'dense': {'cbf': {'n_w': 81}},
    'sync': {'repair': {'corner_mode': 'sync', 'corner_delay': 'measured'}},
    'theta60': {'repair': {'corner_theta': 60}},
    'fine': {'repair': {'corner_theta': 60, 'corner_dx': 0.05}},
}.items():
    cfg = yaml.safe_load(Path('benchmarks/v1.yaml').read_text())
    for key, values in patch.items():
        cfg[key].update(values)
    with Path(f'outputs/replay_{name}.yaml').open('x') as f:
        yaml.safe_dump(cfg, f)
PY
python -m benchmarks.run --robot burger --indices 28 --methods M4 M5 \
  --config outputs/replay_dense.yaml --out outputs/replay_dense
for variant in sync theta60 fine; do
  python -m benchmarks.run --robot burger --indices 28 --methods M5 \
    --config "outputs/replay_$variant.yaml" --out "outputs/replay_$variant"
done
python -m benchmarks.collision outputs/replay_fine M5

# The same 30 dev cases, two external filters, two nominal cost functions.
python -m benchmarks.run --robot qbot --methods M4 M5 --out outputs/qbot_A
python -m benchmarks.run --robot qbot --methods M4 M5 --option-c --out outputs/qbot_C
for m in M4 M5; do
  python -m benchmarks.compare_guidance --method "$m" \
    --baseline outputs/qbot_A --guided outputs/qbot_C
done
```
