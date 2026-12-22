# 40 · Forward-only QBot benchmark

[Profile and primitive](38_qbot_forward_v0.md) · [Frozen cases](../nav_core/benchmarks/scenarios/seed43/qbot_forward_test.json) · [Paired results](../nav_core/benchmarks/results/forward_43/report.json) · [Report checks](../nav_core/benchmarks/forward_report.py)

**Result.** Shifted MPPI had the lowest observed collision count with either filter. M5 had the same number of collisions as M4 in each comparison, with different cases affected. None of the three settings demonstrated a net collision reduction from local update on this sample. Keep shifted as the main control and report both feedback ablations. The one-case mean deficit cannot establish a general effect of dynamics on feedback.

[Follow-up on collision attribution, solve times and zero-delay repair](41_forward_leaks.md)

## P0 · Sizing the local update

The [navigation adapter](../nav_core/nav_core/safety/scene.py) applies a separate rule only to positive-floor Dubins4D. The reversible car's braking-distance heuristic assumes it can stop. Use normalized units, maximum speed 1, acceleration limit 1.25, floor 0.125 and horizon 1.6. Under maximum braking the car travels for 0.7 time units before reaching the floor, then continues for 0.9 units.

$$
t_b=\min(T,(v_{max}-v_{min})/a_{max}),\qquad
d=v_{max}t_b-\tfrac12 a_{max}t_b^2+v_{min}(T-t_b)=0.50625.
$$

- **Grid size.** Keep the 1.5 factor, round up to a 0.05 cell and obtain 0.8. With extra 0.8 and edge 0.6 the minimum half-width is 1.6 and the usable half-width is 1.0. Cost grouping can enlarge it. One length unit is 1.6 m.
- **PDE initialization.** Within that grid, seed eligible leaking nodes out to the full primitive travel distance of 1.6 around each corner. The active set can propagate further. Keep global CFL, active_set warm start, full padding, 11 speed bins, 30 headings, tolerance 1e−4 and an 8,000 sweep limit on this plant. This is a numerical heuristic for a stationary solve. The finite-horizon braking trajectory does not bound an infinite-horizon BRT.

The [expanded-domain check](../nav_core/benchmarks/results/forward_43/windows_expanded.json) uses the largest corner group by pair count on the first scan of dev poses 000, 001, 010, 011, 020 and 021, two per family. It holds grid phase, faces, pairs and center fixed, compares all usable nodes on the original grid, then adds 0.8 to the half-width. All 18 solves converged. Two expanded solves required 9,747 and 11,296 sweeps. The offline reference allows 32,000 sweeps.

| Comparison over 6,493,740 states | Different signs | First field ≥ 0 and second < 0 |
|---|---:|---:|
| Seed 0.8 vs 1.6 on the same grid | 205 | 86 |
| Seed 0.8 vs expanded grid with seed 1.6 | 201 | 85 |
| Selected seed 1.6 vs expanded grid with seed 1.6 | 48 | 25 |

The last row isolates the remaining domain sensitivity. These are correlated grid nodes from six snapshots. They provide neither a collision probability nor a certificate. The snapshots exclude later geometry changes, queueing and interpolation between nodes. The [exploratory sweep](../nav_core/benchmarks/results/forward_43/windows_screen.json) uses the legacy grouping and a 2,000-sweep cap. Treat unfinished solutions there as diagnostics only.

Of the 30 exploratory comparisons, only six had all four solves converge. On those six, the common inner square (half-width 0.8) had 94, 91 and 20 sign disagreements against the larger domain for the 0.6, 0.8 and 1.6 trials. The 1.6 trial can also expand the grid. Use the six controlled comparisons above to separate radius and padding.

## P1 · Matched scenarios

Each of 120 seed-43 scenarios starts from (x, y, θ, 0.1 m/s) with a position-only goal of radius 0.2 m. There are 40 arena, 40 occluded6 and 40 gaps cases, with 10 each at 0.70, 0.85, 1.00 and 1.20 m. The generator rejected 354 geometric samples and left 25 searches unresolved. All accepted references passed connectivity, bounded kinodynamic search and independent replay with a speed-based clearance allowance. The longest reference took 44.5 s. Of 120 chords, 84 cross an obstacle after footprint inflation, including 36 initially facing at least 90° away from the goal.

Only 99 cases match the old QBot replication in pose, goal, world and seeds. To isolate the floor, [replay reversible M0](../nav_core/benchmarks/forward_control.py) on **all 120 forward cases** at the same positive initial speed. The reversible model can realize a forward trajectory by releasing the brake at the floor. Both the planner and simulated plant use the corresponding speed limit. Reversible M0 reached 113, collided in zero and timed out in seven. With the positive floor, 12 arrivals and three timeouts became collisions, and four timeouts became arrivals. This comparison controls for initial speed and case selection.

## P2 · MPPI and strict HJ-CBF

The seven forward arms include M0 once and M4/M5 with shifted, last and mean. All 840 episodes run independently, with another 120 for the matched reversible control. Each pair shares its scenario and random seeds. M0 has no intervention to feed back. M4 and M5 share the [same MPPI settings](39_burger_feedback.md), short_face_support at 1.5 cells (6 cm), inward placement, primitive extension, unknown occupied for HJ, zero extra margin and γ = 0.2. Only M5 adds corner repair and window extension. The mission limit is 100 s. Both planners use accumulated noiseless LiDAR in static worlds. The modeled FIFO clock uses the existing 4D coefficients. Wall times under parallel load do not establish online latency.

Counts are reached / collision / timeout. Modified periods and strict failures per 1,000 substeps are listed as M4 / M5. There were no initialization, filter or unsupported errors.

| Warm start | M0 | M4 | M5 | Modified periods | Strict failures per 1,000 |
|---|---:|---:|---:|---:|---:|
| shifted | 105/15/0 | 108/12/0 | 108/12/0 | 679 / 999 | 28.45 / 44.88 |
| last | 105/15/0 | 105/15/0 | 105/15/0 | 657 / 891 | 31.49 / 49.97 |
| mean | 105/15/0 | 107/13/0 | 107/13/0 | 638 / 921 | 27.78 / 46.84 |

Comparing M4 → M5 under last, 011 and 082 recovered and 093 and 110 collided. Under mean, 011 recovered and 110 collided. Within M5, changing shifted → mean recovered 003 but cost 070 and 110. No policy was selected separately for a filter.

### What changes when the first window arrives?

Under shifted MPPI, M4 and M5 both reached 108 goals with 12 collisions. They both recovered M0 collisions 020, 047 and 074. This reduction of three in 120 has two-sided exact paired p = 0.25. M5 also recovered 011 and lost 003. [First-difference replay](../nav_core/benchmarks/results/forward_43/snapshots.json) reproduced the logged margins and actions, then solved on the current scan with no prior window and no queue delay, at the same state and nominal input.

| Case | Time (s) | Window age (s) | M4 h (mm) | Delayed M5 h (mm) | Fresh h (mm) | First changed ω, M4 → M5 → fresh (rad/s) |
|---|---:|---:|---:|---:|---:|---|
| 003 | 5.1 | 5.1 | −31.19 | −77.84 | −38.66 | −0.5 → +0.5 → −0.5 |
| 011 | 6.5 | 6.5 | 92.08 | 6.67 | 1.93 | −0.0097 → +0.125 → +0.5 |

003 was already outside both estimated safe sets when the turn flipped. All three variants had negative best slack. Refreshing the window changed the action, without restoring feasibility. In 011 the first disagreement was on the second substep. The fresh solve requested a stronger turn in the same direction as delayed M5. These are selected one-decision checks. They do not establish the outcomes of an entire synchronous run.

### When could repair change the control?

All 1,016 solves converged. Replaying LiDAR integration, slot eviction and FIFO publication identifies 480 windows that appeared in at least one decision scene. An available window may have no effect on the selected action. Among episodes with different commands, the median age of the newest available window at first divergence was 6.95 / 7.25 / 7.20 s (shifted / last / mean), measured from submission.

| Mode | Solves | Windows seen | Episodes with window | Changed actions¹ | Changed outcome¹ | Modeled service p50 / p95 (s) | Modeled queue + service p50 / p95 (s) | Parallel wall p50 / p95 (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| shifted | 329 | 154 | 99 | 26 | 2 | 5.43 / 11.75 | 6.15 / 34.50 | 8.81 / 21.52 |
| last | 345 | 163 | 100 | 32 | 4 | 5.43 / 12.18 | 6.34 / 35.50 | 9.25 / 21.60 |
| mean | 342 | 163 | 100 | 32 | 2 | 5.42 / 12.34 | 6.26 / 33.55 | 7.91 / 18.27 |

¹ Number of cases with any difference between M4 and M5 under the same feedback mode. The 100 ms control period continues during the modeled delay. A late or evicted solve can finish without entering a scene. Prioritize a matched test of window freshness before making a claim about online improvement. PDE convergence and the strict discrete filter do not guarantee collision avoidance.

### Does local update help?

[Paired analysis](../nav_core/benchmarks/results/forward_43/repair_impact.json) · [Reproduction code](../nav_core/benchmarks/repair_impact.py)

Compare M4 and M5 at the same state, with the same MPPI proposal, up to and including the first differing action. After that point the trajectories and scans can diverge. The counts below are episodes out of 120 per row. A reduction in h means a drop of more than 1e−6 mm at the start of a control period. This is a numerical comparison tolerance. A sign change means h₄ ≥ 0 and h₅ < 0.

| Mode | Window in scene | Lower h | Changed sign | Different action | Collision → arrival | Arrival → collision |
|---|---:|---:|---:|---:|---:|---:|
| shifted | 99 | 66 | 5 | 26 | 1 | 1 |
| last | 100 | 68 | 7 | 32 | 2 | 2 |
| mean | 100 | 69 | 7 | 32 | 1 | 1 |

Under shifted, 40 cases had a lower margin with no change in command. Of the 12 M4 collisions, one had no available window, two saw a window without a different action and nine changed action. Only 011 reached the goal under M5. Another case, 003, went from arrival to collision. Among the 107 joint arrivals, median paired changes in minimum clearance and arrival time were both zero. Mean changes were −0.44 mm and +0.24 s. The current delayed implementation shows no net collision or arrival benefit for forward-only QBot. A tie in this sample does not establish equivalence.

**Current-scan check.** On all 26 shifted episodes with a different action, replay the first disagreement and rebuild the repair on that scan without cached windows. Check the original M4 and M5 commands and h, then compare both substeps of the new command with tolerance 1e−9. Twelve fresh decisions matched M4, seven matched delayed M5, and seven differed from both. In the nine M4 collisions with a control change, the corresponding counts were one, four and four. Refreshing can change decisions. These selected single decisions leave the other 94 cases and all downstream motion untested under synchronous repair. A full zero-delay comparison would need closed-loop replanning from the start on all 120 pairs.

## Reproduction

Run in the local environment with the installed forward table. Use a new output folder. The archived M4 batches used seven workers and M5 used nine. Worker count affects wall times. The model clock is deterministic. Raw trajectories stay in the ignored output directory. Run the report before reviewing aggregated metrics.

```bash
cd nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python scripts/forward_v0.py --verify
out=outputs/forward_43_repeat
mkdir -p "$out"
python -m benchmarks.forward_windows > "$out/windows.json"
python -m benchmarks.forward_windows --expanded --workers 6 > "$out/expanded_ref.json"
python -m benchmarks.scenarios --robot qbot_forward --split test --validate
python -m benchmarks.scenarios --robot qbot_forward --split test --directory "$out/regenerated"
cmp benchmarks/scenarios/seed43/qbot_forward_test.json "$out/regenerated/qbot_forward_test.json"
python -m benchmarks.forward_control "$out/reversible" --workers 3
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot_forward --split test --replication \
  --methods M0 --workers 5 --out "$out/m0"
for method in M4 M5; do
  workers=9
  if [ "$method" = M4 ]; then workers=7; fi
  for mode in shifted last mean; do
    python -m benchmarks.run --config benchmarks/study.yaml --robot qbot_forward --split test --replication \
      --methods "$method" --common-study --common-feedback "$mode" --workers "$workers" --out "$out/${method}_$mode"
  done
done
python -m benchmarks.forward_report "$out" --workers 8 > "$out/report.json"
python -m benchmarks.repair_impact "$out" --workers 8 > "$out/repair_impact.json"
python -m benchmarks.forward_snapshot "$out" --ids 3 11 > "$out/snapshots.json"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
