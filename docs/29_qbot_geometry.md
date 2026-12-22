# QBot geometry from LiDAR to primitive placement

[QBot fit comparison](30_qbot_fit.md) covers 216 M5 simulations, noisy rotated gap probes, fixed-state margin diagnostics and two candidate Gazebo commands.

**2026-12-15.** We replayed all 24 M5 timeouts and 21 successful gap crossings from the [original benchmark](27_filter_benchmark.md), then ran a paired comparison on 30 separate development cases. The strongest lead is the fit and inflation of short wall ends. Keep 1.5 cells as the default and use 1 cell for development. The test outcomes, V₀, MPPI and CBF settings are unchanged.

## Where case 080 loses the opening

![Contour, default fit and trial fit from the same observation history](figures/qbot_gap_fit.png)

Gray cells on the left are occupied. Green traces the FREE contour and orange shows the enclosing fit. The other panels shade the inward rectangles. Dashed lines there mark physical limits on the robot center at x = 0. All views use the map at 99.9 s.

1. **Observation and grid.** Replay uses the same simulator with zero range noise. At the inspected snapshots the maximum absolute distance from a valid return to the true surface was below 10⁻¹² m. This checks simulated coordinates and raycasting only. The lower wall is at y = −0.35 m and its contour on the 4 cm grid is at −0.34 m.
2. **Contour and fit.** A flat top and a short return around the far corner collapse to a chord from (−0.06, −0.36) to (0.06, −0.40) m at the default 6 cm Douglas–Peucker tolerance. The slope is −18.4°. The enclosing shift moves the near endpoint to y = −0.307 m.
3. **Inflation and intersections.** `_run_faces` offsets the supporting lines along their normals by 0.285 m, intersects neighboring lines and extends free ends tangentially. The near endpoint reaches y = +0.087 m, beyond the upper boundary at +0.055 m. The intersection also extends the adjoining long face into the opening.
4. **Placement and query.** The rectangle of that lower long face limits h at x = y = θ = v = 0. Removing only tangential minimum-length extension while holding thickness fixed leaves the section blocked. True box directions with the same square joins and V₀ give center h = +14.53 mm. The default fit gives −13.11 mm.

| 080 at x = 0 | Continuous span |
|---|---:|
| Physical gap 700 mm less diameter 570 mm, analytic | 130 mm |
| Distance to occupied cell squares exceeds radius | 108 mm |
| Distance to uninflated fitted segments exceeds radius | 82 mm |
| Default inflated rectangles / V₀ | 0 / 0 mm |
| Trial inflated rectangles / V₀ | 95 / 95 mm |

The last four rows use 1 mm samples restricted to the physical throat band. We measure from first to last point of the longest positive run. Excluding contact can remove 2 mm relative to the analytic span. Cells and finite segments are disk-offset references. The rectangle construction changes joins, extensions and thickness together. The HJ margin is normalized and differs from physical clearance.

## How often it happens

We tested x = −0.30 and 0 m at θ = v = 0 with obstacle primitives alone. Use the last frame for timeouts and the first decision with x ≥ 0 for successes. **Eight of 19 gap timeouts** have zero contiguous positive span at both sections, all with 0.70 m gaps. They are 080, 084, 088, 092, 096, 100, 108 and 116. The rectangles already give zero span. At x = −0.30 m all samples are negative for these eight cases. At x = 0, case 092 peaks at +0.013 mm with no adjacent positive samples. The other seven have only negative samples. All 21 successful controls have openings, but none crossed a 0.70 m gap, so width confounds the groups.

Matching approach progress at the first x ≥ −0.40 m, seven of 16 timeouts that got this far were already blocked, versus 0/21 successes. The tighter fit removes those closures, though the x = 0 span for 086 drops from 287 to 258 mm. An open section does not establish path feasibility. This probe also excludes potential unsafe states outside the band.

**Fixed-state replay.** We reconstructed the last 100 decisions of each timeout. For the 21 cases where plain MPPI reached the goal, we kept the same state and proposal over 2,100 decisions, omitted frontier and repair, and checked h(next) ≥ 0.8 h(now) on the first nominal substep. The default fit rejected 1,653 and the one-cell fit rejected 108. There were 1,545 rejection-to-pass changes and zero in reverse. A diagnostic using true boxes with square joins rejected 47. These actions never drove the next scan and cannot estimate new test success rates.

## Closed-loop development comparison

Each row repeats the same 30 starts and seeds. All runs retain unknown = occupied, inward placement and a 100 s limit. M5 uses the existing FIFO, global CFL and modeled delay. Changing the tolerance affects both simplification and the deviation limit for merging shallow turns.

| Method and tolerance | Reached / collision / timeout | Strict CBF failures by substep | Minimum physical clearance |
|---|---:|---:|---:|
| M4, 6 cm | 24 / 0 / 6 | 24 / 17,812 | 87.4 mm |
| M4, 4 cm | 28 / 0 / 2 | 12 / 11,672 | 48.6 mm |
| M5, 6 cm | 24 / 0 / 6 | 98 / 17,974 | 98.2 mm |
| M5, 4 cm | 28 / 0 / 2 | 36 / 11,784 | 58.2 mm |

Both arms recovered 010, 024, 025 and 027 with no reverse outcome changes. M5 never modified the proposals on 020 and 028. Separate M0 runs timed out on both. M5 window count rose from 199 to 203 and point updates from 6.643 to 8.076 billion (+21.6%). Unconverged windows fell from six to one. The minimum clearances are across different trajectories, including newly completed narrow crossings. Four discordant pairs give two-sided exact McNemar p = 0.125. Generalization remains open.

### Two different changes in h

For the 4 cm arm, query the same current state on the previous and current grids without repair, both with frontier, then compare logged M5. Ticks are 0.1 s apart.

- **024, tick 94.** The active face switches from upper to lower wall. The two grids give +12.96 and −6.64 mm. M5 also gives −6.64 mm with 83.4 mm of physical clearance. Map reconstruction suffices to explain this change. The episode has 17 infeasible substeps.
- **017, tick 89.** Both grids give +27.04 mm while M5 gives −6.58 mm. Inspect published window coverage at the query. The contrast alone cannot date publication to this tick.

Next, check support points and temporal stability at short wall ends. Log face changes separately from window coverage. Check clearance, infeasibility and work on noisy and fresh scenarios before selecting a default. Continuous-time safety and Gazebo behavior remain unverified.

## Reproduction

Start at the repository root with the navigation environment and downloaded V₀. The first Python command requires the original full QBot trajectories. Choose a fresh output path for development. The two original groups ran concurrently, so timings depend on load.
```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m benchmarks.qbot_geometry outputs/all_filters_20261215
out=outputs/geometry_repeat
run_qbot_dev() {
  python -m benchmarks.run --robot qbot --split dev --nominal mppi \
    --config benchmarks/study.yaml --workers 5 "$@"
}
run_qbot_dev --out "$out/base" --methods M4 M5
run_qbot_dev --out "$out/tight" --methods M4 M5 --face-tol-cells 1
run_qbot_dev --out "$out/mppi" --methods M0 --indices 20 28
python -m benchmarks.qbot_geometry --dev "$out/base"
python -m benchmarks.qbot_geometry --dev "$out/tight"
```

The original batch directory gains geometry_sections.csv for cross-sections and geometry_tail.csv for individual decisions. Each development directory gets geometry_failures.csv for M5 decisions with strict failures. See nav_core/benchmarks/qbot_geometry.py and nav_core/nav_core/mapping/obstacles.py.
