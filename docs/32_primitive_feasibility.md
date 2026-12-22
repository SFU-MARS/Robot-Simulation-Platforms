# 32 Primitive table boundary and loss of CBF feasibility

[Matched repair regressions and swept checks](33_repair_regressions.md) explains padding, spatial switches, early warnings and interventions across 480 Burger traces.

We found two independent spatial switches in Burger M5. A third effect occurs when a new scene becomes available between scans. The experiments below separate those effects from physical clearance and from the existence of a sampled CBF action. The published [study configuration](../nav_core/benchmarks/study.yaml) stays unchanged.

## Two spatial boundaries in one frozen scene

![Burger 002 at 4.8 seconds. The left panel isolates the V0 boundary and the right panel the usable repair window.](figures/primitive_seam.png)

The [window extension](31_window_boundary.md) removes the original 91.62 mm jump at the usable window edge. Moving along the same line with fixed heading reveals a second switch at the limit of the primitive table. At offsets −121.08 and −120.96 mm, the window-only margins are 155.284 and 176.225 mm. Enabling both extensions gives 176.228 and 176.225 mm. This measures adjacent samples on one section. It gives no uniform error bound.

[Scene.primitive_margin](../nav_core/nav_core/safety/scene.py) uses each face's local coordinates after the long-face transform. Inside the reliable rectangle the query is unchanged. Outside, project xy to its closest point P, leaving speed and heading unchanged. For a linear table, use model length units and compute

```text
L = max(1, sqrt(alpha))
m(P) = (V0(P) − shift) / L
b = (analytic_lower_bound(z) − shift) / L
m(z) = b                          if b < 0
       max(b, m(P) − ||xy − P||)  otherwise
```

With identical controls, translated Dubins trajectories keep their displacement. The ideal normalized value is therefore 1-Lipschitz in position. This motivates the second lower bound. A numerical boundary sample can have interpolation and PDE error. The extension can raise the positive primitive margin, so it remains experimental. The CBF query takes the minimum over faces and windows. The stored V₀, PDE initialization, HJ policy, MPPI sampling and raw value query stay unchanged. The added work is interpolation and projection, with no additional PDE solve per query.

## When the sampled CBF runs out of controls

We replayed the last four seconds before the final decision and the planned final period of six selected **window-only, zero-reserve** collisions. The replay checks FIFO submissions, recorded publication times, required solver work and commands to 1e−9. Each row marks the first substep in that interval with h ≥ 0 and a negative best successor even after densifying to 201 angular velocities plus the original candidates and nominal. Failure of the strict rate condition can occur earlier.

| Case | Time (s) | h → best dense h next (mm) | Footprint gap now (mm) | Last passing turn (s) | Best 2 s gap, world / scene (mm) |
|---|---:|---:|---:|---:|---:|
| 002 | 8.05 | 1.121 → −0.055 | 41.69 | 8.05 | 6.48 / −3.27 |
| 012 | 1.10 | 0.003 → −0.233 | 62.76 | 0.65 | −13.36 / 0.37 |
| 021 | 21.40 | 0.642 → −0.135 | 26.74 | 21.20 | 1.40 / 0.61 |
| 022 | 2.45 | 0.656 → −1.054 | 74.63 | 1.70 | −4.30 / −7.30 |
| 108 | 16.65 | 0.019 → −0.483 | 117.72 | 16.55 | −2.22 / −0.52 |
| dev 020 | 43.15 | 0.139 → −0.881 | 125.55 | 43.05 | 1.67 / 0.88 |

[Offline turn search](../nav_core/benchmarks/loss_probe.py) checks 237 paths over 2 s. Choose ω from {−1, 0, +1} rad/s with at most one switch at a 50 ms boundary. Include the start and both endpoints of each arc. For each path take the minimum sampled clearance, then maximize separately on the ground-truth world minus footprint and on the frozen online geometry via `Scene.margin`. The maximizing paths may differ. For this HJ-CBF configuration, `uses_region=False`. The scene metric uses obstacle and frontier rectangles without a polygon ring or backup buffer. It is a geometric diagnostic independent of the HJ lookup. At 0.1 m/s a gap above 2.5 mm covers the distance to the nearest sample. The last passing turn is the latest tested start at or before the displayed event that passes this check in the world. This finite search cannot establish inevitability or safety beyond 2 s. Ground truth never enters the online controller.

- In 002 a physical turn exists in this family while the online geometry rejects every tested path. In 012 the modeled optimum exceeds the physical optimum by 13.73 mm and falls below sampling slack. Check obstacle coverage and contour placement in both directions before inflating all faces.
- In 012 and 022 the largest same-state scene drops before the event were 30.26 mm at 0.60 s and 15.49 mm at 1.20 s. In the other four replay intervals the queried margin had no such drop. This comparison fixes the state at each scan. It does not imply identical geometry throughout the episode.
- [Immediate publication](../nav_core/benchmarks/publication_probe.py) first reproduces the delayed trajectory's states, nominal and commands, then reruns closed loop with synchronous repair. Only 108 reached the goal, with 24.63 mm minimum sampled clearance. Cases 002, 012, 021 and 022 still collided. Synchronous publication can change subsequent jobs and observations. It is an offline timing experiment.

See [loss events](../nav_core/benchmarks/results/feasibility_20261215/loss.json) and [publication results](../nav_core/benchmarks/results/feasibility_20261215/publication.json).

## Paired runs

Use the same Burger seeds, maps, MPPI, inward faces, unknown occupied, active-set initialization, global CFL, delayed FIFO and 100 s limit. The original and window-only rows reuse previous logs. The remaining rows add 120 dev and 360 test episodes. These are exploratory comparisons on previously inspected cases. No QBot closed-loop, Gazebo or hardware validation was performed here.

For reserve r, the strict condition on the unshifted margin m is `m(next) ≥ 0.8 m(now) + 0.2 r`. A 10 mm reserve tightens every comparison by 2 mm. It does not move the PDE zero level. Strict failures include fallback actions even when the successor remains positive.

| Split / policy | Reached | Collision | Timeout | Strict failures / planned substeps |
|---|---:|---:|---:|---:|
| dev · M5 | 28 | 0 | 2 | 351 / 16,460 |
| dev · Window | 28 | 1 | 1 | 430 / 15,332 |
| dev · Window + V₀ | 29 | 0 | 1 | 274 / 15,144 |
| dev · Window + 10 mm | 23 | 0 | 7 | 3,845 / 26,008 |
| dev · Window + V₀ + 10 mm | 27 | 0 | 3 | 2,561 / 24,524 |
| dev · Window + V₀ + 5 mm | 25 | 0 | 5 | 1,506 / 23,868 |
| test · M5 | 110 | 8 | 2 | 1,633 / 61,460 |
| test · Window | 112 | 7 | 1 | 1,705 / 62,120 |
| test · Window + V₀ | 112 | 6 | 2 | 1,354 / 63,700 |
| test · Window + 10 mm | 99 | 3 | 18 | 13,750 / 100,288 |
| test · Window + V₀ + 10 mm | 102 | 3 | 15 | 11,227 / 94,508 |

**Decision.** Keep both extensions available with zero reserve for investigation. Leave the benchmark and Gazebo defaults alone. The 5 mm arm ran only on dev. Neither fixed reserve gave a convincing completion trade-off. The two 10 mm test arms introduced collisions in previously successful cases 075 and 027 respectively.

- Relative to original M5, both extensions at zero reserve recover 030, 111 and 112. Case 096 changes from collision to timeout. Case 100 changes from timeout to collision and 108 from arrival to collision. Relative to the window-only variant, 021 recovers and dev 020 returns to timeout. Case 002 still collides despite the smooth section.
- In the two new collisions, the best sampled 2 s world / scene gaps at the negative-next event were −18.39 / +1.41 mm in 100 at 57.65 s and −6.09 / +0.46 mm in 108 at 16.75 s. The last tested turns above 2.5 mm world clearance started 0.60 and 0.20 s earlier. Both still collide under [synchronous repair](../nav_core/benchmarks/results/feasibility_20261215/cone_publication.json). The earlier sync recovery of 108 applies only to the window-only variant.
- Next isolate the geometry along those paths before the last passing turn. Compare occupancy cells, footprint expansion, face endpoints and the primitive union against the same physical footprint. Preserve the strict failure log. A positive one-step h and a smooth spatial section alone do not establish recursive feasibility.

The [dev](../nav_core/benchmarks/results/feasibility_20261215/dev.json) and [test](../nav_core/benchmarks/results/feasibility_20261215/test.json) transitions use the original M5 as reference. In file names, `cone` means both extensions with no reserve, `reserve` means window only with 10 mm, `both` means both extensions with 10 mm and `step` means both with 5 mm.

### Where the geometry disagrees

On the zero-reserve double extension, take the turn that maximizes sampled rectangle clearance at each loss event. At its first sampled physical contact, compare the **same position** to the world, to the nearest non-free grid cell center minus footprint, and to the primitive rectangles. The last column tracks the smallest rectangle margin up to contact, since a thin rectangle can have positive distance again after crossing. These are hypothetical turns from the logged state.

| Case | World (mm) | Cell center (mm) | Rectangle (mm) | Minimum rectangle through contact (mm) |
|---|---:|---:|---:|---:|
| 100 | −2.35 | −2.03 | +11.45 | +1.41 |
| 108 | −2.20 | −1.83 | +12.06 | +0.46 |

Both grids indicate overlap. The positive sample minima are below the 2.5 mm discretization allowance. Subdividing each chord into 100 intervals reveals rectangle margins of −0.141 and −0.779 mm. The maximum arc-to-chord deviation is 0.03125 mm for this speed, curvature and step. Nearest chord sampling adds at most 0.025 mm. Thus both hypothetical turns intersect a rectangle between samples. The table alone would overstate a coverage gap.

We also sampled each **logged command** at 101 points on its exact arc, stopping before the arc containing physical contact. In the eight replay tails, two arcs had positive geometric margins at both ends and a negative interior sample. Window-only 012 at 2.30 s reached −1.14 mm. Double-extension 108 at 18.30 s went from +1.36 through −0.16 to +1.82 mm. The HJ margin was already negative at the start of both arcs. In all eight tails the first detected rectangle contact came after the negative-next event. Swept checks should supplement earlier feasibility monitoring. These observations do not establish a unique root cause.

The grid metric uses in-map occupied and unknown centers. The [event file](../nav_core/benchmarks/results/feasibility_20261215/loss.json) also records the distance to the associated union of cell squares.

## Reproduce

Start at the repository root in the [simulation environment](19_simulation_runs.md). Supply the [original runs](27_filter_benchmark.md) and [window runs](31_window_boundary.md) with full traces. If using the repeat commands from section 31, substitute its test directory `$prev/test_extension` for the archived `$prev/extension`. Use a fresh output path. The final command is a single synchronous demonstration.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=outputs/all_filters_20261215
prev=outputs/window_entry_20261215
d=outputs/feasibility_repeat
python -m benchmarks.feasibility_comparison "$d/configs" --prepare
for split in dev test; do
  for variant in cone reserve both step; do
    if [ "$split" = test ] && [ "$variant" = step ]; then continue; fi
    python -m benchmarks.run --config "$d/configs/$variant.yaml" --robot burger --methods M5 \
      --split "$split" --workers 4 --out "$d/${split}_$variant"
  done
done
python -m benchmarks.feasibility_comparison "$d" --split dev \
  --original "$prev/dev_original" --window "$prev/dev_extension" > "$d/dev.json"
python -m benchmarks.feasibility_comparison "$d" --split test \
  --original "$base/burger" --window "$prev/extension" > "$d/test.json"
python -m benchmarks.primitive_section "$base" "$d/seams.png"
python -m benchmarks.loss_summary "$prev/extension" "$prev/dev_extension" --cone "$d/test_cone" > "$d/loss.json"
python -m benchmarks.loss_probe "$prev/extension" burger_test_021 --out "$d/021.json"
python -m benchmarks.publication_probe "$prev/extension" burger_test_{012,022,002,021,108} > "$d/publication.json"
python -m benchmarks.publication_probe "$d/test_cone" burger_test_{100,108} > "$d/cone_publication.json"
for i in 100 108; do
  python -m benchmarks.loss_probe "$d/test_cone" "burger_test_$i" --out "$d/cone_test_$i.json"
done
python scripts/run_sim.py --robot burger --filter hj_cbf --window-policy extension \
  --primitive-extension --cbf-margin 0 --out "$d/single.png"
```
