# QBot face fitting and map changes

2026-12-15 · Follow-up to the [geometry audit](29_qbot_geometry.md). The development candidates were 1.5 cells with contiguous support on short edges and a uniform 1 cell. The [subsequent paired trial](34_qbot_controller.md) found a collision regression with the uniform fit. Defer the Gazebo comparison. Defaults and frozen test runs remain unchanged.

## P0　Short wall ends

QBot cells are 4 cm and its radius is 28.5 cm. A short return behind a wall can rotate the Douglas–Peucker chord. Intersecting offset lines magnifies the error. The optional `short_face_support` path operates in `_run_faces` in `mapping/obstacles.py`.

1. Keep segmentation and nearest-segment assignment. Inspect chords between two cells and one robot diameter long. A shared contour endpoint can support both adjacent directions.
2. Find the longest contiguous straight run within 20° of the chord in the ordered contour. Require at least two cells and half the chord length. Otherwise retain the original fit. The direction comes from observations without a world-axis prior.
3. Preserve the free-facing normal orientation. Project both endpoints and assigned points onto the new axes. Use their tangential extent and outermost normal support plus the full radius. Reject a turn reversal or a nearly parallel join (absolute sine below 0.5). Use the original intersections, free-end extension and inward placement.
4. This adds no segments and does not freeze old walls. Changes in motion can still affect scans, final face counts and PDE work. Oblique rasterized walls may lack contiguous support. Enclosing the assigned samples with a supporting line does not certify coverage of the full disk offset by finite rectangles.

## P1　Identify map-induced sign changes

At the same current state xₖ, evaluate the previous and current scenes. Raw includes obstacles and frontier. Full also includes published repair windows. All four values are in mm after subtracting the CBF margin.

| | Previous map at xₖ | Current map at xₖ |
|---|---|---|
| Primitives | prior_raw_mm | raw_mm |
| With local update | prior_full_mm | h_mm |

`raw_loss` counts prior_raw_mm ≥ 0 and raw_mm < 0. The same test on full values gives `full_loss`. A negative full value with nonnegative raw indicates a contributing window, without establishing its publication tick. Strict CBF infeasibility is a separate metric. The first decision of each episode has no previous scene.

![Paired QBot runs](figures/qbot_fit_trade.png)

## P2　Closed-loop comparison

QBot M5 uses MPPI followed by HJ-CBF, `unknown=occupied`, inward placement, FIFO, global CFL, active-set ordering, cost grouping and a 100 s limit. The 30 development pairs × three fits × two Gaussian range-noise levels give 180 runs. Seed 314159 gives 12 additional pairs, four per family, checked by the original reference procedure. These give 36 runs at 1 cm noise. IDs restart at 000 in each batch. Each batch pairs initial states, goals, LiDAR and MPPI seeds. No collisions were observed in 216 runs. All non-arrivals were timeouts.

| Batch / σ | Fit | Reached | Strict failures / 1,000 substeps | Raw / full sign losses | Min clearance mm | Total PDE updates 10⁹ | Publication p95 s |
|---|---|---:|---:|---:|---:|---:|---:|
| Dev / 0 | 6 cm | 24/30 | 5.45 | 3 / 6 | 98.2 | 6.64 | 10.00 |
| | 4 cm | 28/30 | 3.05 | 4 / 4 | 58.2 | 8.08 | 9.03 |
| | 6 cm + support | 27/30 | 0.37 | 0 / 1 | 57.3 | 7.31 | 5.18 |
| Dev / 1 cm | 6 cm | 22/30 | 5.31 | 13 / 15 | 61.4 | 8.96 | 4.74 |
| | 4 cm | 24/30 | 8.57 | 11 / 12 | 46.9 | 8.92 | 4.97 |
| | 6 cm + support | 24/30 | 4.98 | 9 / 12 | 97.6 | 8.87 | 4.58 |
| Fresh / 1 cm | 6 cm | 10/12 | 4.20 | 2 / 4 | 103.1 | 3.73 | 5.23 |
| | 4 cm | 10/12 | 0.44 | 1 / 1 | 128.6 | 3.59 | 9.28 |
| | 6 cm + support | 10/12 | 2.04 | 1 / 1 | 111.0 | 3.51 | 6.43 |

- **024.** Without noise the 4 cm fit reached the goal in 12.36 s with 17 infeasible substeps. Support took 11.56 s with zero. At 1 cm noise all three timed out, with 67 failures for 4 cm and 10 for support. Noisy narrow crossings remain open.
- **Work.** Trajectories and time spent waiting affect totals. Without noise, support used 9.5% fewer point updates overall and 21.8% fewer per decision than 4 cm. At 1 cm noise the development totals differ by only 0.6%. Both noise levels show higher work per decision for support than the original 6 cm. Publication latency includes modeled FIFO wait and service. It does not measure controller or ROS latency.
- **Scope.** All fits timed out only on 008 and 009 in the fresh batch. The 4 cm fit had the fewest strict failures there. These samples cannot establish a universal optimum. Minimum clearances come from different paths, including robots that stopped well before the entrance. All traces passed checks for plant transitions, first terminal event, clearances and FIFO accounting. All 60 original clean baseline and tight-fit state and command traces reproduced exactly.

## Independent geometry probes

Two widths (0.70, 0.85 m) × five rotations (0, 7.5, 15, 30, 45°) × eight grid shifts and noise seeds (310–317) × three σ values (0, 1, 2 cm) give 240 accumulated maps. Use 20 centerline observation poses from −1.12 to −0.36 m. At wall-local x = 0 with heading along the passage and speed zero, test 25 physically free points and one 10 mm intrusion per side. Use raw primitives including frontier without repair. These static probes do not estimate closed-loop collision rates.

| Fit | Intrusion with h > 0 / 480 | Physically free with h ≤ 0 / 6,000 | False blocks also requiring no occupied cell contact / 6,000 |
|---|---:|---:|---:|
| 6 cm | 12 | 4,229 | 4,301 |
| 4 cm | 4 | 3,700 | 3,784 |
| 6 cm + support | 7 | 3,697 | 3,860 |

All fits missed some intrusions. Adding an offline distance check against occupied cell squares caught all sampled intrusions at the expense of additional false blocks. This check does not affect commands. These tests provide no safety guarantee. Revisit coverage of rotated wall ends and noisy scans from 024 first.

## Reproduction and Gazebo comparison

Start in the navigation environment at the repository root. Use a new output directory. The original results are under nav_core/outputs/fit_trade, with fit_summary.csv and fit_cases.csv for aggregate and individual results. The fresh subdirectory holds the second batch. Worker counts affect actual timings. Plotting requires Matplotlib.
```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out=outputs/fit_repeat
mkdir -p "$out"
run_fit() {
  dest=$1
  shift
  python -m benchmarks.run --robot qbot --split dev --methods M5 \
    --geometry-audit --workers 4 --out "$dest" "$@"
}
run_three() {
  dir=$1
  level=$2
  shift 2
  run_fit "$dir/base$level" "$@"
  run_fit "$dir/tight$level" --face-tol-cells 1 "$@"
  run_fit "$dir/support$level" --short-face-support "$@"
}
run_three "$out" 0 --config benchmarks/study.yaml
run_three "$out" 1 --config benchmarks/study.yaml --noise-std 0.01
python -m benchmarks.fit_trade "$out" --plot "$out/fit.png"
python -m benchmarks.fit_probe "$out/probes.csv"
python -m benchmarks.fit_trade "$out/fresh" --fresh
run_three "$out/fresh" 1 --config "$out/fresh/study.yaml" \
  --dev-manifest "$out/fresh/qbot_dev.json"
python -m benchmarks.fit_trade "$out/fresh" --validation
```

Prepare ROS 2 and Gazebo Classic using the [desktop guide](14_ros2_desktop_test.md). In a sourced workspace, start the candidate with the following command.
```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf unknown:=occupied primitives:=faces \
  corners:=true corner_grouping:=cost corner_queue:=fifo corner_mode:=thread \
  cbf_monitor:=true face_tol_cells:=1.5 short_face_support:=true \
  log_path:=$HOME/qbot_support.csv
```

For the comparator set `face_tol_cells:=1.0 short_face_support:=false` and use a different log path. The default `face_tol_cells:=0.0` delegates to mapping. The launch starts qbot_arena. Each CSV row reports the number of strict failures that period in cbf_infeasible. The diagnostic runs after the first command publication and is excluded from decide_s. Also inspect actual periods, scan_age and first use of each window. Stub tests do not establish desktop behavior.
