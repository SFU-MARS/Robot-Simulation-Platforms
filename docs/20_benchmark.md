# 20 Navigation benchmark v1

The [full MPPI comparison](27_filter_benchmark.md) covers M0–M7 and B_hj on the same 240 cases, totaling 2,160 runs. It explains global CFL, FIFO scheduling and 12,773 local solves, with outcomes by map.

See [repair timing and P2 results](23_repair_and_cbf.md). Paired runs on 30 development cases per robot support keeping strict HJ-CBF. Use `--relax-rate` for experiments only.

Navigation uses `active_set` when repair is enabled. Frozen benchmark v1 keeps `value`. Use `--corner-warm active_set` or `--corner-warm cold` for development comparisons. See [P0.1 results and commands](22_warm_start.md).

[Collision replay and archived experiments](21_collision_and_guidance.md) cover Burger 028 and the QBot soft cost. The [warm-start audit](22_warm_start.md) documents M5 history dependence and next steps.

## Research question and control loop

Can a single full-state BRT be placed on newly detected faces of different lengths and poses, then corrected locally where the union leaks? Evaluate transfer across vehicles, geometry and sensing. In each period the simulator ray-casts the hidden world, integrates the scan into an initially unknown grid and asks MPPI for a nominal action. MPPI scores trajectories on the grid, treating unknown space optimistically. The external filter extracts faces and frontier from that same grid, places primitives, uses available local updates and checks the action. Delayed repairs need not be ready immediately. Ground truth is reserved for scenario validation, synthetic sensing and scoring.

## Steps 1–2 · Experiments A, B and C

Use external filtering (Option A). The research candidate is M5. Existing single-run and ROS defaults remain separate. Each paired comparison shares scenarios and seeds.

| ID | Filter | Repair | Role |
| --- | --- | --- | --- |
| M0 | none | off | MPPI alone |
| M1 | backup | off | geometric witness, use_hj=false |
| M2 / M3 | hj | off / on | classical switching |
| M4 / M5 | hj_cbf | off / on | primary ablation |
| M6 / M7 | hj_backup | off / on | HJ proposal with witness |

A compares all eight under MPPI. B pairs M2/M3, M4/M5 and M6/M7. C repeats selected methods with pursuit on identical cases. For a clean test of HJ proposals include a supplemental backup with use_hj=true, matching M6's witness search. Comparing M6 with M1 changes both proposal and search. The witness can limit passage in narrow corridors. Report failures even if a different mode succeeds. The HJ-only modes carry no backup certificate.

## Steps 3–5 · Offline generation

Per robot sample 30 development and 120 held-out cases, with 10 and 40 respectively in each family (arena, occlusion, gap). Split the 40 gap tests equally among four widths. Store full initial states (Burger x,y,heading, QBot also speed, initially zero), goal xy, independent seeds and a reference control sequence. Require footprint clearance, connected free space and a bounded dynamics rollout reaching the goal disk within the time limit. The reference planner sees the full world and is independent of all tested methods. Record search failures as unresolved. Never screen on controller outcomes or initial witness availability.

## Steps 6–8 · Protocol

Fix inward placement, faces, no cut, unknown occupied, no frontier repair, and modelled delay for online repair. Keep the profile range and MPPI cost scales per robot. Use development cases to assess range and unknown policy independently. Freeze YAML, scenarios, seeds, code and asset hashes before testing. Keep development and test results separate.

## Steps 9–10 · Evidence and deployment

Run a development pilot, tune on development only, then run all methods on held-out pairs. Report paired arrivals and collisions, clearance, timeouts, initialization and filter errors, path length on joint successes, control deviations, interventions, witness rejections, infeasible CBF sub-steps and total decision latency. Separate measured synchronous work from modelled availability. Use the [desktop matrix](14_ros2_desktop_test.md) to verify real scheduling after simulation.

**Conflict diagnostic.** Flag a timeout for review when a sustained interval combines little progress with repeated changes to nominal commands. Log the time series. Check the trajectory, frontier and corner timing, and the same case under MPPI alone. Detours, poor sensing and infeasible CBF steps can mimic conflict. A flag alone cannot establish causality. Evaluate DualGuard separately, including its sampling filter, output check and added compute cost.

## Implementation and reproduction

The [configuration](../nav_core/benchmarks/v1.yaml) and [frozen cases](../nav_core/benchmarks/scenarios/) are separate. Per robot, development IDs 000–009, 010–019 and 020–029 cover arena, occlusion and gaps respectively. Select development subsets with `--offset` and `--limit` or an explicit list such as `--indices 10 20`. Test runs use the complete case list. Use a new output directory per run.

The [generator](../nav_core/benchmarks/scenarios.py) requires more than 0.12 m of extra start clearance, a clear goal disk and at least 0.8 m between endpoints. Gap tasks cross the wall. Dijkstra checks four-neighbour connectivity on a footprint-inflated grid. A width-32 kinodynamic beam search expands five steering rates and, for QBot, three accelerations. Binning position, heading and speed preserves distinct states. Search is capped at 120 actions of 0.6 s for Burger or 0.5 s for QBot. Saved action indices are replayed with exact dynamics and clearance exceeding maximum speed times half the sample interval. `reference_chord_m` sums chords between action endpoints and has no shortest-path guarantee. Bounded search may favour easier tasks. Five candidates were unresolved (two Burger, three QBot).

Generate a separate copy with `python -m benchmarks.scenarios --robot burger --split dev --directory outputs/regenerated`. Existing files are protected. Scenario, MPPI and LiDAR draws have separate fixed seeds. All four manifests regenerated byte-for-byte on the development machine on 2026-12-15.

```bash
# Repository root, with dependencies and V0 installed as in chapter 19
conda activate hj_nav
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=3
python scripts/fetch_v0.py --check
for robot in burger qbot; do
  for split in dev test; do
    python -m benchmarks.scenarios --robot "$robot" --split "$split" --validate
  done
done

# A and B, one dev case per robot
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --limit 1 --out "outputs/pilot_$robot"
done

# Reproduce the occlusion and gap diagnostics
for offset in 10 20; do
  python -m benchmarks.run --robot qbot --offset "$offset" --limit 1 \
    --methods M0 M4 M5 --out "outputs/qbot_dev_$offset"
done
python -m benchmarks.plot_conflict outputs/qbot_dev_10 qbot_dev_010 M4

# C, controller sensitivity and matched backup search
python -m benchmarks.run --robot burger --nominal pursuit --methods M0 M1 B_hj M6 \
  --limit 1 --out outputs/pursuit_check

# Full development pass, then held-out evaluation ONLY after configuration freeze
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --split dev --out "outputs/dev_$robot"
done
```

```bash
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --split test --out "outputs/test_$robot"
done
```

### Outputs and diagnostics

The [runner](../nav_core/benchmarks/run.py) records YAML, profile, scenarios, code and asset hashes, trajectories, nominal actions, every filtered sub-step, timings and flags. Decision time spans scan integration through control clipping, including inline solves and excluding ray-casting and plant execution. Modelled delay governs window availability only. Parallel pilot timings cannot establish hardware feasibility. Pass a development YAML copy via `--config` to vary just `safety.unknown` or `robots.qbot.sensing_range`. Range also changes the observations available to MPPI.

In `episodes.csv`, `cbf_infeasible` counts proposed sub-steps with no satisfying candidate. The denominator `cbf_substeps` includes the complete last decision. Other filters leave it blank. Control deviation is normalized by input bounds across all sub-steps. Any change counts as a modified period. Flag `conflict_review` on timeout if a 5 s window improves on its starting goal distance by less than 0.05 m at best and at least half its periods are modified. These are initial diagnostic thresholds. Trajectory JSON stores overlapping window start indices, which are not independent events. In `paired.csv`, match IDs and apply two-sided exact sign tests to discordant arrival and collision pairs separately. Time and path differences use joint arrivals only.

### Development observations, 2026-12-15

- Both robots reached the goal under M0–M7 on case 000. Burger M4 and M5 had 4/208 and 7/208 infeasible sub-steps.
- The 0.70 m gap in `qbot_dev_020` has a verified reference path. M0, M4 and M5 timed out at 100 s. Neither CBF modified a command.
- In `qbot_dev_010`, M0 reached in 62.61 s. M4 and M5 timed out with 961 and 960 modified periods out of 1000 respectively and zero infeasible sub-steps. Changing only M4's unknown policy to free still timed out. Keeping occupied and changing range from 2 m to 3.5 m led to arrival at 32.16 s with 10/644 infeasible sub-steps. Use these single cases for diagnosis only.

## Development decision · 2026-12-15

Keep [v1.yaml](../nav_core/benchmarks/v1.yaml) for the paired external-filter benchmark. The [input checksums](../nav_core/benchmarks/v1.sha256) cover both profiles, both V0s, YAML and the four manifests. Use the same settings for every method on each robot. Only the repair switch changes within M4/M5. The v1 settings came from development. The subsequent [held-out evaluation](26_heldout_benchmark.md) used study.yaml and a source snapshot.

| Robot | Sensor range | MPPI horizon × dt | MPPI margin | CBF gamma | CBF margin |
| --- | ---: | ---: | ---: | ---: | ---: |
| Burger | 0.8 m | 30 × 0.1 s | 0.03 m | 0.2 | 0 m |
| QBot | 2.0 m | 30 × 0.1 s | 0.08 m | 0.2 | 0 m |

### What stopped QBot?

**020, 0.70 m gap.** At 10 s the accumulated grid contains 255 occupied cells. Three cells remain traversable across the wall column after radius inflation. The goal costs at the robot and at the gap centre are finite (1.955 and 1.395 m). The centre's EDT distance is 0.36 m, versus a 0.285 m radius. The true centred clearance is 0.065 m per side.

[Replay](../nav_core/benchmarks/diagnose.py) compares two controlled probes from that state on the same grid over 3 s. One brakes to rest, the other accelerates backwards and turns toward the gap centre. These probes illustrate the objective and need not appear among the sampled sequences. Both have zero hard penalty. The geodesic terms including terminal cost are 9.774 and 7.944. At margin 0.08 m the soft terms are 0.329 and 3.211, so stopping costs 10.103 versus 11.156 for reversing. At 0.04 m the ranking flips to 9.781 versus 8.963. The reverse probe ends at x = −0.022 m, near the middle of the wall. The short horizon sees the proximity cost before much of the benefit of passing.

Changing only the MPPI margin to 0.04 or 0.02 m gives M0 arrivals in 18.19 or 15.63 s. Changing only the horizon to 20 or 45 steps or range to 3.5 m still times out. With 0.04 m, M4 and M5 time out after changing 929 and 915 periods. The failure mode shifted. At 0.04 m M4 rejects the nominal first sub-step on an obstacle face in 925 periods.

**010, occlusion.** At 10 s the first sub-step has h = 0.297 mm. MPPI proposes (a, ω) = (0.3118, −0.2160) in m/s² and rad/s. At gamma 0.2 the threshold is 0.238 mm. Nominal h_next = −0.115 mm, whereas a = 0 with the same ω gives 0.252 mm. The limiting primitive is observed obstacle face 8 (zero-based). These are HJ margins converted to physical units, distinct from geometric clearance.

The audit re-integrates scans at recorded states, checks both commands of every M4 period and counts first-sub-step violations by the minimizing face at the nominal successor. Of 1,000 periods, 958 have such a violation, all on obstacle faces. A second sub-step can also cause modification. No candidate-set failure occurred. Increasing range changes what both controllers see and their subsequent trajectories. The free-unknown control alone did not resolve this case.

### Paired evidence

The [screen](../nav_core/benchmarks/tune.py) uses IDs 000, 001, 010, 011, 020 and 021 for each robot. Vary one parameter per stage. Both robots had a collision at horizon 45 under M0. At 20 steps neither improved arrival counts over 30. Burger M0 reached all six at margins 0.02, 0.03 and 0.05 m. Increasing Burger range to 1.2 m introduced an M4 collision in 020. QBot M0 reached all six at margins 0.02 and 0.04 m. At 0.04 m M4 reached only two at either range. Adding CBF margin 0.01 or 0.02 m introduced a Burger collision and reduced QBot arrivals at 3.5 m with the original MPPI margin from five to three or two.

Full development comparisons below use the original MPPI margins. Counts are per 30 cases. The last column counts infeasible sub-steps over proposed sub-steps. Parallel timings are unsuitable for latency claims.

| Robot | Method | Range (m) | gamma | Reached | Collision | Timeout | Infeasible |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Burger | M0 | 0.8 | — | 27 | 3 | 0 | — |
| Burger | M4 | 0.8 | 0.1 | 26 | 4 | 0 | 436/11136 |
| Burger | M4 | 0.8 | 0.2 | 29 | 1 | 0 | 255/12640 |
| Burger | M4 | 0.8 | 0.4 | 28 | 2 | 0 | 223/11620 |
| QBot | M0 | 2.0 | — | 28 | 0 | 2 | — |
| QBot | M0 | 3.5 | — | 28 | 0 | 2 | — |
| QBot | M4 | 2.0 | 0.2 | 24 | 0 | 6 | 24/17812 |
| QBot | M4 | 3.5 | 0.1 | 23 | 0 | 7 | 115/19640 |
| QBot | M4 | 3.5 | 0.2 | 25 | 0 | 5 | 36/16324 |
| QBot | M4 | 3.5 | 0.4 | 26 | 0 | 4 | 88/14264 |

Burger keeps the lowest observed M4 collision count. In 028 both M4 and M5 collided (4.025 and 60.05 s). M5 reached 010 and 020. Investigate 028 before deployment. QBot keeps the profile range and gamma for the primary comparison. At 3.5 m and gamma 0.2 the only M4 gain was 010, which still timed out with repair. At gamma 0.4 the M4 gains in 010 and 027 came with 38 and 30 infeasible sub-steps respectively. M5 also reached both at 3.5 m and gamma 0.4 (21.91 and 7.97 s). However, 39/440 and 30/160 sub-steps had no feasible candidate. At those steps the implementation maximizes h_next and cannot enforce the requested inequality. Keep this setting for sensitivity analysis. The primary choice prioritizes fewer such fallbacks over the two additional arrivals.

At baseline QBot M4, 020 and 028 reproduce M0 stalls without interventions. M0 reaches the other four timeout cases, 010, 024, 025 and 027. Their first-sub-step violation counts are 958, 913, 906 and 983, all obstacle-limited. M5 timed out in targeted checks on 010, 020, 024, 025 and 027 at both ranges with gamma 0.2. This failure-enriched subset cannot estimate overall repair performance. Keep Option A as the primary experiment.

### Reproduce the development decision

```bash
# From nav_core with hj_nav activated. Choose fresh output directories.
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256

# Six paired cases per robot. Each sweep writes screen.csv and one YAML per variant.
python -m benchmarks.tune planner --out outputs/plan_dev
soft=outputs/plan_dev/qbot_mppi_margin_0.04.yaml
wide=outputs/plan_dev/qbot_sensing_range_3.5.yaml
python -m benchmarks.tune range --config "$soft" --out outputs/range_dev
python -m benchmarks.tune filter --robots burger --out outputs/bcbf_dev
python -m benchmarks.tune filter --robots qbot --config "$soft" --out outputs/qcbf_dev
python -m benchmarks.tune filter --robots qbot --config "$wide" --out outputs/qrfilter_dev

# All 30 dev cases. QBot gamma sweeps use 3.5 m with the original 0.08 m MPPI margin.
for robot in burger qbot; do
  for m in M0 M4; do
    python -m benchmarks.run --robot "$robot" --methods "$m" --out "outputs/base30_${robot}_$m"
  done
done
for m in M0 M4; do
  python -m benchmarks.run --robot qbot --methods "$m" --config "$wide" --out "outputs/range30_qbot_$m"
done
for g in 0.1 0.4; do
  python -m benchmarks.run --robot burger --methods M4 --config "outputs/bcbf_dev/burger_gamma_$g.yaml" --out "outputs/burger_g_$g"
  python -m benchmarks.run --robot qbot --methods M4 --config "outputs/qrfilter_dev/qbot_gamma_$g.yaml" --out "outputs/qbot_g_$g"
done

# Cost probes and constraint replay. Decision index 100 is at 10 s.
python -m benchmarks.diagnose outputs/base30_qbot_M0 20 M0 --period 100
for i in 10 24 25 27; do
  python -m benchmarks.diagnose outputs/base30_qbot_M4 "$i" M4 --audit
done
python -m benchmarks.diagnose outputs/range_dev/qbot_base 20 M4 --audit

# Targeted delayed-repair checks on the same IDs.
python -m benchmarks.run --robot burger --indices 28 20 10 --methods M5 --out outputs/burgerM5
python -m benchmarks.run --robot qbot --indices 10 20 24 25 27 --methods M5 --out outputs/baseM5_check
python -m benchmarks.run --robot qbot --indices 10 20 24 25 27 --methods M5 --config "$wide" --out outputs/rangeM5_check
python -m benchmarks.run --robot qbot --indices 20 10 --methods M5 --config "$soft" --out outputs/softM5
python -m benchmarks.run --robot qbot --indices 10 27 --methods M5 --config outputs/qrfilter_dev/qbot_gamma_0.4.yaml --out outputs/looseM5_check
```
