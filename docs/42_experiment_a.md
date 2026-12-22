# 42 · Experiment A | Safety filter effectiveness

[Timing follow-up](43_experiment_a_timing.md) tests immediate publication, compiled queue acceleration and Burger turn commitments.

**Local update closes most of the numerical leak on both robots. The closed-loop benefit depends on the controller and the time when the result becomes available.** With the modeled FIFO worker, M5 recovered 14 Burger runs and zero forward-only QBot runs relative to M4. No M4 arrival became a collision or timeout. These are targeted stress tests. Experiment B remains pending.

[Design](../nav_core/benchmarks/experiment_a.yaml) · [Frozen cases and resolved parameters](../nav_core/benchmarks/scenarios/experiment_a.json) · [A1 counts](../nav_core/benchmarks/results/experiment_a/a1.json) · [A2 paired records and service times](../nav_core/benchmarks/results/experiment_a/a2.json)

## What to show

Use A06 with `local_mppi` to explain the mechanism, then show the complete outcome matrix. A06 is an illustrative near-right-angle slot. Each robot has its own geometry and initial state. Counts include every case, including regressions in numerical conservatism and runs with no change.

![A06 local MPPI trajectories and physical footprints at contact](figures/experiment_a_paths.png)

- **Burger** saw the corner at 0 s. A nearby repair was queried at 1.2 s, the current margin dropped relative to M4 at 1.4 s, and the commands first differed at 2.4 s. M4 entered a verified joint trap at 4.4 s and collided at 5.225 s. M5 reached the goal at 25.675 s. Its first strict CBF failure also occurred at 2.4 s.
- **Forward-only QBot** submitted at 0 s, entered a joint trap at 6.6 s, first intervened at 7.4 s and collided at 8.46 s. The modeled result was due at 8.683 s. M4 and M5 had identical commands and paths.

## A1 · Fixed geometry

[The 32-case four-panel gallery](experiment_a1_gallery.md) adds a detected-geometry diagnostic: both primitive-union and local-update fields use the initial scan, with the same physical-obstacle numerical reference overlaid. The original ideal-geometry A1 data below remain unchanged.

[The value comparison](../nav_core/benchmarks/a_values.py) uses ideal footprint-offset approach faces and identical inward primitive rectangles for three fields. Compare the primitive minimum, a fresh synchronous local solve and a full-grid HJ solve started from the terminal field over the primitive horizon. The last uses the same numerical stencil, without primitive initialization. No LiDAR, waiting or controller is involved. This isolates field error when the repair is available.

![A06 value slices, negative in orange with dashed numerical reference](figures/experiment_a_values.png)

Each case samples 61 × 61 positions around the inflated focus, excluding placed rectangles, and three headings toward the vertex (−15°, 0°, +15° offsets). The figure uses 0°. The physical half-width is 0.14 m for Burger and 0.72 m for QBot. QBot uses the case's initial speed. The direct grid has 30 headings, spacing 0.1 / 0.05 in model units respectively, and 11 speeds for 4D. A miss has estimate ≥ 0 and reference < 0. An extra negative has estimate < 0 and reference ≥ 0. Arrows compare primitive → repair.

**Count label:** sign-disagreement counts on discrete state samples, specifically `miss = count(mask AND V_method >= 0 AND V_reference < 0)`. This is the reference-negative direction, not a collision count or a count of both disagreement directions.

| A01–A12 combined | Valid queries | Reference negative | State-sample sign disagreements (`miss`) | Extra negatives |
|---|---:|---:|---:|---:|
| Burger | 95,970 | 29,180 | 13,954 → 16 | 0 → 519 |
| Forward-only QBot | 118,587 | 14,729 | 3,083 → 27 | 1,028 → 2,962 |

These spatial and angular samples are correlated. The finite-horizon numerical reference and stationary local correction have different stopping rules. Residual errors include discretization and interpolation. The extra negatives quantify a cost of conservative correction. These counts cannot certify physical safety.

**Counting scope:** the table compares discrete state samples on ideal placed rectangles. It is neither a physical-obstacle ground-truth miss rate nor the new detected-geometry gallery count. The [four-case audit](45_a1_reference_audit.md) reproduces these numbers and examines remaining gallery gaps and reference-resolution sensitivity.

## A2 · Paired navigation

Each robot has 16 scenarios × 3 controllers × 3 methods = 144 runs. The table reports **collisions per 12 L-shaped cases**. All remaining runs reached the goal. There were no timeouts across 288 runs. The last columns count episodes with a finite query in a target window and with a change to any command relative to M4.

| Robot | Nominal | M0 | M4 | M5 | Target queried | Command changed |
|---|---|---:|---:|---:|---:|---:|
| Burger | pursuit | 12 | 12 | 7 | 12 | 12 |
| Burger | local_mppi | 12 | 12 | 3 | 12 | 12 |
| Burger | mppi | 1 | 1 | 1 | 6 | 6 |
| Forward-only QBot | pursuit | 12 | 12 | 12 | 0 | 0 |
| Forward-only QBot | local_mppi | 10 | 10 | 10 | 8 | 6 |
| Forward-only QBot | mppi | 1 | 0 | 0 | 9 | 1 |

![Every controller × method outcome, controls below the separator](figures/experiment_a_outcomes.png)

**Timing.** For L cases, 821 Burger solves had modeled median / p95 service of 0.388 / 0.630 s. The 57 QBot solves took 6.977 / 17.628 s. All converged by the configured stopping rule. Target jobs were submitted in all 36 runs per robot. The first target result was due by the end in 36 Burger and 17 QBot runs. A finite query occurred in 30 and 17 respectively. A solve can finish after termination or outside the useful portion of the trajectory. This is a deterministic, single-worker latency model based on point updates and grid size. Measured wall time under batch contention is logged separately. Hardware real-time performance remains open.

**QBot failures.** Of 22 M5 collisions, 12 pursuit and 4 local MPPI runs ended before any window was used. In six other local MPPI runs the action changed. A08 changed at 7.0 s after a joint trap at 6.0 s. A01, A02, A03, A09 and A10 changed before the first trap witness and still collided. The witness can be late. These traces alone cannot establish that zero delay would have prevented the collisions. In the geodesic MPPI arm M4 already reached 12/12.

**Feasibility.** Across the same L cases, strict CBF failures per evaluated substep increased from 167/7,988 to 928/14,612 on Burger and from 363/5,396 to 620/5,354 on QBot. When no sampled control satisfies the constraint the controller maximizes the next margin. Even a successful run can contain infeasible substeps. Compare these rates alongside collision counts. The closed-loop trajectories have different lengths.

**A13–A16 controls.** Each robot had two M0 collisions (pursuit into the wall and convex obstacle), zero M4 and zero M5 across 12 controller–case pairs. These are non-L controls. The detector also admits close parallel and convex pairs. On ideal geometry Burger launched no solves, while QBot launched one each for A14 and A15. The QBot corridor alone reduced misses from 442 to 1 and increased extra negatives from 23 to 418. Keep these cases in the report and separate them from a strict no-trigger control. Online fitting can create further candidates.

## Reproducible protocol

[Generation](../nav_core/benchmarks/a_scenarios.py) uses seed 46, independent scenario, MPPI and LiDAR seeds, and no navigation outcomes. Each 20° bin from 60° to 120° covers four 5° subintervals in shuffled order. The four columns stratify QBot initial speed across 0.1–0.8 m/s and Burger approach distance across 0.49–1.09 m at constant 0.1 m/s. QBot distance is 1.3–2.4 m. Direct (0–10°) and oblique (12–35°) heading offsets alternate. Rotation, arm length, start and goal vary. A13–A16 are a wall, a convex diamond, a parallel corridor and separated ends.

Freeze the complete start state and XY goal. The case's fourth state overrides the inherited fixed-speed setting during reference validation. Check clearance, straight-chord obstruction or passage, grid connectivity, kinodynamic search and independent control replay. Only offline checks see the physical map. The [Burger atlas](figures/experiment_a_burger.png) and [QBot atlas](figures/experiment_a_qbot_forward.png) show feasible reference paths.

- [Nominal](../nav_core/nav_core/nominal/mppi.py) uses pursuit, Euclidean goal distance with sampled obstacle costs (`local_mppi`), or geodesic cost-to-go (`mppi`). Both MPPI variants use 256 samples, 30 × 0.1 s, σ = 0.6, λ = 0.05, shifted plans and no HJ sampling input. They treat unknown cells as traversable on the accumulated scan map. Ranges are 0.8 / 2 m, control periods 0.2 / 0.1 s, goal radii 0.1 / 0.2 m, noise zero and timeout 100 s.
- M0 executes nominal commands. M4 and M5 apply strict HJ-CBF after planning, with γ = 0.2, zero margin, unknown occupied, inward uncut placement, 1.5-cell tolerance (3 / 6 cm), short-face support and primitive extension. M5 adds window extension and delayed repair. No backup or executed-action feedback is included.
- [Repair details](41_forward_leaks.md) cover face pairing within 0.3 model units, grouping (Burger cover, QBot cost), reuse and FIFO. M5 initializes from current primitives, prioritizes the previous active set, uses global CFL and excludes frontiers from repair. While pending it can use an older eligible window or only the primitive field. The simulator computes the job synchronously and delays publication in simulation time.
- [Runner](../nav_core/benchmarks/a_run.py) and [audit](../nav_core/benchmarks/a_report.py) record speed at initial state, object detection, approach and first intervention. A target pair lies within 0.5 × scene scale metres of the focus. Approach uses 0.75 × scale. Times start at plant t = 0. Ready is scheduled, used means a finite current or candidate query, and lower margin and changed command refer to the common trajectory before divergence. They can originate from another window. The offline physical trap test bounds forward paths between maximum-turn braking arcs. A joint witness needs an obstructed cross-section and an escape per obstacle in isolation. Missing evidence is inconclusive.

## Repeat locally

Use both installed primitive tables and a fresh output folder for code changes. The runner reuses checked records from the same folder for smoke and resume. The archived A2 report records manifest and primitive hashes. Scenario regeneration should compare byte-for-byte in the same environment.

```bash
# From the repository root
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
cd nav_core
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python scripts/forward_v0.py --verify
out=outputs/experiment_a_repeat
mkdir -p "$out"
python -m benchmarks.a_scenarios --out "$out/regenerated.json"
cmp benchmarks/scenarios/experiment_a.json "$out/regenerated.json"
python -m benchmarks.a_plots "$out/figures"
python -m benchmarks.a_values "$out" --workers 3
python -m benchmarks.a_run "$out" --workers 5 --smoke
python -m benchmarks.a_run "$out" --workers 7
python -m benchmarks.a_report "$out" --workers 4
python -m benchmarks.a_plots "$out/figures" --results "$out"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
