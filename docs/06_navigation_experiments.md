# 06 A2: general online navigation and legacy experiments

Updated: 2026-12-24.

**Current A2 means general online navigation tests.** Complete [A1 core validation → A1.1 detection → A1.2 online deployment](08_roadmap.md#experiment-stages) before freezing new A2. The earlier targeted A2 and B results below remain legacy evidence. Existing runners have not integrated the complete certified max/min online baseline, so old outcomes are not relabeled as new A2.

## 1. Methods and paired settings

| Method | Field/filter | Purpose |
|---|---|---|
| M0 | Nominal controller only | Unfiltered baseline |
| M4 | Cached primitive union + HJ-CBF | Primitive filtering |
| M5 | Cached union + available local-window updates + HJ-CBF | Local-update ablation |

Use identical scenarios, seeds, controller parameters, feedback policy and sensing for each paired comparison. M5's intended difference is local update. Do not enable `D_mean` only in M5 and attribute its controller effect to local update. Existing shifted MPPI remains the comparison baseline; executed-action feedback is a separate controller ablation.

Option A applies HJ after the nominal proposal. MPPI samples from the current true robot state using the observed map and its shifted nominal plan; it does not assume access to hidden obstacles. Pursuit, Euclidean-guided `local_mppi`, and geodesic-guided `mppi` vary planning strength. DualGuard-style sampling is a separate prospective comparison, not an HJ-value cost term or part of the reported baseline.

The original wider study also included `backup`, switching `hj`, and `hj_backup`; their witnesses/control searches differ. Keep those archived comparisons separate from the primary M0/M4/M5 mechanism test.

## 2. Scenario contract

The A manifest uses seed 46 and 16 cases per dynamics: 12 L-shaped scenes plus wall, convex obstacle, corridor and separated endpoints. Opening angles cover 60–120° in strata; approach distance, speed, heading, global orientation and goal vary. Initial states contain all dynamics coordinates; goals specify XY only. Feasibility validation uses ground truth offline, independently replaying a reference control sequence. Navigation does not receive that map or sequence.

![Burger scenarios](figures/experiment_a_burger.png)

![Forward-only QBot scenarios](figures/experiment_a_qbot_forward.png)

The original A2 protocol has 2 dynamics × 16 cases × 3 controllers × 3 methods = **288 episodes**. It uses 256 MPPI samples, 30 × 0.1-s horizon, noise scale 0.6, temperature 0.05 and shifted plans. Sensor ranges are 0.8 / 2 m, control periods 0.2 / 0.1 s, goal radii 0.1 / 0.2 m, zero range noise and timeout 100 s. HJ-CBF uses gamma 0.2, zero extra margin and finite candidate controls. These settings are recorded with the manifest and archived report, not inferred from current CLI defaults.

Historical A2 explicitly used unknown occupied, inward placement, 1.5-cell fitting, short-face support, primitive extension and M5 window extension. New runtime defaults and the detection follow-up use free. The old A2 outcomes have not been rerun or relabeled under that policy change.

## 3. Historical A2 outcomes

Collisions among 12 L cases per row; all remaining cases reached the goal:

| Dynamics | Nominal | M0 | M4 | M5 | Target window queried | Command changed vs M4 |
|---|---|---:|---:|---:|---:|---:|
| Burger | pursuit | 12 | 12 | 7 | 12 | 12 |
| Burger | local MPPI | 12 | 12 | 3 | 12 | 12 |
| Burger | geodesic MPPI | 1 | 1 | 1 | 6 | 6 |
| forward-only QBot | pursuit | 12 | 12 | 12 | 0 | 0 |
| forward-only QBot | local MPPI | 10 | 10 | 10 | 8 | 6 |
| forward-only QBot | geodesic MPPI | 1 | 0 | 0 | 9 | 1 |

For the four non-L controls, each dynamics had two M0 collisions and zero M4/M5 collisions across 12 controller/case pairs. There were no timeouts in the full 288-run archive. These controls are not guaranteed no-trigger cases: the detector can create close parallel/convex candidates.

![Archived A2 outcomes](figures/experiment_a_outcomes.png)

![Archived M4/M5 paths](figures/experiment_a_paths.png)

For L cases, modeled median / p95 service time was 0.388 / 0.630 s for 821 Burger solves and 6.977 / 17.628 s for 57 QBot solves. This deterministic FIFO model delayed publication of synchronously computed fields. It was not a measured real-time background worker. Of 22 QBot M5 collisions, 16 occurred before any window was used; in six other local-MPPI cases commands changed but collision remained. Timely publication alone is therefore not a complete explanation.

The [timing investigation](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/43_experiment_a_timing.md) includes synchronous controls and actual paced background-worker pilots. The [original A2 chapter](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/42_experiment_a.md) retains all substep infeasibility counts and original commands; the [earlier report in Git](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/project_progress_report.md) retains Burger sustained-turn counterfactuals. Ground-truth hindsight controls are diagnostics, not deployable controllers.

## 4. New A2 design and legacy B evidence

The planned new A2 uses **120 feasible initial-goal pairs per dynamics across three maps**. Freeze the manifest, complete states, XY goals, independent seeds, configuration, primitive hashes, code version and publication mode. Cover easy and difficult geometry, velocity/heading strata, occlusion and gaps. Do not select evaluation pairs based on which method succeeds.

Existing seed-43 pilot counts are success / collision / timeout:

| Dynamics / publication | M0 | M4 | M5 |
|---|---:|---:|---:|
| Burger / delayed | 103 / 17 / 0 | 111 / 9 / 0 | 111 / 4 / 5 |
| forward-only QBot / delayed | 105 / 15 / 0 | 108 / 12 / 0 | 108 / 12 / 0 |
| forward-only QBot / sync diagnostic | Same M0 | Same M4 | 110 / 10 / 0 |

Equal totals can hide different recovered/regressed cases. These are previous solver/controller settings, not results from the new certified pipeline. Historical seed-42 experiments cover 2,160 runs across more filters; see [26](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/26_heldout_benchmark.md), [27](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/27_filter_benchmark.md), [37](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/37_replication.md), [39](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/39_burger_feedback.md) and [40](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/40_forward_benchmark.md).

## 5. Metrics and failure diagnosis

Report success, collision, timeout, minimum clearance, travel time, path length on joint successes, intervention and `cbf_infeasible`, with paired recoveries/regressions. Include solver and publication measurements:

| Event | Meaning |
|---|---|
| Observed | Relevant geometry enters sensor evidence |
| Submitted | Geometry/window job queued |
| Computed | Solver returns a field and residual status |
| Published | That result becomes available to navigation |
| Queried | A current/candidate state receives a finite usable-window value |
| Control changed | Executed control differs from the paired nominal/filter alternative |

A submitted or completed window is not evidence it influenced navigation. Distinguish no publication, no usable query, changed value without changed control, infeasible sampled CBF, and actual controller-filter conflict. Monitor low progress with sustained filtering, but confirm by paired fixed-state replay; a timeout alone does not establish conflict.

`sync` blocks for computation; `thread` is a real background worker; `delayed` can be a modeled publication schedule. Report simulation time separately from wall time. A successful filtered trajectory can still contain infeasible CBF substeps, so arrival rate alone is insufficient.

## 6. Commands and reproducibility

```bash
# From the repository root; use fresh output folders for the current code.
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/forward_v0.py --verify

# Check scenario generation without replacing the frozen manifest.
mkdir -p outputs/navigation_review
$PY -m benchmarks.a_scenarios --out outputs/navigation_review/regenerated.json
cmp benchmarks/scenarios/experiment_a.json outputs/navigation_review/regenerated.json

# Existing A2 runner: smoke, full paired matrix, then audit and plots.
$PY -m benchmarks.a_run outputs/navigation_review/a2 --workers 2 --smoke
$PY -m benchmarks.a_run outputs/navigation_review/a2 --workers 2
$PY -m benchmarks.a_report outputs/navigation_review/a2 --workers 2
# Render A2 figures without requesting legacy A1 value files.
$PY -m benchmarks.a_plots outputs/navigation_review/a2/figures
$PY - <<'PYCODE'
from pathlib import Path
from benchmarks.a_plots import load, outcomes, paths
out = Path('outputs/navigation_review/a2')
data = load()
outcomes(data, out, out / 'figures')
paths(data, out, out / 'figures')
PYCODE

# Existing navigation protocol, limited development comparison.
$PY -m benchmarks.run --robot burger --config benchmarks/study.yaml \
  --split dev --limit 3 --methods M0 M4 M5 --workers 1 \
  --out outputs/navigation_review/burger_dev

# Seed-43 replication under its common-study protocol, not the new A1 solver.
$PY -m benchmarks.run --robot qbot_forward --common-study \
  --common-feedback shifted --replication --split test --methods M0 M4 M5 \
  --workers 2 --out outputs/navigation_review/forward_replication
```

These commands run the **current implementation of existing protocols**, not a bit-identical regeneration of old results after solver changes. Check source/configuration hashes and use fresh folders. The archived studies retain `unknown=occupied` explicitly; passing a free default in an unrelated single-run CLI does not change those manifests. Before a new A2 release, freeze and document the new online solver/policy configuration rather than overwriting historical YAML or JSON.

For A1 use [04](04.0_experiment_a1.0.md#reproduction), for detection demos use [02](02_online_detection.md), and for individual simulations / ROS2 use [deployment](07_reproduction_and_deployment.md). Primary records live in [experiment_a](../nav_core/benchmarks/results/experiment_a). Resume only compatible checkpoints; keep failures and pending cases distinct.

## 7. Remaining deployment sequence

Resolve A1.1 geometry coverage first. In A1.2, validate sparse execution and window/boundary compatibility against complete A1, then geometry revision/cache and publication timing. Replay representative legacy A2 pairs as deployment diagnostics before freezing the new A2 general-navigation matrix. Keep 100-s historical timeouts explicit; evaluate completion time relative to feasible reference paths rather than silently lengthening only failing M5 episodes. Gazebo follows the frozen protocol; these simulator records do not establish hardware readiness.
