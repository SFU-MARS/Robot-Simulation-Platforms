# 48 Local update: stopping and residual reactivation

Updated: 2026-12-22.

This continues P1 from [47 Deployment correctness](47_deployment_correctness.md). P0's `W0=min(U_raw,ell)` remains in place. This change fixes **queue exhaustion being mistaken for convergence** without changing detection, windows, frozen boundaries, grids, global CFL, MPPI or unknown policy. Original A1/A2/gallery results are preserved; new data are in [reactivation](../nav_core/benchmarks/results/experiment_a/reactivation/).

## 1. Why the old stopping rule was insufficient

The old queue activated a node and its stencil neighbours when its decrease exceeded `tol=1e-4`. Two omissions remained:

1. Candidate/seed heuristics could omit an entire residual component.
2. **Sub-tolerance decreases were still written to V without activating neighbours.** Accumulated small changes could leave a neighbour needing an update after the queue became empty.

Queue exhaustion described scheduling, not stationarity. Raising the old sweep cap did not restart an already empty queue.

The checked quantity is the descending operator's residual:

```text
G_h(W) = min(W, ell, S_h(W))
r(q)   = W(q) - G_h(W)(q)
```

It is evaluated over **all unfrozen state nodes** and includes one global pseudo-time step. Its units are raw value, not metres, residual/dt or error to the correct BRT. Theta periodicity, speed boundaries and 4D fixed derivative bounds must match the solve.

## 2. Current default

[`stationary_update`](../fast-brt/fast_brt/corner.py) now:

1. **Preserves the historical initial seed pass**, including its sub-tolerance writes.
2. On queue exhaustion or total-budget exit, scans every unfrozen node with the same scalar PDE stencil.
3. Returns `converged=True` only when `max(r)<=tol`.
4. If residuals exceed tol and budget remains, reactivates all such nodes.
5. During **reactivation/closure**, commits only proposals whose decrease exceeds the activation tolerance; every actual write activates the node and its stencil neighbours. Small proposals are held, preventing untracked dependency changes.
6. Checks the whole window again after closure; all passes share one `max_sweeps` budget, never resetting it on restart.

Preserving the first pass preserves the already-computed value field, not its old convergence label. Closure only lowers it. With matched inputs/settings, **the new field is nowhere above the historical queue-only field**, asserted pointwise on all four snapshots. This ordering is not a guarantee relative to the true BRT.

The proposal remains `min(W,ell,S_h(W))`. Only the commitment of sub-tolerance proposals changes, not the Hamiltonian, CFL or geometry. With `tol=0`, the threshold rule has the same effective writes as the descending update. Finite-tolerance schedules can still yield different fields.

Defaults are `residual_reactivation=True, commit_small_changes=None`; the latter means **write small changes in the initial pass, hold them in closure**. Explicit bools are diagnostic controls: `True` commits throughout; `False` holds small changes from the first pass. `residual_reactivation=False` disables restarts but still performs the final residual check; it cannot force a queue-empty result to count as converged.

NumPy, Numba and packed backends support the rule. Numba's read-only scan reuses `_new_3d/_new_4d` and runs at queue boundaries/budget exit, not every sweep. The 4D bounds stay fixed throughout one solve; generic callers without explicit bounds get initial-field bounds on a copied stepper, with no change to the caller's object. Local CFL remains experimental, with stopping checked in global-step residual units; it is not the selected default.

## 3. Why the two simpler alternatives were not selected

| Control | Observation | Decision |
|---|---|---|
| Keep every small write and repeatedly scan/restart | A05 needed 289 scans and about 25.12 s; A06 hit the 8,000-sweep cap with 4,200 nodes still above tol | Retain as `--scan-only`, not the default |
| Hold small writes from the initial pass onward | Only two checks per case, but physical-reference miss rose `371→395` in A04 and `319→338` in A05 | Retain as `--threshold-initial`, not the default |
| Preserve the initial pass and track every closure write | Retains the original field and only lowers it, checking residual and budget separately | Current default |

These controls are archived in [reactivation_scan_only](../nav_core/benchmarks/results/experiment_a/reactivation_scan_only/) and [reactivation_threshold_initial](../nav_core/benchmarks/results/experiment_a/reactivation_threshold_initial/). They are not the main results and must not be pooled with them. The selected policy avoids repeated full scans without raising the original M5 field to obtain faster stopping.

## 4. Main results and interpretation

Each case JSON retains the same detection snapshot, terminal, grid, seeds, frozen values, initial-state slice and tolerance. Burger has a total cap of 2,000 sweeps; forward-only QBot has 8,000. The `queue_only` control reproduces saved P0 windows and scene fields pointwise. It also performs one read-only residual check, included in its wall time.

| Case | `count(r>tol)`, before → after | New `max(r)` | Sweeps, before → after | Wall time (s), before → after | Physical-reference miss, before → after |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 1,118 → **0** | 9.99421e-05 | 228 → 253 | 0.18 → 0.17 | 193 → 193 |
| forward-only QBot A04 | 41,962 → **0** | 9.99942e-05 | 1457 → 1507 | 6.01 → 5.77 | 371 → 371 |
| forward-only QBot A05 | 44,445 → **0** | 9.99998e-05 | 3014 → 3071 | 10.15 → 10.11 | 319 → 319 |
| forward-only QBot A06 | 47,005 → **0** | 9.99942e-05 | 4734 → 4801 | 10.06 → 10.08 | 102 → 102 |

All four are `converged=True`, with **two residual checks and one reactivation per window**, without increasing the sweep cap. Extra changes only in A04, from 7,544 to 7,545; the other cases retain 2,583, 3,159 and 5,265.

`miss=count(mask AND V_method>=0 AND V_reference<0)` and `extra=count(mask AND V_method<0 AND V_reference>=0)`, with the same mask, physical reference and samples as [47](47_deployment_correctness.md). These count **sign disagreements at discrete state samples**, not collisions or certificates. Correct stopping does not guarantee zero physical-reference misses.

Times are single-thread Numba measurements from one local paired run, not a real-time deadline guarantee. Subsecond differences and small percentage fluctuations should not be interpreted as reliable speedups. The scan-only pilot illustrates algorithmic work; cross-run wall times alone do not establish an acceleration factor.

### Full-window Jacobi controls

The full-Jacobi control starts from **the same W0, frozen values and 4D bounds**, updating every unfrozen node at every sweep until the residual passes or the same cap is reached. It tests active scheduling. It is not a physical-obstacle terminal-start ground truth and does not prove `J<=W0`.

| Case | Full-Jacobi sweeps | Full `max(r)` | Full wall time (s) | Max raw value difference from active closure | Native-grid sign disagreements |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 212 | 9.30429e-05 | 0.69 | 0.003793 | 8 |
| forward-only QBot A04 | 1527 | 9.94205e-05 | 68.42 | 0.032724 | 356 |

Both full-Jacobi controls are residual-converged. The last column compares negative-value classifications over the full native state grid; it is not physical-reference miss under the gallery mask.

Two schedules passing the residual criterion can still disagree in values or zero-level signs. Tolerance refinement, window/boundary checks and grid convergence remain necessary. Do not replace `residual<=1e-4` with `|W-J|<=1e-4`.

### A15 feasible-passage negative control

This retains the extra `+0.2 m` scan, obstacle-only queries, default grid and admissible straight-then-loiter witness with continuous clearance lower bound about 0.03259 m.

All four local windows become `converged=True`, each with two checks. The centerline margin at `s=-0.45 m` remains **−0.001425 m**; 344 sampled cross sections remain entirely nonpositive over `[-0.644,-0.301] m`. Paired scene wall time is about `0.83→0.89 s`.

The stopping fix therefore does not resolve A15's numerical closure. This false-positive case remains part of subsequent grid/boundary validation; enlargement of the negative set alone is not success.

## 5. Status, logs and asynchronous timing

`UpdateStats` adds `queue_empty`, `residual_max`, `residual_above_tol`, `residual_checks`, `residual_evaluations`, `residual_seconds`, `reactivations`, `small_change_policy` and `stop_reason`. `point_updates` still counts queued node evaluations, including proposals that are not committed. Full-scan evaluations are separate.

Stop reasons distinguish `residual_tolerance`, `max_sweeps`, `queue_empty_with_residual` and `nonfinite_residual`. Convergence is separate from queue exhaustion: a cap-exit field can pass its final residual check, while a capped or empty queue alone never implies convergence. Nonfinite initial/terminal values are rejected. Missing fields in old JSON retain defaults; old `converged=True` values do not become new certificates retroactively.

Navigation traces record these fields and accumulate residual evaluations/reactivations. The deterministic `corner_delay=model` work proxy includes residual evaluations rather than treating scans as free; its old coefficients still need recalibration. Measured-delay/thread modes use actual wall time. A2 is not rerun here, and asynchronous deadlines are not established by this audit.

Publication/cache policy can still use an unconverged capped window, now explicitly marked `converged=False`. This change does not reject publication or resume such a window incrementally; that policy must be considered with geometry revisions and stale-window handling.

## 6. Validation and reproduction

Regressions cover omitted/empty seeds, zero and total restart budgets, NumPy/Numba/packed, read-only scan parity, preserved frozen values, full small-grid Jacobi, sub-tolerance dependency tracking, default closure never raising the historical result, and rejection of nonfinite inputs.

Validation: **82 fast-brt tests passed, four ODP reference tests skipped; 54 navigation tests passed**.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache

# Four real snapshots + A15; full-window Burger/4D Jacobi controls
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reactivation \
  --full-reference burger_A09 qbot_forward_A04

# Diagnostic controls write to separate directories
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reactivation --scan-only
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reactivation --threshold-initial

# Solver regressions
NAV_CORE_REQUIRE_V0=1 /opt/miniconda3/envs/hj_nav/bin/python -m pytest -q \
  tests/test_safety.py tests/test_warm_start.py tests/test_forward_study.py \
  tests/test_window_boundary.py tests/test_primitive_extension.py tests/test_a_timing.py

cd ../fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  tests/test_corner.py tests/test_corner_packed.py tests/test_query.py tests/test_reactivation.py
```

The script requires installed primitives and local A1/P0 arrays. Each completed case writes an independent JSON checkpoint. New arrays are in `nav_core/outputs/experiment_a1_reactivation/`, with input/source hashes in the results; original arrays remain unchanged. The P0 diagnostic explicitly retains queue-only behavior so reproduction does not silently incorporate P1.

The next priority is now **[theory-first static A1](49_theory_first_a1.md)**: establish operator assumptions, then complete-grid initialization and local-execution equivalence. Retain the tolerance/initializer/boundary/unified-active-set investigation, but separate theory-reference prerequisites from later deployment parameter selection and acceleration. The stopping fix does not complete that validation.
