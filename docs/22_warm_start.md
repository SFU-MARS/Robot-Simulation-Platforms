# 22 Local HJ warm starts and numerical error

See [repair timing and P2 results](23_repair_and_cbf.md). Paired runs on 30 development cases per robot support keeping strict HJ-CBF. Use `--relax-rate` for experiments only.

**Development decision.** P0.1 implements and checks `active_set`. Frozen v1 retains `value` as its baseline. In the original P0 audit below, warm refers to that legacy mode. Keep the zero margin and defer `epsilon=adaptive`.

## P0 · When does a warm start recover the same solution?

Use the convention that positive values are outside the backward reachable tube. For a fixed game, state domain, dynamics, controls, time horizon and boundary conditions, consider

$$
V_\ell(x)=\sup_{u(\cdot)}\inf_{t\in[0,T]}\ell(x^u(t)).
$$

If $\ell_{new}(x)\leq\ell_{old}(x)$ everywhere, the same inequality holds along each trajectory and survives both extrema. Thus $V_{new}\leq V_{old}$. Nested zero sublevel sets alone do not order two arbitrary implicit functions. In the converged warm-start setting of [Herbert et al., Theorem 2](https://arxiv.org/pdf/1903.07715#page=4), a sufficient condition for exact recovery is $k(x)\ge V^*_{new}(x)$ everywhere. For $k=\min(U_{new},I V_{old})$, **both** terms must meet that condition to invoke the theorem. [Local HJ patching, Theorem 1](https://arxiv.org/pdf/2304.09850#page=5) concerns the viability kernel of the initial candidate set under its own algorithm and convergence assumptions. Neither theorem certifies this moving-window discretization.

Three distinct operations matter in this implementation.

1. [Mapping](../nav_core/nav_core/mapping/occupancy.py) accumulates evidence. Thresholded occupancy can change in either direction. Even with only new occupied cells, fitted segments can rotate, split or merge. The subset of rectangles in a window can change. With `corner_frontier=false` the frontier is excluded from repair but remains in the full scene.
2. [SceneFilter](../nav_core/nav_core/safety/scene.py) matches slots by nearby centres. A sampled bidirectional distance between clipped segments decides whether to reuse a completed window. A failed reuse test still permits its values to seed a new solve. A delayed job may leave an old window in use until completion. These are three separate decisions.
3. [solve_window](../fast-brt/fast_brt/corner.py) takes the minimum of the fresh primitive field and the interpolated previous solution over the full overlap, including the old edge band. The active set starts near candidate leaks. The obstacle interior and outer grid layers are frozen. Updates can only decrease values. In 4D, the initialized field also sets velocity derivative bounds. A low inherited node cannot recover, even with more sweeps. An exhausted active set does not imply equality with a fresh solve.

## Fixed-state experiment

Replay the logged QBot M5 poses and nominal controls through decision 500 (50 s), rebuild the accumulated map and check **all 501 command sequences per case**. Trace the active window back through actual parent solves. Evaluate the same 50 s state on each ancestor, including earlier times when the robot was elsewhere. The final windows originated at decisions 457, 99 and 81. Keep the solve-time faces, pairs and grid fixed in each warm/cold comparison. Cold starts from the current primitive field with the same local algorithm. It is a numerical reference, not ground truth.

All values below are window margins in mm, using $1000 L V/\sqrt{\alpha}$ for this asset. The controller uses the minimum over primitives and usable windows. The 001 cold scene margin is 20.112 mm after this minimum.

| Case | Actual warm | Cold | Only previous cold as parent | Restart final cold once | Fixed final grid | Fixed final geometry | Both fixed throughout |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 001 | 0.097 | 20.485 | 20.454 | 20.376 | −6.718 | 8.539 | 20.344 |
| 017 | 0.638 | 103.847 | 89.423 | 103.765 | 0.449 | 72.225 | 103.559 |
| 021 | 0.648 | 1.587 | 0.654 | 1.587 | 1.125 | −1.383 | 1.587 |

The last three columns replay the same number of solves with one or both inputs held at their final settings. They use future information for diagnosis. Changing the grid changes sampling, extent, boundary and active set together. The effects interact and cannot be added. For 017 the default cold solves at 82 and 99 reached the 2,000-sweep cap. Raising it to 12,000 gave convergence at 2,298 and 2,385 sweeps with unchanged probe values. The first solve of 017 with both inputs fixed also hit the default cap. All later restarts converged. See `crossed_convergence`.

| Case | Transition | Occupied cells lost / gained | XY nodes leaving fitted target / overlap | Cold − warm at transition | Already forced by parent | Remesh shift |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 001 | 17 → 33 | 0 / 26 | 35 / 5,184 | 26.818 | 26.801 | −1.263 |
| 017 | 64 → 82 | 0 / 38 | 17 / 7,656 | 90.042 | 90.042 | +0.053 |
| 021 | 65 → 81 | 0 / 4 | 1 / 6,084 | 0.939 | 0.939 | −0.152 |

The first two transitions show where a large discrepancy appears. The third is the final transfer after a near reset at 65. Lost target nodes satisfy $\ell_{old}\le0<\ell_{new}$ on the **same** new XY nodes within the old grid. All 19 transfers increased $\ell$ by more than $10^{-6}$ at some nodes. Two also lost occupied cells. This falsifies a blanket monotonicity assumption without identifying an individual face as the cause.

At the probe's interpolation stencil let $w_i$ be its weights, $C_i$ the current cold solution, $W_i$ the current warm solution and $P_i$ the parent sampled on new nodes. In raw units,

$$
\sum_i w_i(C_i-W_i)=\underbrace{\sum_i w_i[C_i-P_i]_+}_{\text{forced deficit}}+\sum_i w_i(\min(C_i,P_i)-W_i).
$$

The first term measures positive nodal deficits unavoidable under the cap, up to rounding. The second is signed and includes solver differences. Remesh shift compares $\sum_i w_iP_i$ with direct parent interpolation at the probe, before clipping or PDE updates. It can have either sign. No probe stencil above used the old edge band. Indirect propagation from elsewhere remains possible.

At 50 s, changing only the window to cold changes the first acceleration from 0 to −0.462, 0 to −0.426 and −0.250 to −0.443 m/s² respectively. These are single-decision counterfactuals. In separate delayed closed-loop checks with `corner_warm=False` and tolerance reuse retained, all three reached the goal, but 021 recorded 85 infeasible substeps out of 336. Changing initialization also changes modeled completion times. Three selected failures cannot establish a safety or success rate.

## P0.1 · Active-set warm start

[SceneFilter](../nav_core/nav_core/safety/scene.py) uses `corner_warm="active_set"` by default when repair is enabled. The existing switches for enabling repair, reusing a window by tolerance, and publishing delayed results are unchanged. Frozen [v1](20_benchmark.md) explicitly resolves its historical `value` mode unless overridden. Explicit Python booleans retain their previous meaning (`True` → `value`, `False` → `cold`). The low-level [solve_window](../fast-brt/fast_brt/corner.py) keeps its legacy keyword default for direct callers.

- `active_set` rebuilds U, the terminal field, the 4D velocity derivative bounds and the leak seeds from current inputs. Each completed solve saves a boolean mask where U − V exceeds the solver tolerance. The next solve maps this mask by nearest XY node in the overlap, with matching heading and speed axes. Missing or incompatible masks give cold ordering. It never reads old HJ values.
- `cold` uses the same current field and seeds in their natural order. In both modes every unfrozen leak seed is evaluated. Prioritizing matching seeds only permutes the first Jacobi queue. Each sweep reads a common snapshot before writing, so the values and the next active set agree by induction, including at a fixed sweep cap. This preserves the cold discretization's limitations.
- `value` applies the old interpolated cap and is retained to reproduce the P0 failures. A change in fitted geometry can be a legitimate revision of incomplete observations. These failures do not by themselves demonstrate a defective detector.

### Development checks

On the three original QBot histories, `--check-active` replayed 501 decisions each. It checked 22 full windows (45,990,780 nodes), including 19 transfers, at the exact original solve geometries. Every active-set value, initial region size, sweep count, point-update count and convergence flag matched cold. The mask prioritized 1,919,656 seeds. Both runs performed 751,742,392 point updates. Summed stationary sweep times were 44.63 s active and 44.39 s cold under concurrent load. No speedup was established. Numba now reuses queue storage and precomputes strides for all modes.

Separate M5 closed loops used the same scan model, seeds, MPPI settings and simulated delay rule. The active and cold arms matched exactly on all 753 decision sequences, trajectories, modeled delays and stale counts. The last three columns describe those two arms.

| Case | v1 `value` | `active_set` = `cold` | min clearance | CBF infeasible | solves / unconverged |
| --- | --- | --- | ---: | ---: | ---: |
| QBot 001 | timeout 100 s | reached 11.75 s | 234.1 mm | 0 / 236 | 6 / 0 |
| QBot 017 | timeout 100 s | reached 35.59 s | 205.3 mm | 0 / 712 | 28 / 3 |
| QBot 021 | timeout 100 s | reached 16.77 s | 119.5 mm | 85 / 336 | 9 / 0 |
| Burger 028 | collision 60.05 s | reached 22.05 s | 17.1 mm | 13 / 444 | 16 / 0 |

These are four targeted development failures. The results do not establish a safety guarantee or an aggregate success rate. In particular, 017 hit the iteration cap on three new solves, and 021 still had 85 infeasible substeps. Relative to `value`, a different update count can change when a window becomes usable. Offline fixed-window checks isolate numerical inheritance from that scheduling effect. `episodes.csv` records `corner_prioritized`, `corner_point_updates` and `corner_unconverged`. The resolved mode is in `resolved_config.yaml` under `selected`.

Run from the repository root with fresh output directories. The audit takes the original `value` trajectory because the new arms finish before 50 s.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for init in value cold active_set; do
  python -m benchmarks.run --robot qbot --indices 1 17 21 --methods M5 \
    --corner-warm "$init" --out "outputs/p01_qbot_$init"
  python -m benchmarks.run --robot burger --indices 28 --methods M5 \
    --corner-warm "$init" --out "outputs/p01_burger_$init"
done
for i in 1 17 21; do
  python -m benchmarks.warm_start --run outputs/p01_qbot_value --index "$i" \
    --period 500 --check-active --out "outputs/p01_compare/$i.json"
done
```

## P1 · Measure error before choosing a margin

On all usable final grid nodes with $|h_{cold}|\le5$ mm, across all headings and speeds, the warm/cold discrepancies were as follows. The band selects nodes for analysis only.

| Case | Nodes | Warm ≤ 0 < cold | Cold ≤ 0 < warm | p95 absolute difference (mm) |
| --- | ---: | ---: | ---: | ---: |
| 001 | 30,450 | 4,894 | 21 | 41.328 |
| 017 | 26,875 | 4,938 | 3 | 24.651 |
| 021 | 16,564 | 2,977 | 0 | 63.585 |

These counts are correlated grid samples. Neither sign establishes physical safety. A blanket claim that warm is always more conservative than cold fails even on the discrete grids. The p95 values include history and must not be used to calibrate epsilon.

## Research priorities

- **P0.1** Four targeted closed-loop checks are complete. Track unconverged and stale windows before generalizing across maps.
- **P1** With history disabled, compare common physical probes while refining spatial, angular and speed grids, moving the grid origin and tightening solver tolerance separately. Compare against independent dynamics checks where available. Track positive overestimation, sign changes and intervention outcomes. Consider `epsilon=adaptive` in physical units by resolution, interpolation and freshness only after validation. For QBot, a raw 0.1 would subtract 35.8 mm. Empirical quantiles give no worst-case guarantee.
- **P2 · Relaxed CBF** Check the minimum future margin across the current and available pending scenes. Log changes in $h$ at a fixed state when a window is promoted. If the rate condition alone fails, first relax the rate while requiring nonnegative successor margin. If no tested input passes that floor, log a separate loss of feasibility and seek a verified continuation earlier. A finite candidate search cannot establish inevitability. See the [independent Burger wall bound](21_collision_and_guidance.md).
- **P3 · Deadline-aware scheduling** Rank waiting windows by estimated slack. For an outer enclosure of the repair influence region, use distance to the enclosure divided by maximum absolute speed as a lower bound on time to contact. Subtract remaining worker time, predicted solve time and scan/application delay. Use measured high quantiles by grid shape and workload, then measure deadline misses. The simulated delay model uses post-solve update counts, unavailable at dispatch. Negative slack calls for earlier intervention. Reordering cannot rescue a single late job.
- **P4** Keep external filtering as the main experiment. The separate [DualGuard](https://arxiv.org/pdf/2502.01924#page=4) comparison will filter each sampled step, propagate the corrected control, use the filtered perturbations and check the averaged output. The [archived soft cost](21_collision_and_guidance.md) only changes weights.

## Reproduce

Run from the repository root with the fast-brt submodule and QBot V0 available. Use fresh output paths. The optional `--crossed` runs the last three controls. A probe must have exactly one active window.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m benchmarks.run --robot qbot --indices 1 17 21 --methods M5 --out outputs/p0_m5
for i in 1 17 21; do
  python -m benchmarks.warm_start --run outputs/p0_m5 --index "$i" --period 500 \
    --crossed --out "outputs/p0_audit/case_$i.json"
done
python -m pytest -q tests/test_warm_start.py
```
