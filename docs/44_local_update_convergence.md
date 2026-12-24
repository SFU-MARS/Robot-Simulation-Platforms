# Local update: operator, stopping and computation budget

Updated: 2026-12-20

**Follow-ups:** [48](48_stopping_reactivation.md) replaces the archived queue-only stopping rule below with residual-checked closure. [49](49_theory_first_a1.md) sets the current theory-first validation priority and records a production 4D boundary continuity counterexample. The numerical results in this note remain historical.

This note separates the discrete convergence theorem, the active-set implementation and the A1 stopping diagnostic. It does not change solver defaults or the frozen A1/A2 results.

## What `S_h(W)` computes

`W` is a value array over the state grid. At node `j`, take one-sided differences along each state coordinate:

\[
D_d^-W_j=(W_j-W_{j-e_d})/h_d,\qquad
D_d^+W_j=(W_{j+e_d}-W_j)/h_d,\qquad
p_d=(D_d^-W_j+D_d^+W_j)/2.
\]

The first-order Lax–Friedrichs step is

\[
S_h(W)_j=W_j+\Delta\tau\left[H(x_j,p)
+\tfrac12\sum_d a_{d,j}(D_d^+W_j-D_d^-W_j)\right].
\]

Here `H(x,p)=max_u p·f(x,u)` for our avoidance control convention. For Burger,
`H=v cos(theta) p_x + v sin(theta) p_y + wMax |p_theta|`.
The coefficients `a_d` bound characteristic speeds for numerical dissipation; they are not the geometry parameter `alpha`. A valid CFL step and compatible boundary rules are required for monotonicity. `Delta tau` is numerical pseudo-time, not wall time or a control period.

The actual update adds two caps:

\[
F_\ell(W)=\min(\ell,S_h(W)),\qquad
G_\ell(W)=\min(W,F_\ell(W)).
\]

`ell` encodes the joint obstacle set. The first cap forms the BRT update; the second prevents any value increase. Each active Jacobi sweep reads a common old array. This propagates a value field through neighboring states, rather than rolling out a single nominal trajectory.

## What the theorem covers

For the specified full discrete problem, let `J` be the stationary limit of iteration from `ell`. Under continuity, order preservation, boundedness and `J <= U <= ell`, the complete iteration from `U=min_i V_i` converges to `J`. Single-face iterates computed with the same grid, operator and compatible boundaries provide a sufficient construction of such a `U`.

This is not an unconditional result for the exported/interpolated primitive tables. Rectangle fitting changes the obstacle representation; table interpolation and coordinate transforms need not preserve the initializer inequalities. Freezing the spatial-window boundary and obstacle interiors defines a different discrete boundary problem. Active-set seeds, thresholding and finite termination add a further approximation. Padding alone does not prove equivalence with the unrestricted problem.

For a fixed descending iteration, `W_early >= W_late`, so its predicted unsafe set can only grow with further iterations. Early stopping does not explain why a stationary calculation can predict a larger BRT than the finite-horizon primitive-export reference. The targets themselves differ. A small downward residual also cannot correct an initializer that is already too low.

## Archived stopping rule before residual closure

The queue stops when empty or when `max_sweeps` is reached. A processed node is written even when its change is small; only a change exceeding `tol=1e-4` reactivates the node and its stencil neighbors. The usual caps in this study are 2,000 sweeps for Burger and 8,000 for forward-only QBot.

`stats.converged=True` currently means queue exhaustion. It does not certify a full-window residual. Raising the cap does nothing after that queue has already emptied. There is no wall-clock deadline inside this kernel.

For the diagnostic, scan every unfrozen node using the same operator:

\[
r_j^\downarrow=W_j-G_\ell(W)_j
=\max(W_j-F_\ell(W)_j,0).
\]

Reactivate all nodes with `r_down > tol`, run the active solver again, and repeat the scan. This certifies only a downward residual at the stated tolerance on this fixed window. It is not a two-sided residual of `F`, an error bound relative to `J`, or a physical safety certificate.

## A06 pilot results

The [script](../nav_core/benchmarks/a_convergence.py) preserves geometry, grid, frozen values, global CFL and the original 4D derivative bounds. It checks residual evaluation against the NumPy operator bit for bit, reproduces archived A1 queries, and asserts nonincreasing values and unchanged frozen nodes. [Recorded results](../nav_core/benchmarks/results/experiment_a/convergence_a06.json) include per-pass residuals and input hashes.

| Measurement | Burger A06 | forward-only QBot A06 |
|---|---:|---:|
| Original sweeps before queue exhaustion | 261 | 348 |
| Sweeps with cap increased to 20,000 | 261 | 348 |
| Larger-cap field bitwise identical | yes | yes |
| Original maximum downward residual, all unfrozen nodes | 0.00809276 | 0.00180972 |
| Full residual reactivation passes | 16 | 34 |
| Additional active sweeps across those passes | 116 | 260 |
| Additional point updates | 21,990 | 670,015 |
| Final maximum downward residual | 0.0000998974 | 0.0000999868 |
| Maximum value decrease in usable free region | 0.00382143 | 0.00392610 |
| Usable grid nodes crossing from nonnegative to negative | 0 | 1 |
| Additional warm computation, including residual scans | 0.061 s | 1.650 s |

Residual and value magnitudes use raw solver value units, not metres. Timings are single-thread laptop measurements after warming the residual kernel, not service-time guarantees or total window solve times. Active sweep counts are not full-grid time steps and must not be multiplied by `Delta tau` to infer a recovered physical horizon.

On the original A1 query samples, `miss/extra` relative to the archived finite-horizon reference stayed **5/10** for Burger and **3/213** for forward-only QBot. `miss` means local nonnegative/direct negative; `extra` means local negative/direct nonnegative. Neither is a physical ground-truth label. The one QBot grid sign change did not change those sampled classifications. These two windows do not establish convergence for all A1 cases or equivalence with a matched stationary reference.

Reproduce after generating the original A1 `values/*.npz` files:

```bash
cd nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_convergence \
  --max-sweeps 20000 --max-passes 200 --tol 1e-4 \
  --out outputs/experiment_a/convergence_a06.json
```

The next A1 convergence comparison should use a matched stationary reference and separately vary residual tolerance and spatial-window extent. Increasing the cap alone cannot perform this check.

## Online computation window

Keep three quantities separate: spatial-window extent, PDE pseudo-time and available wall-clock time. An asynchronous solve can span multiple control periods. Its useful deadline is when the robot may first need the correction, accounting for queueing and publication latency.

The current `latest_start` scheduling heuristic uses `max(0,distance_m)/max_speed - service_s`; a previous-tick feasibility warning may shorten this estimate for a window covering the robot. This is a geometric prioritization proxy, not a proof that safety holds until arrival.

A possible next implementation is a resumable worker: preserve field and active queue between bounded chunks; verify residuals periodically; publish only coherent snapshots associated with the current geometry version. Distinguish `queue_empty`, `residual_converged`, `sweep_cap` and `budget_exhausted`. The current kernel does not yet provide this resumable wall-clock budget. More computation before the estimated deadline improves the numerical solve, but cannot by itself certify the safety of intermediate fields or eliminate boundary and perception errors.
