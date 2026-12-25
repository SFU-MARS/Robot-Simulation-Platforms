# 03 Local HJ update: theory and implementation contract

Updated: 2026-12-24.

**Current conclusion:** retain the actual cached primitive $V_0$. A reference-free upward certificate can establish the initializer bound required by complete descending updates, for the positive-speed finite-grid operator specified below. This complete-grid correctness baseline is implemented and tested in A1; it has not replaced the navigation window solver.

Read [A1 protocol and results](04_experiment_a1.md) for evidence, [candidate corners/windows](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/46_candidate_windows.md) for the online walkthrough, and the [Git-history snapshot](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/13_online_local_update.md) for early timing tables and decisions. Definitions and proofs live here; case counts live in A1.

**A1.2 conclusion and scope:** complete A1.1 with occupied-cell `ell` passes 32/32 strict checks. The sparse 32/32 result below is execution equivalence with rectangle `ell`, not online acceptance of the new configuration. Validate per-frame successive-scan correctness first, then sparse/warm starts and asynchronous execution; see [08](08_roadmap.md#a12-online-order).

## Reproduction commands

These check kernels and observed-cell geometry without rerunning the expensive full batch: `--noconftest` isolates these self-contained tests from the legacy ODP-dependent test fixtures.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -m pytest --noconftest -q ../fast-brt/tests/test_initializer_certificate.py \
  ../fast-brt/tests/test_upper_envelope.py ../fast-brt/tests/test_sparse_update.py \
  tests/test_observed_collision.py tests/test_a1_gap_certificates.py
```

Full solver/replay commands are in [07](07_reproduction_and_deployment.md#a12-reproduction); rectangle sparse commands are in [section 10](#sparse-validation).

## Contents

- [Objects and the two errors](#objects)
- [Discrete operator](#operator)
- [Max certificate](#certificate)
- [Complete min convergence](#convergence)
- [Local execution and current deployment](#local-execution)
- [Comparison with the time-indexed method](#time-indexed)
- [CFL, time and acceleration](#cfl)
- [Code and validation](#implementation)

<a id="objects"></a>
## 1. Objects and the two errors

| Symbol | Definition |
|---|---|
| $V_0$ | Actual offline canonical primitive; a finite-horizon cached table |
| $V_i$ | Placed/length-adapted instance queried from that table |
| $U_{\rm raw}=\min_iV_i$ | Raw cached union |
| $\ell$ | Level-set function of the frozen obstacle region; primary A1 uses the minimum of rectangle encodings |
| $U_c$ | Terminal-capped union with the prescribed XY boundary |
| $B$ | Initializer accepted by the full supersolution certificate |
| $W^k$ | Joint descending iterate starting from $B$ |
| $J_h$ | Stationary limit of the same discrete problem from $\ell$ |

$J_h$ refers to a specific grid, operator, terminal and boundary, not an analytical physical-obstacle BRT. Primary A1 freezes ideal-face placed rectangles; the separate detection follow-up freezes rectangles from one scan. Changing geometry or boundary changes the problem and therefore its $J_h$.

Two errors can coexist. Joint avoidance may require incompatible single-face controls, making the minimum optimistic near a leaking corner. Separately, discretization/transfer/boundary mismatch can put cached values below $J_h$. Downward-only updates cannot raise those underestimated values. A positive $U_{\rm raw}$ is not itself a defect; the necessary ordering is $J_h\leq U_c\leq\ell$, not $U_c\leq0$.

Length shifts and pose changes are exact identities for compatible continuous values. Finite tables queried on a different grid do not automatically inherit the discrete ordering. Same spacing alone is insufficient: origin, orientation, heading/speed nodes, operator, horizon and boundary all matter. The proof below keeps the actual cache as initializer and certifies its corrected bound without querying $J_h$.

The A1.1 occupied-cell comparison computes `ell` directly from observed occupied squares inflated by the robot footprint, while retaining the actual cached `V₀` initializer. `ell` need not be an exact Euclidean signed distance; the new problem still requires its own initializer certificate. See [the two calculation paths](experiment_a1_1_detection.md#observed-collision-target).

<a id="operator"></a>
## 2. The discrete propagation operator

Arrays use $(x,y,v,\theta)$, with a singleton speed axis for Burger. On a finite rectangular XY grid, fix $b=\ell|_{\partial\Omega}$, use periodic heading, and substitute the current node for an unavailable speed neighbor. The latter implements the constrained speed control choice; it is not a sign-dependent ghost extrapolation.

For the validated first-order stencil:

$$
\begin{aligned}
S_h(W)_j={}&q_0W_j+q_xW_{j_x}+q_yW_{j_y}\\
&+q_\theta\max(W_{j_{\theta-}},W_{j_{\theta+}})
+q_v\max(W_{j_{v-}},W_{j_{v+}}),\\
q_x={}&\Delta\tau|v\cos\theta|/h_x,\quad
q_y=\Delta\tau|v\sin\theta|/h_y,\\
q_\theta={}&\Delta\tau\omega_{\max}/h_\theta,\quad
q_v=\Delta\tau a_{\max}/h_v,\\
q_0={}&1-q_x-q_y-q_\theta-q_v\geq0.
\end{aligned}
$$

Spatial neighbors follow the signs of $v\cos\theta$ and $v\sin\theta$; Burger has $q_v=0$. With valid CFL weights this is a continuous, order-preserving max of convex combinations. Boundary nodes are held fixed. Define

$$
F_\ell(W)=\min\{\ell,S_h(W)\},\qquad
G_\ell(W)=\min\{W,F_\ell(W)\}.
$$

$F_\ell$ is the terminal-capped BRT step. $G_\ell$ additionally forbids increases. A fixed point of $G_\ell$ only implies $W\leq F_\ell(W)$; it need not be a fixed point of $F_\ell$.

The terminal-start iterates $Z^0=\ell$, $Z^{k+1}=F_\ell(Z^k)$ decrease. They are bounded below, for example by the minimum terminal value under this convex stencil and common terminal boundary. Continuity therefore gives a limit $J_h$ with $F_\ell(J_h)=J_h$.

<a id="certificate"></a>
## 3. Reference-free max initializer certificate

### 3.1 Comparison result and its assumptions

Assume the finite domain and stencil above, nonnegative weights, common fixed boundary, and **strictly positive speed at every node**. If

$$
B\leq\ell,\qquad B|_{\partial\Omega}=b,\qquad F_\ell(B)\leq B,
$$

then $J_h\leq B\leq\ell$.

**Proof.** Suppose $d=\max_j(J_{h,j}-B_j)>0$. A maximizing node is interior. There $B_j<J_{h,j}\leq\ell_j$, so $F_\ell(B)_j\leq B_j$ requires $S_h(B)_j\leq B_j$. Also $J_{h,j}\leq S_h(J_h)_j$. Convex weights and the max inequality give

$$
d\leq S_h(J_h)_j-S_h(B)_j\leq d.
$$

Equality forces every positive-weight spatial neighbor to attain the same difference $d$. Positive speed guarantees a nonzero spatial branch. Following that branch at fixed heading/speed keeps its weight and direction unchanged and eventually reaches the XY boundary. The difference there is zero, a contradiction.

This is a discrete maximum principle, not an assertion that every continuous controlled trajectory exits the domain. Normal-QBot with a zero-speed node is outside this proof; the certificate implementation rejects that case. Different stencils or boundary rules need their own comparison argument.

### 3.2 Constructing and accepting the bound

Initialize $U_c=\min(U_{\rm raw},\ell)$ in the interior and assign the common boundary. Then

$$
B^0=U_c,\qquad
B^{k+1}=\min\{\ell,\max(B^k,F_\uparrow(B^k))\}.
$$

$F_\uparrow$ is an outward-rounded upper enclosure of $F_\ell$ for the stored coefficients. The implementation rounds every stencil subtraction, nonnegative multiplication and addition upward, disables fast-math, and requires a strict monotone CFL margin. Min/max preserve the enclosure. The iteration keeps $U_c\leq B^k\leq\ell$.

**Intermediate iterates are not certified.** Accept only after a complete interior check establishes

$$
\max_j[F_\uparrow(B)_j-B_j]_+=0
\quad\text{and}\quad \mathrm{violating\_nodes}=0.
$$

This supplies $F_\ell(B)\leq B$, so the comparison proof applies without any reference field. A positive residual, even $10^{-10}$, does not pass this exact inequality check. There is no guarantee of finite termination or an online time budget.

The arithmetic enclosure concerns the real-arithmetic operator with stored floating-point coefficients and sampled terminals. It does not certify trigonometric sampling, cached-table accuracy, detection coverage or the continuous physical BRT. Also $B\geq J_h$ can leave unsafe nodes positive: an initializer certificate is not a final safety certificate.

<a id="convergence"></a>
<a id="134-the-stationary-local-update"></a>
## 4. Complete min convergence after certification

More generally, let $F_\ell$ be continuous and order preserving on a common finite grid/boundary, with bounded terminal-start iterates. If $J_h\leq B\leq\ell$, then

$$
W^0=B,\qquad W^{k+1}=G_\ell(W^k)
\quad\Longrightarrow\quad W^k\to J_h.
$$

**Proof.** By induction,

$$
J_h\leq W^{k+1}\leq W^k,\qquad W^k\leq Z^k.
$$

The lower bound follows from $F_\ell(J_h)=J_h$ and monotonicity. For the upper bound,

$$
W^{k+1}\leq F_\ell(W^k)\leq F_\ell(Z^k)=Z^{k+1}.
$$

Thus $J_h\leq W^k\leq Z^k\to J_h$. The max certificate supplies the prerequisite; it does not replace descending joint propagation.

A useful diagnostic construction uses $V_i=F_i^{N_i}(\ell_i)$ under the same propagation and common boundary, where $F_i(W)=\min(\ell_i,S_h(W))$. Induction gives $J_h\leq V_i\leq\ell_i$, hence $J_h\leq\min_iV_i\leq\ell$. This explains earlier direct single-face controls. They are **not** the cached initializer used by the current method; arbitrary resampling of actual $V_0$ does not inherit their proof.

<a id="local-execution"></a>
## 5. Local execution and current deployment

### 5.1 Conditions for replacing complete sweeps

Sparse/active-set execution must detect every initially pending update and revisit all stencil dependencies affected by a committed change. Fair revisiting and correct limiting residuals are needed for convergence; an exact synchronous match additionally requires preserving the Jacobi read/commit semantics. A positive activation tolerance or a hard iteration cap changes the finite result.

Truncating the spatial domain is a separate approximation. A finite window must cover relevant dependencies and impose a boundary compatible with the target problem. Increasing padding may improve agreement but does not by itself prove equivalence to the full domain. Changing geometry requires a new bound/certificate or a justified transfer of the old one.

### 5.2 What the navigation code currently does

| Component | Current behavior | What remains unproved |
|---|---|---|
| Initializer | Fresh cached union, terminal cap before frozen masks/bounds | Lower ordering to the target $J_h$ |
| Candidates/windows | Face pairs, grouping, padding, usable inset | Exhaustive joint-interaction coverage |
| Seeds | Geometric interaction bands, prior activity as priority | Complete initial dependency coverage |
| Frozen nodes | Obstacle interiors and outer XY layers | Equivalence to complete interior updates |
| Stopping | Full unfrozen-grid downward residual and reactivation | Full fixed point and initializer certificate |
| Publication | `sync`, modeled `delayed`, or real `thread` | Field validity under changing geometry/latency |

The certified max stage is presently a separate offline baseline, **not enabled inside `SceneFilter`**. The production 4D default remains `corner_speed_boundary="legacy"`; opt-in `"constrained"` replaces the speed stencil but does not replace XY boundary treatment, initializer certification or window selection.

```python
from nav_core.safety import make_filter

gate = make_filter(profile, "hj_cbf", v0, corners=True,
                   corner_speed_boundary="constrained")
```

The constrained option requires maximizing controls and speed-grid endpoints matching dynamics limits. Unknown defaults to free, with historical study configurations preserved separately.

### 5.3 Residuals and stopping

On unfrozen nodes, distinguish

$$
r_-(W)=\max_j[W_j-F_\ell(W)_j]_+,\qquad
r_+(W)=\max_j[F_\ell(W)_j-W_j]_+.
$$

The current online closure checks the downward residual $r_-$ using the solve's fixed operator/bounds. Queue exhaustion triggers a full scan; violations reactivate nodes within one total sweep budget. The historical first pass is retained, while default closure commits only above-threshold changes so every closure write triggers dependent checks. `converged=True` describes that downward tolerance on unfrozen nodes, not $r_+=0$ or the max certificate.

A small residual is not a value-error bound without further comparison/rate information. A1 records full $F$ residuals, upper/lower reference brackets, value differences and sign counts independently. The detection follow-up's practical $10^{-3}$ criterion does not relax the strict max certificate.

<a id="time-indexed"></a>
## 6. Why the method differs from Chong's time-indexed update

The original time-indexed approach reconstructs face-composed fields $U^n$ at successive look-back times. In our BRT adaptation, an active region reads the previous corrected slice; outside it the prescribed reconstructed slice is used:

$$
Y_j^{n+1}=\begin{cases}
F_\ell(Y^n)_j,&j\in\mathcal R_n,\\
U_j^{n+1},&j\notin\mathcal R_n.
\end{cases}
$$

The terminal cap is our avoidance-BRT adaptation. Recovering a prescribed finite horizon requires the time history and compatible active-region rules. See [12](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/12_local_update_brt.md).

Our cached asset contains one exported slice. We therefore seek a stationary discrete solution through numerical sweeps, using a certified initializer when validating correctness. The sweep index is not a recovered offline time index. The stationary unsafe set can exceed the primitive export-horizon set without contradicting the length identity. The old unqualified assumption that every placed table is already an exact single-face fixed point has been replaced by explicit operator/boundary/order conditions.

<a id="cfl"></a>
## 7. CFL, model time and acceleration

CFL means **Courant–Friedrichs–Lewy condition**. The current global step uses

$$
\Delta\tau=\frac{0.8}{v_{\max}/h_x+v_{\max}/h_y+
\omega_{\max}/h_\theta+a_{\max}/h_v}.
$$

Omit acceleration in 3D. This is PDE pseudo-time, not solver wall time or the control period. Physical time divided by the profile's time unit is model time. `sync`/`thread` determine execution/publication, not the CFL rule.

Local CFL uses state-dependent motion rates in place of global XY bounds. It remains an opt-in research method: identical algebraic stationary inequalities do not establish identical finite-tolerance fields, active sets or interpolated control decisions. A lossless acceleration claim needs matched operators/boundaries and full-field, zero-set, residual and paired control checks. Keep global CFL as the comparison baseline; preserve [Local CFL evidence](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/25_solver_decision.md) and discuss a provable sparse implementation before switching defaults.

<a id="implementation"></a>
## 8. Code, evidence and next step

| Responsibility | Code / evidence |
|---|---|
| Common discrete operator | [theory_reference.py](../fast-brt/fast_brt/theory_reference.py) |
| Upward certificate | [initializer_certificate.py](../fast-brt/fast_brt/initializer_certificate.py), [upper_envelope.py](../fast-brt/fast_brt/upper_envelope.py) |
| Frozen detection runner | [a_detection_certificate.py](../nav_core/benchmarks/a_detection_certificate.py) |
| Online window solver | [corner.py](../fast-brt/fast_brt/corner.py), [corner_numba.py](../fast-brt/fast_brt/corner_numba.py) |
| Online orchestration | [scene.py](../nav_core/nav_core/safety/scene.py) |
| Candidate/seed examples | [46](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/46_candidate_windows.md) |
| Terminal-cap / stopping fixes | [47](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/47_deployment_correctness.md), [48](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/48_stopping_reactivation.md) |

From the repository root, focused kernel verification is:

```bash
PYTHONPATH=fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  fast-brt/tests/test_theory_reference.py \
  fast-brt/tests/test_initializer_certificate.py \
  fast-brt/tests/test_upper_envelope.py \
  fast-brt/tests/test_reactivation.py fast-brt/tests/test_speed_boundary.py
```

The occupied-cell A1.1 baseline now passes all 32 strict checks. First validate continuous observations/map revisions on a fixed query-covering grid; then restore sparse/warm starts, asynchronous publication and moving windows/controller integration against matched complete-grid baselines. See [A1.2 order](08_roadmap.md#a12-online-order). Keep `epsilon=adaptive` as a research idea, not a substitute for these conditions. Historical primitive/grid controls and the cold-envelope alternative remain in the [A1 investigation in Git history](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md).

<a id="sparse-execution"></a>
## 9. A1.2: restoring online computation with sparse and batched execution

The opt-in [sparse backend](../fast-brt/fast_brt/sparse_update.py) runs the same frozen-domain A1 operators. It is not yet wired into `SceneFilter`, and introduces no spatial window, geometry revision, publication deadline or controller change. Actual cached $V_0$, terminal cap, prescribed XY boundary, constrained speed stencil and global CFL remain unchanged.

The first comparison separates full max + sparse min from sparse max + sparse min. If the two max stages produce identical certified $B$, one descending run validates both compositions. Full sweeps remain the baseline. `batch_sweeps` counts ordinary Jacobi microsteps; the total budget still counts those microsteps, not batches.

- A compact index list replaces scanning every grid node to find active nodes.
- Every committed change, including changes below the stopping tolerance, activates its reverse stencil dependencies. There is no positive activation threshold. XY edges follow reverse advection, theta wraps, and speed endpoints retain constrained neighbors.
- A generation-stamped membership array deduplicates queue insertions without clearing a full mask every sweep.
- Dense fallback avoids constructing large lists. The exploratory max/min thresholds are 0.5/0.1 of interior states; the lower min threshold was selected after the Burger pilot showed queue overhead could exceed saved stencil work. These are scheduling parameters, not new PDE coefficients or navigation defaults.
- Every microstep reads the previous field before committing changes. Max proposals retain outward rounding and the strict full-domain certificate. Min stopping retains a full-domain residual check; a failed audit reactivates computation within the original total budget.

### Several updates per batch

For a batch of $K$ microsteps, expand the next-step active set by another $K-1$ reverse-dependency layers before execution. Evaluate that fixed enlarged set with Jacobi reads/commits at each microstep. No node outside it can acquire a new dependency change before the batch ends. The final microstep's changed nodes seed the next batch. This preserves the original numerical sequence, unlike repeatedly updating isolated nodes against frozen neighbors.

The halo includes heading and speed, not only XY. Batching reduces queue rebuilds but may increase PDE evaluations or trigger dense fallback; larger $K$ is not automatically faster. It neither increases the CFL timestep nor grants more wall time within a control period. Kernel tests compare prefixes for $K=1,2,4,8$, periodic/state-boundary propagation, capped failures and complete certification/descent.

Initial optimized Burger A09/A15 pilots were elementwise identical to full max/min. With the same 0.5 dense threshold for both stages, total speedups were about 1.26–1.37×; sparse min alone was slower. A separate 0.1 min-threshold pilot brought min time close to full-sweep time. These are exploratory measurements under concurrent machine load, not real-time latency guarantees. The 32-case run uses max/min thresholds 0.5/0.1 and `batch_sweeps=1`; unfinished cases are not passes.

See [A1 execution validation](03_local_update.md#sparse-validation) for current results, commands and the distinction between scheduling equivalence and fixed-point convergence.

Raw pilot records: [Burger A09](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/pilot/burger_A09.json) · [Burger A15](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/pilot/burger_A15.json) · [min-stage density control](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/pilot/density_pilot.json)。

<a id="sparse-validation"></a>
## 10. A1.2: sparse-execution validation on frozen rectangle-ell problems

This follow-up reconstructs detection and actual cached V₀ and requires the raw/terminal-capped union, terminal and observed-map hashes to match the original records. It compares full and sparse max/min fields over **all interior states**, without solving a new physical/reference PDE. Original detection-baseline artifacts and strict/practical acceptance flags remain untouched.

Scheduling acceptance requires elementwise equal max/min fields (`max_abs=0`, zero sign differences), a strict max certificate, identical descending sweep counts and matching convergence flags at the same budget. A11 may match the 30,000-sweep baseline exactly while both remain unconverged: that passes the execution comparison, not a new fixed-point theorem test.

The runner records setup, kernel, queue and final-audit wall times, stencil evaluations, dense sweeps and batching. It warms Numba before timing and preserves source/asset/input signatures plus baseline arrays for compatible resumes. Full-budget cases use the original 1e-11 descending tolerance and 30,000-sweep cap. Timings are exploratory paired measurements under the recorded worker concurrency.

<!-- SPARSE_EXECUTION_STATUS_START -->
**Sparse scheduling: 32/32 complete; 32/32 pass the execution-equivalence comparison.** Pending cases are not passes; this does not change the detection baseline fixed-point convergence flags.

| Dynamics | Completed / 16 | Median max speedup | Median min speedup | Median total speedup | Median max / min work ratio |
|---|---:|---:|---:|---:|---:|
| Burger | 16 | 1.72× | 0.98× | 1.47× | 0.335 / 0.924 |
| forward-only QBot | 16 | 1.71× | 1.03× | 1.29× | 0.202 / 0.716 |

Speedup > 1 is faster; work ratio < 1 means fewer stencil evaluations. Timings exclude JIT and include setup/queue/final audit, under the recorded concurrency; they are not isolated-core latency guarantees.

[Execution summary](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/summary.json)

![Sparse execution comparison](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/scheduling.png)
<!-- SPARSE_EXECUTION_STATUS_END -->

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python

# All 32 frozen cases; a separate output directory, no original A1 overwrite.
$PY -m benchmarks.a_sparse_update --workers 4 --batches 1 \
  --dense-fraction 0.5 --min-dense-fraction 0.1 \
  --out outputs/a1_sparse_full32
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32
# In a separate terminal while the run is active: publish completed cases and update EN/ZH status.
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32 --watch

# Separate batching comparison; settings/source signatures prevent mixed resumes.
$PY -m benchmarks.a_sparse_update --cases burger_A09 burger_A15 qbot_forward_A04 \
  --workers 1 --batches 1 2 4 --dense-fraction 0.5 --min-dense-fraction 0.5 \
  --out outputs/a1_sparse_batching
```
