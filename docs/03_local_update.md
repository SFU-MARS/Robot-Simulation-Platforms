# 03 Local update: from a primitive union to the joint-obstacle BRT

Updated: 2026-12-26.

**We retain offline `V₀` and use HJ PDE updates to resolve shared-control interactions at leaking corners.** First form the cached union, use max iteration to obtain a valid initializer, then descend with min iteration toward the specified discrete $J_h$.

![Method flow](figures/local_update_flow.png)

<details>
<summary>Diagram source (Mermaid)</summary>

```mermaid
flowchart TD
  A["Actual cached V0: length reuse + placement"] --> U["Primitive union: U_raw = min_i V_i"]
  E["Fix ell, update grid, operator and boundary"] --> C
  U --> C["Set min(U_raw, ell) and common boundary → U_c"]
  C --> B["Max iteration: raise values where needed, never above ell"]
  B --> Q{"Full initializer check: F_up(B) ≤ B?"}
  Q -->|No| B
  Q -->|Yes| I["J_h ≤ B ≤ ell; initialize W = B"]
  I --> M["Min iteration: HJ step, then min(W, ell, PDE step)"]
  M --> R{"Full residual / convergence check"}
  R -->|Continue| M
  R -->|Pass| O["Updated field for this discrete problem"]
```

Redraw the PNG without a Mermaid plugin or PDE solve:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python nav_core/scripts/plot_primitive_geometry.py
```

</details>

This is the complete-solve correctness path, not a finite-time guarantee for max certification. Sparse nodes, finite windows and publication timing are subsequent implementation choices; they cannot remove initializer/boundary requirements. Settings and outcomes belong in [A1.0](04.0_experiment_a1.0.md) / [A1.1](04.1_experiment_a1.1.md).

<a id="objects"></a>
## 1. Start with the union: which initialization condition is needed?

### 1.1 Why is the union not already the joint BRT?

Query actual cached primitives for each face and form

$$
U_{\rm raw}(z)=\min_iV_i(z).
$$

Each $V_i$ describes avoidance of one face. Controls that avoid different faces may conflict: turning right for one and left for another does not supply a common safe control. Joint PDE propagation resolves this leaking-corner interaction.

A separate issue is that finite cache precision, grid transfer, rotation/interpolation and boundary differences can put some cached values **below** the intended $J_h$. Descending-only updates cannot raise them; arbitrary cached unions therefore need an initialization check.

### 1.2 What are ell and J_h?

`ell<=0` defines the obstacle region, with positive values outside. It can encode rectangles or occupied cells plus footprint and need not be exact Euclidean signed distance. $J_h$ is the stationary discrete limit obtained from `ell` with a fixed grid, operator and boundary. Changing these inputs changes the problem; it is not an analytic physical-scene BRT.

### 1.3 The squeeze argument requires J_h ≤ B ≤ ell

$$
J_h\leq B\leq\ell.
$$

The upper bound is obtained by setting interior values

$$
U_c=\min(U_{\rm raw},\ell)
$$

and assigning the common XY boundary $b=\ell|_{\partial\Omega}$. Earlier prose called this a **cap**: it only limits the initializer from above by `ell`. **This is a min operation, not max iteration, and does not establish $J_h\leq U_c$.** The next stage establishes that lower bound without reading an unknown reference.

<a id="certificate"></a>
## 2. Max iteration: construct a valid initializer

### 2.1 A single update F

Let $S_h(W)$ be one discrete HJ propagation step on the array; §3 gives its stencil. The BRT step is

$$
F_\ell(W)=\min\{\ell,S_h(W)\}.
$$

The initializer check uses an upward-rounded enclosure $F_\uparrow$, with $F_\ell(W)\leq F_\uparrow(W)$ for the stored-coefficient operator, preventing roundoff from falsely accepting the inequality.

### 2.2 Which values are raised?

Starting at $B^0=U_c$, update the full interior:

$$
B^{k+1}=\min\{\ell,\max(B^k,F_\uparrow(B^k))\}.
$$

Where `F_up(B)>B`, raise the value; elsewhere keep it. The outer minimum keeps it below `ell`. No preselection of locations with $U<J_h$ and no reference input are required.

**Performing max iterations is not itself acceptance.** Accept only after every interior node satisfies

$$
F_\uparrow(B)\leq B,
$$

recorded as `positive_residual=0` and `violating_nodes=0`. Even a small positive violation fails this strict check. Finite completion within an online budget is not guaranteed.

An initial check can certify the field with zero max sweeps. Otherwise each sweep reads a common old field and can stop when no node rises. At the sweep limit the full check still decides acceptance. This original max starts from the capped primitive union. The Split repair in §4 starts from the ordinary descent result and uses the shifted operator.

### 2.3 Why is the check sufficient?

For the finite-domain stencil in §3, nonnegative weights, common fixed boundary and **strictly positive speed at every node**,

$$
B\leq\ell,\quad B|_{\partial\Omega}=b,\quad F_\ell(B)\leq B
\quad\Longrightarrow\quad J_h\leq B\leq\ell.
$$

Since $F_\ell(B)\leq F_\uparrow(B)\leq B$, the computable check supplies this premise. This is an **initializer certificate**, not a detection-coverage or final safety certificate: $B\geq J_h$ may still leave unsafe states positive. Min updating remains necessary. The proof excludes normal-QBot with zero-speed nodes; the implementation rejects that case. See §4 for the argument.

**Check the max-certificate kernels:**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  ../fast-brt/tests/test_initializer_certificate.py ../fast-brt/tests/test_upper_envelope.py
```

These self-contained tests do not require legacy ODP fixtures, hence `--noconftest`.

<a id="operator"></a>
## 3. HJ propagation and descending min iteration

### 3.1 What does S_h(W) actually do?

It updates values from neighboring states and the robot dynamics; it does not move obstacles or repeat placement. Array order is `(x,y,v,theta)`, with singleton speed for Burger. The first-order stencil is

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

Spatial neighbors follow the signs of `v*cos(theta)` and `v*sin(theta)`; heading/speed maxima represent avoidance control choices. Burger has $q_v=0$. Heading is periodic. Missing speed-endpoint neighbors use the current node, constraining controls at the limits rather than using sign-dependent speed ghosts.

XY boundary values remain $b=\ell|_{\partial\Omega}$. Nonnegative weights make this operator continuous and order preserving: $A\leq B$ implies $S_h(A)\leq S_h(B)$. This is not a statement about every numerical scheme.

### 3.2 Descend from valid B

Set $W^0=B$ and update all interior nodes:

$$
W^{k+1}=\min\{W^k,F_\ell(W^k)\}
       =\min\{W^k,\ell,S_h(W^k)\}.
$$

This propagates joint interactions. Valid initialization preserves $J_h\leq W^{k+1}\leq W^k$, and the limit is the same problem's $J_h$. **Max establishes the initializer condition; min completes the joint BRT update.**

### 3.3 Stopping

The theorem concerns the limit; implementations stop finitely. Record full-$F$ residual, reference bracket, value discrepancy and sign differences separately. A small residual is not automatically a small value error; no remaining downward changes is not a full fixed-point check.

With $[x]_+=\max(x,0)$,

$$
r_-(W)=\max_j[W_j-F_\ell(W)_j]_+,\qquad
r_+(W)=\max_j[F_\ell(W)_j-W_j]_+.
$$

Descending-only stopping can inspect only $r_-$. A full-$F$ check must also see $r_+$. Concrete tolerances and solve commands belong in [A1.0 acceptance](04.0_experiment_a1.0.md#acceptance).

<a id="convergence"></a>
<a id="134-the-stationary-local-update"></a>
## 4. Proof: establish the bound, then squeeze the iterates

### 4.1 Why does the initializer check imply J_h ≤ B?

Under the positive-speed finite-domain assumptions above:

**Proof.** Suppose $d=\max_j(J_{h,j}-B_j)>0$. A maximizing node is interior. There $B_j<J_{h,j}\leq\ell_j$, so $F_\ell(B)_j\leq B_j$ requires $S_h(B)_j\leq B_j$. Also $J_{h,j}\leq S_h(J_h)_j$. Convex weights and the max inequality give

$$
d\leq S_h(J_h)_j-S_h(B)_j\leq d.
$$

Equality forces every positive-weight spatial neighbor to attain the same difference $d$. Positive speed guarantees a nonzero spatial branch. Following that branch at fixed heading/speed keeps its weight and direction unchanged and eventually reaches the XY boundary. The difference there is zero, a contradiction.

This is a discrete maximum principle, not an assertion that every continuous controlled trajectory exits the domain. Normal-QBot with a zero-speed node is outside this proof; the certificate implementation rejects that case. Different stencils or boundary rules need their own comparison argument.

### 4.2 Why does valid initialization reach the same J_h?

Let $Z^0=\ell$, $Z^{k+1}=F_\ell(Z^k)$. With common fixed boundary these iterates decrease and are bounded below, for example by the minimum terminal value. Continuity gives a limit $J_h$ satisfying $F_\ell(J_h)=J_h$.

More generally, continuity, order preservation, bounded terminal-start iterates on the common finite grid and $J_h\leq B\leq\ell$ suffice for $W^k\to J_h$:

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

<a id="primitive-union-order"></a>
### 4.2a When does the primitive union inherit the ordering?

**Proposition (exact arithmetic).** Use one finite grid, the same dynamics, time step, CFL, and order-preserving propagation $S_h$ for every face and the joint problem. Fold fixed boundary data into the arrays. Write $F_i(W)=\min\{\ell_i,S_h(W)\}$ and $F(W)=\min\{\ell,S_h(W)\}$ on interior nodes, with their respective fixed XY values on the boundary. Assume $\ell=\min_i\ell_i$ pointwise and $b=\min_i b_i$ on the boundary. A common prescribed boundary also satisfies this rule. Assume the terminal-start sequences have finite limits.

Let $V_i^0=\ell_i$, $V_i^{n+1}=F_i(V_i^n)$, $Z^0=\ell$, $Z^{n+1}=F(Z^n)$, $J_h=\lim_n Z^n$. For any per-face budgets $N_i\in\{0,1,\ldots,\infty\}$, set $V_i=V_i^{N_i}$, with infinity denoting the terminal-start limit. Then

$$
\boxed{J_h\le U:=\min_i V_i\le\ell,\qquad F(U)\le U.}
$$

**Proof.** Both sequences decrease from their respective terminal fields by the cap and monotonicity. For each $i$, $Z^0\le V_i^0$. If $Z^n\le V_i^n$, then
$$
Z^{n+1}=F(Z^n)\le F(V_i^n)\le F_i(V_i^n)=V_i^{n+1}.
$$
The second inequality uses $\ell\le\ell_i$ and $b\le b_i$. Hence $J_h\le Z^{N_i}\le V_i^{N_i}\le\ell_i$ for each finite budget, and taking limits covers infinite budgets. Taking the pointwise minimum proves the ordering. Also $F_i(V_i)\le V_i$ by descent (by continuity at the limit). Since $U\le V_i$,
$$
F(U)\le F(V_i)\le F_i(V_i)\le V_i\quad\text{for every } i.
$$
Taking the minimum again gives $F(U)\le U$. This last argument also works for arbitrary capped single-face supersolutions. In that extension use the comparison principle in §4.1 to infer $J_h\le U$.

**Interpretation.** For a single face at the stationary limit, $U=J_h$. With several faces, $J_h<U$ can occur because one control must avoid every face. This gap can include $J_h\le0<U$ even with perfect primitives. It calls for descending joint propagation. The ordering above needs no upward initialization in exact arithmetic. A floating-point implementation still needs an enclosure or an audit appropriate to its operator.

A continuous single-face solution, a transferred table from a different grid, or a higher-order ODP solve does not automatically have this property for the target $F$. With occupied cells plus footprint defining $\ell$, first verify the terminal relation. If only $\ell\le\min_i\ell_i$ holds and $b\le\min_i b_i$, the lower-bound argument survives. Clip by $\ell$ and impose $b$ to recover the upper cap and boundary. No such inference is available for unordered targets. [Single-face ODP controls](01_primitive.md#odp13-native) test this distinction.

**Exact continuous values can fail this discrete test.** The [arc construction](01_primitive.md#burger-arcs) gives an example at $(0,0.9,-\pi/2)$ on the $241^2\times60$ Burger grid. For $M=B+0.5$, the center has $M_0<0.411$, the forward neighbor $M_y>0.361$, and a heading neighbor $M_{\theta+}>0.530$. Hence $(S_h(B)-B)/\Delta\tau>-1+0.119(30/\pi)>0$, and $\ell>B$ there. [Page 9](../nav_core/benchmarks/results/experiment_a/primitive_encoding/primitive_theory.pdf) derives the bounds in real arithmetic. A positive residual alone cannot establish $J_h>B$. A [separate fixed-boundary full solve](../nav_core/benchmarks/results/experiment_a/primitive_encoding/stencil.json) gave $+0.084486$ at that node versus continuous $-0.089037$. The [native ODP one-step test](../nav_core/benchmarks/results/experiment_a/primitive_encoding/probe.json) also shows that medium can reverse input ordering. Keep the comparison proof specific to its stencil.

### 4.3 What does the floating-point check enclose?

`F_up` rounds stencil subtractions, nonnegative products and additions upward, disables fast-math and requires a strict CFL margin. Min/max preserve the enclosure. It concerns the operator defined by **stored coefficients and sampled ell**, not trig sampling, cache accuracy or physical geometry. Different stencils/boundaries require their own comparison argument.

<a id="certificate-reuse"></a>
### 4.4 Can added obstacles avoid the next max iteration?

**Yes, provided the previous final field still passes a certificate.** Being close to a numerical reference is insufficient. Keep the grid, $S_h$, and boundary rule fixed. Only add occupied cells, so $\ell_{\rm new}\leq\ell_{\rm old}$ over the entire array; check this relation rather than assume observations are monotone.

Let the previous field $C$ satisfy $C\leq\ell_{\rm old}$ and $F_{\rm old}(C)\leq C$. Set

$$
U=\min(C,\ell_{\rm new}).
$$

This also sets the new XY boundary. Since $U\leq C$ and $S_h$ is order preserving,

$$
F_{\rm new}(U)\leq F_{\rm new}(C)
\leq F_{\rm old}(C)\leq C,
\qquad F_{\rm new}(U)\leq\ell_{\rm new}.
$$

Hence $F_{\rm new}(U)\leq U$. **The initializer inherits the certificate without max iteration; min iteration must still propagate the added obstacles' influence.** Deletions do not satisfy this argument and require recertification.

Descent must retain the certificate. In exact arithmetic, $F(W)\leq W$ and $W^+=F(W)$ imply $F(W^+)\leq F(W)=W^+$. This holds at every step, without requiring an exact fixed point first.

**Floating-point arithmetic creates an implementation gap.** The previous max stage checked an upward-rounded proposal, while min used ordinary rounding. Its output can have a tiny positive residual and fail the strict check. Instead of discarding that residual, the opt-in `CertificateOperator` preserves the certificate during descent. Historical A1 and production navigation kernels remain unchanged.

Fix a lower bound $L$ below every field and terminal value throughout reuse. Since the weights sum to one, the same §3.1 stencil can be written

$$
S_h(W)_j=L+q_0(W_j-L)+q_x(W_{j_x}-L)+q_y(W_{j_y}-L)
+q_\theta(\max W_\theta-L)+q_v(\max W_v-L).
$$

Every parenthesized term is nonnegative. Compute an upward-rounded bound for $q_0=1-q_x-q_y-q_\theta-q_v$ and round each subtraction, product and addition upward. The resulting $\widehat S_L$ both bounds the same stored-coefficient $S_h$ and is monotone in floating-point arithmetic. Define $T_{\ell,L}(W)=\min(\ell,\widehat S_L(W))$ and use it for both checking and descent:

$$
T_{\ell,L}(W)\leq W,\qquad
W^+=\min(W,T_{\ell,L}(W)).
$$

The inheritance and descent arguments apply to this $T$ without ignoring any positive residual. $L$ is a fixed numerical lower bound, not obstacle padding or an adjustment to $\ell$. Changes to $L$, grid, operator or boundary rules invalidate automatic inheritance. The prototype copies the operator, checks its coefficient contract, and retains full pre/post inheritance audits in measured timings.

This path encloses the original stencil in floating-point arithmetic. **It does not promise bitwise equality with legacy ordinary-rounded iterates or identify its rounded fixed point with exact $J_h$.** Independently check the original-$F$ residual, same-problem reference value discrepancy and sign differences. Bitwise equality is required between full and sparse execution of the new operator. Settings, one-time conversion costs and timing results are in [08 §2.6](08_roadmap.md#a12-certificate-reuse).

```bash
cd fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q tests/test_certificate_reuse.py
```

<a id="a12-candidate"></a>
### 4.5 What repair guarantees and what an ordinary candidate can establish

For an addition, keep the same shifted operator $T=T_{\ell,L}$ throughout repair. Let $X$ be the ordinary candidate and $R$ the stable result of $Y\gets\max(Y,T(Y))$ from $X$. If $R_i>X_i$, the last increase set $R_i=T_i(Y)$ at some $Y\le R$. Monotonicity and certification force $R_i=T_i(R)$. On untouched nodes $R_i=X_i$ and $T_i(R)\ge T_i(X)$. Hence

$$
r_-^T(R)=\max_i[R_i-T_i(R)]_+\le r_-^T(X).
$$

The first strict min step from $R$ has maximum decrement $r_-^T(R)$. If this meets the step tolerance, the loop can stop after one sweep subject to the final full audit. Certification alone gives no such bound. The regression test starts from a certified terminal field with a single low cell and shows a change on sweep two. When $R$ is already certified, a separate a posteriori bound is $J_h-X\le R-X$. Obtaining this witness still requires repair.

**A bound using the ordinary iteration history.** Start at certified $B$. Assume finite binary64 round-to-nearest, gradual underflow, no contraction or reassociation, valid fixed boundary and nonnegative stored-coefficient stencil weights summing to one in the real operator (center by complement). Choose a power of two $M\ge\max(1,|L|,\|\ell\|_\infty)$ with $M\le 2^{1020}$. The terminal norm can be replaced by $\max(|L|,\max\ell)$ since $\ell\ge L$. Require the checked candidate $X\ge L$. Each ordinary min sweep only decreases values, so all iterates are bounded by $M$ in magnitude.

Write $u=2^{-53}$. For a fixed sweep input, each neighbor difference and each weighted difference in the ordinary stencil has magnitude at most $2M$, including after rounding. Exact partial sums of the center and weighted differences are convex combinations bounded by $M$. Each of at most four subtractions, four products and four additions incurs absolute rounding error at most $2uM$. Indeed, inductively the previous errors contribute at most $24uM<M$ to a partial sum, so even its perturbed pre-rounding magnitude stays below $2M$. Subsequent weights are at most one. Max selection and min caps introduce no arithmetic error. Thus the local discrepancy from the exact descending map $D(W)=\min(W,F_\ell(W))$ is at most $24uM$ per sweep.

Since $D$ is monotone, sup-norm nonexpansive and fixes $J_h$, induction from $B\ge J_h$ yields

$$
J_h-X\le 24nuM\,\mathbf 1
$$

after $n$ ordinary Jacobi sweeps. A skipped node keeps its preceding bound. With an initial one-sided deficit $\varepsilon_0$, add it to the right side. Pure additions and clipping preserve that input bound under the same grid and operator since $J_{\rm new}\le J_{\rm old}$. The estimate controls undershoot only. It gives no upper error or general sign guarantee. In particular it cannot justify declaring a positive candidate safe. In §2.9 of the roadmap it is a diagnostic only. The code retains strict repair and the original publication gate.

**Why a residual alone is difficult.** For the same positive-speed stencil set $m=\max(n_x,n_y)-2$ and $\alpha=\min_{v,\theta}\max(q_x,q_y)>0$. For $e=(J_h-X)_+$ with zero boundary and $\delta=\|(F_\ell(X)-X)_+\|_\infty$, monotonicity of the cap and the max inequality give $e\le\delta\mathbf 1+Pe$ in the interior. Here $P$ is the nonnegative stencil choosing a neighbor of largest error for each control max, with boundary mass discarded. From any interior node at least $\alpha^m$ of the mass reaches the boundary in at most $m$ steps by repeatedly following the larger spatial weight at fixed speed and heading. Therefore $\|P^m\|_\infty\le1-\alpha^m$ and $\|e\|_\infty\le m\delta/\alpha^m$. The factor is enormous on the actual grids. This valid worst-case estimate gives no useful replacement for strict repair here.

<a id="local-execution"></a>
## 5. Requirements for local and online execution

### 5.1 Skipping nodes while retaining the same problem

Sparse/active-set execution must find every initial pending update and reactivate all dependencies of each committed change. Stepwise Jacobi equivalence additionally requires old-array reads and simultaneous commits. Positive activation tolerances and hard iteration caps change finite results.

Spatial windows truncate the domain and need dependency coverage and compatible boundaries. Padding may improve agreement without proving full-domain equivalence. Geometry changes also require re-establishing initialization conditions.

### 5.2 Current navigation versus the complete pipeline

| Part | Navigation behavior | Missing condition |
|---|---|---|
| Initialization | Fresh cached union, `min(U,ell)` | No certified max stage |
| Windows | Face pairing, grouping, padding, usable inset | No exhaustive interaction coverage |
| Seeds | Geometric bands; previous activity as priority | Not complete initial residual coverage |
| Frozen nodes | Obstacle interiors and outer XY layers | Not complete-interior execution |
| Stopping | Full unfrozen-window downward residual and reactivation | Not full fixed-point/max certification |
| Publication | `sync`, modeled `delayed`, actual `thread` | Version and field-age validation |

Certified max/min remains a separate complete-solve baseline, **not enabled in `SceneFilter`**. Production 4D still defaults to `corner_speed_boundary="legacy"`; `"constrained"` only changes the speed stencil, not initialization, XY boundaries or window selection.

```python
from nav_core.safety import make_filter

gate = make_filter(profile, "hj_cbf", v0, corners=True,
                   corner_speed_boundary="constrained")
```

The option requires maximizing controls and speed endpoints matching dynamics limits. Queue exhaustion triggers a full unfrozen-window scan and reactivation of downward violations. Its `converged=True` describes that check, not all conditions of the theorem.

<a id="sparse-execution"></a>
### 5.3 Can one scheduling step perform several PDE steps?

Yes, but isolated nodes cannot simply update repeatedly without propagating dependencies. Expand reverse dependencies from pending nodes; a batch of $K$ microsteps includes another $K-1$ layers, and each microstep retains Jacobi reads/commits. This reduces scheduling cost while preserving numerical propagation.

**Validate sparse/batched kernels:**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  ../fast-brt/tests/test_sparse_update.py
```

<a id="sparse-validation"></a>
Sparse settings, timings, figures and reproduction commands are in the [A1.1 execution comparison](04.1_experiment_a1.1.md#sparse-validation). Execution equivalence is not automatic acceptance of the new occupied-cell configuration or online navigation.

<a id="time-indexed"></a>
## 6. Difference from Chong's time-indexed method

Time-indexed updating requires reconstructed unions $U^n$ at successive look-back times. In our avoidance-BRT notation, active nodes read the previous corrected slice and exterior nodes use the corresponding reconstructed slice:

$$
Y_j^{n+1}=\begin{cases}
F_\ell(Y^n)_j,&j\in\mathcal R_n,\\
U_j^{n+1},&j\notin\mathcal R_n.
\end{cases}
$$

Here $F_\ell=\min(\ell,S_h)$ is the avoidance-BRT treatment. Recovering a specified finite horizon requires time history and compatible active-region/boundary rules.

Our cache contains one exported slice, so the complete update seeks a **stationary discrete solution**. Sweep index is not the offline time index. A larger stationary unsafe set than the export-horizon set does not contradict length reuse. Explicit initialization checks replace the assumption that every placed cache is already an exact single-face fixed point.

<a id="cfl"></a>
## 7. CFL, model time and wall time

CFL means **Courant–Friedrichs–Lewy condition**, here ensuring nonnegative stencil weights. The global step is

$$
\Delta\tau=\frac{0.8}{v_{\max}/h_x+v_{\max}/h_y+\omega_{\max}/h_\theta+a_{\max}/h_v}.
$$

Omit acceleration in 3D. This is PDE pseudo-time; model time is physical time divided by the profile time unit; wall time measures computation duration. `sync` waits for computation and `thread` runs it in the background; they are not CFL choices.

Local CFL uses state-dependent motion rates and remains a research option. Equal stationary algebraic inequalities do not eliminate finite-precision field/residual/control comparisons. Global CFL remains the baseline.

<a id="implementation"></a>
## 8. Code locations

| Function | Code |
|---|---|
| Complete discrete operator | [theory_reference.py](../fast-brt/fast_brt/theory_reference.py) |
| Max iteration / arithmetic enclosure | [initializer_certificate.py](../fast-brt/fast_brt/initializer_certificate.py), [upper_envelope.py](../fast-brt/fast_brt/upper_envelope.py) |
| Sparse scheduling | [sparse_update.py](../fast-brt/fast_brt/sparse_update.py) |
| Existing window solver | [corner.py](../fast-brt/fast_brt/corner.py), [corner_numba.py](../fast-brt/fast_brt/corner_numba.py) |
| Online orchestration | [scene.py](../nav_core/nav_core/safety/scene.py) |

See [08](08_roadmap.md#a12-online-order) for restoring online conditions. Keep theorem and current navigation implementation distinct; a finite experiment does not imply arbitrary deployment safety.
