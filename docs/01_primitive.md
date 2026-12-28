# 01 Primitive: reuse one offline V₀ at different face lengths and poses

Updated: 2026-12-26.

**The primitive is the actual offline canonical value function `V₀`.** Online reuse applies a length-dependent value shift and transforms the robot state into the placed face frame before querying that same table. “2D” describes the obstacle's spatial geometry; the value table also contains heading and, for QBot, speed.

<a id="definition"></a>
## 1. Rectangle definition and length reuse

### 1.1 Center and dimensions

![Canonical center, length and thickness](figures/primitive_definition.png)

The rectangle is centered at the origin, with length $L$ and thickness $L/\sqrt\alpha$. Its orange upper edge faces free space. That edge's midpoint is $(0,L/(2\sqrt\alpha))$, **not the origin**.

In model coordinates,

$$
\ell_0(x',y')=\max\{|x'|,\sqrt\alpha|y'|\},\qquad
\ell_L(x',y')=\ell_0(x',y')-L/2,\qquad\alpha=20.
$$

The set `ell_L <= 0` is exactly this rectangle. Values are negative inside, zero on its boundary and positive outside; this level-set encoding need not equal Euclidean signed distance everywhere.

### 1.2 Why subtract L/2?

`V₀` is the HJ value obtained from initial function `ell₀`; they are different functions. With common dynamics, control bounds, horizon and compatible boundary treatment,

$$
V_L(z,t)=V_0(z,t)-L/2.
$$

The constant passes through the trajectory minimum and control supremum. This is a value shift, not spatial or dynamics scaling, and does not require stationarity. We use a BRT, which considers collision at any time in the horizon, rather than a BRS that checks only the final time. Changing dynamics or horizon requires an appropriate cache; changing face length alone does not.

<a id="placement"></a>
## 2. Place the primitive on a detected boundary

![Canonical frame and inward placement](figures/primitive_placement.png)

The orange world-frame segment is a **Detected C-space obstacle boundary**, already accounting for the footprint. Align the rectangle's facing edge with this segment.

### 2.1 Geometry variables

- $a,b$: detected endpoints; $L=\|b-a\|$ is their separation.
- $\beta$: tangent angle relative to the world x axis, oriented so its left normal faces free space.
- $n$: unit normal toward free space.
- $m=(a+b)/2$: face midpoint.
- $c$: placed rectangle center and primitive frame origin.

To put the thickness inward,

$$
c=m-\frac{L}{2\sqrt\alpha}n.
$$

Placing the canonical origin directly at $m$ would put half the rectangle outside the face. Instead move its center inward by half the thickness.

### 2.2 State transformation and query

$$
p'=R(-\beta)(p-c),\qquad\theta'=\operatorname{wrap}(\theta-\beta),
$$

$$
V_i(p,\theta,v)=V_0(p',\theta',v)-L/2.
$$

Speed is unchanged by planar rotation; Burger has no speed axis. Convert physical positions/lengths and other state units using the profile first. Rotate and rescale gradients when returning them to world coordinates. These formulas describe ordinary-length placement without the short/long-face approximations in §4.2.

**Redraw the two geometry diagrams** without a PDE solve:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python nav_core/scripts/plot_primitive_geometry.py
```

### 2.3 Does certification mean every operation uses the offline grid?

**No.** The cache retains its own grid metadata for interpreting the table. A local update may use another grid. Transforming its nodes into the canonical frame usually puts them between cached nodes, requiring interpolation. Equal spacing alone does not align nodes after rotation or a half-cell translation.

Continuous coordinate invariance and discrete PDE compatibility are different statements. The same relative robot–obstacle state has the same continuous value under a coordinate change, but a resampled cache is not necessarily an exact solution of another grid's stencil or a valid $J_h\leq U\leq\ell$ initializer.

We **keep actual cached `V₀` queries as the starting point**, then check/correct that field using the selected update grid and operator. After max certification gives $J_h\leq B\leq\ell$, min iteration begins. The [certificate](03_local_update.md#certificate) neither unifies all grids nor makes the original cached table error-free.

<a id="assets"></a>
## 3. What is stored and queried?

### 3.1 NPZ and current assets

**NPZ is NumPy's format for storing multiple arrays in one `.npz` file.** Here it contains the value table and metadata describing its grid, dynamics and horizon. It is a file format, not a reachability method.

| Profile | State / table axes | Physical length / time unit | Offline grid | Physical horizon |
|---|---|---|---|---|
| Burger (`burger`) | $(x,y,\theta)$ | 0.1 m / 1 s | $241^2\times60$ | 2 s |
| forward-only QBot (`qbot_forward`) | state $(x,y,\theta,v)$; table `(x,y,v,theta)` | 1.6 m / 2 s | $385^2\times11\times36$ | 3.2 s |
| normal-QBot (`qbot`) | Includes zero speed and reversing | See profile / metadata | Separate asset | See metadata |

Actual caches were computed with `optimized_dp`: BRT, linear encoding, alpha 20 and `accuracy="low"`. Forward-only and normal-QBot require different assets. [Profiles](../robots) and the [release manifest](../robots/v0_release.yaml) record paths, units and verification data. [query.py](../fast-brt/fast_brt/query.py) loads and places the cache; [scene.py](../nav_core/nav_core/safety/scene.py) constructs navigation instances. Large NPZ files are not committed with the docs.

**Fetch / verify existing assets:**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/fetch_v0.py
$PY scripts/forward_v0.py --verify
```

For a new forward-only computation, use the [mars-14 commands](07_reproduction_and_deployment.md#forward-v0). This documentation change needs no recomputation.

### 3.2 Current interpolation

`PrimitiveV0.interpolate()` uses **multilinear interpolation** on `(x,y,theta)` or `(x,y,v,theta)`, weighting adjacent table nodes. Heading is periodic across `-pi/pi`. Spatial queries outside the reliable range use separate fallback/extension logic, not ordinary interpolation within the table.

<a id="numerics"></a>
## 4. Contour gaps, short faces and extensions

### 4.1 Why do the analytic front and interpolated zero contour differ?

![Burger primitive reuse at three lengths](../docs_zh/figures/study_primitive_lengths.png)

**The visible gap primarily illustrates numerical discrepancy between a continuous analytic boundary and a discretely computed/queried contour, not failure of the constant-shift identity.** The analytic front is a special constant-speed Burger comparison at a specified heading. The queried contour is extracted from finite-grid values.

The path includes PDE discretization on finite XY/heading nodes, finite-precision storage, interpolation and contour extraction. Horizon and boundary must also describe the same problem before attributing remaining differences to numerical error. This figure alone does not isolate each contribution.

More heading nodes may reduce heading errors but cannot remove XY discretization. Higher-order interpolation need not preserve ordering and may overshoot. We retain explicit multilinear queries and check initialization for the update operator. Replacing a physical obstacle by a rectangle is a **separate geometry approximation**, changing the obstacle region being solved.

### 4.2 Why treat short faces specially?

A thin rectangle may span fewer than one or two spatial cells. The minimum-length heuristic approximately requires

$$
L_{\min}\approx2\Delta x\sqrt\alpha.
$$

The historical Burger 241-grid setting gives about 0.45 model units, or 4.5 cm. Resolution, alpha and units matter; the robot radius affects upstream C-space geometry but does not uniquely determine minimum length.

`PrimitiveV0.place()` extends short faces. Above the reference length it caps thickness and collapses tangential coordinates. These are engineering approximations beyond pure `V₀−L/2` reuse.

### 4.3 Extensions

`primitive_extension` handles the primitive's reliable query edge; `window_extension` handles a local-update window's query edge. They reduce query-switch discontinuities but do not solve the PDE outside the grid or establish full-domain equivalence. The speed-boundary stencil is a separate numerical choice, not an interpolation option.

<a id="evidence"></a>
<a id="odp13-native"></a>
### 4.4 Single-face ODP check on mars-13

Burger uses $v=1$, $|\omega|\le1$, $T=2$, $\ell(x,y)=\max(|x|,\sqrt{20}|y|)-0.5$ in model units. The rectangle is centered at the origin. At $(0,0.9,-\pi/2)$ every control satisfies $|x(1)|\le1-\cos(1)$ and $-0.1\le y(1)\le0.9-\sin(1)$, strictly inside this rectangle. Hence the continuous value is negative. This state is a native node in all six experiments.

For a head-on start at distance $d$, the full-rate turn gives $x=1-\cos t$ and $y=d-\sin t$. At $d=0.9$ the first intersection of $1-\cos t=\sqrt{20}(d-\sin t)$ gives the exact value $-0.0890372$. At that time all controls obey $|x|\le1-\cos t$ and $d-t\le y\le d-\sin t$ with $|d-t|\le d-\sin t$. This upper bound is attained by turning at full rate until parallel to the face, then continuing straight. The critical start grazes the corner at $t=\pi/3$, so $d^*=\sqrt3/2+1/(2\sqrt{20})=0.977829$. The same displacement bounds at $\pi/3$ rule out a better turn near that threshold.

[ODP results](../nav_core/benchmarks/results/experiment_a/primitive_odp_native/summary.json) use 144,060 common native states in $[-1.2,1.2]^2$ and all 60 original headings. Among 137,760 states initially outside the rectangle, 6,744 have an all-control unsafe bound, 130,004 have a safe witness, and 1,012 remain unresolved. At each sampled time up to 1.57 s, enclose forward and lateral displacement in $[\sin t,t]$ and $\pm(1-\cos t)$, then project to XY. For the safe test use constant rates $-1,0,1$ and subtract $\sqrt{20}\Delta t/2$ from the smallest sampled level over 2 s with $\Delta t=0.005$. The $10^{-6}$ sign guard applies only to diagnostic counts. These are sufficient tests with floating-point evaluation, not a full classification.

| Accuracy | XY | Heading | $V(d=0.9)$ | Zero crossing | False safe | False unsafe |
|---|---:|---:|---:|---:|---:|---:|
| low | 241² | 60 | +0.084487 | 0.846624 | 708 | 0 |
| medium | 241² | 60 | -0.047624 | 0.936341 | 288 | 20 |
| low | 241² | 120 | +0.046498 | 0.869045 | 578 | 0 |
| medium | 241² | 120 | -0.056235 | 0.945498 | 288 | 0 |
| low | 481² | 60 | +0.040663 | 0.873961 | 352 | 24 |
| medium | 481² | 60 | -0.063713 | 0.950287 | 166 | 40 |

The released low table was reproduced bit for bit. On the original grid, directly solving the shifted rectangle and subtracting 0.5 after solving produced zero sign disagreements for each accuracy, with maximum absolute differences $6.20\times10^{-6}$ and $0.00481$ respectively. The low direct solve still gives $+0.084487$ at the unsafe probe. This isolates a discrepancy already present before placement or joint propagation. Medium changes both spatial derivatives and time integration. It improves the head-on crossing but leaves incorrect signs. These experiments do not establish monotonicity of medium, [discrete initializer ordering](03_local_update.md#primitive-union-order) or online safety. [Commands and environment](07_reproduction_and_deployment.md#odp13).

<a id="burger-arcs"></a>
### 4.5 A single convex primitive from two circular arcs

For fixed-speed Burger in the free plane with no disturbance, $v>0$, symmetric turn bound $\Omega>0$, and a continuous position cost with convex sublevel sets, put $R=v/\Omega$, $\tau=\min(\Omega T,\pi/2)$, $e=(\cos\theta,\sin\theta)$ and $n=(-\sin\theta,\cos\theta)$. In the local frame take $\rho=\max(|x|,\sqrt{20}|y|)$. The unshifted linear value is

$$
M=\sup_u\inf_{0\le t\le T}\rho(p^u(t))
=\max_{\sigma=\pm1}\min_{0\le a\le\tau}\rho\big(p+R(e\sin a+\sigma n(1-\cos a))\big).
$$

In heading coordinates scaled by $R$, every path crosses $0\le X\le\sin\tau$ as a graph between $\pm(1-\sqrt{1-X^2})$. Indeed, at normalized time $s=\Omega t\le\tau$, the heading deviation is at most $s$, so $X\ge\sin s$ and $|Y|\le1-\cos s$. At the larger of the two arc minima, the convex sublevel contains a segment joining both arcs. Every such graph crosses it. This bounds the value above. A maximizing arc attains the bound up to a quarter turn. For longer horizons extend each quarter turn straight along its tangent. If both extended paths dropped strictly below the bound, the strict sublevel would contain a segment intersecting both original arcs, a contradiction. At least one extension works.

The [analytic evaluator](../nav_core/benchmarks/burger_analytic.py) tests endpoints, coordinate extrema and $x=\pm\sqrt{20}y$ on each arc. The continuous linear and quadratic values for one face are $M-L/2$ and $M^2-L^2/4$ respectively. The quadratic matches Eq. (4) of the AnyBRT draft. Nonlinear squaring need not commute with discrete averaging. The arc proof does not cover general nonconvex unions, variable speed, gradient-based control or the fixed-grid boundary problem. See [the full proofs and figures in Chinese](../nav_core/benchmarks/results/experiment_a/primitive_encoding/primitive_theory.pdf).

[Paired data](../nav_core/benchmarks/results/experiment_a/primitive_encoding/summary.json) use the same states as §4.4. The formula agrees with both previous witness sets and resolves 1,012 more states. Of 137,760 initially outside, 7,368 are negative and 130,392 positive. Counts below use all of them, so they differ from §4.4. The $10^{-6}$ sign guard excludes none. MAE uses all 144,060 states on the linear scale. For quadratic use $\sqrt{\max(0,V_0^{\rm quad})}-0.5$. The first two medium quadratic grids each had four negative raw samples. FS means negative reference and positive estimate, FU the reverse.

| medium | linear MAE | quadratic MAE | linear FS / FU | quadratic FS / FU |
|---|---:|---:|---:|---:|
| 241² × 60 | 0.012051 | 0.012983 | 628 / 80 | 832 / 40 |
| 241² × 120 | 0.007517 | 0.008698 | 588 / 4 | 716 / 4 |
| 481² × 60 | 0.009515 | 0.009668 | 442 / 120 | 584 / 64 |
| 961² × 120 | 0.003458 | 0.003653 | 202 / 72 | 238 / 16 |

The largest grid uses a CUDA replica of medium. The other grids use native ODP. [Six full-array checks](../nav_core/benchmarks/results/experiment_a/primitive_encoding/gpu.json) matched bit for bit before the larger run. The largest grid lacks a native cross-check. Linear had fewer FS in these pairs, quadratic fewer total sign errors on the largest grid. These are finite comparisons with a floating-point evaluation of the formula. See [discrete compatibility](03_local_update.md#primitive-union-order) and [reproduction](07_reproduction_and_deployment.md#burger-pair).

## 5. Reading next

[02](02_online_detection.md) explains LiDAR-to-boundary and `ell` construction; [03](03_local_update.md) explains initialization and updates; [A1.0](04.0_experiment_a1.0.md) contains the fixed-geometry experiment, figures and reproduction commands. Experimental results belong in their experiment chapters.
