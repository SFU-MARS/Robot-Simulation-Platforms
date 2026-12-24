# 01 Primitive: definition, computation and numerical reuse

Updated: 2026-12-24.

**Primitive means the actual offline canonical value function $V_0$.** Its geometry is two-dimensional, but the table includes the full robot state: heading and, for QBot, speed. A placed $V_i$ is an instance of the same primitive. The rectangle associated with an instance is the represented obstacle, not another value-function primitive.

- [Definition and length adaptation](#definition)
- [Pose, units and inward placement](#placement)
- [Actual assets and query path](#assets)
- [Resolution, short faces and extensions](#numerics)
- [Evidence and reproduction](#evidence)

<a id="definition"></a>
## 1. Definition and length adaptation

For the linear canonical terminal in model coordinates,

$$
\ell_0(p')=\max\{|x'|,\sqrt\alpha|y'|\},\qquad
\ell_L(p')=\ell_0(p')-L/2,\qquad \alpha=20.
$$

Its nonpositive set is a rectangle of length $L$ and thickness $L/\sqrt\alpha$. The canonical terminal is centered at the origin; after shifting, its free-facing edge is at $y'=L/(2\sqrt\alpha)$ when free space is in positive $y'$. It is therefore the **rectangle center**, not generally the midpoint of that facing edge, that is the canonical origin.

For compatible dynamics, controls, boundary treatment and a fixed horizon, the continuous avoidance value satisfies

$$
V_L(x,t)=V_0(x,t)-L/2.
$$

The constant moves through the trajectory minimum and control supremum. This is a value shift, not a rescaling of robot dynamics or XY distances, and does not require a stationary $V_0$. Changing dynamics, control limits, encoding or horizon requires a corresponding primitive. Changing the observed face length does not.

Avoidance uses a BRT, accounting for a hit at any time within the horizon. A terminal-only BRS does not express that objective; see [BRT recursion](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/12_local_update_brt.md).

Terminology: `length reuse` = **length-dependent value shift + placement coordinate transformation**.

<a id="placement"></a>
## 2. Pose, units and inward placement

Let a detected C-space face have endpoints $a,b$, length $L$, tangent angle $\beta$ and free-space unit normal $n$. Choose the tangent orientation so that $n$ is its left normal. In common model units,

$$
c=\frac{a+b}{2}-\frac{L}{2\sqrt\alpha}n,
\qquad p'=R(-\beta)(p-c),\qquad
\theta'=\operatorname{wrap}(\theta-\beta),
$$

$$
V_i(p,\theta,v)=V_0(p',\theta',v)-L/2.
$$

Speed is unchanged by pose adaptation; Burger has no speed axis. This places the rectangle's free-facing edge on the C-space face and its thickness on the obstacle side. Physical coordinates and length must first be converted consistently with the robot profile. Spatial gradients transform by the corresponding rotation and units; theta/speed derivatives must follow their own axes.

Pose invariance follows from planar equivariance of these dynamics. It does not assert that a sampled array remains an exact solution of a separately discretized world-grid PDE after rotation/interpolation. The current [initializer certificate](03_local_update.md#certificate) handles that discrete compatibility problem while retaining the actual cache.

<a id="assets"></a>
## 3. Actual assets and query path

| Profile | State/table | Physical length / time unit | Offline grid | Physical horizon |
|---|---|---|---|---|
| Burger (`burger`) | state $(x,y,\theta)$ | 0.1 m / 1 s | $241^2\times60$ | 2 s |
| forward-only QBot (`qbot_forward`) | state $(x,y,\theta,v)$; table `(x,y,v,theta)` | 1.6 m / 2 s | $385^2\times11\times36$ | 3.2 s |
| normal-QBot (`qbot`) | reversible Dubins4D, including zero speed | Read its profile and asset metadata | Separate asset | Read metadata |

Actual NPZ assets are generated offline with `optimized_dp`, BRT mode, linear encoding, alpha 20 and `accuracy="low"`. Historical `medium`, quadratic and smaller-grid results are comparisons, not a recommendation to mix arbitrary schemes into one local-update contract. Same scheme order alone does not establish ordering.

The [profiles](../robots) and [release manifest](../robots/v0_release.yaml) identify assets and units. [PrimitiveV0](../fast-brt/fast_brt/query.py) loads and queries the cache; [scene placement](../nav_core/nav_core/safety/scene.py) creates instances. NPZ fields are not committed with the documentation. The forward-only asset is distinct from normal-QBot's; loading the reversible cache does not implement the positive-speed-floor dynamics.

<a id="numerics"></a>
## 4. Resolution, short faces and extensions

![Burger primitive reuse at three face lengths](../docs_zh/figures/study_primitive_lengths.png)

The analytic front in this Burger illustration is a special fixed-heading constant-speed comparison, not an analytic reference for every scene/dynamics. Its difference from the interpolated zero contour includes finite-grid PDE, storage and query errors. The exact length-shift identity is not the source of every visible discrepancy.

| Layer | What changes / what is not guaranteed |
|---|---|
| Physical geometry → rectangles | Finite-thickness, finite-segment representation can under-cover or over-cover true C-space geometry |
| Offline PDE/table | Grid spacing, theta/speed nodes, horizon and boundary influence the numerical approximation |
| Placement query | Multilinear interpolation, translation phase and rotation introduce target-grid discrepancies |
| Joint composition | A minimum of individually avoidable faces can miss shared-control interactions |
| Online query continuation | `primitive_extension` / `window_extension` smooth query behavior; they are not external-domain PDE solves |

The short-face heuristic resolves roughly two spatial cells across the rectangle thickness:

$$
L_{\min}\approx2\,\Delta x\sqrt\alpha.
$$

For the historical Burger 241-grid setting this is about 0.45 model units, or 4.5 cm. It depends on asset resolution, encoding and units; robot radius also affects the upstream C-space geometry, but is not the sole definition of a minimum primitive length. Short faces may be extended; long faces can invoke thickness caps/tangential collapse. These are implementation modifications beyond the exact shift formula.

Larger alpha makes rectangles thinner, potentially reducing backside over-coverage while making the terminal harder to resolve. Historical plots show underestimation of the single-face unsafe front in some settings, but do **not** establish a universal one-sided error bound for all states, rotations or dynamics. Higher theta resolution can help heading interpolation; it cannot alone fix XY discretization or speed-boundary incompatibility.

## 5. What is established

- Matched single-rectangle length-shift controls agree to floating-point precision under the specified compatible construction.
- Actual ODP-cache replay and separate speed-boundary controls identify implementation-specific discrepancies; constrained speed treatment is not just a new interpolator.
- A raw reused union need not satisfy $J_h\leq U$. The max certificate supplies a sufficient corrected initializer under its comparison assumptions, followed by complete min updates.
- Primary A1 and the separate detection follow-up keep the actual $V_0$ throughout; neither substitutes freshly solved single-face fields. See [A1](04_experiment_a1.md).

<a id="evidence"></a>
## 6. Evidence and reproduction

From the repository root:

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/fetch_v0.py
$PY scripts/forward_v0.py --verify
```

A new forward-only ODP job, remote export, transfer and installation procedure is documented in [07: forward-only V₀](07_reproduction_and_deployment.md#forward-v0). It remains available, but this documentation stage does not require recomputing the primitive. Keep the checked asset's hash and dynamics metadata with each experiment.

For specific single-face/grid controls, consult the preserved [theory-first investigation](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/49_theory_first_a1.md), §§9.3–9.8. [The earlier primitive study](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/10_primitive_alpha_accuracy.md) preserves alpha/accuracy sweeps, figures and legacy commands with their original settings. Use the [current A1 reproduction procedure](04_experiment_a1.md#reproduction) for the accepted complete-update baseline; those older commands are not interchangeable experiments.
