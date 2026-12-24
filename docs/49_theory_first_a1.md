# 49 Theory-first A1: verify the discrete theory before deployment and acceleration

**Stage closure (2026-12-24):** actual detection → cached $V_0$ → strict max certificate → complete min update achieves **32/32 practical agreement and 31/32 strict acceptance**, using the same detected geometry / grid / operator / boundary. The practical criterion was selected after observing this batch: max discrepancy ≤ $10^{-3}$ and miss=extra=0; every case passes the max certificate. QBot A11's $4.51\times10^{-4}$ is a discrepancy from an unconverged upper-reference iterate, whose bracket remains about 0.755; it is not a fixed-point error bound. Under the certificate / comparison assumptions, the theorem establishes convergence of complete iterations to the same $J_h$; finite-tolerance evidence is reported separately. See §9.11. The investigation history below is retained; earlier unresolved-initializer statements describe their historical stage.

Updated: 2026-12-23.

**Grid compatibility controls (2026-12-23, §9.5):** 24 controlled configurations, domain/joint-translation controls and independent reference brackets are complete. Matched grids pass; exact nested-node restriction can violate ordering even without rotation or interpolation. Common-grid/operator/boundary single-face minima remain valid controls. Sufficient conditions and counterexamples are documented; no new mars-14 export is requested.

**Production correction and independent refinement (2026-12-23, §9.4):** constrained speed is integrated as an opt-in and all 32 frozen A1 cases are complete. Terminal-start reaches full-F residual tolerance in 16/16 forward-only QBot cases; actual V₀ initializer compatibility remains unresolved. Separate XY/theta refinement, figures and commands are included. No mars-14 recomputation is requested yet.

**Primitive validation (§9.3):** same-grid length shifts pass; 0°/90° rotation controls pass while 37° numerical reuse retains refinement-sensitive discrepancies and ordering violations. QBot speed sign-ghost incompatibility is isolated by boundary controls. Native-grid local replay comparisons with the original ODP files are complete.

**Actual V₀ reuse (2026-12-23):** all 32 initializer-only comparisons are complete and fail common-reference fixed-point equivalence; actual `U<J_h` counterexamples are documented in §9.2. Resolve initializer compatibility before adding detection.

**T0/T1/T2 reference validation is complete:** explicit operator and active-set proofs, all 32 static A1 cases at three tolerances, and seven tighter case checks. See §§6–9. This validates the specified finite discrete reference problem; the production kernel and deployment approximations remain separate.

## 1. What geometry and fields did this test actually use?

**“Ideal placed rectangles” are the obstacle model supplied to the PDE, not the complete physical obstacles.** The frozen A1 scene provides physical boxes. The scenario generator analytically constructs selected approach-side faces offset by the robot footprint radius (and the prescribed corner/endpoints). These are called **ideal C-space faces**. They are not LiDAR output and do not include every side or rounded endpoint of the physical C-space boundary.

The existing inward-placement rule turns each selected face into a thin rectangle behind that face. In the ordinary uncapped case, a face of length L gives rectangle length L and thickness `L/sqrt(alpha)`; minimum face length and maximum thickness still follow the placement metadata. “Represented geometry” means the union of these rectangles.

The actual T0–T2 pipeline was:

```text
Known physical boxes
  -> analytically constructed, selected ideal C-space faces (no detection)
  -> inward-placed rectangles R_i
  -> terminal field ell_i for each R_i on one common grid
       -> direct single-face solves V_i = F_i^Ni(ell_i)
       -> U = min_i V_i -> full update / active-set update
  -> joint terminal ell = min_i ell_i -> independent complete iteration
                                       -> numerical joint reference
```

The two branches share rectangle geometry, operator, grid and boundary. Both single-face and joint solves use the common joint-terminal XY boundary data described in §6. **The original T0–T2 tests did not load, transform and interpolate exported V₀; actual reuse is tested separately in §9.2.** The placement metadata are reused; the exported V₀ values are not. We retain the terminology **primitive = offline V₀**; here V_i denotes a directly recomputed single-face field that constructs an ideal theory initializer.

Consequently, agreement checks the joint-geometry update mechanism for the represented rectangles. It does not establish that their union covers the complete physical C-space obstacle. In the figures, gray physical obstacles and the blue physical C-space outline are geometry context; the PDE receives the purple rectangles. Geometry absent from the terminal field cannot be recovered merely by more PDE iterations.

**T0 status:** a continuous, order-preserving, bounded offline reference operator exists and was already used for every T0–T2 solve. The original production speed ghost remains the default; §9.4 adds and tests a constrained-speed option. Initializer compatibility and finite-window conditions still require separate validation.

**T1 status:** initialization equivalence is proved for the compatible construction `V_i=F_i^Ni(ell_i)` and the resulting `J<=U<=ell`. The actual transformed/interpolated V₀ initializer has not yet inherited that proof.

**T2 status:** exact convergence follows from ordering, the common operator/boundary and fair dependency reactivation. Positive tolerance introduces finite stopping/activation error. A smaller tolerance reduces the observed discrepancy, but no universal tolerance threshold has been proved to certify exact values or zero-level signs. Smaller tolerance cannot repair wrong boundaries, omitted update regions or an initializer below J.

## 2. Which conclusion is being validated?

Separate two theoretical levels:

1. **Initialization equivalence for complete discrete iteration:** under the stated assumptions, complete descending iteration from primitive minimum U and complete iteration from joint terminal ell approach the same stationary limit J for the same numerical problem.
2. **Equivalence of local execution:** active-set execution must eventually process required nodes, reactivate affected dependencies and use compatible boundaries. Fixed spatial-window truncation requires additional coverage/boundary conditions.

The first does not automatically establish the second; active-set equivalence does not establish equivalence of arbitrary finite windows to a full domain.

Let `F_ell(W)=min(ell,S_h(W))` and `G_ell(W)=min(W,F_ell(W))`. On a common finite grid with compatible boundaries, continuous order-preserving F, bounded-below terminal-start iteration and `J<=U<=ell`, the squeeze argument in [13 §13.4](13_online_local_update.md) gives:

```text
J <= G_ell^k(U) <= F_ell^k(ell)  ->  J
```

**Mathematical proof establishes generality; static experiments check whether a particular operator/implementation meets the assumptions and agrees with the conclusion.** Agreement on all 32 cases is not a proof for arbitrary geometry, continuous BRTs or closed-loop safety.

Operator, boundary and initialization ordering are prerequisites, not all post-validation engineering details. Deployment window size, grid/cost choices and acceleration can wait; the theory reference itself needs a specified operator, boundary and convergence criterion.

## 3. Static validation protocol

### T0: establish a theory-compatible reference operator

Fix the full state grid, dynamics/control convention, state constraints, CFL, LF coefficients and boundary operator. Check continuity, order preservation and boundedness. Finite perturbation tests search for counterexamples; they do not replace the mathematical checks.

Use identical 4D dissipation bounds in single-face, joint-terminal and primitive-minimum runs. Bounds derived independently from different initializers do not define one common S_h. Boundary treatment must support `F_ell<=F_ell_i`; freezing each run at its own different initial boundary values is not the same problem.

**The production kernel is not a T0-validated reference:** §5 shows its speed-ghost continuity counterexample. §6 now defines a separate theory-compatible reference boundary/operator. Runtime defaults remain unchanged.

### T1: compare two initializations on the same complete domain

Use the existing **16 A1 cases × Burger/forward-only QBot = 32 cases**, retaining A13–A16 negative controls. Begin with frozen ideal placed rectangles and joint terminal `ell=min_i ell_i`. The object is the represented rectangle union, not physical-obstacle ground truth.

- Compute each single-face field directly on the **same grid, S_h and compatible boundary**, from its own terminal: `V_i=F_i^(N_i)(ell_i)`. Then take `U=min_i V_i`. Do not construct this layer through rotation/interpolation of exported V₀.
- Reference: complete `F_ell` iteration from joint ell, with adequate convergence evidence.
- Proposed initialization: complete `G_ell` iteration from U, with identical numerical settings.
- Update every non-fixed-boundary node each sweep, including obstacle interiors. Do not inherit the online initializer-dependent freezing of obstacle interiors. The specified boundary operator remains part of the problem definition.
- Exclude candidate selection, small windows, cache/stale values, asynchronous delay, controllers and deadlines. Record time without using speed as the success criterion.

Establish ideal U ordering through the common operator and terminal-start construction, and check it numerically. Applying `U=min(U,ell)` alone does not prove the lower bound. Finite `N_i` can satisfy the sufficient construction; fully converged single-face tables are not the only valid initialization.

The target is a stationary discrete limit, not the finite-horizon BRT at the primitive export horizon. Preserve the original finite-horizon/stationary A1 comparison and gallery; do not relabel them as completed validation of this protocol.

### T2: validate active-set execution

Hold T1 geometry, initializer, operator, complete domain and boundary fixed while comparing full Jacobi with active-set execution. An initial full residual scan establishes coverage, followed by sufficient dependency reactivation. Do not select the method by sparsity or latency yet.

This checks whether **visiting only necessary nodes on the complete domain is equivalent**. Fixed small-window truncation has not been added. A windowed-equivalence claim also needs frozen-exterior/boundary compatibility with the full problem; changing to a smaller domain cannot bypass that obligation.

### Records and acceptance

Save geometry, grid, operator, boundary, precision, initialization, tolerance, budgets and source/input hashes for each case. Record at least:

- Full-state-grid `U-ell` and ordering diagnostics against a converged reference. A numerical reference does not automatically certify a lower bound against exact J.
- Changes along both complete iteration sequences, downward residual and `|F(W)-W|`. `G(W)=W` alone cannot exclude an initializer below J.
- Whole-domain and fixed-ROI value differences, negative-set disagreements and near-zero distributions, not only the initial heading/speed slice.
- Tolerance refinement, for example `1e-4/1e-5/1e-6`, and stability under longer iteration. Across grids/time steps, also record `r/dt` rather than interpreting a smaller step residual as improved accuracy.
- Feasible-witness controls, explicitly identifying whether the witness concerns physical or represented geometry. Do not demand agreement across different geometry models.

Acceptance requires explicit supported assumptions, numerical agreement improving under tolerance refinement and explanations for anomalies. It is neither tuning epsilon until contours overlap nor requiring bitwise equality at arbitrary finite tolerance. Numerical budgets protect resources: cap-hit means incomplete, not converged, and failed cases are not discarded.

## 4. Which limitations are observed, and which are unproved?

| Item | Evidence status | Treatment |
|---|---|---|
| `U_raw>ell`, positive obstacle nodes frozen | Confirmed; P0 terminal cap implemented | Ideal T1 avoids interpolation; actual table reuse returns later |
| Empty queue with nonzero residual | Confirmed; P1 stopping fixed, without a value-error bound | T2 independently checks local execution rather than assuming the heuristic is correct |
| Production 4D boundary continuity | Synthetic counterexample confirmed in §5 | Must address in T0 |
| `J<=U` for exported/interpolated U | Not established; neither universal validity nor universal violation shown | Construct ideal U in T1; validate reuse separately |
| Coverage of all needed corrections by windows | No complete guarantee; inspected 4D misses were inside usable windows and survived enlargement | Defer deployment window choice, but state equivalence conditions explicitly |
| Grid/tolerance sensitivity | Observed in A15 refinement and full/active comparisons | Establish convergence evidence in T1/T2; choose deployment settings later |
| Frontier/fitting blockage | Some contributions confirmed; A15 also closes without frontier | Freeze geometry for the core test, then introduce these layers separately |
| Geometry updates, cache, stale publication | Mechanisms and guarantee gaps confirmed; not every miss has been attributed to them | Handle after static core validation |

## 5. Initial operator preflight: a discontinuous speed boundary

This is a synthetic operator test, **not an A1 case or a valid primitive-ordering construction**. It checks whether the current S_h can be assumed to satisfy the theorem's continuity hypothesis without qualification.

At an interior-XY node with `v=v_min`, set the entire minimum-speed slice to epsilon and its adjacent speed slice to −1. Values are constant in XY/theta, terminal is 1, derivative bounds are fixed at `(-1,1)` and `aMax=1`. The current ghost rule is:

```text
ghost = W_here + abs(W_neighbor - W_here) * sign(W_here)
```

For sufficiently small `epsilon>0`, the speed contribution is zero and `F(W_epsilon)(q)=epsilon`. At `epsilon=0`, `sign(0)=0` instead yields:

```text
F(W_0)(q) = -dt / (2*dv)
```

The small test grid has `dv=0.4375`, `dt≈0.0590016`:

| epsilon | Current `F(W)(q)` |
|---:|---:|
| `1e-3` | Approximately `1e-3` |
| `1e-5` | Approximately `1e-5` |
| `1e-7` | Approximately `1e-7` |
| `0` | **−0.0674304** |

Although `W_epsilon→W_0`, the output does not approach `F(W_0)`. NumPy and Numba agree; the script also checks v_max and interior-speed controls. This is not an ordinary interpolation deviation removed by shrinking epsilon.

This does not refute the conditional theorem, establish that an actual A1 iterate visits this field, or attribute all misses to this boundary. A weaker condition restricted to an invariant set would need a separate argument; current theorem coverage cannot simply be assumed.

[Data](../nav_core/benchmarks/results/experiment_a/theory_operator_preflight.json) · [Script](../nav_core/benchmarks/a_theory_operator_audit.py)

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_theory_operator_audit
```

## 6. T0 reference operator and proof

Code: [theory_reference.py](../fast-brt/fast_brt/theory_reference.py). This is an **offline reference**, not a replacement for the production navigation kernel. The earlier speed-ghost counterexample remains relevant to production.

Use state order `(x,y,v,theta)`, with a singleton speed axis for Burger. Define `r_x=v cos(theta)`, `r_y=v sin(theta)`:

```text
dt = 0.8 / (v_abs_max/dx + v_abs_max/dy + w_max/dtheta + a_max/dv)
b_x = dt*abs(r_x)/dx       b_y = dt*abs(r_y)/dy
b_theta = dt*w_max/dtheta  b_v = dt*a_max/dv
b_0 = 1 - b_x - b_y - b_theta - b_v >= 0
S_h(W)_q = b_0 W_q + b_x W_qx + b_y W_qy
           + b_theta max(W_theta-, W_theta+)
           + b_v max(W_v-, W_v+)
F_ell(W) = min(ell, S_h(W))
G_ell(W) = min(W, F_ell(W))
```

Burger omits the acceleration term. `q_x` is the +x neighbor when `r_x>=0`, otherwise −x; likewise for y. This is the first-order LF/upwind interior step for the maximizing safety Hamiltonian `v cos(theta)V_x + v sin(theta)V_y + w_max|V_theta| + a_max|V_v|`, with field-independent dissipation bounds. It is evaluated in difference form in float64 to preserve constants. It is not an analytic BRT and does not call ODP.

Boundary rules define the discrete problem:

- Theta wraps periodically.
- At `v_min`, replace the unavailable lower-speed neighbor by `W_q`, giving `b_v(max(W_q,W_v+)-W_q)`. At `v_max`, use `b_v(max(W_v-,W_q)-W_q)`. These one-sided choices represent inward/holding speed controls and remove the `sign(W_q)` ghost. **They differ from the production speed boundary.** Continuum convergence is not proved here.
- All XY outer nodes are fixed to the **same joint-terminal boundary data** `b=ell_joint|boundary`, including every single-face solve. Each single-face terminal is overridden by b there. This is a finite Dirichlet problem, not a full-space BRT. All interior nodes, including obstacle interiors, may update.

**Proof in exact arithmetic:** each selected affine branch has nonnegative weights summing to one. S is continuous, order preserving and nonexpansive in the sup norm. Terminal clipping preserves continuity/order; the global initial/terminal/boundary extrema bound every iterate. The shared boundary is the identity on a common prescribed boundary. Terminal-start full iteration therefore decreases to a fixed point J. Nonexpansiveness is not strict contraction: it does **not** establish `value error <= residual`.

For each face, `V_i=F_i^(N_i)(ell_i)` on this identical grid/boundary supplies `J<=V_i<=ell_i`, hence `J<=U=min_i V_i<=ell`. Also `F_i(V_i)<=V_i` holds even for finite N_i, because each terminal-start sequence is descending. Consequently

```text
F(U) <= F_i(U) <= F_i(V_i) <= V_i  for every i,
therefore F(U) <= U.
```

Thus full F iteration from this ideal U is already descending; the G cap is redundant in exact arithmetic. Exported-primitive interpolation does not automatically preserve these properties.

**Implementation tests:** order preservation, nonexpansiveness, boundedness, constants, NumPy/Numba agreement, affine drift, inward-only speed controls and continuity across `W=0`; plus small-grid 3D/4D initialization/active-set comparisons and cap-hit reporting. See [test_theory_reference.py](../fast-brt/tests/test_theory_reference.py). The coefficient argument establishes the mathematical properties; tests check implementation fidelity.

## 7. T2 local-execution theorem and finite tolerance

Keep T1's complete finite grid and common boundary. Update subsets by G, leaving other nodes unchanged. Starting with `J<=U<=ell`, the sequence decreases and stays above J, hence has a limit W*. Require that every node with a persistent positive downward residual eventually gets updated: initially inspect all nodes, reactivate each changed node and its stencil-dependent neighbors, and process fairly, without a positive cutoff or premature budget stop.

If `W*_q>F(W*)_q`, continuity gives a persistent positive decrease near the limit. Fair activation applies it, contradicting convergence. Thus `W*<=F(W*)`. Since `W*<=ell`, monotonicity gives `W*<=F^k(ell)->J`. Together with `W*>=J`, this proves **W*=J**.

Already-satisfied nodes need not be visited forever, but no necessary node may be permanently omitted. This does not establish equivalence of a smaller window with incompatible frozen exterior data.

The numerical test uses Jacobi proposals on pending nodes, then commits only decreases greater than tol. Each actual write schedules the center and adjacent XY/speed/periodic-theta dependencies. Small proposals are held, not silently written. Each tighter tolerance level starts with a full inspection; an independent whole-domain NumPy scan checks the final residual. Positive tolerance approximates the exact theorem. This policy differs from the production initial pass and is not a speed claim.

## 8. Reproducible T1/T2 experiment

Driver: [a_theory_validation.py](../nav_core/benchmarks/a_theory_validation.py). All 32 frozen A1 cases are retained, including A13–A16 controls. Geometry is ideal placed rectangles. Placement metadata is used, but exported V₀ values are **not queried or interpolated**.

- Burger: `dx=dy=0.1`, 30 headings, constant model speed 1; half-domain at least 4.2.
- Forward-only QBot: `dx=dy=0.05`, 30 headings, 11 speeds in `[0.125,1]`, `a_max=1.25`, `w_max=1`; half-domain at least 2.45.
- Expand XY if needed to contain every rectangle vertex plus 1 model unit, retaining resolution. This is complete iteration for the specified finite domain, not a domain-truncation study.
- Single-face budgets: `ceil(export_horizon/dt)` steps, using horizon 2 for Burger and 1.6 for forward-only QBot. Finite terminal-start iterates construct an admissible U; they are not exported primitive queries.
- Compare joint-terminal full F, U-start full G and U-start active G. Refine `tol=1e-4,1e-5,1e-6`, continuing each trajectory from its preceding level. Allow 30,000 additional sweeps per level; a cap hit is incomplete. Run 200 further full sweeps after the tightest joint solve to inspect stability.
- Float64 metrics cover the **whole state grid**, plus a fixed spatial ROI across all heading/speed samples. `miss=count(mask AND V_method>=0 AND V_reference<0)` counts discrete state-sample sign disagreement. Reference is the numerical joint-terminal iterate, not exact J or physical ground truth.

Per-case JSON stores geometry, grid, units, boundary, dt/CFL, settings, precision, source/manifest hashes, initializer array hashes, single-face statistics, residuals, value/sign comparisons and refinement. These data do not overwrite historical A1/gallery results. Optional `--save-arrays` saves the large fields locally.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q tests/test_theory_reference.py

cd ../nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_theory_validation --workers 2
```

The second command resumes matching JSON checkpoints. Source/settings changes require a new `--out`. Add `--cases burger_A01 qbot_forward_A01` for a pilot; omit it for all 32. Use `--tolerances` and a new output directory for tighter checks.

## 9. Completed results: 2026-12-22

**T0:** the explicit offline operator satisfies the stated exact-arithmetic hypotheses by the coefficient proof in §6. Seven reference unit tests pass; with the existing stopping/reactivation regression tests, **30 tests pass**. The production sign-ghost operator is still outside this conclusion.

**T1/T2:** all **32 cases × 3 tolerances × 3 solve paths** complete their residual checks, without a 30,000-sweep cap hit. Burger contributes 4,335,360 state samples and forward-only QBot 51,749,280 per comparison. Every case has `max(U-ell)=0`; the lowest `U-J_reference` is `−3.55e-15` for Burger and 0 for forward-only QBot. These are numerical diagnostics; the exact lower ordering comes from the construction/proof, not from assuming the numerical reference equals J. Proposed upward changes in full iteration are at most `1.42e-14`, consistent with float64 roundoff.

T1 measures full U-start versus joint-terminal full iteration. T2 measures active versus full U-start iteration. Differences are raw model value units, **not meters**. The last column compares active with joint reference, using the exact sign rule in §8.

| Dynamics | tol | T1 max difference | T2 max difference | Active vs joint: miss / extra |
|---|---:|---:|---:|---:|
| Burger | 1e-04 | 7.397e-04 | 1.340e-02 | 141 / 0 |
| Burger | 1e-05 | 6.842e-05 | 1.513e-03 | 12 / 0 |
| Burger | 1e-06 | 7.274e-06 | 1.541e-04 | 0 / 0 |
| Forward-only QBot | 1e-04 | 3.257e-03 | 2.872e-02 | 3169 / 0 |
| Forward-only QBot | 1e-05 | 2.080e-04 | 3.263e-03 | 408 / 0 |
| Forward-only QBot | 1e-06 | 6.701e-06 | 3.306e-04 | 60 / 0 |

![Tolerance refinement over all 32 cases](../nav_core/benchmarks/results/experiment_a/theory_validation/tolerance_refinement.png)

Each curve is the maximum over all grid states and all 16 cases of that dynamics. These are refinement curves, not a proven error bound. At `tol=1e-6`, T1 has zero sign disagreement for both dynamics. T2 has zero for Burger but **60 misses / 0 extras** for forward-only QBot, with `abs(V_reference)<=1.65e-4` on those disagreeing samples. We do not report exact active/full equality at this tolerance. The worst T2 value discrepancy is the corridor control A15 for both dynamics.

After the tightest joint solve, 200 further full sweeps change its values by at most `7.48e-6` (Burger) and `5.27e-5` (forward-only QBot). This directly demonstrates why a `1e-6` residual is not a `1e-6` value-error certificate.

**Additional `tol=1e-8` checks:** rerun the prior diagnostic cases and controls with the two-level sequence `1e-6,1e-8`. This includes the newly observed largest-sensitivity controls; it is not an all-32 tighter run.

| Case | T1 max difference | T2 max difference | Active vs joint: miss / extra |
|---|---:|---:|---:|
| burger_A15 | 7.204e-10 | 1.360e-06 | 0 / 0 |
| qbot_forward_A01 | 1.184e-08 | 1.981e-06 | 0 / 0 |
| qbot_forward_A04 | 1.561e-08 | 1.873e-06 | 0 / 0 |
| qbot_forward_A05 | 1.671e-08 | 1.883e-06 | 0 / 0 |
| qbot_forward_A06 | 1.930e-08 | 1.785e-06 | 0 / 0 |
| qbot_forward_A15 | 2.459e-09 | 3.407e-06 | 0 / 0 |
| qbot_forward_A16 | 1.661e-08 | 1.201e-06 | 0 / 0 |

These checks test numerical convergence toward the common discrete limit. They do not test continuous-trajectory feasibility witnesses or establish that a corridor remains viable for physical geometry. A13–A16 remain geometry controls; changing the numerical boundary/represented geometry is a different question from agreement between solvers.

[All-case summary](../nav_core/benchmarks/results/experiment_a/theory_validation/summary.json) · [Tighter checks](../nav_core/benchmarks/results/experiment_a/theory_validation_tight/summary.json). Per-case JSON files are alongside each summary. The original gallery/finite-horizon miss counts are unchanged and use different reference/geometry/sampling definitions.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_theory_validation \
  --cases burger_A15 qbot_forward_A01 qbot_forward_A04 qbot_forward_A05 qbot_forward_A06 qbot_forward_A15 qbot_forward_A16 \
  --tolerances 1e-6 1e-8 --workers 2 --out benchmarks/results/experiment_a/theory_validation_tight
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.summarize_theory_validation
```

**Conclusion:** the specified common-grid initialization and fair active-set theory have explicit proofs, and these finite-case numerical checks support the expected agreement under tolerance refinement. This is **not** validation of the production ghost boundary, interpolated V₀ ordering, finite-window coverage, physical-obstacle BRT or navigation safety. Before transferring the conclusion to deployment, reconcile the production operator with the reference assumptions; then introduce the approximation layers below one at a time.

### 9.1 Case inventory and visual examples

Added 2026-12-23. Each ID below has a Burger and a forward-only QBot instance: **16 × 2 = 32**. Geometry, states and seeds remain those of the [frozen A1 manifest](../nav_core/benchmarks/scenarios/experiment_a.json), not new easier cases. Burger speed is 0.1 m/s; rotations, full states and seeds are in the manifest.

| ID | Geometry | Burger angle (deg) | Forward-only QBot angle (deg) | QBot initial speed (m/s) |
|---|---|---:|---:|---:|
| A01 | L | 74.1 | 74.7 | 0.116 |
| A02 | L | 70.0 | 69.1 | 0.402 |
| A03 | L | 64.7 | 64.2 | 0.539 |
| A04 | L | 79.5 | 77.9 | 0.669 |
| A05 | L | 91.5 | 94.4 | 0.111 |
| A06 | L | 81.3 | 84.8 | 0.392 |
| A07 | L | 89.0 | 85.7 | 0.532 |
| A08 | L | 96.5 | 95.1 | 0.657 |
| A09 | L | 119.6 | 116.8 | 0.235 |
| A10 | L | 102.7 | 103.6 | 0.438 |
| A11 | L | 106.0 | 109.9 | 0.463 |
| A12 | L | 111.5 | 112.9 | 0.725 |
| A13 | wall | — | — | 0.112 |
| A14 | convex | — | — | 0.427 |
| A15 | corridor | — | — | 0.546 |
| A16 | separated | — | — | 0.759 |

Four examples are plotted: Burger A09 and forward-only QBot A04 show L-shaped geometry; Burger A15 and forward-only QBot A15 are corridor controls and each dynamics' largest T2 value-discrepancy case. Reruns retain the original three tolerances ending at 1e-6, saving arrays. Initializer hashes and final whole-grid comparison metrics were checked against the archived results.

- **A — Geometry:** gray physical obstacles; blue physical C-space boundary (inflated by robot radius); orange selected **ideal C-space faces, no detection**; translucent purple placed rectangles supplied to the PDE. The physical room walls are not part of this terminal geometry. Red marks the initial robot position, footprint and heading.
- **B — Initial U:** minimum of directly computed single-face fields. Purple solid is the method zero contour; blue-green dashed is the **joint-rectangle numerical reference** zero contour.
- **C — Full update:** update U on the complete discrete domain.
- **D — Active-set update:** same domain/operator/initializer, with dependency reactivation; not the production finite-window solve.

B–D use pale blue for reference-negative only (miss), pale pink for method-negative only (extra), and lavender for both-negative. All four panels of a case share world-coordinate limits covering the displayed negative sets. The figure edge is not the computational-domain boundary; solves use §8's complete domain.

The displayed slice uses the native-grid heading/speed nearest the initial state, without field interpolation. Titles show both actual initial state and plotted slice. Counts include all XY nodes at those fixed heading/speed coordinates, not a projection over all remaining states. Zero slice miss does not imply zero whole-grid miss:

| Case | U: slice miss | Full update: slice miss | Active: slice miss | Active: whole-state-grid miss |
|---|---:|---:|---:|---:|
| burger_A09 | 71 | 0 | 0 | 0 |
| burger_A15 | 1 | 0 | 0 | 0 |
| qbot_forward_A04 | 14 | 0 | 0 | 1 |
| qbot_forward_A15 | 50 | 0 | 0 | 10 |

**Single-face fields in U use finite propagation, whereas the reference is stationary.** B-to-C changes may include both continued single-face propagation and multi-obstacle interaction. Not every initial miss can be attributed exclusively to a leaking corner; isolating that mechanism needs a matched-horizon or converged-single-face control.

![burger_A09: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/burger_A09.png)

![burger_A15: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/burger_A15.png)

![qbot_forward_A04: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/qbot_forward_A04.png)

![qbot_forward_A15: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/qbot_forward_A15.png)

Burger A09 and QBot A04 show initial gaps to the dashed reference filled after update. Burger A15 remains open in this slice. For QBot A15, the *joint reference itself* closes most of the corridor at the selected heading/speed, and C/D match it. This establishes discrete solver agreement, not physical corridor infeasibility or resolution of the older detection/fitting blockage.

Reproduce these figures:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_theory_validation \
  --cases burger_A09 burger_A15 qbot_forward_A04 qbot_forward_A15 \
  --save-arrays --workers 2 --out benchmarks/results/experiment_a/theory_visualization
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_theory_cases
```

[Figure metadata and slice statistics](../nav_core/benchmarks/results/experiment_a/theory_visualization/figures.json) · [Plot script](../nav_core/benchmarks/plot_theory_cases.py). PNG/JSON are retained; large regenerable NPZ arrays stay local. The earlier tolerance-refinement plot summarizes convergence; these new figures show case geometry and state slices.

### 9.2 Actual exported V₀ reuse: initializer-only ablation

2026-12-23: all **32 cases** completed. **Actual reuse did not pass joint-reference equivalence.** The queried initializer need not satisfy `J_h<=U`; complete-domain descending iteration, tighter tolerances and further sweeps cannot restore values already below J_h. Detection, finite local windows and active-set reactivation are absent here.

#### What changed, and what stayed fixed?

Keep the §8 frozen manifest, ideal rectangles, grid, joint terminal `ell`, monotone reference operator, joint-terminal XY Dirichlet boundary, periodic theta and 4D speed boundary. Each case checks the ell hash, grid coordinates and dt against T1; the independent joint solve also reproduces its archived sweep counts and residuals. **Complete update means every interior node of the same finite discrete domain, not unbounded space.**

Only the single-face field source changes:

```text
Original T1: ell_i -> single-face solves using the same reference operator -> min_i V_i
This test:   exported offline V₀ -> placement / transformation / query -> min_i queried V_i
Both then:  U=min(raw,ell), impose the common XY boundary, run full-domain G iteration
Reference:  independent full-domain F iteration from joint terminal ell
```

We use the production PDE initializer path `grid_min_value`: interpolation inside its reliable query region, existing analytical lower-bound fallback outside. This is separate from CBF-side `primitive_extension`, which is not additionally enabled here. Compiled and independent NumPy queries agree within `1e-10` at every state. Float64 is retained to match T1; the production float32 cast is not introduced.

The existing Burger table is `241×241×60`, model horizon 2, reliable XY ±4; forward-only QBot is `385×385×11×36`, model horizon 1.6, reliable XY ±3.2. File paths and SHA256 are in result provenance. These exports are **not single-face solves on this same grid/operator/boundary**. Whether this numerical reuse preserves ordering is the question being tested.

#### All-case results

Final tolerance `1e-6`; each row aggregates all state grids from 16 cases:

| Dynamics | Cases | miss / extra | max value error (full) | max value error (ROI) | max r_down | max r_F |
|---|---:|---:|---:|---:|---:|---:|
| Burger | 16 | 0 / 9,705 | 8.94428 | 7.7486 | 9.124e-07 | 4.2233 |
| Forward-only QBot | 16 | 0 / 26,542 | 7.15542 | 0.131016 | 9.766e-07 | 2.79808 |

`miss=count(V_method>=0 AND V_reference<0)`; `extra=count(V_method<0 AND V_reference>=0)`. The mask is each complete grid, including every heading/speed, summed across cases: these are **discrete state-sample sign-disagreement counts**, not collisions or area. ROI is the unchanged T1 rotated square around the focus (model half-width 1.4 for Burger, 0.45 for QBot). Burger / QBot have 4,335,360 / 51,749,280 total samples; differing grids and state dimensions prevent interpreting raw extra counts as a cross-dynamics ranking. Value errors use model-value units, not meters. Whole-domain maxima can lie far from zero, so ROI and sign statistics are also retained.

`r_down=max_grid max(W-F(W),0)` measures remaining downward change; `r_F=||F(W)-W||_inf` measures the complete fixed-point residual. **All 32 cases pass downward stopping, but none pass the full fixed-point check.** Refinement `1e-4 -> 1e-5 -> 1e-6` and 200 additional full sweeps do not eliminate the large value discrepancy or extra samples. These signs are relative to the represented-rectangle reference, not a physical-obstacle safety certificate.

![Actual V0 reuse versus compatible direct-field initialization](../nav_core/benchmarks/results/experiment_a/v0_reuse/reuse_refinement.png)

Left: dashed curves use the original compatible direct-field initializer; solid curves use exported V₀. Right: extra state counts with actual reuse. The former approaches the reference under refinement; the latter retains substantial discrepancy.

#### A lower-order counterexample independent of reference stopping error

| Dynamics | raw > ell | raw >= 0 AND ell < 0 | cases U < min(ell) | samples U < min(ell) |
|---|---:|---:|---:|---:|
| Burger | 586,956 | 170 | 15 / 16 | 1,323 |
| Forward-only QBot | 12,912,964 | 1,921 | 16 / 16 | 5,827 |

The ordering table uses interior nodes, excluding the imposed XY boundary. `raw` is the pre-cap query; `U` includes `min(raw,ell)` and the common boundary. Terminal capping enforces `U<=ell`, **not `J_h<=U`**. Positive raw values outside obstacles are valid; relevant checks concern terminal violations and terminal-negative samples.

Let `m=min_grid ell`. The reference propagation uses nonnegative convex weights / a maximum over control directions, and its boundary is at least m. Every terminal-start iterate is therefore at least m, hence `J_h>=m`. An observed `U<m` proves a lower-order violation without treating a stopped joint iterate as exact:

| Case | U at witness | min(ell) | U − min(ell) | Query branch |
|---|---:|---:|---:|---|
| Burger A09 | -1.704983075 | -1.663638291 | -0.041344784 | reliable interpolation |
| Forward-only QBot A04 | -0.190017390 | -0.154160345 | -0.035857045 | reliable interpolation |

Since `G(W)=min(W,F(W))` never increases any node, these nodes satisfy `G^k(U)<=U<J_h` for every k. **The conditional theorem remains valid; the actual initializer violates its premise.** This does not establish a flaw in the continuous primitive length transformation. Numerical export, rotated resampling, different grids/operators/boundaries and long-face query extension/fallback must be distinguished.

#### Is fallback the sole cause? Separate controls

For Burger A09 and QBot A04 only, reset nodes whose initial min-winning face used fallback to `ell`, retain the reliable-interpolation nodes, and run complete update again. This is a separate diagnostic, not part of the main initializer-only ablation or a validated production fix.

| Case | Original full value error | Error after reset | Original extra → reset extra | r_F after reset |
|---|---:|---:|---:|---:|
| Burger A09 | 8.94427 | 2.65161 | 986 → 368 | 0.544159 |
| Forward-only QBot A04 | 5.15964 | 1.39425 | 1,444 → 1,444 | 0.265886 |

Tightening the reset trial to `1e-8` leaves these discrepancies. Fallback affects some value errors substantially, but is not the sole cause: both strict witnesses above are inside the reliable interpolation region. Remaining error cannot be assigned exclusively to interpolation, because offline/online discrete-problem compatibility also differs. Control comparisons use the archived joint iterate at `1e-6`; a tighter trial residual is not itself a reference-error bound.

#### Reading the figures

Use the A1 gallery / §9.1 palette and world coordinates:

- **A:** unchanged ideal geometry; orange lines are ideal faces, without detection.
- **B:** actual exported-V₀ initializer U after terminal capping, with the joint reference.
- **C:** complete-domain descending update W, with the same reference.
- **D:** `W-J_reference` over the full computational domain. Blue means lower values. Black dotted lines mark only the **initial winning-query fallback boundary**, not a local window or a causal error boundary. Symmetric-log coloring uses `linthresh=0.01` for display only, not solver epsilon or tolerance.

A–C share geometry/detail limits; D deliberately shows the complete domain. Purple solid contours are the method's zeros; teal dashed contours are reference zeros. Light blue indicates miss, pink extra, and pale purple both negative. Text statistics cover all XY nodes at the chosen native heading/speed, including nodes outside the displayed detail view; the maximum value difference is also over the complete XY slice. These slice counts differ from the all-state table above.

| Case | U: slice miss / extra | Full update: slice miss / extra |
|---|---:|---:|
| burger_A09 | 70 / 3 | 0 / 7 |
| burger_A15 | 6 / 3 | 0 / 4 |
| qbot_forward_A04 | 11 / 5 | 0 / 7 |
| qbot_forward_A15 | 44 / 5 | 0 / 6 |

![burger_A09: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/burger_A09.png)

![burger_A15: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/burger_A15.png)

![qbot_forward_A04: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/qbot_forward_A04.png)

![qbot_forward_A15: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/qbot_forward_A15.png)

The reference remains a numerical solution for **the same ideal rectangles and reference operator**, not analytical ground truth for complete physical obstacles. Native slice selection matches §9.1.

#### Reproduction and data

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_v0_reuse --workers 2
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.v0_reuse_diagnostics
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_v0_reuse --aggregate
```

[32-case summary](../nav_core/benchmarks/results/experiment_a/v0_reuse/summary.json) · [aggregate](../nav_core/benchmarks/results/experiment_a/v0_reuse/aggregate.json) · [ordering witnesses / controls](../nav_core/benchmarks/results/experiment_a/v0_reuse/diagnostics.json) · [figure metadata](../nav_core/benchmarks/results/experiment_a/v0_reuse/figures.json) · [driver](../nav_core/benchmarks/a_v0_reuse.py). Reproducible NPZ arrays remain local; PNG, JSON and code are retained in the repository. That initializer-only batch did not change navigation defaults or the production kernel; the later opt-in kernel change is documented in §9.4.

### 9.3 Primitive validation: length, rotation/interpolation, ODP and boundaries

2026-12-23: P1, P2 and P3 completed in order. **The core length-shift identity holds; general numerical rotation/reuse does not automatically preserve ordering; the legacy QBot speed sign-ghost breaks constant shifts.** These are single-rectangle controls, not another 32-case A1 run. No detection, placement length guards/caps or fallback are used: interpolation is called directly for the mathematical rectangle.

#### Mathematical statement

For identical dynamics, admissible controls and horizon,

$$
V^T_\ell(z)=\sup_u\min_{0\leq s\leq T}\ell(z^u(s)),\qquad
V^T_{\ell-c}=V^T_\ell-c,\quad c=L/2.
$$

The constant commutes with both min and sup, so `ell_L=ell_0-L/2` implies `V_L=V_0-L/2`. Trajectories and constraints do not change. Speed state constraints independent of V do not break this continuous identity. Spatial rotation additionally requires the corresponding dynamics/control symmetry. Approximating physical obstacles by rectangles is a separate issue.

The discrete identity requires `S_h(W-c)=S_h(W)-c`, including shifted terminal and prescribed boundary values. The reference convex max-neighbor stencil has this property; induction gives `F_{ell-c}^N(ell-c)=F_ell^N(ell)-c`. **Constant-shift equivariance does not imply that arbitrary rotate/interpolate commutes with solve.**

Clarification of §9.2: continuous rectangle-terminal minima for Burger A09 / QBot A04 are −1.706670 / −0.196637, whereas sampled-grid minima are −1.663638 / −0.154160. Witness U values −1.704983 / −0.190017 are below the sampled minimum but not the continuous minimum. These prove lower-order incompatibility with that J_h, not poorer accuracy relative to the continuum.

#### P1 — Single rectangle on one grid, no rotation/fallback

Locally solve `ell_0` using float64 `finite_reference`, then compare `V₀-L/2` with an independent solve from `ell_0-L/2`. This is not a comparison of two copies of the same subtraction. Model lengths are **0.4, 1, 2**. Every pair shares horizon, steps and operator, and its terminal Dirichlet boundary shifts consistently. Burger: 65×65×48, model T=1; QBot: 49×49×7×48, T=0.8, v∈[0.125,1].

| Dynamics | Maximum value discrepancy across three lengths |
|---|---:|
| Burger | 7.11e-15 |
| Forward-only QBot | 1.42e-14 |

**Passes to float64 roundoff.** Raw strict sign counts remain in JSON: roundoff near zero can change signs. We additionally record `miss_robust=count(U>=0 AND D<-1e-7)` and `extra_robust=count(U<0 AND D>1e-7)`; all P1 robust counts are zero. The threshold is diagnostic only, not solver epsilon or a safety margin.

![Same-grid primitive length validation](../nav_core/benchmarks/results/experiment_a/primitive_validation/primitive_shift.png)

Purple solid: `V₀−L/2`; teal dashed: independent rectangle solve; orange: terminal rectangle. Coordinates are model units. Slices use heading −90°, Burger v=1 / QBot v=0.5625.

#### P2 — Rotation/interpolation and joint grid refinement

Fix L=1 and center=(0,0); test **0°, 37°, 90°**. Within each refinement level, canonical V₀ and the direct rotated rectangle use the same local solver, horizon, grid and boundary rule. Reuse inverse-rotates x/y/theta and uses multilinear interpolation without fallback. Burger T=1, domain half=3.2; QBot T=0.8, half=2.4.

| Level | dx=dy | theta cells | Burger XY grid | QBot XY grid | QBot speed cells |
|---|---:|---:|---:|---:|---:|
| coarse | 0.20 | 24 | 33×33 | 25×25 | 5 |
| medium | 0.10 | 48 | 65×65 | 49×49 | 7 |
| fine | 0.05 | 96 | 129×129 | 97×97 | 11 |

Spatial, heading and speed grids are refined jointly; improvements cannot be attributed to dx alone. Finite-horizon comparisons use fixed common samples: XY∈[−1.2,1.2], spacing 0.05, 24 headings, QBot speeds 0.125/0.5625/1. Counts are identical across levels: 57,624 for Burger and 172,872 for QBot.

**0°/90° controls remain at roundoff (maximum <1e-13). The 37° results are:**

| Dynamics | dx | max error | mean error | slice contour distance | max(J_h − capped U) |
|---|---:|---:|---:|---:|---:|
| Burger | 0.20 | 0.234473 | 0.021889 | 0.098513 | 0.173873 |
| Burger | 0.10 | 0.138474 | 0.008664 | 0.034117 | 0.172137 |
| Burger | 0.05 | 0.101802 | 0.003984 | 0.015677 | 0.125369 |
| Forward-only QBot | 0.20 | 0.214316 | 0.014730 | 0.073031 | 0.130949 |
| Forward-only QBot | 0.10 | 0.123736 | 0.005231 | 0.024508 | 0.141798 |
| Forward-only QBot | 0.05 | 0.085157 | 0.002308 | 0.015677 | 0.108040 |

Value discrepancies compare matched-horizon numerical fields. Slice contour distance is an approximate symmetric Hausdorff distance between marching contours, densified to segment spacing ≤0.002 model units. It depends on evaluation-grid/contour discretization and is not a continuum error bound.

The final column separately computes stationary J_h (full F, tol=1e-8), comparing `min(U,ell)` on **native ROI nodes**. This is different from the finite-horizon direct field D. With a compatible initializer, finite-horizon fields should lie above the stationary limit; general-angle reuse can cross below it. The reported deficit is against a stopped numerical reference, not an exact J_h with a certified error bound.

**Value and selected-slice contour discrepancies decrease under refinement, but ordering is not automatically restored, and sign counts need not be monotone.** Finer grids alone do not certify `J_h<=U`.

![Rotation refinement](../nav_core/benchmarks/results/experiment_a/primitive_validation/rotation_refinement.png)

![Coarse and fine rotated rectangles](../nav_core/benchmarks/results/experiment_a/primitive_validation/rotation_examples.png)

The 37° figures use world heading −53° and QBot v=0.5625, interpolated to a fixed slice; this heading is not native at every level. Light blue is reference-only negative, pink reuse-only negative, and pale purple both negative, matching the A1 palette.

A domain control expands the medium half-width by 50%, keeping spacing, theta, speed and T fixed. Maximum reuse/direct changes in the common ROI are Burger 7.07e-9 / 1.09e-9 and QBot 8.05e-6 / 9.54e-7, much smaller than the 37° discrepancy. This checks finite-horizon fields only; it does not establish stationary domain independence.

#### P3 — Existing ODP exports versus local computation; speed boundary isolation

Existing exports use optimized_dp HJSolver, `accuracy=low`, BRT. QBot metadata explicitly records `solver=odp`; the older Burger metadata lacks this field, while its export workflow/history uses ODP. The local environment has no ODP/HeteroCL. **This is not a fresh local ODP execution:** a NumPy/Numba low kernel, checked against the existing NumPy Stepper at the single-step level, is compared with the existing ODP files.

The native export comparison has no rotation/interpolation/fallback and uses the original full grids/horizons: Burger 241×241×60, T=2; QBot 385×385×11×36, T=1.6. Float32, full global-CFL steps followed by a final partial step. `legacy` retains sign ghosts; `speed_only` changes only the speed boundary to constrained; `reference` additionally changes XY to terminal Dirichlet. Burger has no speed dimension, so its first two modes coincide. This reference mode is a float32/CFL control, not a bitwise reproduction of the earlier float64 driver.

| Dynamics | Local boundary mode | Steps | full-domain max error | ROI max error |
|---|---|---:|---:|---:|
| Burger | legacy | 124 | 2.86102e-06 | 4.76837e-07 |
| Burger | speed_only | 124 | 2.86102e-06 | 4.76837e-07 |
| Burger | reference | 124 | 4.67266 | 4.76837e-07 |
| Forward-only QBot | legacy | 201 | 1.90735e-06 | 4.76837e-07 |
| Forward-only QBot | speed_only | 201 | 1.90735e-06 | 4.76837e-07 |
| Forward-only QBot | reference | 201 | 1.95259 | 4.76837e-07 |

ROI is native XY∈[−1.2,1.2], all heading/speed states. **Changing XY boundaries can produce large whole-domain maxima while the ROI remains close; the full maximum alone does not diagnose primitive-interior failure.** JSON retains file SHA256, export metadata, solver steps and speed-slice comparisons.

Why can V₀ agree while subtracting L/2 disagrees with a direct rectangle solve? Canonical `ell_0>=0` and its tube value is nonnegative; subtraction introduces negative values. The legacy ghost rule

$$
B(W)=W_0+|W_1-W_0|\operatorname{sign}(W_0)
$$

generally violates `B(W-c)=B(W)-c` when the sign changes. The boundary rule changes even when the interior Hamiltonian retains translation equivariance.

Medium-grid controls, using the original production horizons and independent V₀ / L=1 rectangle solves, give:

| XY boundary | Speed boundary | max shift discrepancy | robust miss / extra |
|---|---|---:|---:|
| terminal Dirichlet | constrained | 2.86e-6 | 0 / 0 |
| sign ghost | constrained | 1.91e-6 | 0 / 0 |
| terminal Dirichlet | sign ghost + global LF | 0.0886625 | 74 / 0 |
| sign ghost | sign ghost + global LF | 0.0886625 | 74 / 0 |

Here miss is relative to the **direct rectangle solve with the same legacy boundary**, not physical safety. With speed sign ghosts, maximum discrepancies at v_min / middle / v_max are 0.0886625 / 0.0307624 / 0.00913414, showing propagation into interior speeds. Burger's two XY variants have shift discrepancy ≤2.87e-6; its outer XY values do not cross zero in this test, which does not make sign ghosts generally shift-equivariant.

![Speed boundary controls](../nav_core/benchmarks/results/experiment_a/primitive_validation/speed_boundary.png)

**Keep the findings separate: §9.2 already used the constrained-speed reference, so its actual-reuse mismatch cannot all be blamed on the legacy speed ghost. P2 reproduces rotation ordering violations within the same local reference; P3 identifies a separate production-boundary compatibility issue.**

#### Conclusions and next steps

1. **The primitive constant-length shift passes mathematical and local numerical checks.** §9.2 incompatibility should not be summarized as a refutation of primitive theory.
2. **General-angle discrete reuse can break ordering.** 0°/90° controls, refinement and domain expansion isolate this layer. Resampling error and Cartesian stencil anisotropy have not yet been separated individually; no continuum convergence rate is proved.
3. **The legacy QBot speed boundary is incompatible with constant shifts.** Prioritize an opt-in constrained-speed production comparison. This experiment does not establish repaired navigation, and changing speed boundaries alone does not remove rotation ordering issues.
4. Return to frozen A1 to isolate speed-boundary correction and rotation-compatible initialization. No epsilon, navigation defaults, ODP files or detection benchmark were changed.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p2
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.primitive_domain_control
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p3_boundary
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p3_export
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_primitive_validation
# Kernel checks without the unrelated ODP-dependent test conftest:
cd ..
PYTHONPATH=fast-brt NUMBA_NUM_THREADS=2 /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  fast-brt/tests/test_primitive_audit.py fast-brt/tests/test_theory_reference.py
```

[Aggregate](../nav_core/benchmarks/results/experiment_a/primitive_validation/aggregate.json) · [Domain control](../nav_core/benchmarks/results/experiment_a/primitive_validation/domain_control.json) · [Provenance](../nav_core/benchmarks/results/experiment_a/primitive_validation/provenance.json) · [Benchmark driver](../nav_core/benchmarks/a_primitive_validation.py) · [Local kernel](../fast-brt/fast_brt/primitive_audit.py). All 12 kernel/reference tests pass. PNG/JSON are retained; regenerable NPZ arrays remain local. No new Markdown document was created.

### 9.4 Production speed correction, separate resolution axes and frozen A1

This stage isolates numerical factors without adding detection, finite spatial windows, asynchronous deadlines or a new interpolator. Original ODP assets and navigation defaults are retained.

#### Production change

`Stepper4D(..., speed_boundary="constrained")`, `solve_window(..., speed_boundary="constrained")` and navigation's `corner_speed_boundary="constrained"` now select the same opt-in stencil; the default remains `"legacy"`. NumPy, Numba and packed implement it consistently; sync/delayed/thread use the shared SceneFilter solve entry. The mode requires `u_mode="max"` and speed-grid endpoints equal to the dynamics limits. An arbitrarily truncated speed window must not be interpreted as the physical speed limits.

For speed index k, use neighbors

$$
N^-_k(W)=\begin{cases}W_{k-1},&k>0\\W_k,&k=0,\end{cases}
\qquad
N^+_k(W)=\begin{cases}W_{k+1},&k<n_v-1\\W_k,&k=n_v-1.\end{cases}
$$

The speed increment is

$$
\Delta_v W_k=\Delta t\frac{a_{\max}}{\Delta v}
\left[\max(N^-_k(W),N^+_k(W))-W_k\right].
$$

Interior nodes use the max-neighbor upwind stencil. The minimum-speed endpoint permits inward acceleration/zero; the maximum permits inward deceleration/zero. This replaces the old speed Hamiltonian and field-dependent LF dissipation, removing dependence on speed sign ghosts. XY, theta, terminal cap, global CFL, stopping/reactivation and geometry remain unchanged. With fixed XY boundary data, periodic theta and valid CFL, the complete-domain experiment corresponds to §6's monotone stencil, with float32 production arithmetic versus float64 reference arithmetic. **The speed correction does not certify online frozen exteriors or initializer ordering.** It changes PDE boundary treatment, not `PrimitiveV0.interpolate` or out-of-table query values.

#### Independent theta and XY refinement

Use L=1, rotation=37 degrees. All spacings are in model units. Burger: half-domain=3.2, T=1. Forward-only QBot: half=2.4, T=0.8, **fixed seven speed nodes**. Retain multilinear interpolation and the float64 reference solver, with the same common query states as §9.3 (57,624 / 172,872). The controlled canonical tables are computed locally; they are not new production ODP exports. Production Burger / forward-only QBot already use XY spacing 0.05 / 0.025 and 60 / 36 theta nodes, respectively; these coarser controlled experiments are not direct recommendations for production resolution.

- Theta-only: fixed `dx=dy=0.1`, `n_theta=24/48/96`.
- XY-only: fixed `n_theta=48`, `dx=dy=0.2/0.1/0.05`.
- Fixed fine comparison: `dx=0.05,n_theta=96`, unchanged speed grid. This is another numerical field, not continuum truth.
- Every setting includes an unrotated length-shift control; all max errors are below 1e-12.

| Dynamics | Comparison | Coarse → middle → fine mean absolute value discrepancy |
|---|---|---|
| Burger | theta-only, paired-grid direct | 0.0117691 → 0.00866406 → 0.00834719 |
| Burger | XY-only, paired-grid direct | 0.0191208 → 0.00866406 → 0.00419924 |
| Forward-only QBot | theta-only, paired-grid direct | 0.00653675 → 0.00523138 → 0.00515487 |
| Forward-only QBot | XY-only, paired-grid direct | 0.0134915 → 0.00523138 → 0.00239151 |

The paired-grid direct rectangle solve changes with each grid. The figure therefore also compares every transported field with **one fixed fine direct field**. Increasing theta from 48 to 96 reduces paired discrepancy by only 3.7% / 1.5%, but reduces discrepancy against the fixed fine field by approximately 33% / 16%. Theta refinement is not useless. Halving XY spacing from 0.1 to 0.05 reduces paired discrepancy by approximately 52% / 54%. Maximum errors and zero-set sign counts need not improve monotonically; refinement alone does not certify `J_h<=U`.

![Independent resolution axes](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/axis_refinement.png)

![Independent resolution contour examples](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/axis_contours.png)

Purple solid: transported V₀−L/2 zero contour. Teal dashed: the current grid's direct numerical field. Orange: rectangle boundary. Light blue is reference-only negative, pink method-only negative, lavender both negative. Fixed world heading is −53 degrees and QBot model speed is 0.5625. Rotating the entire physical configuration while keeping relative state fixed still preserves the primitive query. This experiment compares two numerical paths, **not a physical BRT changing with world orientation**. Refinement changes both offline PDE discretization and interpolation; the discrepancy is not solely interpolation error.

#### Actual exported V₀ on frozen A1

Use the original 16 cases × 2 dynamics, including negative controls. Exactly reconstruct each T1 grid, ideal placed rectangles, joint terminal and outer XY terminal boundary; retain actual ODP assets and placement. Compute the float64 reference, then run the float32 production kernel from both `ell` (cold) and terminal-capped actual `U`. All interior nodes are initially active, with complete-domain residual closure, `tol=1e-6,max_sweeps=30000,commit_small_changes=False`. Execution uses a dependency-tracked active queue, **not a full Jacobi traversal every sweep**. There is no finite local-window approximation, obstacle-interior freezing or runtime deadline. Each speed mode gets its own terminal-start baseline. Legacy faithfully retains production behavior: cold and reuse freeze derivative bounds computed from their respective initializers, so these two legacy runs do not strictly share one operator. Constrained mode has no such field-dependent parameter and does share an operator across initializers.

Distinguish

$$
r_G=\|W-\min(W,F(W))\|_\infty,\qquad r_F=\|F(W)-W\|_\infty.
$$

`stats.converged` currently means only `r_G<=tol`. This benchmark separately scans the entire interior with the NumPy production stencil to compute `r_F`, retaining the same frozen derivative bounds in legacy mode. Small `r_G` and large `r_F` indicate unresolved upward proposals, not a fixed point of F.

Forward-only QBot A04:

| Speed mode | cold r_F | actual reuse r_F | cold vs float64 reference max error | reuse vs same-mode cold, ROI miss / extra |
|---|---:|---:|---:|---:|
| legacy | 0.0228644 | 2.02927 | 4.44534 | 40 / 1234 |
| constrained | 9.999e-7 | 2.02927 | 2.24029e-4 | 0 / 1416 |

Large full-domain discrepancies include far-field/boundary effects and are not physical collision measurements. **Speed correction resolves the terminal-start operator defect, while actual primitive initializer incompatibility remains.** The constrained cold difference from the float64 reference includes float32 arithmetic and active finite-tolerance stopping; a 1e-6 residual is not a 1e-6 value-error bound. Sign counts count discrete state samples: `miss=count(mask & W>=0 & J<0)`, not cases or collisions.

**All 32 cases are complete.** Pass means full-interior `r_F<=1e-6`; ROI sign counts sum all heading/speed states across each group of 16 cases. Every run passes its downward residual, so full-F failure is not exhaustion of the iteration budget.

| Dynamics / speed mode | cold full-F pass | largest cold r_F | largest cold vs float64 reference difference | reuse full-F pass | reuse vs cold, ROI miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger / legacy | 16/16 | 9.99891e-07 | 0.000145305 | 0/16 | 0 / 2,117 |
| Forward-only QBot / legacy | 0/16 | 0.057355 | 4.56645 | 0/16 | 1,036 / 16,737 |
| Forward-only QBot / constrained | 16/16 | 9.99931e-07 | 0.000330238 | 0/16 | 0 / 19,519 |

Constrained correction brings terminal-start to full residual tolerance in all 16 forward-only QBot cases; actual V₀ reuse remains unverified as an initializer satisfying `J_h<=U`. Legacy cold/reuse use different derivative bounds and serve as production behavior controls. Near-zero state signs are sensitive to float32 arithmetic and stopping tolerance; counts are not collision-risk measurements. Complete results, timings and provenance: [aggregate JSON](../nav_core/benchmarks/results/experiment_a/production_boundary/aggregate.json).

![Burger A09 production control](../nav_core/benchmarks/results/experiment_a/production_boundary/burger_A09.png)

![Forward-only QBot A04 production speed comparison](../nav_core/benchmarks/results/experiment_a/production_boundary/qbot_forward_A04.png)

![Forward-only QBot A15 production speed comparison](../nav_core/benchmarks/results/experiment_a/production_boundary/qbot_forward_A15.png)

Purple actual-V₀ updated fields are compared with teal **terminal-start production baselines** (a common operator in constrained mode; initializer-dependent derivative bounds in legacy mode), not physical-obstacle ground truth. Each plot is one native heading/speed slice; numerical tables include all states.

#### Decisions and reproduction

1. Keep constrained speed as an explicit production option. No navigation-default change or new closed-loop regression claim is made here.
2. **No mars-14 recomputation is requested yet.** Existing native ODP replay isolates the boundary issue; merely increasing `n_theta` cannot restore initializer ordering. Existing exports are preserved.
3. Next prioritize rotation/grid-compatible initialization, using existing same-grid direct single-face initialization as the correctness control. `U=ell` is the established valid fallback. Terminal caps, epsilon and longer descending iterations cannot repair an initializer already below J_h. No new certified reusable initializer is claimed here.
4. Keep multilinear interpolation, which preserves ordering of arrays on a common grid with common weights. An unverified cubic replacement may overshoot and is not the priority.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.primitive_axis_refinement
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_production_boundary --workers 2
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.summarize_production_boundary
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_axis_boundary
cd ..
PYTHONPATH=fast-brt NUMBA_NUM_THREADS=2 /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
 fast-brt/tests/test_speed_boundary.py fast-brt/tests/test_reactivation.py \
 fast-brt/tests/test_primitive_audit.py fast-brt/tests/test_theory_reference.py
PYTHONPATH=nav_core:fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m pytest -q \
 nav_core/tests/test_forward_study.py nav_core/tests/test_safety.py
```

[Resolution JSON](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/summary.json) · [Production A1 JSON](../nav_core/benchmarks/results/experiment_a/production_boundary/summary.json) · [Production driver](../nav_core/benchmarks/a_production_boundary.py). All 39 kernel/reference and 40 navigation integration/safety tests pass. Integration includes forwarding through the shared window-solver entry; no new navigation episodes were run. JSON retains source and primitive hashes; PNG/JSON are tracked and reproducible NPZ arrays remain ignored.

### 9.5 Primitive/update grid compatibility: sufficient ordering conditions and four-stage controls

Completed **24 main configurations (12 × 2 dynamics)** and six target-domain expansion controls. Every main configuration also compares a 1.5-times source domain. Four joint obstacle/grid/boundary translations and eight ascending-reference bracket checks provide additional controls. These are new controlled rectangle experiments, **not another run of the original 32 frozen A1 scenes**. All computations are local; production ODP assets, interpolation and navigation defaults are unchanged, with no epsilon added.

#### How is `J_h <= U <= ell` guaranteed?

Place all arrays on one finite grid with a common monotone propagation operator `S_h` and prescribed boundary b. Let

$$
\ell=\min_i\ell_i,\qquad F_\ell(W)=\min(\ell,S_h(W)),\qquad
F_i(W)=\min(\ell_i,S_h(W)).
$$

Overwrite each single-face terminal's outer boundary with the common b. The joint terminal-start stationary limit satisfies `F_ell(J_h)=J_h`. Define

$$
V_i^{(0)}=\ell_i,\qquad V_i^{(k+1)}=F_i(V_i^{(k)}).
$$

Because `ell<=ell_i`, `J_h=F_ell(J_h)<=F_i(J_h)`. Starting with `J_h<=ell<=ell_i`, monotonicity gives

$$
J_h\le F_i(J_h)\le F_i(V_i^{(k)})=V_i^{(k+1)}\le\ell_i.
$$

Thus for arbitrary finite budgets `N_i>=0`, which may differ across faces and **need not reach convergence**,

$$
\boxed{J_h\le U=\min_i V_i^{(N_i)}\le\min_i\ell_i=\ell.}
$$

Each terminal-start single-face sequence also has `F_i(V_i)<=V_i`, implying `F_ell(U)<=U`. This is the sufficient construction from §6. All 18 reference/audit tests pass, including six new 3D/4D unequal-budget union-ordering checks. The guarantee follows from the assumptions and induction; tests check implementation.

**Absence of rotation alone is insufficient.** A completely matched discrete construction works; mismatched spacing, grid phase or finite boundaries can violate its assumptions even without rotation. Conversely, arbitrarily rotated rectangles still satisfy the proof when their individual fields are directly recomputed on the common world grid/operator/boundary. The issue is transfer of a cached discrete V₀, not physical coordinate transformations. Multilinear interpolation preserves order between arrays on a shared grid with shared weights, not order against another PDE's `J_h`. Terminal capping fixes only the upper bound.

#### Controlled settings

All lengths use model units. Canonical terminal: `ell_0=max(|x|,sqrt(20)|y|)`. Rectangle: `ell_L=ell_0−L/2`, L=1; center means rectangle center. Use locally computed float64 V₀, not production ODP assets. Both dynamics have 48 heading nodes. Burger: speed=1, half-domain=3.2, T=1. Forward-only QBot: seven speed nodes over `[0.125,1]`, `a_max=1.25`, half=2.4, T=0.8. Every source/target shares the same finite time partition: 60 Burger steps and 57 QBot steps, removing time-step differences as a confound. Speed is constrained, theta periodic, and XY uses terminal Dirichlet data.

1. **Matched:** common h=0.1 or h=0.2, domain, origin, orientation, state axes, operator and boundary. Compare V₀−L/2 against an independently solved same-grid rectangle.
2. **Spacing only:** source h=0.05→target h=0.1 and 0.1→0.2, with identical origin/domain and nested nodes. Transfer uses direct integer indexing, **not interpolation**; interpolation at these nodes is independently checked for parity.
3. **Translation relative to the fixed world grid:** h=0.1, rectangle offset `(0.05,0.05)`, plus an integer offset `(0.1,0.1)`. The former introduces half-cell phase/interpolation; the latter needs no interior interpolation.
4. **Rotation:** a single 90°/37° rectangle; parallel and orthogonal pairs; an orthogonal pair globally rotated 37°; and a pair with relative angle 37°. Base orthogonal centers are `(-0.4,0)` and `(0,0.4)`; the parallel control uses `(-0.4,-0.3)` and `(0.4,0.3)`.

**Every case retains a theory control:** directly compute finite-horizon single-face fields on the target grid, with the common joint-terminal boundary, then form `U_oracle=min_i V_i`. This is the sufficient-construction correctness control, not another reusable-V₀ implementation. Run complete-domain G from both U_oracle and transported/capped U, and full F from the joint terminal. Tolerance is 1e-9, followed by 200 reference sweeps. There is no active-set cutoff, local window, obstacle-interior freezing or runtime deadline.

Where a translated/rotated source square cannot cover every face query at a target node, set the entire union initializer at that node to ell: explicit **terminal completion**, not the production lower fallback. Every reported ROI node is covered by every source table. ROI contains native XY nodes in `[-1.2,1.2]` and all heading/speed nodes. Identical boundary rules do not imply identical boundary locations; the domain controls below address that distinction. Transformed experiments are not claimed to be exactly conjugate finite-boundary problems.

#### Results: spacing alone can break ordering

The table reports **ROI `max(J_reference−U,0)`**, after terminal capping. The reference solves the specified target-grid numerical problem, not continuum ground truth.

| Configuration | Burger | Forward-only QBot |
|---|---:|---:|
| Matched h=0.1 | ≤1e-12 | ≤1e-12 |
| Matched h=0.2 | ≤1e-12 | ≤1e-12 |
| Exact restriction 0.05→0.1 | 0.09814281 | 0.08384342 |
| Exact restriction 0.1→0.2 | 0.15861919 | 0.13707095 |
| Integer translation (0.1,0.1) | ≤1e-12 | ≤1e-12 |
| Half-cell translation (0.05,0.05) | 0.16830255 | 0.16317490 |
| Single rectangle, 90° | ≤1e-12 | ≤1e-12 |
| Single rectangle, 37° | 0.17213620 | 0.14172886 |
| Parallel pair | ≤1e-12 | ≤1e-12 |
| Orthogonal pair | ≤1e-12 | ≤1e-12 |
| Orthogonal pair rotated 37° | 0.14032614 | 0.15055408 |
| Pair with 37° relative angle | 0.18177004 | 0.14867072 |

Both matched spacings agree to roundoff. The 90° control passes for this square XY grid and 48 headings. However, **exact restriction from 0.05 to 0.1 already yields approximately 0.098 / 0.084 violations without interpolation or rotation**. Fine and coarse stencils differ: `R S_h != S_H R`. Nested nodes do not make the discretized PDEs identical.

Across all 24 configurations, same-grid single-face oracle updates differ from the joint reference by at most **9.24283e-10** in the ROI. This isolates transfer compatibility rather than min-union itself. Integer translation and parallel/orthogonal pairs can have roundoff-level initial ROI ordering while their full-domain ordering fails near incompatible finite boundaries; subsequent G updates can propagate small discrepancies inward. **A zero in this ROI table is not a full-domain certificate**; JSON also records `initial_interior`.

The half-cell translation has a witness independent of the stopped reference: Burger's sampled terminal minimum is `−0.2763932023`, whereas one U value is `−0.4446957527`, below that discrete problem's global lower bound. The continuous rectangle minimum remains `−0.5`. Thus the primitive is not necessarily farther from continuum truth than the coarse-grid reference. Raising U merely to match a coarse grid is not a physical safety proof.

#### Reference brackets and boundary controls

For nested restriction, half-cell translation, single 37° and rotated-pair cases of both dynamics, also iterate full F from `L0=min(ell)` with boundary b. In exact arithmetic,

$$
L_k\le J_h\le F_\ell^n(\ell).
$$

The lower sequence increases while the upper sequence decreases. The largest ROI bracket width across eight checks is **3.41251e-08**, far below the observed ordering gaps. One Burger restriction witness has `U=−0.0635981695`, lower iterate `0.03454463894`, and upper iterate `0.03454463894`. These are float64 checks, not interval-arithmetic certification.

Independently enlarge source and target half-domains by 50% for half translation, single 37° and rotated-pair cases, retaining spacing, grid phase, state axes, dt and T. Across six target-domain controls, the largest ROI reference change is **0.000281679**, and the main lower-order gaps persist. Each case separately records source-only expansion changes in finite and updated fields. These are case-specific sensitivity checks, not a universal domain-independence theorem.

Finally translate the **obstacle, entire target grid and boundary together** by `(0.1,0.1)` or `(0.05,0.05)`. All four dynamics/offset controls agree over the entire finite-solve field to within **1.42109e-14**. Translation itself is correct; changing phase relative to a fixed world grid or failing to match the finite boundary creates different numerical problems.

The value-error figure selects the heading/speed slice containing each configuration's worst ROI lower-ordering witness. Blue means `U<J_reference`, the black star marks the witness, and red means larger U; the displayed color scale clips at ±0.2. It complements the fixed-slice zero-contour figures below.

![Ordering witnesses](../nav_core/benchmarks/results/experiment_a/grid_compatibility/ordering_witnesses.png)

![Burger four stages](../nav_core/benchmarks/results/experiment_a/grid_compatibility/burger_four_stages.png)

![Forward-only QBot four stages](../nav_core/benchmarks/results/experiment_a/grid_compatibility/qbot_forward_four_stages.png)

![Burger two-face controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/burger_two_faces.png)

![Forward-only QBot two-face controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/qbot_forward_two_faces.png)

Top row: initial U. Bottom: W after complete-grid update. Purple: method zero contour; dashed teal: target-grid reference; orange: rectangle boundaries. Light blue is reference-only negative, pink method-only negative, lavender both negative. Fixed slice is theta=−90°, Burger v=1 / QBot v=0.5625. Corner annotations use all ROI states, not only the displayed slice. Similar zero contours do not establish value ordering.

#### Decisions

- The guaranteed construction is explicit: common-grid/operator/boundary single-face fields, followed by min; single-face convergence is unnecessary.
- Finer primitives, integer spacing ratios and removal of rotation are not sufficient shortcuts.
- Retain same-grid oracle and `U=ell` as correctness controls. A reusable transfer used by the current theorem needs an upper-bound property relative to compatible single-face fields, or a justified upper error envelope. Empirical epsilon and ordinary interpolation do not provide that proof. Such certified reusable transfer is not implemented in this round.
- Preserve ODP assets. No mars-14 job is needed yet; resolve discrete compatibility before detection, windows and runtime acceleration.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.primitive_grid_compatibility --target-expansion-controls
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.grid_compatibility_brackets --robots burger
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.grid_compatibility_brackets --robots qbot_forward
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.grid_boundary_controls
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_grid_compatibility
cd ..
PYTHONPATH=fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
 fast-brt/tests/test_theory_reference.py fast-brt/tests/test_primitive_audit.py
```

[Summary / target-domain controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/summary.json) · [Burger brackets](../nav_core/benchmarks/results/experiment_a/grid_compatibility/brackets_burger.json) · [QBot brackets](../nav_core/benchmarks/results/experiment_a/grid_compatibility/brackets_qbot_forward.json) · [Joint translation controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/translated_domain_controls.json) · [Driver](../nav_core/benchmarks/primitive_grid_compatibility.py). Per-case records retain geometry, grids, common dt, source/field hashes, residuals, timings and full-interior/ROI metrics. PNG/JSON are retained; NPZ arrays are reproducible and ignored. No new Markdown document was created.

### 9.6 Actual V₀ and primitive-aligned local update (2026-12-23)

**This prototype uses the existing ODP NPZ arrays as the method initializer.** It does not replace them with freshly solved single-face fields. Implementation: [`fast_brt/aligned.py`](../fast-brt/fast_brt/aligned.py); runner: [`primitive_aligned.py`](../nav_core/benchmarks/primitive_aligned.py). It is opt-in research code; the navigation scheduler, existing world-axis windows and online defaults are unchanged.

#### Grid contract

| Item | Burger | Forward-only QBot |
|---|---|---|
| Actual asset | `v0_dubins_3d_linear_alpha20_low.npz` | `v0_dubins_4d_forward_linear_alpha20_low.npz` |
| Native array shape | 241 × 241 × 60 | 385 × 385 × 11 × 36 |
| Inherited spatial spacing | 0.05 model units | 0.025 model units |
| Inherited heading nodes | 60, spacing 6°, periodic | 36, spacing 10°, periodic |
| Inherited speed nodes | constant v=1 | all 11 nodes, 0.125…1, spacing 0.0875 |
| Prototype patch | 49 × 49 × 60 | 97 × 97 × 11 × 36 |
| Spatial domain / metric ROI | `[-1.2,1.2]²` / `[-0.6,0.6]²` | same, in model units |
| Physical conversion | length=0.1 m; time=1 s | length=1.6 m; time=2 s |
| Export horizon | 2 model time units | 1.6 model time units |

`PrimitiveAlignedPatch` selects unit-stride integer slices of V₀'s XY axes and inherits **every** heading/speed node. It does not round a world-window center or create a new heading discretization. Native state order is `(x,y,theta)` / `(x,y,v,theta)`; navigation's `(x,y,theta,v)` must be reordered before this API. All calculations use model units, radians and linear value encoding with alpha=20. The anchor rectangle center, rather than its free-facing face midpoint, defines the frame origin.

The shared operator is the existing convex max-neighbor LF/Euler stencil, implemented by `MonotoneReference` and compiled kernels. `F(W)=min(ell,S_h W)`; the descending update is `G(W)=min(W,F(W))`. Heading is periodic, speed uses the constrained endpoint rule, and XY boundary data remain fixed. CFL=0.8. Stored V₀ is float32 and this prototype propagates float64. This unifies the **two prototype paths**; it does not claim that the original ODP export or the default navigation solver already has identical boundary rules.

Remaining differences are explicit: the finite patch boundary differs from the export's large-domain sign ghost; QBot's constrained speed stencil differs from the legacy ODP speed sign-ghost/global-LF treatment; export precision and time partition differ; and a finite-horizon V₀ need not be stationary. Long-face collapse and queries outside the reliable V₀ domain are rejected here, rather than silently using a different formula or lower fallback. JSON records complete axes, units, frame, dt, asset SHA256, source hashes and transfer counts.

Explicitly, at an interior node s in the anchor frame,

$$
S_hW_s=W_s+\lambda_x(W_{s+\mathrm{sgn}(v\cos\theta')e_x}-W_s)
+\lambda_y(W_{s+\mathrm{sgn}(v\sin\theta')e_y}-W_s)
+\lambda_\theta(\max(W_{s-e_\theta},W_{s+e_\theta})-W_s)
+\lambda_v(\max(W_{s-e_v},W_{s+e_v})-W_s).
$$

Here `lambda_x=dt*abs(v*cos(theta′))/dx`, `lambda_y=dt*abs(v*sin(theta′))/dy`, `lambda_theta=dt*wMax/dtheta`, and `lambda_v=dt*aMax/dv` (zero for Burger). Their sum is at most one. An unavailable speed neighbor is the current node. This is the precise common operator used by both continuation paths.

#### Same V₀, two continuation paths

For anchor center c and angle beta, let R be its planar rotation:

$$
p'=R^T(p-c),\qquad \theta'=\theta-\beta,\qquad v'=v.
$$

The anchor initializer is **direct array indexing**, `U_i=V0[x_slice,y_slice,...]−L_i/2`. For a globally rotated/translated scene, the patch nodes rotate/translate with it; there is no interpolation in this initializer. This is an actual coordinate change, not resampling onto a fixed world grid.

For both Dubins dynamics, `Rᵀ[v cos(theta),v sin(theta)]=[v cos(theta′),v sin(theta′)]`; angular rate and acceleration are unchanged. Gradient transport is `grad_p V=R grad_p′ V`, with unchanged heading/speed components. The query implementation returns the derivative of its multilinear interpolant and tests it against finite differences away from knots.

Each case compares eight full-F steps from the **same capped actual V₀ union and same boundary data**: compiled canonical propagation, an independently vectorized stencil, and propagation with world velocities independently projected onto the anchor grid directions. Neither path starts from a recomputed single-face field, and neither is required to leave V₀ unchanged. Queries additionally compare direct nodes, the existing `PrimitiveV0.min_value` API, and jointly transformed scene/state coordinates. A fixed random seed, 20261223, selects 2,048 query nodes per case. The full-field continuation checks cover all patch nodes.

#### What `V_i^direct` means in this experiment

For a **single represented rectangle**, `V_i^direct` is a numerical finite-horizon solve from its terminal field on this specified patch, with this operator and the same fixed XY data. It is an evaluator, not an analytic solution or a replacement primitive. For pair cases the finite evaluator solves the **joint** rectangle terminal; its difference from a min-union includes the intended corner interaction and is not a pure interpolation-error measure.

The main boundary condition is `b=min(raw_union,ell)` on the outer XY nodes, frozen from the actual initializer. Both the cold evaluator and actual-V₀ continuation share b. This tests consistency **conditional on the cached exterior**. Because b itself comes from V₀, agreement here is not an independent validation of the complete physical BRT or exterior accuracy. A separate terminal-boundary control uses b=ell; it exposes the error from changing the boundary problem.

| Single primitive comparison at export horizon | Maximum absolute difference in ROI | Maximum over entire patch interior |
|---|---:|---:|
| Burger, L=0.6 / 1 / 2 | 1.37440e-6 for each | 2.85374e-5 for each |
| Forward-only QBot, L=1 | 2.47314e-5 | 0.0164090 |

Lengths and values are in model units. QBot's larger outer-interior discrepancy must not be hidden by the central ROI statistic. The comparison retains the boundary/operator/time-history differences above; it is not a universal error bound on reuse. The eight-step single-primitive continuation changes the field by up to **0.000145235 / 0.00593159** (Burger / QBot), while the two coordinate descriptions agree to roundoff. Finite exported horizon is therefore treated correctly rather than asserted to be stationary.

#### Two primitives and ordering

Anchor center is `(0,0)` in local coordinates. The second rectangle has center `(0.4,0.4)`, length 1, and relative angle 0°, 90° or 37°; the anchor also has length 1. The complete scene is placed at world center `(1.234,−0.789)` and rotated by 37°. This outer rigid transform is separate from the **relative** angle between faces. All represented rectangles remain inside the patch and all primitive queries remain inside the reliable source domain.

Parallel and orthogonal second faces use exact source nodes: 0.4 is an integer multiple of both spatial spacings, and 90° is a multiple of both heading spacings. The 37° face requires resampling; this is counted explicitly. Both raw union and `U=min(raw_union,ell)` are retained. Terminal capping ensures `U<=ell`, not `J_h<=U`.

The fixed-point evaluator iterates full F from the joint terminal with boundary b, tolerance 1e-8 and budget 6,000. An independent lower sequence starts at the global terminal minimum with the same b. The method iterates full G from the actual union. There is no active-set truncation, obstacle-interior freezing, detection or runtime deadline. Metrics use all heading/speed states in the ROI; JSON also reports the full interior. `miss=count(mask AND W>=0 AND J_h<0)` is a **discrete state-sample sign disagreement**, not a collision count or a continuous area.

| Dynamics / configuration | Second-face resampling | Initial ROI max(J_h−U,0) | Updated ROI max absolute difference | Updated miss / extra |
|---|---:|---:|---:|---:|
| Burger / single_L1.0 | — | 4.85443e-08 | 4.85443e-08 | 0 / 0 |
| Burger / parallel | 0/144060 | 4.85443e-08 | 4.85443e-08 | 0 / 0 |
| Burger / orthogonal | 0/144060 | 4.85443e-08 | 4.85443e-08 | 0 / 0 |
| Burger / oblique37 | 144060/144060 | 0.122376 | 0.122376 | 0 / 24 |
| Forward-only QBot / single_L1.0 | — | 9.99413e-08 | 9.99413e-08 | 0 / 0 |
| Forward-only QBot / parallel | 0/3725964 | 9.99413e-08 | 9.99413e-08 | 0 / 112 |
| Forward-only QBot / orthogonal | 0/3725964 | 9.99413e-08 | 9.99413e-08 | 0 / 0 |
| Forward-only QBot / oblique37 | 3725964/3725964 | 0.0811146 | 0.0811146 | 0 / 220 |

Across these cases, compiled and independently vectorized continuations agree exactly at the tested steps; projecting world dynamics changes continuation values by at most 2.22e-15. Global rigid-query difference is zero with node snapping; the existing query API differs by less than 1e-14. Gradient finite-difference errors are below 2e-8. The largest ROI upper/lower reference bracket width is 6.18e-7. Thus the approximately 1e-7 aligned-case gaps are numerical-scale discrepancies, not strict exact-arithmetic ordering certificates. The 37° gaps of 0.122376 / 0.0811146 remain far larger than their reference brackets (below 6.23e-9).

The 37° result is an ordering counterexample for this sampled problem, not merely an unconverged cold reference. Its lower-bracket witness remains positive. G can remove an overly large initial value but cannot raise an initial value below J_h; more descending iterations do not fix that error. Similar-looking zero contours do not establish value ordering.

Boundary control: Burger single L=1 has ROI lower gap **0.0488484** when this small patch uses b=ell, versus **4.85e-8** with its cached primitive boundary. Expanding the terminal-boundary patch to `[-2.4,2.4]²` reduces the central gap to **4.85e-8** and the finite-time ROI discrepancy to **1.37369e-6**. The expanded patch still has a large full-F residual near its altered boundary; this is a central-ROI sensitivity check, not full-domain equivalence. Boundary mismatch is independently important even when anchor interpolation is eliminated.

The oblique discrepancy concerns the entire transfer between a rotated canonical field and the anchor-grid PDE, including resampling and stencil compatibility. These tests do not separate a pure interpolation error from the discretized PDE's directional error; they do not indicate an incorrect rigid-coordinate formula.

![37-degree ordering gaps](../nav_core/benchmarks/results/experiment_a/primitive_aligned/ordering_gaps.png)

The heatmaps show U−J_h / W−J_h for the 37° second face. Blue means a lower-order violation; the black star marks the largest initial ROI witness, and colors clip at ±0.15. Unlike a zero contour, this exposes value-order errors away from the zero set.

![Burger aligned prototype](../nav_core/benchmarks/results/experiment_a/primitive_aligned/burger_aligned.png)

![Forward-only QBot aligned prototype](../nav_core/benchmarks/results/experiment_a/primitive_aligned/qbot_forward_aligned.png)

Top: actual V₀ union; bottom: full-G local update. Purple is method zero contour; dashed teal is the matched-patch numerical reference; orange is represented rectangle boundary. Dotted gray square is the metric ROI. Light blue / pink / lavender mean reference-only / method-only / shared negative states in the displayed slice. Each column chooses the heading/speed containing its largest initial ROI lower-order gap; annotations count **all** ROI states. Axes deliberately use the anchor frame and model units for this grid experiment, not a navigation map.

Full-G stopping and full-F stationarity remain distinct: aligned cases retain full-F residuals around 2e-7, reflecting numerical-scale discrepancies; the 37° cases retain **0.042981 / 0.021959**. QBot parallel also has 112 strict zero-sign extra samples, all removed by the reported `1e-7` robust-reference threshold. The saved timings include reference/bracket computations; they are not real-time navigation latency measurements.

#### Decision and reproduction

**Keep the aligned prototype.** It removes anchor resampling and preserves scalar queries, dynamics and gradients under a common rigid transform. It does **not** establish arbitrary-geometry ordering: the next targeted problem is the second primitive's 37° transfer and a justified upper-bound construction. Increasing resolution or adding an empirical epsilon is not a proof. Keep boundary compatibility as a separate requirement. No new mars-14 export is needed for this prototype, and it is not yet connected to asynchronous navigation/window caching.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.primitive_aligned --robots burger --overwrite
$PY -u -m benchmarks.primitive_aligned --robots qbot_forward \
  --cases single_L1.0 parallel orthogonal oblique37 --overwrite
$PY -u -m benchmarks.primitive_aligned --robots burger --boundary terminal --overwrite
$PY -u -m benchmarks.primitive_aligned --robots burger --cases single_L1.0 \
  --half 2.4 --boundary terminal --suffix _expanded --overwrite
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_primitive_aligned
cd ..
PYTHONPATH=fast-brt $PY -m pytest --noconftest -q \
  fast-brt/tests/test_aligned.py fast-brt/tests/test_primitive_audit.py \
  fast-brt/tests/test_theory_reference.py fast-brt/tests/test_speed_boundary.py
```

`--overwrite` explicitly recomputes results after source changes; otherwise matching checkpoints resume. [Summary](../nav_core/benchmarks/results/experiment_a/primitive_aligned/summary.json). JSON/PNG are retained, NPZ arrays are ignored and reproducible. Tests cover native-node reads, independent continuation, frame/dynamics/gradient transport, second-face alignment, and rejection of fallback/collapse; the combined suite passes **30 tests**. No new Markdown document was added.

### 9.7 Does an actual cached union converge once ordering holds? (2026-12-23)

**Yes, under the stated discrete assumptions; the cached V₀ remains central.** This experiment separates three claims: the conditional convergence theorem, what happens to the unchanged exported union, and whether restoring the initializer hypothesis removes the discrepancy. It uses the same two actual NPZ assets and the single / parallel / orthogonal / 37° configurations of §9.6. There is no online detection, asynchronous delay, active-set selection, obstacle-interior freezing or realtime deadline.

#### The conditional result, explicitly

Fix geometry, a finite calculation domain, its boundary data b and the monotone continuous operator `F(W)=min(ell,S_h W)`. Here ell includes the prescribed b on boundary nodes. Define the intended discrete reference by the descending cold sequence:

$$
J_h=\lim_{k\to\infty}F^k(\ell),\qquad G(W)=\min(W,F(W)).
$$

Suppose this sequence is bounded below and the initializer has the same boundary and satisfies `J_h<=U<=ell`. Continuity gives `F(J_h)=J_h`. Monotonicity of G and the descending cold sequence then give

$$
J_h=G^k(J_h)\le G^k(U)\le G^k(\ell)=F^k(\ell)\longrightarrow J_h.
$$

Thus **the full descending iteration from that U converges to the same J_h**. U need not be a fixed point or equal a direct single-face solve. It may come from the actual cached V₀, provided the ordering/boundary assumptions hold. This argument identifies the cold-sequence limit; it does not require asserting that every possible fixed point is unique. It is a discrete statement, not a proof that this finite-domain J_h equals the continuous physical BRT.

Conversely, if a state s has `U(s)<J_h(s)`, then every descending iterate satisfies `W_k(s)<=U(s)<J_h(s)`. The initial deficit is an unavoidable error floor. G can stop at `G(W)=W` while `F(W)>W`; a small downward residual alone cannot establish convergence to J_h.

There is also a useful approximate version for this nonexpansive stencil. If `J_h−epsilon<=U<=ell`, let `U_plus=min(ell,U+epsilon)` with b unchanged. Then `J_h<=U_plus<=ell`, and nonexpansiveness gives `||G^k(U)−G^k(U_plus)||_infinity<=epsilon`. Consequently,

$$
\limsup_k\|G^k(U)-J_h\|_\infty\le\epsilon.
$$

This explains why a small initial lower-order defect can leave a small persistent error without invalidating the convergence mechanism. A useful deployment result would need a justified bound on that defect without knowing J_h; the reference-assisted diagnostic below does not supply such a bound online.

#### Actual experiment and ordering control

The domain and boundary are unchanged from §9.6: native V₀ spacing and all theta/speed nodes; XY domain `[-1.2,1.2]²`; b is the frozen capped cached union. All interior states of this **entire calculation domain** are updated, not only the earlier central ROI. Its finite boundary still defines the problem; “full update” does not mean an infinite spatial domain or an independently certified exterior. Initializer and terminal SHA256 hashes are checked against §9.6 before solving.

Upper and lower reference sequences are independently computed at residual tolerance 1e-12, budget 12,000, with identical b. The upper sequence starts at ell; the lower at `min(ell)` with b imposed. This tightens the reference bracket rather than treating a small residual as an error bound. Every saved result reports the full-interior bracket width.

Two complete-grid G traces are run:

1. **Unchanged actual cached union:** the existing length shifts, placement, min and terminal cap. No direct field replaces the initializer.
2. **Reference-assisted ordering control:** measure `delta_ref=max_s(upper−U,0)+1e-12`, rounded upward, then use `U_test=min(ell,U+delta_ref)` in the interior and keep b unchanged. Verify `upper<=U_test<=ell` nodewise. This retains the same actual cached field plus a scalar; it is explicitly a **theorem diagnostic**. Its scalar depends on a cold reference, so it is not an online procedure, a proposed default epsilon, or a demonstrated reference-free upper-bound transfer. The large 37° lift in particular is not proposed for deployment.

Checkpoint sweeps are 0, 1, 2, 4, …, 8,192, stopping earlier only when the independently checked downward residual becomes exactly zero in float64. At each checkpoint record full-F residual, downward-G residual, error to the upper reference, distance outside the reference bracket, terminal-order violation and discrete sign counts. Monotone decrease and unchanged boundary are checked after every block. The `full_f` cold fields are evaluators/calibration controls; all method traces originate from actual V₀.

| Dynamics / case | Raw final error | Diagnostic scalar lift | Ordered-control final error | Ordered-control full-F residual |
|---|---:|---:|---:|---:|
| Burger / single_L1.0 | 1.99883e-07 | 1.99884e-07 | 1.75793e-12 | 1.77636e-15 |
| Burger / parallel | 1.99883e-07 | 1.99884e-07 | 3.8054e-12 | 1.77636e-15 |
| Burger / orthogonal | 1.99883e-07 | 1.99884e-07 | 2.19336e-12 | 1.77636e-15 |
| Burger / oblique37 | 0.122376 | 0.122376 | 2.52065e-12 | 1.77636e-15 |
| Forward-only QBot / single_L1.0 | 2.24155e-07 | 2.24156e-07 | 2.46132e-11 | 2.66454e-15 |
| Forward-only QBot / parallel | 2.24155e-07 | 2.24156e-07 | 3.66472e-11 | 2.66454e-15 |
| Forward-only QBot / orthogonal | 2.24155e-07 | 2.24156e-07 | 4.25668e-11 | 2.66454e-15 |
| Forward-only QBot / oblique37 | 0.0811146 | 0.0811146 | 2.88494e-11 | 2.66454e-15 |

All **8/8 ordering controls** converge to the reference bracket's numerical accuracy. Maximum final full-interior error is **4.25668e-11**, maximum full-F residual **2.66454e-15**; the widest independent reference bracket is **8.27098e-11**. All raw and ordered traces reach a float64 G fixed point before the sweep cap. Raw aligned configurations retain approximately 2e-7 error; raw 37° pairs retain 0.122376 / 0.0811146. These are complete-domain values, so they differ from §9.6's central-ROI statistics.

The approximately 1e-7 aligned gaps from §9.6 were **numerically small**, not exact satisfaction of the theorem premise. The raw trace therefore need not reach zero error, even after queue exhaustion. The restored-order control answers the user's conditional question directly; it must not be presented as proof that the original raw union already had correct ordering.

![Complete-domain convergence](../nav_core/benchmarks/results/experiment_a/primitive_convergence/convergence.png)

Purple: unchanged cached union; teal: the same field with the explicitly reference-assisted scalar lift. Gray dotted line: independent upper/lower reference bracket width. These curves use every interior state, not a selected slice or an online deadline. A reference-stopping error of order the bracket width can remain when a method iterate is closer to the fixed point than the stopped upper reference.

![Full fixed-point residual](../nav_core/benchmarks/results/experiment_a/primitive_convergence/full_residual.png)

![37-degree ordering control](../nav_core/benchmarks/results/experiment_a/primitive_convergence/oblique_control.png)

The final figure holds a witness heading/speed slice fixed across initial, raw-updated and ordering-control-updated panels. Blue means values below the numerical reference. The star locates the worst full-interior initial lower-order witness. The geometry/operator/boundary are identical across columns.

#### Why can placement break ordering?

Global rigid-coordinate invariance remains true. The numerical requirement is stronger: a transferred cached field must be compatible with the **target stencil**. Let T_i denote placement/resampling of a length-shifted canonical field. In general,

$$
F_{i,h}^{\mathrm{target}}(T_iV_0)
\ne T_i(F_h^{\mathrm{canonical}}V_0).
$$

For a general relative angle, target neighbors map to rotated, off-node canonical locations. Interpolating a propagated canonical array is not the same operation as taking a target-grid PDE step of the interpolated array. Multilinear interpolation preserves order between two source arrays using the same weights; it does not automatically order that interpolant against an independently discretized target-grid J_h. The min operation does not create a one-sided guarantee missing from a constituent field.

The new sparse diagnostic evaluates both one-step paths on the **same actual winning primitive**, with the same dt and constrained monotone operator. It evaluates the canonical step only at required interpolation nodes, without recomputing a canonical primitive or changing the initializer. This controls for coordinate-formula mistakes and finite-horizon reinitialization.

| 37° witness | Anchor state | Cached U | Reference lower / upper | One-step commutator |
|---|---|---:|---|---:|
| Burger | (0, 0.1, 36°) | -0.265643364 | -0.143266996 / -0.143266996 | 0.0285974524 |
| Forward-only QBot | (0.2, 0.25, 1, 40°) | -0.401689706 | -0.320575129 / -0.320575129 | 0.0151062597 |

State order is `(x,y,theta)` / `(x,y,v,theta)`, in model units. In both 37° cases the winning field is the second primitive. The aligned controls have commutators at roundoff. Burger’s oblique witness maps to canonical approximately `(−0.499999, 0.00113536, −1°)`, between source XY/heading nodes: placed-then-stepped value is −0.237045918, while stepped-then-placed is −0.265643370.

For the tiny aligned discrepancy, there is a concrete precision witness. Burger’s single-face source query is 4.248528957366943, exactly `float32(ell_0)`, while float64 ell_0 is 4.248529157249601. QBot’s corresponding values are 5.031152725219727 and 5.031152949374526. Their differences explain the approximately 1.99883e-7 / 2.24155e-7 worst-state deficits; the target reference at those states equals ell_L. These witnesses are at source nodes, so no interpolation is involved. This identifies the aligned error floor at these points, not a universal bound on every exported value.

The one-step commutator diagnoses transfer/stencil incompatibility; it is not claimed to equal the accumulated fixed-point error or to separate interpolation error from directional PDE discretization error. The 37° negative controls show that additional descending iterations cannot repair an initializer already below the required discrete reference.

#### Next step and commands

The convergence mechanism is retained. Keep **offline actual V₀ → length reuse/placement → primitive union → online local update** as the method. The remaining task is a reference-free way to control the lower-order error of oblique placement, with explicit boundary compatibility. The diagnostic scalar here is evidence about the hypothesis, not that solution. No production defaults or assets have changed; no mars-14 job is needed for these tests.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.primitive_convergence --robots burger
$PY -u -m benchmarks.primitive_convergence --robots qbot_forward --cases single_L1.0 parallel
$PY -u -m benchmarks.primitive_convergence --robots qbot_forward --cases orthogonal oblique37
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_primitive_convergence
cd ..
PYTHONPATH=fast-brt $PY -m pytest --noconftest -q \
  fast-brt/tests/test_aligned.py fast-brt/tests/test_primitive_audit.py \
  fast-brt/tests/test_theory_reference.py fast-brt/tests/test_speed_boundary.py \
  fast-brt/tests/test_transfer_diagnostics.py
```

The two QBot commands may run in parallel; they write disjoint checkpoints. Existing matching checkpoints resume. [Driver](../nav_core/benchmarks/primitive_convergence.py), [sparse diagnostic](../fast-brt/fast_brt/transfer_diagnostics.py), [summary](../nav_core/benchmarks/results/experiment_a/primitive_convergence/summary.json). Tests: **32 passed**, including sparse/full-field propagation parity for both state dimensions and speed endpoints. Results are float64 numerical evidence, not interval-arithmetic certificates. This section updates the existing document; no new Markdown file is introduced.

### 9.8 Why direct unions preserve ordering while scaled cached unions can fail; a reference-free bound (2026-12-23)

**The main deficit is localized to the placed cached field of the 37° second face. It lies below the corresponding target-grid direct field and, at some states, below the joint J_h. Taking min inherits this constituent violation; it does not invalidate an ordering that all inputs already satisfy.** Two reference-free sufficient constructions are implemented and validated: a cold-seeded cached-floor envelope, and a warm upward projection from the actual cached union followed by a supersolution certificate. The latter avoids terminal cold initialization, but both still require target-grid propagation. These are correctness baselines, not free transfers or demonstrated online optimizations.

#### Objects and experiment: V₀ remains the actual offline asset

Use the same two NPZ assets as §9.6, with parallel, orthogonal and 37° two-face configurations for Burger and forward-only QBot: 6 cases. The anchor rectangle has center=(0,0), angle=0; the second has center=(0.4,0.4), angle=0/90/37°; L=1, in model units. A common global rotation of 37° is applied, while the calculation grid follows the anchor primitive. Native XY spacing and all theta/speed nodes are retained over `[-1.2,1.2]²`. These are constructed transfer controls, not new A1 detection/navigation scores.

- `P_i`: actual cached V₀ after length shift and placement/query, capped by that rectangle's terminal `ell_i`. The anchor reads native nodes; the second face is interpolated when needed. All fields receive the same fixed XY boundary b from the original cached union.
- `ell=min_i ell_i`: the joint terminal of these **represented rectangles**, not an independent physical-obstacle truth.
- `F_i(W)=min(ell_i,S_h W)` and `F(W)=min(ell,S_h W)`: the same target grid, monotone constrained-speed stencil and b.
- `D_i=F_i^N(ell_i)`: a finite single-face direct field used only as a diagnostic. It is neither analytic nor a newly exported canonical V₀. N=`ceil(export_horizon/dt)`: 124 for Burger, 201 for forward-only QBot. The actual horizon=N·dt is slightly above the export horizon and is saved precisely in JSON.
- `J_h=lim F^k(ell)`: the stationary discrete reference for that joint terminal/operator/finite-boundary problem. Independent upper/lower sequences use tolerance=1e-11 and budget=12,000; bracket widths are recorded rather than treating residuals as error bounds.

Why is a direct union ordered? Since `ell_i>=ell`, `J_h<=ell_i` and `F_i(J_h)>=F(J_h)=J_h`, monotonicity gives, for every finite N,

$$
D_i=F_i^N(\ell_i)\ge J_h,
\qquad J_h\le\min\{\ell,\min_iD_i\}\le\ell.
$$

Single-face convergence is unnecessary for this argument, but common operator/boundary and terminal ordering are essential. Arbitrary direct fields with different boundary data do not inherit this proof. The actual `P_i=T_i(V_0-L_i/2)` has no corresponding target-grid dominance guarantee. Continuous relative-pose invariance does not automatically give an interpolated discrete field this one-sided property.

#### Hybrid replacement isolates the responsible face

Replace only one P_i by diagnostic D_i and hold everything else fixed. The metric is `max(J_h−U,0)` over **every interior state of the entire calculation domain**, not unsafe-set area or collisions.

| 37° pair initializer | Burger | Forward-only QBot |
|---|---:|---:|
| Both actual cached fields: min(P₀,P₁) | 0.122376 | 0.0811146 |
| Replace anchor only: min(D₀,P₁) | 0.122376 | 0.0811146 |
| Replace oblique face only: min(P₀,D₁) | 1.99883e-7 | 2.24155e-7 |
| Both direct fields: min(D₀,D₁) | 1.77636e-15 | 8.88178e-16 |

Every union is also capped by ell. Raw parallel/orthogonal deficits remain approximately 2e-7, with principal witnesses consistent with §9.7's float32 terminal quantization; small is not exactly zero. Replacing the oblique face removes the large deficit; replacing the anchor does not.

![Hybrid ordering diagnosis](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/hybrid_diagnosis.png)

A concrete Burger witness in anchor coordinates is `(x′,y′,theta′)=(0,0.1,36°)`:

| Field | Value |
|---|---:|
| P₀ | −0.052786410 |
| P₁ (37°) | −0.265643364 |
| D₁ | −0.139562055 |
| Joint J_h | −0.143266996 |
| B₁ constructed below | −0.139079068 |

The cached union selects P₁, already about 0.1224 below J_h; descending updates cannot raise it back. D₁ and B₁ are above J_h, allowing subsequent joint updates to converge downward. **This does not show that the length formula V₀−L/2 is wrong. It shows failure of one-sided compatibility after placement against the target discretization.** Section 9.3 separately validates length shifts under the same operator; §9.7's same-cache one-step commutator directly shows that resampling and target propagation do not commute. The discrepancy combines interpolation and grid/stencil discretization; it cannot all be attributed to interpolation alone.

#### Separate the common boundary's contribution

The common b comes from the joint union, so even a single-face direct field sees the other face's low values on the window boundary. Reporting only `max|P_i−D_i|` confounds this effect: Burger common-boundary absolute differences reach about 4, whereas the relevant lower deficit is about 0.126. Additional controls freeze each face's **own cached boundary**:

| Own-boundary control, full interior | Burger max abs / max(D−P,0) | Forward-only QBot max abs / max(D−P,0) |
|---|---:|---:|
| Anchor face | 2.92860e-5 / 1.99883e-7 | 0.0165034 / 2.24155e-7 |
| 37° face | 0.126086 / 0.126086 | 0.0811147 / 0.0811147 |

The oblique deficit persists without the joint boundary. The anchor's two-sided absolute differences, particularly QBot's 0.0165, also include native-export/target-operator, horizon and finite-boundary propagation differences; this experiment does not eliminate each remaining positive discrepancy separately. Own-boundary controls diagnose attribution, not the common-boundary joint ordering theorem.

#### Reference-free construction: a cached-floor upper envelope

For each actual placed field `P_i<=ell_i`, define

$$
B_i^0=\ell_i,\qquad
B_i^{k+1}=\min\bigl\{B_i^k,\ell_i,\max\{P_i,F_i(B_i^k)\}\bigr\},
\qquad U_{\mathrm{bound}}^k=\min\{\ell,\min_iB_i^k\}.
$$

All fields retain boundary b. Inputs are only **actual P_i, ell_i, target operator and step budget**: no D_i, J_h, reference-derived scalar or reference-error mask. The benchmark constructs every bound checkpoint before computing the stationary reference used for evaluation. P_i is a floor throughout propagation: `E_i^k=B_i^k−P_i>=0`. The output is the actual cache plus a spatial error envelope, not a replacement of the cached asset by a direct field.

**Why is every budget valid?** If `B_i^k>=J_h`, then

$$
F_i(B_i^k)\ge F_i(J_h)\ge F(J_h)=J_h.
$$

All three arguments of the outer min are therefore at least J_h. Starting from `B_i^0=ell_i>=J_h`, induction gives

$$
P_i\le B_i^{k+1}\le B_i^k\le\ell_i,
\qquad J_h\le U_{\mathrm{bound}}^k\le\ell\quad\text{for every }k.
$$

This permits arbitrary relative placement angles because P_i itself need not satisfy the lower ordering. The cost is **seeding the envelope from the known upper terminal**. Section 9.7's squeeze result then guarantees that complete descending joint updates converge to the same J_h. Budget controls closeness to the cache, not validity of the inductive ordering argument.

The Numba float64 implementation disables fastmath and uses `nextafter(...,+inf)` after each stencil subtraction, nonnegative multiplication and addition; min/max retain the bound. A strict CFL margin ensures monotonicity of the stored-coefficient stencil. The proof concerns the real-arithmetic operator with **stored float64 coefficients, sampled terminals and specified boundary**. It is not an interval certificate for trigonometric sampling, the source float32 V₀, geometry coverage or the continuous physical BRT. New tests compare a one-step upper bound with 80-digit Decimal arithmetic and check monotone descent, terminal cap, cached floor and boundary preservation. The related suite including the warm certificate below has **38 passing tests**.

A residual-only scalar correction cannot simply replace this construction. Without an additional comparison/contraction/exit-time bound, a small residual does not establish closeness to the selected cold fixed point; a general monotone operator can even have multiple fixed points. This construction uses induction from ell, not a guessed epsilon derived from a residual.

#### Results, figures and cost

Per-face budgets are 8 / 32 / 128 / 256 sweeps, with every checkpoint evaluated against the common reference. At budget 256, the 37° pairs give:

| Full-interior metric | Burger | Forward-only QBot |
|---|---:|---:|
| max(U_bound−raw union) | 0.126564 | 0.0812382 |
| mean(U_bound−raw union) | 0.00115451 | 0.000217330 |
| Samples changed by ≤1e-6 relative to raw union | 85.18% | 93.71% |
| max(J_reference−U_bound,0) | 0 | 0 |
| Max absolute error after complete G updates | 7.85683e-12 | 2.47130e-11 |
| Full-F residual after complete G updates | 7.39031e-12 | 9.48619e-12 |
| Reference upper/lower bracket width | 3.53138e-11 | 5.80675e-10 |
| Recorded wall time for both face envelopes | 1.52 s | 60.53 s |

Retention percentages count differences ≤1e-6; they are **not exact locked-node counts, computation saved or speedups**. Recorded wall times include environment/JIT and concurrent contention effects and are not a paired performance benchmark. The current kernel uses complete-grid sweeps; QBot has about 3.57 million interior states. No active-set acceleration was implemented here. Burger's two envelopes stop changing in float64 after about 153 / 212 sweeps. QBot need not reach an envelope fixed point at budget 256 for the inductive bound to hold.

At budget 256 every interior sample in both dynamics' parallel/orthogonal cases differs from the raw union by ≤1e-6. The [summary](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/summary.json) retains all 6 pair controls, ordering checks, reference brackets, joint continuations, source hashes and timings. Direct-union and bound-union continuations are separately validated.

![Bound fields](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/bound_fields.png)

Each row fixes one witness heading/speed in anchor coordinates. Columns 1/2/4 show signed errors to J_h for the raw cached union, direct union and fully updated bound, respectively; blue means below J_h, with color limits clipped to ±0.15. Column 3 shows nonnegative correction `U_bound−U_raw`. Purple solid lines are the displayed field's zero contour; teal dashed lines are J_h=0. The star marks the raw ordering witness. Full state-space metrics are in the table; a single slice does not establish behavior at every state.

![Envelope budgets](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/bound_budgets.png)

**An upper initializer bound is not a conservative safety-value certificate.** When `U_bound>=J_h`, its negative set may be smaller. Before joint updates, these 37° pairs still have Burger 2,157 / QBot 15,227 misses, where `miss=count(mask AND U_bound>=0 AND J_reference<0)`. After complete joint updates, both miss and extra counts are zero. The bound prevents downward-only iteration from being trapped by values already too low; it does not justify skipping local updates and using the bound directly as a certified safety filter.

#### A more direct route: actual-cache warm start and a discrete supersolution certificate

The cold envelope has broader assumptions but substantial propagation cost. A further result uses the **spatial structure of the current Burger / forward-only QBot stencil** to obtain a sufficient certificate without starting from ell:

$$
U\le B\le\ell,\qquad B|_{\partial\Omega}=b,\qquad F(B)\le B
\quad\Longrightarrow\quad J_h\le B\le\ell.
$$

This does not follow from monotonicity alone. It additionally uses a finite XY domain, common fixed boundary, nonnegative stencil weights, and **strictly positive speed at every node, providing a positive-weight spatial path to the XY boundary at fixed theta/v**. Both tested dynamics satisfy these assumptions; normal-QBot with a v=0 node is not covered and is explicitly rejected by the implementation.

**Discrete comparison proof:** suppose `d=max(J_h−B)>0`. Its maximizer is interior; `J_h<=ell` implies `B<ell` there. Thus `F(B)<=B` gives `S_h B<=B`, while `J_h=F(J_h)<=S_h J_h`. Consequently,

$$
d\le(S_hJ_h-S_hB)(s)\le d.
$$

The second inequality follows from convex nonnegative weights and `max(a)-max(b)<=max(a-b)`. Equality requires every positive-weight, control-independent spatial neighbor to attain the same maximal difference d. Follow the larger of the `|c_x|` and `|c_y|` branches repeatedly, keeping theta/v and direction fixed. Positive speed makes its weight nonzero; the finite rectangular grid eventually reaches an XY boundary, where the difference is zero: a contradiction. Hence d≤0. This is a maximum principle for the stored finite-domain stencil, not an assumption that all continuous controlled trajectories leave the domain.

Starting from the actual cached **union U**, perform an upward projection:

$$
B^0=U,\qquad B^{k+1}=\min\{\ell,\max(B^k,F_{\uparrow}(B^k))\}.
$$

Here `F_up` rounds every stencil arithmetic operation upward and satisfies `F_up(B)>=F(B)`. Iteration preserves `U<=B^k<=ell`, raises values only where necessary, and neither substitutes a direct field for V₀ nor cold-starts from the terminal. **Certification requires a complete sweep confirming `F_up(B)<=B`, with violating_nodes=0.** A positive residual, even 1e-10, does not pass. Intermediate finite-budget fields can remain below J_h, unlike the anytime cold envelope.

This is consistent with §9.7: a fixed point of `G(W)=min(W,F(W))` only implies `W<=F(W)`, the opposite direction. The new certificate requires the **supersolution inequality `F(B)<=B`**, together with the separately established comparison principle. The two inequalities cannot be interchanged.

The kernel receives only U, ell and the operator. The benchmark opens the saved J / lower arrays for evaluation only after certification. New unit tests cover 3D/4D supersolution checks, complete joint descent, the real stencil inequality using 80-digit Decimal arithmetic, and explicit rejection of zero-speed cases.

Both actual cached 37° pairs are complete:

| Warm projection metric | Burger | Forward-only QBot |
|---|---:|---:|
| Full sweeps to strict certification | 167 | 836 |
| Final outward positive residual / violating nodes | 0 / 0 | 0 / 0 |
| Max correction | 0.126557 | 0.0812382 |
| Mean correction | 0.000923580 | 0.000207348 |
| Samples changed by ≤1e-6 relative to raw union | 86.98% | 94.00% |
| Exactly unchanged samples | 61.20% | 71.10% |
| Max error after complete joint updates | 7.85483e-12 | 2.12802e-11 |
| Recorded projection + certificate wall time | 1.00 s | 102.04 s |
| Recorded subsequent joint-update wall time | 0.30 s | 51.75 s |

All proportions and max errors use the full interior state space. At 512 sweeps QBot still had positive residual=2.075e-11 and 108,494 nodes violating the strict inequality, so certification was explicitly rejected; it passed at 836 sweeps. **Warm start does not mean this implementation is already faster: QBot's strict certificate costs more than the 256-budget cold envelope.** This validates feasibility, not a speedup or online readiness. Exactly unchanged samples are also not a count of nodes that may be frozen early: later neighbor changes can activate them during upward propagation.

![Warm initializer certificate](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/warm_certificate.png)

Left: nonnegative corrections on the same witness slice. Right: full-interior outward positive residual; only its final zero passes certification. Zero is plotted at 1e-18 solely for the logarithmic axis. Before joint updates, the warm bounds still have 2,136 / 15,198 discrete sign misses; after complete updates, miss and extra counts are both zero. An initializer certificate is therefore still not a final safety certificate.

[Warm kernel](../fast-brt/fast_brt/initializer_certificate.py), [warm benchmark](../nav_core/benchmarks/primitive_upward_certificate.py), [Burger result](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/burger_upward_certificate.json), [forward-only QBot result](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/qbot_forward_upward_certificate.json). The full related suite including these tests has **38 passing tests**.

#### Decision and next step

Retain actual offline V₀ + local update; no new mars-14 computation is needed. There are now two **reference-free sufficient constructions**: the cold envelope maintains its bound at any budget; the warm upward projection starts from the actual cached union but must complete a discrete supersolution certificate. Both still require target-grid propagation. Neither is a cheap certified transfer using only cached queries/interpolation, and arbitrary online-window exterior/boundary validity remains unresolved.

Prioritize dependency-aware active-set execution for the warm projection, retaining a final complete outward certificate. Keep the cold envelope as an independent correctness/anytime baseline. Its nodes that reach `B_i=P_i` can be frozen exactly by monotone descent and the floor, but near-floor freezing needs justification. Reuse after geometry revisions also requires additional proof. Sparse acceleration is not implemented here; the complete-grid constructions provide its acceptance baseline.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.primitive_initializer_bound --robots burger qbot_forward
$PY -u -m benchmarks.primitive_face_boundary_control --robots burger qbot_forward
$PY -u -m benchmarks.primitive_upward_certificate --robots burger qbot_forward
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_initializer_bound
cd ..
PYTHONPATH=fast-brt $PY -m pytest --noconftest -q \
  fast-brt/tests/test_aligned.py fast-brt/tests/test_primitive_audit.py \
  fast-brt/tests/test_theory_reference.py fast-brt/tests/test_speed_boundary.py \
  fast-brt/tests/test_transfer_diagnostics.py fast-brt/tests/test_upper_envelope.py \
  fast-brt/tests/test_initializer_certificate.py
```

The main driver resumes only checkpoints with identical source/asset hashes, rather than silently reusing stale results. JSON/PNG are retained; ignored NPZ arrays are reproducible. [Kernel](../fast-brt/fast_brt/upper_envelope.py), [benchmark](../nav_core/benchmarks/primitive_initializer_bound.py), [boundary control](../nav_core/benchmarks/primitive_face_boundary_control.py). Production defaults and primitive assets are unchanged; this updates existing documentation without adding a Markdown file.

### 9.9 All 32 A1 cases: actual V₀ → max certificate → min update (2026-12-23)

This expands §9.8's two oblique prototypes to the original A1 **16 cases × 2 dynamics**, prioritizing correctness without an online realtime deadline. Every initializer uses the actual offline V₀; neither `V_i^direct` nor a reference replaces it.

#### A concrete example: ordering violations and leaking corners are distinct

![Ordering versus leaking](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/ordering_vs_leaking.png)

The figure uses §9.8's Burger 37° two-rectangle case at theta′=36°, v=1, in anchor-frame model units. Gray polygons are represented rectangles; purple solid lines are the actual cached union's zero contour; teal dashed lines are J_h=0 for the same joint discrete problem. Pointwise values prevent zero-contour appearance from being confused with value ordering.

- **Point A `(0,0.1,36°)`:** cached V₁=U=−0.265643, `V₁^direct`≈−0.139562, joint J_h≈−0.143267. The +0.003705 margin `V₁^direct−J_h` is overwhelmed by `V₁−V₁^direct`≈−0.126081, leaving U about 0.122376 below J_h. Both U and J_h are negative here: this is a lower-order violation, not a leaking-corner sign miss.
- **Point B `(−0.45,−0.30,36°)`:** U≈+0.035736 while J_h≈−0.003923, a sign miss. Additional stationary single-face solves, each with full-F residual <1e-12, still have minimum≈+0.035736 at B. This discrepancy is therefore not explained solely by cached interpolation or a finite single-face horizon; joint updates must represent the combined reachability of both rectangles.

Both errors coexist in one scene and heading slice. **“The primitive is inaccurate near a leaking corner” does not fully describe the issue.** One mechanism is a one-sided transfer discrepancy against the target discretization; the other is missing joint propagation even when single-face solutions are accurate. The former can require upward correction; the latter usually requires downward joint updates. A uniform increase or decrease of the whole field does not finish both tasks.

A direct negative control reinforces the distinction: **Burger A13 has one wall / one represented rectangle, without a two-face leaking corner, yet its raw initializer has a lower-order deficit of about 0.176422 in the original central ROI.** A13 retains a nonzero production long-face collapse parameter (0.114802 model units), so it is not a rotation-only control and its 0.176422 deficit cannot all be assigned to interpolation. It does establish that the violation does not require a leaking corner; actual reuse/query compatibility with the target discrete problem is involved.

This small example contains represented rectangles, not LiDAR or a physical-obstacle ground truth. [Witness values and stationary controls](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/witness.json) are retained. It illustrates the mechanism; the following 32-case batch broadens validation.

Joint coupling also has a control interpretation: avoiding obstacle 1 separately and avoiding obstacle 2 separately can require different controls. Optimizing each problem and then taking min generally differs from the joint problem with one shared control. This explains why joint local updates remain necessary even with accurate single-face solutions, independently of cached-placement numerical discrepancies.

#### Fixed problem contract and unchanged actual initializer

Reconstruct the archived §9.1 / §9.2 A1 theory-first problems: ideal C-space faces → inward placed rectangles, **without detection**. Method and same-rectangle joint reference share ell, grid, operator and boundary. Unlike §9.8's anchor-aligned small patch, this batch deliberately restores the original A1 world-coordinate calculation grids to test the previously failing initializers:

| Setting | Burger | Forward-only QBot |
|---|---|---|
| Cases | A01–A16, including negative controls | A01–A16, including negative controls |
| Model XY spacing | 0.1 | 0.05 |
| Theta nodes | 30, periodic | 30, periodic |
| Speed nodes | v=1 | 11 nodes, 0.125–1 |
| Domain | Archived complete domain per case, containing all rectangles and margin | Archived 99×99 XY domain |
| Outer XY boundary b | Fixed joint-terminal boundary values | Same |
| PDE operator | Common monotone constrained-speed stencil; CFL=0.8 | Same |

Production `grid_min_value` queries the actual V₀, retaining its interpolation, out-of-domain fallback and face settings. Apply `U=min(raw,ell)` and common b. **Each raw/U SHA256 must match §9.2 exactly**: the initializer is not silently improved. Terminal hash, rectangle placement, grid origin/spacing/axes and dt are also verified.

Consequently, large full-domain deficits in this batch cannot all be attributed to 37° interpolation. Source/target spacing, theta resolution, fallback and boundary compatibility can contribute. The experiment asks whether the original actual-query U can be corrected without a reference and then converge completely; it does not claim that raw U already equals an accurate single-face solution.

#### Two method stages and independent acceptance

```mermaid
flowchart LR
  A["Actual offline V₀"] --> B["Length reuse + placement + terminal cap: U"]
  B --> C["Upward max iteration"]
  C --> D{"Full outward certificate passes?"}
  D -->|No| C
  D -->|Yes| E["Certified initializer B: J_h ≤ B ≤ ell"]
  E --> F["Descending min iteration"]
  F --> G["Updated field W"]
  H["Same ell / grid / operator / boundary"] --> I["Independent upper / lower references"]
  G --> J["Full-state numerical validation"]
  I --> J
```

1. **Upward initializer correction:** start from U and apply §9.8's `B←min(ell,max(B,F_up(B)))` over every interior state. No obstacle-interior freezing, candidate-corner restriction or local queue. Acceptance requires a complete `F_up(B)<=B` check with positive residual=0 and violating_nodes=0, not an ordinary tolerance such as 1e-6. Also verify `U<=B<=ell` and unchanged boundary.
2. **Descending joint updates:** start from certified B, apply `W←min(W,F(W))` across the complete grid at tolerance=1e-11, then independently evaluate the full-F residual rather than relying on downward residual alone.
3. **Compute references only afterward:** upper starts at ell; lower starts at the global terminal minimum with the same b. Both full-F solves use tolerance=1e-12. Record the independent reference bracket width. Reference arrays are not inputs to either method stage.
4. **Numerical acceptance:** strict certificate; every solve reaches its stopping condition; full-F residual≤1e-10; reference bracket≤1e-8; full-interior `max|W−J_reference|<=1e-8`; certified B does not fall below the lower reference, allowing 1e-12 evaluation roundoff. Thresholds are fixed before the batch.

The 30,000-sweep per-stage guard is not an online deadline; exhausting it without acceptance is recorded as failure. Case-level checkpointing reuses completed cases only with identical source/settings hashes. All error/count metrics span the full `(x,y,theta)` or `(x,y,v,theta)` interior, with the original ROI additionally retained. A displayed heading/speed slice is not the full-state validation.

#### Results and stage conclusion

**All 32/32 pass the predefined acceptance criteria, closing this stage of actual cached V₀ plus complete-domain two-stage discrete solving.** This goes beyond the two oblique prototypes and does not replace the previously failing initializers.

| Dynamics | Cases / certificate / final pass | Max final error | Max full-F residual | Max reference bracket | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 / 16 | 5.75611e-11 | 8.27249e-12 | 9.16633e-12 | 0 / 0 |
| Forward-only QBot | 16 / 16 / 16 | 3.58659e-10 | 9.70513e-12 | 7.68328e-11 | 0 / 0 |

Every certificate has exactly zero outward positive residual and violating nodes. Final error is the maximum absolute difference over all interior states. Sign counts are discrete state-sample disagreements: `miss=count(mask AND W>=0 AND J_reference<0)` and `extra=count(mask AND W<0 AND J_reference>=0)`, not collisions or continuous area.

| Dynamics | Raw U miss / extra | Certified B miss / extra | Updated W miss / extra |
|---|---:|---:|---:|
| Burger | 15,299 / 4,067 | 18,662 / 0 | 0 / 0 |
| Forward-only QBot | 20,161 / 21,051 | 26,235 / 0 | 0 / 0 |

Both stages remain necessary: B restores ordering but is not the final J_h and can still have sign misses; complete joint updates remove the remaining discrepancy.

![All 32 cases](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/all_cases.png)

Left: full-interior maximum absolute errors. Nonzero orange certified-B error is expected: B is an ordered initializer. Right: full upward sweep counts, not online latency.

| Case / geometry | Burger certificate sweeps | Burger final error / figure | QBot certificate sweeps | QBot final error / figure |
|---|---:|---:|---:|---:|
| A01 / L | 257 | [3.18e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01.png) | 669 | [2.93e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01.png) |
| A02 / L | 229 | [3.96e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02.png) | 681 | [3.47e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02.png) |
| A03 / L | 272 | [4.07e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03.png) | 678 | [3.59e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03.png) |
| A04 / L | 302 | [4.11e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04.png) | 677 | [3.12e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png) |
| A05 / L | 296 | [4.24e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05.png) | 655 | [2.64e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05.png) |
| A06 / L | 240 | [3.92e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06.png) | 667 | [2.86e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06.png) |
| A07 / L | 263 | [2.9e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07.png) | 659 | [2.62e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07.png) |
| A08 / L | 242 | [3.71e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08.png) | 682 | [2.8e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08.png) |
| A09 / L | 298 | [4.35e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png) | 675 | [3.3e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09.png) |
| A10 / L | 287 | [3.51e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10.png) | 687 | [3.07e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10.png) |
| A11 / L | 241 | [3.24e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11.png) | 679 | [3.44e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11.png) |
| A12 / L | 279 | [3.58e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12.png) | 670 | [3.2e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12.png) |
| A13 / wall | 219 | [3.88e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13.png) | 679 | [1.92e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13.png) |
| A14 / convex | 307 | [4.26e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14.png) | 646 | [2.63e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14.png) |
| A15 / corridor | 272 | [4.55e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15.png) | 692 | [3.51e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15.png) |
| A16 / separated | 368 | [5.76e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16.png) | 714 | [2.31e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16.png) |

The error links open all **32 figures**. Top rows use the nearest initial heading/speed; bottom rows use the worst raw-deficit heading/speed. The first three columns share an XY view and show U, certified B and final W. Purple contours belong to that field; teal dashed contours are joint J_h=0. The final column covers the complete XY domain and automatically scales errors of roughly 1e-10 or smaller; vivid colors are not evidence of a large BRT mismatch. The worst-state star is visible in the full-domain panel and can lie outside the other detail views.

![Burger A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png)

![Forward-only QBot A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png)

**Stage wrap-up:** retain offline canonical V₀ as the core. Distinguish the mathematical length-reuse structure, compatibility of the actual scaled/placed query with the target discrete operator, and complete joint convergence after certification. The first two do not justify claiming every transferred primitive is exact. Initializer correction and full continuation now have conditional proofs and consistent 32/32 numerical evidence.

This conclusion concerns fixed represented rectangles and a common finite grid/operator/boundary. It does not establish detection coverage of physical obstacles, validity of arbitrary online-window exteriors, changing-map behavior, CBF control or realtime deadlines. Freeze this correctness baseline before reintroducing frozen detection, finite windows or acceleration one factor at a time; avoid changing geometry and solver together.

[Summary](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/aggregate.json). Related kernel tests: **38 passed**; root / fast-brt `git diff --check` pass. Production defaults are unchanged.


#### Reproduction

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.a_initializer_certificate --workers 4
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_a1_certificate
# Selected cases; completed matching checkpoints are reused:
$PY -u -m benchmarks.a_initializer_certificate --cases burger_A09 qbot_forward_A04 --workers 2
```

[Batch driver](../nav_core/benchmarks/a_initializer_certificate.py), [plots / witness controls](../nav_core/benchmarks/plot_a1_certificate.py). Production defaults and offline V₀ assets are unchanged; no Markdown document is added. PNG/JSON are retained; slice NPZ and in-progress checkpoints are ignored by Git.

## 9.10 Frozen detection + actual V₀ + complete max/min update (2026-12-23)

This experiment replaces §9.9's ideal represented geometry with **frozen geometry from the actual initial-scan pipeline**. It retains actual cached V₀, the reference-free upward certificate and complete descending update. A1 tests static correctness; deadlines, asynchronous publication and closed-loop behavior belong to A2.

```text
Physical scene + frozen initial state
  → one t=0 LiDAR scan (known pose, zero range noise)
  → occupancy map → current detection → Detected C-space obstacle boundaries
  → inward rectangle placement + unknown=occupied frontier rectangles
  → freeze geometry (faces, rectangles, map evidence and hashes)
  → actual cached V₀ query → U=min(ell_detected, min_i V_i)
  → B ← min(ell_detected, max(B, F_up(B))) until the full certificate passes
  → W ← min(W, F(W)) over the full interior until tolerance
  → compute independent references afterward; never feed them into the method
```

**Frozen inputs and boundaries.** Retain all 32 manifest cases, seeds, starts, sensor extrinsics/range/beam count, map resolution, `face_tol_cells=1.5`, `short_face_support=True`, `inward` and `unknown=occupied`. Here unknown policy adds frontier primitives; **it does not fill every unknown cell as a solid terminal region**. One scan does not include unseen backsides. A separate parity audit checks faces, obstacle rectangles and frontier segments against the historical gallery.

The grid, theta/speed axes, CFL and `MonotoneReference` match §9.9: Burger spacing 0.01 m with 30 headings; forward-only QBot spacing 0.08 m with 30 headings and 11 speeds. Each case retains its archived theory XY domain. Changing geometry changes `ell_detected` and its terminal XY boundary values; the boundary rule remains `b=ell_detected|boundary`. The method and its matched reference share exactly the same terminal and boundary. This finite domain is not an infinite-space certificate. Some Burger starts lie outside it and are shown only in the scene panel; no updated value is claimed there.

**Actual primitive retained.** Initialization uses production `grid_min_value` with actual V₀ placement/length reuse, existing interpolation, fallback and long-face collapse, followed by terminal capping and common XY boundary assignment. As in §9.9, the `primitive_extension` / `window_extension` CBF margin surrogates are not mixed into PDE values. There are no candidate-corner gates, frontier-pair exclusions, restricted seeds, active queues or finite local-window cutoffs: all represented rectangles enter the complete solve. These costs are not production local-update latency.

**Stopping and acceptance.** The upward stage requires an outward-rounded full check `F_up(B)<=B` with zero positive residual and zero violating nodes. Intermediate max iterates are not certified. Descending tolerance is `1e-11`; subsequent upper/lower reference solves use `1e-12`. Acceptance retains §9.9: reference bracket and final max error ≤ `1e-8`, full F residual ≤ `1e-10`, and B no lower than the reference lower bound. `max_sweeps=30000` is a failure guard, not a real-time deadline; exhausting it without convergence does not pass. JSON records per-stage times, sweeps, evaluations and residuals.

**Two different comparisons:**

- **Solver consistency:** compare W with the numerical reference for the same detected rectangles, using matched grid/operator/terminal/boundary and every interior state.
- **Physical-scene diagnostic:** use full physical boxes including room walls, circular footprint and `ell_physical=(box_distance-radius)/model_length`. Solve to stationarity with the same grid/operator and check an independent upper/lower bracket. This solve prescribes its own physical terminal XY boundary, **whose values differ from the detected-geometry boundary**. Terminal encodings also differ. Do not interpret cross-geometry value differences as solver errors or attribute every sign difference solely to detection; boundary/domain/encoding effects have not been controlled here. This is not analytic/continuum ground truth or a new mars-14 ODP solve.

All miss/extra counts are **discrete sample sign disagreements**: `miss=count(mask AND method>=0 AND reference<0)` and `extra=count(mask AND method<0 AND reference>=0)`. Full-state interior, original ROI and observed-center masks are retained. Additional XY counts on the saved nearest-initial-heading/speed slice restrict to physical collision-free positions (`clearance>=0`), separating already-colliding states from hazards in front of the robot. `observed_center` means only that its occupancy cell was observed, not that the whole footprint or future path was visible. Empty masks are excluded.

<!-- DETECTION_RESULTS_START -->
**Occupied baseline status:** Burger passes 16/16. QBot A01–A04 have exhausted 30,000 descending sweeps without convergence; reference solves are still running. They are not passes, nor does this disprove eventual theoretical convergence. The configured iteration budget is insufficient for these discrete problems; the free-policy paired comparison will test the frontier contribution.

| Case | Descending sweeps | Full F residual | Converged |
|---|---:|---:|---|
| qbot_forward_A01 | 30000 | 3.7871284e-06 | False |
| qbot_forward_A02 | 30000 | 3.6834947e-06 | False |
| qbot_forward_A03 | 30000 | 3.3510025e-06 | False |
| qbot_forward_A04 | 30000 | 3.9139592e-06 | False |

### Current results (2026-12-23)

**Progress: 16/32 complete, 16 pass solver acceptance, 16 pending.** Complete QBot solves are still running; pending cases do not count as passes. The batch publisher updates this block as results arrive.

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.1e-10 | 0 / 0 |
| forward-only QBot | 0 / 16 | Pending | — | — |

The solver table covers **all interior state samples with the same detected rectangles, grid, operator, terminal and boundary**. Physical-scene discrepancy is not the solver acceptance metric.

Below are **nearest-initial-heading/speed, physical collision-free, observed-center** XY slice counts, not the full-state counts above:

| Dynamics | XY samples | Raw miss → updated miss | Raw extra → updated extra |
|---|---:|---:|---:|
| Burger | 43,557 | 2,078 → 929 | 5,265 → 6,912 |

These sign differences still include geometry, unknown policy, encoding and finite domain/boundary effects. They are not detection/safety guarantees; observed center does not imply a visible whole footprint.

| Dynamics | Upward sweeps | Upward time (s) | Descending time (s) |
|---|---:|---:|---:|
| Burger | 303–475 | 2.46–9.06 | 0.59–1.80 |

Times are complete offline solves under concurrent case execution, not online latency.

![Overview](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/all_cases.png)

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [5.77e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A01.png) | Pending |
| A02 | [5.52e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A02.png) | Pending |
| A03 | [5.87e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A03.png) | Pending |
| A04 | [5.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A04.png) | Pending |
| A05 | [8.45e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A05.png) | Pending |
| A06 | [7.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A06.png) | Pending |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A07.png) | Pending |
| A08 | [3.89e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A08.png) | Pending |
| A09 | [5.4e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png) | Pending |
| A10 | [5.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A10.png) | Pending |
| A11 | [3.17e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A11.png) | Pending |
| A12 | [5.12e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A12.png) | Pending |
| A13 | [6.74e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A13.png) | Pending |
| A14 | [1.1e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A14.png) | Pending |
| A15 | [7.61e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png) | Pending |
| A16 | [4.46e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A16.png) | Pending |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/physical_free_slice_comparison.json)
<!-- DETECTION_RESULTS_END -->

### Reproduction and artifacts

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.a_detection_certificate --unknown occupied --out outputs/a1_occupied_rerun --workers 3
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_occupied_rerun
$PY -m benchmarks.a_detection_audit --out outputs/a1_occupied_rerun
# Render selected cases without solving again:
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_occupied_rerun --cases burger_A09 burger_A15 qbot_forward_A04
```

[Runner](../nav_core/benchmarks/a_detection_certificate.py) · [plots](../nav_core/benchmarks/plot_a_detection_certificate.py) · [geometry / independent numpy query audit](../nav_core/benchmarks/a_detection_audit.py). Artifacts live in `nav_core/benchmarks/results/experiment_a/a1_detection_certificate/`. JSON/PNG are retained; scan evidence, slice NPZ and running checkpoints are ignored. Completed results are reused only with matching source/settings hashes; use a new `--out` for changed inputs. Historical ideal-geometry and detection-window results and production defaults are preserved.


## 9.11 unknown=free comparison and new default (2026-12-23)

**Unknown-policy update (2026-12-23): `unknown=free` is now the default.** The Python safety-filter API, `run_sim.py`, ROS2 node/launch and new detection-A1 runner use free. Occupancy maps retain UNKNOWN labels; only detected obstacle faces enter default primitive/BRT construction. A frontier is an observation boundary, not automatically a physical obstacle. MPPI already treats unknown as traversable. Free does not certify unseen space as safe; A2 must assess sensing range, occlusion and dynamics together. `--unknown occupied` remains available explicitly. Frozen `benchmarks/study.yaml` and existing scenario manifests retain their explicit occupied policy for historical reproducibility; the new A1 runner overrides policy on the same cases and writes a separate directory.

Retain §9.10 scan, detection, footprint offset, fitting, cached V₀, grid/operator/boundary **rule**, certificate and tolerances; omit only frontier primitives. Detected obstacle faces are retained. Terminal and boundary values naturally change with geometry. Free and occupied results are separate in `a1_detection_free/` and `a1_detection_certificate/`; never merge their counts.

### Paired Burger result: the frontier-policy effect

Both policies pass matched detected-geometry solver acceptance in 16/16 Burger cases. The free-policy maximum error is `1.41856e-10`, with final full-state miss/extra=`0/0`. Per-case checks confirm identical scan evidence, detected obstacle faces, obstacle rectangles and physical-reference slices; free omits only frontier rectangles.

On the same 43,557 XY samples restricted to **nearest-initial-heading/speed slices, physical collision-free positions and observed centers**:

| Policy | Physical-reference miss | Physical-reference extra |
|---|---:|---:|
| occupied | 929 | 6,912 |
| free | 1,480 | 2,348 |

This is a measured conservatism/omission trade-off, not a blanket safety improvement. Unrepresented physical obstacles, approximation and boundaries require separate analysis; these are not navigation collision counts.

**Burger A15:** both groups retain six detected obstacle rectangles. Removing 15 frontier rectangles changes the updated field on 401 bilinearly interpolated centerline samples `p(t)=t[cos(rotation),sin(rotation)]`, `t∈[-0.4,0.4] m`, from **79 negative samples to zero**; the minimum rises from **−0.204474 to +0.369648** in model-value units. Frontier-induced blockage disappears on this fixed nearest-initial-state slice. This does not certify all headings/speeds or a closed-loop trajectory.

[Pairing record](../nav_core/benchmarks/results/experiment_a/a1_detection_free/policy_pairing_partial.json) · [occupied A15](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png) · [free A15](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png). Safety tests: **36 passed**; ROS-stub/conversions tests: **20 passed**. QBot is still running; do not extrapolate the Burger result.

**QBot A04 intermediate result:** free passes the max certificate and reaches `F residual=9.81393e-12` after **2,686 descending sweeps**, whereas occupied remains at `3.91396e-6` after **30,000 sweeps**. With the same scan/obstacle faces, omitting frontiers improves convergence for this case. Independent reference/bracket checks for free are still pending, so this is not yet a complete case pass. [Stage record](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_A04_policy_progress.json).

<!-- DETECTION_FREE_RESULTS_START -->
### unknown=free results (2026-12-24 stage closure)

**Progress: 32/32 complete, 31 pass solver acceptance, 0 pending.** Practical agreement: 32/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate. A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h. Not passed (no convergence claim): qbot_forward_A11.

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 15 | 0.000451 | 0 / 0 |

The solver table covers **all interior state samples with the same detected rectangles, grid, operator, terminal and boundary**. Physical-scene discrepancy is not the solver acceptance metric.

**The primary pipeline now saves/publishes immediately after solver acceptance, without a stationary physical PDE. The physical table below retains already computed diagnostics only; `Not run` is neither a solver failure nor a failed physical reference.**

Below are **nearest-initial-heading/speed, physical collision-free, observed-center** XY slice counts, not the full-state counts above:

| Dynamics | Accepted / computed physical references | Not run separately | XY samples | Raw miss → updated miss | Raw extra → updated extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16/16 | 0 | 43,557 | 2,614 → 1,480 | 1,902 → 2,348 |
| forward-only QBot | 0/11 | 5 | — | Withheld | Withheld |

These sign differences still include geometry, unknown policy, encoding and finite domain/boundary effects. They are not detection/safety guarantees; observed center does not imply a visible whole footprint.

**Physical references have a separate acceptance gate: failed convergence/bracket checks withhold blue overlays and exclude those cases from this count table. Raw diagnostic arrays/counts are preserved. Discrete convergence does not establish continuum accuracy.**

| Dynamics | Upward sweeps | Upward time (s) | Descending time (s) |
|---|---:|---:|---:|
| Burger | 226–577 | 1.74–12.72 | 0.01–1.91 |
| forward-only QBot | 668–983 | 71.36–109.34 | 69.24–1101.06 |

Times are complete offline solves under concurrent case execution, not online latency.

![Overview](../nav_core/benchmarks/results/experiment_a/a1_detection_free/all_cases.png)

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [6.94e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A01.png) | [3.98e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A01.png) |
| A02 | [4.67e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A02.png) | [1.55e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A02.png) |
| A03 | [5.66e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A03.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A03.png) |
| A04 | [5.81e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A04.png) | [4.73e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png) |
| A05 | [3.96e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A05.png) | [1.4e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A05.png) |
| A06 | [6.19e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A06.png) | [1.25e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A06.png) |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A07.png) | [1.56e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A07.png) |
| A08 | [3.91e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A08.png) | [6.85e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A08.png) |
| A09 | [3.8e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A09.png) |
| A10 | [3.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A10.png) | [5.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A10.png) |
| A11 | [3.47e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A11.png) | [0.000451](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A11.png) **practical only** |
| A12 | [4.63e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A12.png) | [1.02e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A12.png) |
| A13 | [4.02e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A13.png) | [9.32e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A13.png) |
| A14 | [4.38e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A14.png) | [1.44e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A14.png) |
| A15 | [1.42e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png) | [4.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A15.png) |
| A16 | [7.22e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A16.png) | [1.58e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A16.png) |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png)

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)

32/32 geometry/scan replays match the historical gallery; per-case sources/assets/baselines are verified, including archived runners. Independent numpy query slice maximum discrepancy: 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).
<!-- DETECTION_FREE_RESULTS_END -->

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.a_detection_certificate --unknown free --workers 2
$PY -m benchmarks.plot_a_detection_certificate
$PY -m benchmarks.a_detection_audit
$PY -m benchmarks.a_detection_publish --watch
# Explicit historical-policy comparison, separate output directory:
$PY -u -m benchmarks.a_detection_certificate --unknown occupied --out outputs/a1_occupied_rerun --workers 2
```


### A16: an independent straight-control witness checks the old physical reference

**New physical-reference counterexample (2026-12-23): the gap admits a straight passage; the old blue set is not exact ground truth.** The physical gap is **0.760 m**, robot diameter **0.570 m**, and net C-space width **0.190 m**. At an actual stored XY plot sample `(0.304343, -0.390749) m`, with the plotted `theta=128.06 deg` and `v=0.758503 m/s`, the old reference is **−0.0185063**. Yet admissible constant control `a=0, omega=0` produces an exact straight trajectory with continuous-time footprint-clearance lower bound **+0.0784173 m** over the full **3.223820 s** physical horizon, including room walls.

Sampling uses `dt_sample≤0.0005 s`. Because signed obstacle distance is 1-Lipschitz, `min(sampled clearance) − v*max(dt_sample)/2` bounds clearance along the entire straight path; this is not merely a collision-free list of samples. The corresponding continuous value is at least `0.0784173/1.6=+0.0490108`, contradicting the negative numerical reference. Thus the old plot contains a demonstrable **false-unsafe / over-conservative numerical classification**. Failure to cover all old blue pixels cannot be counted automatically as true unsafe misses by our method.

The witness starts at the stated point before the gap, not at the original scenario start; retaining the original start and heading with constant controls collides. It certifies only the archived finite horizon, not infinite-horizon viability. The old bilinear reference query at the gap origin `(0,0)` is approximately **+0.0048676**, so not every point in the gap is negative. The archived reference uses **0.08 m** spatial spacing, 30 heading nodes (12-degree spacing), 11 speed nodes and the old LF/speed-boundary path. The follow-up controlled audit isolates a spatial-resolution effect: 8 cm → 4 cm refinement removes the negative sign at this witness, while speed-boundary correction, theta/speed refinement or a smaller time step alone do not. Direct PDE nodes also have false-unsafe classifications, before query interpolation. See [45: A16 reference audit](45_a1_reference_audit.md) for evidence and plots.

Convergence of max/min to a specified discrete `J_h` and approximation of the continuous physical BRT are different validations. This witness challenges the physical accuracy of the archived reference, not matched-grid/operator convergence, and does not assert that the new stationary reference has the same defect.

[Witness data](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [Reproduction script](../nav_core/benchmarks/a16_straight_witness.py)

![A16 safe straight passage versus archived numerical reference](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.png)


### 9.12 Primary solver and physical accuracy separated (2026-12-23)

**An execution change, not a change to the numerical problem.** The primary `a_detection_certificate` now runs only `scan → detected rectangles → actual cached V₀ union → max certificate → full min update → matched-geometry reference/bracket`. It atomically saves slices before publishing the result JSON, without computing or waiting for a stationary physical PDE. The analytical `physical_clearance` geometry query remains for drawing C-space boundaries.

The 27 completed cases are reused unchanged, with verified archived sources. Resume requires matching settings, scientific sources, V₀ assets and grid/reference baselines; only an archived runner orchestration change is allowed. Remaining A11/A13/A14/A15/A16 use the new flow. Old checkpoints contained statistics, not full fields, so they cannot restore intermediate numerical solutions. The occupied batch was stopped; completed results and source archives are preserved. See [pipeline_split.json](../nav_core/benchmarks/results/experiment_a/a1_detection_free/pipeline_split.json).

**Regression:** Burger A01 reproduces all `U/B/W/J` slices bit for bit and every comparison metric. The new output omits `physical_start` and records `physical_reference.status=not_run`. Six resume-integrity tests reject changed sources/assets/baselines/tolerances, missing slices and modified archives. Completed, failed and not-run physical diagnostics are distinct; not-run is not counted as a failed reference.

Physical accuracy now has an independent pilot configured by [physical_reference.yaml](../nav_core/benchmarks/physical_reference.yaml):

- Cases: Burger A15 and forward-only QBot A04/A16.
- Fixed physical horizons: 2.0 s for Burger and 3.2 s for QBot. Choose the step count from CFL, then adjust `dt` to match the horizon exactly; stationary residual is not the stopping target.
- Same domain/origin and nested XY refinement: Burger 1 → 0.5 cm, QBot 8 → 4 cm. Keep 30 heading nodes and 11 speed nodes.
- Float64 `MonotoneReference`, periodic heading, constrained speed endpoints and fixed physical-terminal XY boundaries. Full physical boxes plus footprint only; no detection or V₀.
- Identical XY queries at actual initial heading/speed have `a=omega=0` straight-control witnesses. Sampling at 0.005 s or finer and subtracting `speed*max(dt_sample)/2` from minimum sampled clearance provides a continuous-time lower bound. Red points are provably safe witnesses assigned negative numerical values; no red points does not certify all classifications.
- Finite-horizon results are separate and are not treated as horizon-matched comparisons with stationary method fields. `completed=true` can coexist with `accuracy_certified=false`; completion does not establish ground truth.

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
# Primary A1: verify/reuse completed cases and solve missing cases only.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate --workers 5
# Independent finite-horizon physical pilot.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_physical_reference --workers 2
# Update existing README/report/gallery as primary cases complete.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_publish --watch
```

The generated §9.11 table tracks current primary results. Physical pilot data/figures are in [a1_physical_finite](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/); see [45](45_a1_reference_audit.md) for reference-error analysis. Navigation defaults and solver tolerances are unchanged.

## 10. Deferred work, in order

**2026-12-23 reference audit: validate physical references before interpreting physical miss/extra.** An admissible straight witness disproves the archived A16 finite-horizon unsafe classification; spatial refinement isolates coarse-grid numerical diffusion. Same-geometry solver acceptance and physical-reference acceptance are separate; unconverged physical overlays are withheld. Next, fix the physical horizon and run resolution/trajectory-witness checks. See [45](45_a1_reference_audit.md).

**§9.9 stage closure:** all 32 actual-V₀ max/min complete-domain cases pass; freeze this stage as the correctness baseline. Change one factor at a time next. Frozen-detection experiments should retain actual V₀ → upward certificate → descending updates and the common operator; they no longer need to substitute `V_i^direct` as the method initializer.

**§9.8 update:** hybrid controls isolate the oblique cached face, and a reference-free upper-envelope baseline is implemented and validated. A warm supersolution certificate from the actual cached union also passes; the immediate task is accelerating propagation and establishing boundary/exterior applicability. The earlier investigation order below is retained; absence of any reference-free sufficient construction is no longer the current conclusion.

**T0/T1/T2 reference checks are complete; acceleration must retain the validated operator/ordering/certificate assumptions.** Reintroduce the system in this order:

1. **Actual-V₀ initializer bounds now have correctness baselines; accelerate and broaden their applicability:** §§9.2–9.7 isolate lower-order violations, length shifts, rotation, speed boundaries and grid compatibility. Section 9.8 locates the oblique face through hybrid controls and implements both cold envelopes and warm supersolution certification. Next validate dependency-aware active sets and the final complete certificate under the same contract, then establish boundary/exterior applicability. Terminal caps, global-minimum clamps or extra descending sweeps alone still do not restore ordering. Warm upward projection uses the new comparison proof and must not be generalized to dynamics outside its assumptions.
2. **Frozen detection on the same cases:** add the real LiDAR → detection → C-space faces → rectangle placement pipeline, freeze the resulting geometry, and keep computation unrestricted. Compare the updated field with a complete joint-terminal solve of those **same detected rectangles**, denoted `J_detected,h`. Independently compare its unsafe set with a physical-C-space numerical reference `J_physical,h` to assess geometry error. Match grid, operator, boundary and horizon; raw value differences need compatible terminal encodings. Neither reference is automatically a continuum ground truth.
3. **Finite spatial windows:** against the matched complete-domain reference, add window selection, frozen exterior and seed heuristics. Establish when coverage/boundary conditions hold or measure the discrepancy.
4. **Changing observations:** frontier policy, geometry coverage/boundary count, revisions/cache/publication over time; then acceleration, asynchronous scheduling and real-time budgets.
5. Updated A2/B navigation evidence and Gazebo deployment.

The earlier recommendation to retain direct single-face solves when testing detection isolated then-unvalidated reuse. Section 9.9 now validates actual reuse plus certification, so the next detection study can hold that actual-V₀ pipeline fixed and change only the input geometry. Keep `V_i^direct` as an independent diagnostic, not the method initializer. Crucially, `W_updated≈J_detected,h` tests solver consistency; `J_detected,h≈J_physical,h` tests geometry adequacy. The former does not imply the latter, and longer iteration cannot add unseen or unrepresented obstacles. The frozen-detection benchmark is now running in §9.10; use that section for current progress and acceptance.

The earlier tolerance/initializer/boundary/unified-active-set sequence is retained. Core reference validation is now complete; reconcile production boundary/operator assumptions before applying its conclusion to deployment. Existing runtime fixes and historical results remain in place.
