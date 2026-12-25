# 08 Roadmap: current decisions and next steps

<!-- A1_THEORY_STATUS_START -->
**A1 — strict numerical validation of the theoretical pipeline: 32/32 strict passes.** Frozen ideal represented geometry → actual cached V₀ length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h. Mathematical proofs are in [03](03_local_update.md); finite experiments do not replace proof or certify physical coverage. [A1 protocol and results](04_experiment_a1.md) · [gallery](05_experiment_a1_gallery.md).
<!-- A1_THEORY_STATUS_END -->

Updated: 2026-12-24.

<!-- DETECTION_FREE_STATUS_START -->
**A1.1 detection — unknown=free (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](experiment_a1_1_detection.md#detection-followup); [gallery](experiment_a1_1_detection.md#detection-gallery).
<!-- DETECTION_FREE_STATUS_END -->

This page tracks current decisions and unfinished work. The [reading route](README.md), [shared progress report](../docs_zh/project_progress_report.md), [local-update theory](03_local_update.md) and [current A1](04_experiment_a1.md) provide the main narrative. Earlier configuration tables and investigation milestones are retained in the [earlier roadmap in Git](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/11_roadmap.md).

<a id="experiment-stages"></a>
## Experiment route: A1 → A1.1 → A1.2 → A2

| Stage | Changed condition | Acceptance and current status |
|---|---|---|
| A1 | Ideal represented geometry; actual cached V₀ → max certificate → complete min | Strict numerical validation of the core theoretical pipeline; 32/32 strict passes |
| A1.1 | Add actual LiDAR detection, freeze its geometry, retain complete max/min | Separate matched-solver agreement from physical geometry coverage; existing results and A01/A09 counterexamples, coverage not yet accepted |
| A1.2 | Restore sparse/batched execution, local windows, geometry revisions, asynchronous publication and real-time budgets one at a time | Paired comparisons with the complete baseline; existing sparse tests do not establish online readiness |
| A2 | General online navigation after the preceding pipeline works | 120 feasible pairs per dynamics across three maps, paired M0/M4/M5; new baseline not yet run |

`length reuse` means **length-dependent value shift + placement coordinate transformation**, not uniform spatial or dynamics scaling. Independent A1.2 profiling may continue, but it cannot establish complete online-method acceptance while A1.1 coverage remains unresolved. Previous targeted closed-loop A2 and general-navigation B records retain their names as **legacy A2 / legacy B**. Artifact paths, frozen configurations and historical outcomes stay unchanged and do not count as new A2 results.


## Current decisions

| Item | Decision / scope |
|---|---|
| Research focus | Reusable actual cached $V_0$ and joint local HJ updates for unknown-environment navigation |
| Terminology | Primitive = $V_0$; local update; Burger, normal-QBot, forward-only QBot |
| Placement / encoding | Inward; linear encoding; $\alpha=20$; keep actual offline assets |
| Primary navigation comparison | M0 / M4 / M5 with matched nominal controllers and settings |
| Controller integration | External HJ-CBF after nominal proposal; no HJ-value sampling-cost experiment |
| MPPI warm start | Shifted baseline; executed feedback / D_mean remain explicit paired ablations |
| Unknown policy | New API/CLI/ROS defaults and detection follow-up use free; primary A1 has no unknown policy; frozen studies keep their explicit original policy |
| Correctness baseline | Fixed ideal represented rectangles + actual $V_0$ + strict max certificate + complete min update |
| Deployment solver | Existing seeded/windowed downward solver, with terminal cap and residual reactivation; no certified max stage yet |
| PDE baseline | Common monotone operator, global CFL; Local CFL remains opt-in research |
| Numerical tolerance | Primary A1: discrepancy / reference bracket ≤ $10^{-8}$, full-F residual ≤ $10^{-10}$, strict max certificate; $10^{-3}$ is only the detection follow-up practical comparison |
| Assets / mars-14 | No new primitive computation required for this stage |

**Executable defaults and research settings differ.** `run_sim.py` still defaults to `MPPI + hj_backup`; selecting paper M4/M5 requires explicit HJ-CBF settings. Production `corner_speed_boundary` remains `legacy`; `constrained` is opt-in. The frozen `study.yaml` is a reproducibility artifact, not an automatically updated global default.

## Completed stage

- Continuous length/pose reuse identities and their distinction from numerical transfer are documented.
- Common-operator T0–T2 controls, actual-cache/grid mismatch investigation, and reference-free initializer constructions are retained with evidence.
- Ideal-geometry actual-cache max/min controls pass all 32 strict cases.
- The separate frozen-detection follow-up completes 32 cases: all max certificates pass; practical agreement 32/32, strict acceptance 31/32. A11 retains its unresolved convergence bracket.
- Solver consistency is separated from physical-reference/detection accuracy. Unknown-frontier default is free, with historical occupied records preserved.
- Overleaf includes the max-certificate proof, complete-min corollary and current A1 evidence. Historical A2/B results have not been relabeled as tests of this new baseline.
- Documentation consolidation is complete: numbered reading route, paired languages, migrated links and consistent math formatting; earlier documents remain in Git history.

## Next work, in order

**Triangle terminal generality ablation (2026-12-24):** One fixed rule without case-specific tuning; cached rectangle `V₀` supplies the initializer while the terminal uses the exact joint triangle. A09 recovers safe samples misclassified by the enclosing rectangle, but A01 retains a 0.348 mm target gap despite existing occupied-cell collision evidence. Keep as an ablation; next define coverage against explicit observed collision geometry. [Protocol, all results and counterexample](experiment_a1_1_detection.md#triangle-terminal-ablation).

**Joint-aware placement prototype (2026-12-24):** Completed a 32-case geometry audit and complete max/min for Burger A09 / forward-only QBot A04; both pass matched-geometry strict checks. A09 fixes 4 independently unsafe false-safe samples but newly classifies 7 physical-safe samples as negative. Keep opt-in while refining coverage versus conservatism; all 8 negative controls receive no patches. See [construction, paired figures and results](experiment_a1_1_detection.md#joint-placement-prototype).


**Sensing-scope correction (2026-12-24):** Exclude incomplete range/observation before method diagnosis. Full physical-obstacle range containment passes Burger 6/16 and forward-only QBot 7/16; Burger A04/A08/A11 and QBot A03 leave the primary group. Prioritize A09: all obstacles are within 0.8 m and both front faces have visibility/scan evidence, yet represented rectangles leave an endcap gap. Range, observation and collision-target coverage are separate checks. [Scope and results](experiment_a1_1_detection.md#sensing-scope-gate).

**A1.1 geometry diagnosis (2026-12-24):** All 32 scan snapshots reproduce their recorded faces. A09 has connected faces but a gap behind finite inward endcaps; A04/A11 have separate occupancy components without a joint C-space connection; A08 lacks a local face. Re-screen this historical diagnosis using the sensing gate above before selecting repairs. [Evidence, case counts and figures](experiment_a1_1_detection.md#endpoint-diagnosis).

**Priority update: physical geometry coverage has not passed.** A01/A09 have independent physical-unsafe but rectangle-safe counterexamples at identical states; W nearly matches ODP for the rectangle target. Audit detection / face fitting / inward rectangle-union containment before restoring online execution. Additional PDE iterations cannot remove a target discrepancy. [Full A1 gap audit](experiment_a1_1_detection.md#gap-certificates).

1. **A1.1: resolve geometry coverage first.** Freeze A01/A09 scans and independent physical-unsafe / rectangle-safe witnesses; compare occupancy, fitted faces, footprint offset, endpoint joining and inward rectangle unions one stage at a time. Define the observed/unknown scope before extending controlled tests to all 32 cases. See the [detection plan](02_online_detection.md#coverage-plan).
2. **A1.2: validate the opt-in sparse backend against the complete baseline.** Compact-list and halo-batched kernels are implemented; all 32 full-budget paired cases match the full baseline; online-window integration is still pending (see [execution validation](03_local_update.md#sparse-validation)). Cover initial dependencies, reactivate every committed dependency change, and retain a complete final certificate/residual audit. Report node evaluations and end-to-end latency, not only active-node counts.
3. **Validate online windows and geometry revisions.** Isolate boundary/coverage and caching changes, comparing the same frozen problems with full-domain solves. Do not assume padding or unchanged physical obstacles guarantee numerical equivalence.
4. **Restore asynchronous publication and rerun legacy targeted A2 as A1.2 deployment diagnostics.** Separate observation, submission, completion, publication, query and executed-control events. Check both field validity and controller-filter interaction.
5. **Freeze and run new A2 general online navigation.** Use 120 feasible pairs per dynamics across three maps, fixed complete initial states and position-only goals, seeds/configuration/asset hashes, matched M0/M4/M5 settings and separate ablations.
6. **ROS2/Gazebo.** Follow [07](07_reproduction_and_deployment.md) after the above configuration is frozen; simulator pilots do not establish hardware readiness.

## Retained research ideas and open limits

**Physical-reference accuracy gate (2026-12-24):** A01/A09 blue discrepancy states admit 11/23 safe repeatable circles, including 11/20 entirely in-domain. Theta/XY refinement reduces but does not eliminate reference false-unsafe. Replacing the single-face initializer leaves complete-update results unchanged. Retain actual cached V₀ and matched solver validation; physical-coverage claims must pass the [reference controls](experiment_a1_1_detection.md#physical-reference-controls), rather than optimize solely to cover blue shading.

**Expanded independent safety audit:** Across the initial-heading slices, A01/A09 have 653/1703 states with indefinitely safe circles contained in the old domain. The old physical-reference misclassifies 62/84; fine/medium ODP at T=4 or 8 s misclassifies 4/8. Old-reference counterexamples include clearance above 2 cm. Neither field is exact ground truth. [Safety-set criterion and figures](experiment_a1_1_detection.md#independent-safety-audit).

- Keep Local CFL, `epsilon=adaptive` and deadline-aware scheduling as explicit investigations; they do not replace ordering/boundary conditions.
- Consider DualGuard-style sampling separately if planner-filter conflicts justify that comparison.
- Normal-QBot with zero speed is outside the current positive-speed initializer comparison proof.
- A11 practical agreement does not establish a fixed-point error bound; physical coverage, continuous-time safety and arbitrary online-window equivalence remain separate questions.

No navigation settings, scenarios, solver tolerances or archived outcomes are changed by the documentation consolidation.
