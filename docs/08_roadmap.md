# 08 Roadmap: current decisions and next steps

Updated: 2026-12-24.

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1 (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](04_experiment_a1.md); [gallery](05_experiment_a1_gallery.md).
<!-- DETECTION_FREE_STATUS_END -->

This page tracks current decisions and unfinished work. The [reading route](README.md), [shared progress report](../docs_zh/project_progress_report.md), [local-update theory](03_local_update.md) and [current A1](04_experiment_a1.md) provide the main narrative. Earlier configuration tables and investigation milestones are retained in the [earlier roadmap in Git](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/11_roadmap.md).

## Current decisions

| Item | Decision / scope |
|---|---|
| Research focus | Reusable actual cached $V_0$ and joint local HJ updates for unknown-environment navigation |
| Terminology | Primitive = $V_0$; local update; Burger, normal-QBot, forward-only QBot |
| Placement / encoding | Inward; linear encoding; $\alpha=20$; keep actual offline assets |
| Primary navigation comparison | M0 / M4 / M5 with matched nominal controllers and settings |
| Controller integration | External HJ-CBF after nominal proposal; no HJ-value sampling-cost experiment |
| MPPI warm start | Shifted baseline; executed feedback / D_mean remain explicit paired ablations |
| Unknown policy | New API/CLI/ROS defaults and current A1 use free; frozen studies keep their explicit original policy |
| Correctness baseline | Frozen detection + actual $V_0$ + strict max certificate + complete min update |
| Deployment solver | Existing seeded/windowed downward solver, with terminal cap and residual reactivation; no certified max stage yet |
| PDE baseline | Common monotone operator, global CFL; Local CFL remains opt-in research |
| Numerical tolerance | Practical A1 comparison ≤ $10^{-3}$ plus zero sign differences; max certificate still strict |
| Assets / mars-14 | No new primitive computation required for this stage |

**Executable defaults and research settings differ.** `run_sim.py` still defaults to `MPPI + hj_backup`; selecting paper M4/M5 requires explicit HJ-CBF settings. Production `corner_speed_boundary` remains `legacy`; `constrained` is opt-in. The frozen `study.yaml` is a reproducibility artifact, not an automatically updated global default.

## Completed stage

- Continuous length/pose reuse identities and their distinction from numerical transfer are documented.
- Common-operator T0–T2 controls, actual-cache/grid mismatch investigation, and reference-free initializer constructions are retained with evidence.
- Ideal-geometry actual-cache max/min controls pass all 32 strict cases.
- Current frozen-detection A1 completes 32 cases: all max certificates pass; practical agreement 32/32, strict acceptance 31/32. A11 retains its unresolved convergence bracket.
- Solver consistency is separated from physical-reference/detection accuracy. Unknown-frontier default is free, with historical occupied records preserved.
- Overleaf includes the max-certificate proof, complete-min corollary and current A1 evidence. Historical A2/B results have not been relabeled as tests of this new baseline.
- Documentation consolidation is complete: numbered reading route, paired languages, migrated links and consistent math formatting; earlier documents remain in Git history.

## Next work, in order

1. **Restore sparse computation against the complete baseline.** Cover initial dependencies, reactivate every committed dependency change, and retain a complete final certificate/residual audit. Report node evaluations and end-to-end latency, not only active-node counts.
2. **Validate online windows and geometry revisions.** Isolate boundary/coverage and caching changes, comparing the same frozen problems with full-domain solves. Do not assume padding or unchanged physical obstacles guarantee numerical equivalence.
3. **Restore asynchronous publication and rerun targeted A2.** Separate observation, submission, completion, publication, query and executed-control events. Check both field validity and controller-filter interaction.
4. **Freeze and run B.** Use 120 feasible pairs per dynamics across three maps, fixed complete initial states and position-only goals, seeds/configuration/asset hashes, matched M0/M4/M5 settings and separate ablations.
5. **ROS2/Gazebo.** Follow [07](07_reproduction_and_deployment.md) after the above configuration is frozen; simulator pilots do not establish hardware readiness.

## Retained research ideas and open limits

- Keep Local CFL, `epsilon=adaptive` and deadline-aware scheduling as explicit investigations; they do not replace ordering/boundary conditions.
- Consider DualGuard-style sampling separately if planner-filter conflicts justify that comparison.
- Normal-QBot with zero speed is outside the current positive-speed initializer comparison proof.
- A11 practical agreement does not establish a fixed-point error bound; physical coverage, continuous-time safety and arbitrary online-window equivalence remain separate questions.

No navigation settings, scenarios, solver tolerances or archived outcomes are changed by the documentation consolidation.
