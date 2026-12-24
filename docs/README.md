# Project documentation

<!-- A1_THEORY_STATUS_START -->
**A1 — strict numerical validation of the theoretical pipeline: 32/32 strict passes.** Frozen ideal represented geometry → actual cached V₀ length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h. Mathematical proofs are in [03](03_local_update.md); finite experiments do not replace proof or certify physical coverage. [A1 protocol and results](04_experiment_a1.md) · [gallery](05_experiment_a1_gallery.md).
<!-- A1_THEORY_STATUS_END -->

**Current route: A1 core validation → A1.1 detection / geometry coverage → A1.2 online execution and real-time feasibility → A2 general online navigation.** [Stage definitions](08_roadmap.md#experiment-stages).

Updated: 2026-12-24.

<!-- DETECTION_FREE_STATUS_START -->
**A1.1 detection — unknown=free (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](experiment_a1_1_detection.md#detection-followup); [gallery](experiment_a1_1_detection.md#detection-gallery).
<!-- DETECTION_FREE_STATUS_END -->

## Reading order

Start with the unnumbered [Project Progress Report](../docs_zh/project_progress_report.md), then follow `01–08` for details. The shared report remains a single Chinese document with English terminology; other main documents have paired English/Chinese versions.

| Number | Document | Contents |
|---|---|---|
| 01 | [Primitive](01_primitive.md) | Definition, offline computation, length/pose reuse and numerical error |
| 02 | [Online detection](02_online_detection.md) | LiDAR, C-space boundaries, rectangle approximation and geometry revisions |
| 03 | [Local update](03_local_update.md) | PDE operator, max certificate, min convergence and online conditions |
| 04 | [Experiment A1](04_experiment_a1.md) | Ideal represented-geometry protocol, acceptance, results and reproduction |
| 05 | [A1 gallery](05_experiment_a1_gallery.md) | Primary ideal-geometry A1 four-panel figures and solver supplements |
| A1.1 | [Detection / geometry coverage](experiment_a1_1_detection.md) | Former detected-A1, four-panel gallery, physical coverage gaps and diagnostics |
| 06 | [Navigation experiments](06_navigation_experiments.md) | A2/B design, historical outcomes, paired settings and commands |
| 07 | [Reproduction & deployment](07_reproduction_and_deployment.md) | Local environment, assets, mars-14, smoke runs and ROS2/Gazebo |
| 08 | [Roadmap](08_roadmap.md) | Current decisions, completed work and next steps |

## Maintenance

- The working tree no longer contains documentation `archive/` or `reference/` directories. Earlier documents remain in Git history; necessary historical links are pinned to the pre-reorganization commit.
- Figures and raw benchmark records remain. Historical figures/results retain their original settings and must not be presented as current certified max/min results.
- Update matching EN/ZH chapters together and maintain the relevant topic in place rather than creating a numbered document for every investigation.
- Use `$...$` for inline math and standalone `$$...$$` for display math. In VS Code use **⇧⌘V** to open preview and keep `markdown.math.enabled` enabled; math inside code blocks stays literal.
- The detection publisher maintains only `DETECTION_FREE_*` follow-up blocks; primary `A1_THEORY_STATUS` and the ideal-geometry gallery remain separate.
