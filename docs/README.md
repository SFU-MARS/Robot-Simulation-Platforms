# Project documentation

Updated: 2026-12-24.

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1 (2026-12-24): 32/32 complete, 32/32 practical agreement, 31/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](04_experiment_a1.md); [gallery](05_experiment_a1_gallery.md).
<!-- DETECTION_FREE_STATUS_END -->

## Reading order

Start with the unnumbered [Project Progress Report](../docs_zh/project_progress_report.md), then follow `01–08` for details. The shared report remains a single Chinese document with English terminology; other main documents have paired English/Chinese versions.

| Number | Document | Contents |
|---|---|---|
| 01 | [Primitive](01_primitive.md) | Definition, offline computation, length/pose reuse and numerical error |
| 02 | [Online detection](02_online_detection.md) | LiDAR, C-space boundaries, rectangle approximation and geometry revisions |
| 03 | [Local update](03_local_update.md) | PDE operator, max certificate, min convergence and online conditions |
| 04 | [Experiment A1](04_experiment_a1.md) | Frozen-detection protocol, acceptance, results and reproduction |
| 05 | [A1 gallery](05_experiment_a1_gallery.md) | Current figures and explicitly labeled historical comparisons |
| 06 | [Navigation experiments](06_navigation_experiments.md) | A2/B design, historical outcomes, paired settings and commands |
| 07 | [Reproduction & deployment](07_reproduction_and_deployment.md) | Local environment, assets, mars-14, smoke runs and ROS2/Gazebo |
| 08 | [Roadmap](08_roadmap.md) | Current decisions, completed work and next steps |

## Maintenance

- The working tree no longer contains documentation `archive/` or `reference/` directories. Earlier documents remain in Git history; necessary historical links are pinned to the pre-reorganization commit.
- Figures and raw benchmark records remain. Historical figures/results retain their original settings and must not be presented as current certified max/min results.
- Update matching EN/ZH chapters together and maintain the relevant topic in place rather than creating a numbered document for every investigation.
- Use `$...$` for inline math and standalone `$$...$$` for display math. In VS Code use **⇧⌘V** to open preview and keep `markdown.math.enabled` enabled; math inside code blocks stays literal.
- The A1 publisher uses the new paths and updates only marked status/results blocks and the gallery.
