# Project documentation

Updated: 2026-12-25.

**Conclusion: A1 and current A1.1 each pass all 32 strict checks.** A1 validates ideal represented geometry. A1.1 retains actual cached `V₀`, defines `ell` from occupied cells plus the robot footprint, and validates complete max/min on frozen observations. Neither establishes arbitrary physical-scene or online-navigation safety.

A1.2 starts with continuous scans/map revisions, then restores sparse/warm starts, asynchronous publication, and moving windows/controller integration. [Current results](04.1_experiment_a1.1.md#observed-full32) · [Implementation order](08_roadmap.md#a12-online-order).

## Reading order

Start with the unnumbered [Project Progress Report](../docs_zh/project_progress_report.md), then follow `01 → 02 → 03 → 04.0 → 04.1` for details. The shared report remains a single Chinese document with English terminology; other main documents have paired English/Chinese versions.

| Number | Document | Contents |
|---|---|---|
| 01 | [Primitive](01_primitive.md) | Definition, offline computation, length/pose reuse and numerical error |
| 02 | [Online detection](02_online_detection.md) | LiDAR, C-space boundaries, rectangle approximation and geometry revisions |
| 03 | [Local update](03_local_update.md) | PDE operator, max certificate, min convergence and online conditions |
| 04.0 | [Experiment A1.0](04.0_experiment_a1.0.md) | Known-geometry settings, acceptance, all 32 case figures and reproduction |
| 04.1 | [Detection / geometry coverage](04.1_experiment_a1.1.md) | A1.1, four-panel gallery, physical coverage gaps and diagnostics |
| 06 | [Navigation experiments](06_navigation_experiments.md) | A2/B design, historical outcomes, paired settings and commands |
| 07 | [Reproduction & deployment](07_reproduction_and_deployment.md) | Local environment, assets, mars-14, smoke runs and ROS2/Gazebo |
| 08 | [Roadmap](08_roadmap.md) | Current decisions, completed work and next steps |

## Maintenance

- The working tree no longer contains documentation `archive/` or `reference/` directories. Earlier documents remain in Git history; necessary historical links are pinned to the pre-reorganization commit.
- Figures and raw benchmark records remain. Historical figures/results retain their original settings and must not be presented as current certified max/min results.
- Update matching EN/ZH chapters together and maintain the relevant topic in place rather than creating a numbered document for every investigation.
- Use `$...$` for inline math and standalone `$$...$$` for display math. In VS Code use **⇧⌘V** to open preview and keep `markdown.math.enabled` enabled; math inside code blocks stays literal.
- The detection publisher maintains only `DETECTION_FREE_*` follow-up blocks; primary `A1_THEORY_STATUS` and the ideal-geometry gallery remain separate.

Explain each chapter’s purpose, then follow the method in order. Place commands next to the section they reproduce. Method chapters do not accumulate experiment status or require historical-commit documents to explain current implementation.
