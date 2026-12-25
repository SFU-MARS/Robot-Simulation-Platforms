# Project documentation

Updated: 2026-12-24.

**Conclusion: A1 and current A1.1 each pass all 32 strict checks.** A1 validates ideal represented geometry. A1.1 retains actual cached `V₀`, defines `ell` from occupied cells plus the robot footprint, and validates complete max/min on frozen observations. Neither establishes arbitrary physical-scene or online-navigation safety.

A1.2 starts with continuous scans/map revisions, then restores sparse/warm starts, asynchronous publication, and moving windows/controller integration. [Current results](experiment_a1_1_detection.md#observed-full32) · [Implementation order](08_roadmap.md#a12-online-order).

## Reproduction commands

Inspect the tracked acceptance record without `.npz` files. Full solves, scan replay, and local plotting prerequisites are in [07](07_reproduction_and_deployment.md#a12-reproduction).

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
/opt/miniconda3/envs/hj_nav/bin/python - <<'CHECK'
import json
from pathlib import Path
p = Path('benchmarks/results/experiment_a/a11_observed_cells_full/acceptance.json')
a = json.loads(p.read_text())
print('Completed / strict PASS:', a['completed'], a['passed'])
print(a['groups'])
CHECK
```

## Reading order

Start with the unnumbered [Project Progress Report](../docs_zh/project_progress_report.md), then follow `01–08` for details. The shared report remains a single Chinese document with English terminology; other main documents have paired English/Chinese versions.

| Number | Document | Contents |
|---|---|---|
| 01 | [Primitive](01_primitive.md) | Definition, offline computation, length/pose reuse and numerical error |
| 02 | [Online detection](02_online_detection.md) | LiDAR, C-space boundaries, rectangle approximation and geometry revisions |
| 03 | [Local update](03_local_update.md) | PDE operator, max certificate, min convergence and online conditions |
| 04 | [Experiment A1](04_experiment_a1.md) | Ideal represented-geometry protocol, acceptance, results and reproduction |
| 05 | [A1 gallery](05_experiment_a1_gallery.md) | Primary ideal-geometry A1 four-panel figures and solver supplements |
| A1.1 | [Detection / geometry coverage](experiment_a1_1_detection.md) | A1.1, four-panel gallery, physical coverage gaps and diagnostics |
| 06 | [Navigation experiments](06_navigation_experiments.md) | A2/B design, historical outcomes, paired settings and commands |
| 07 | [Reproduction & deployment](07_reproduction_and_deployment.md) | Local environment, assets, mars-14, smoke runs and ROS2/Gazebo |
| 08 | [Roadmap](08_roadmap.md) | Current decisions, completed work and next steps |

## Maintenance

- The working tree no longer contains documentation `archive/` or `reference/` directories. Earlier documents remain in Git history; necessary historical links are pinned to the pre-reorganization commit.
- Figures and raw benchmark records remain. Historical figures/results retain their original settings and must not be presented as current certified max/min results.
- Update matching EN/ZH chapters together and maintain the relevant topic in place rather than creating a numbered document for every investigation.
- Use `$...$` for inline math and standalone `$$...$$` for display math. In VS Code use **⇧⌘V** to open preview and keep `markdown.math.enabled` enabled; math inside code blocks stays literal.
- The detection publisher maintains only `DETECTION_FREE_*` follow-up blocks; primary `A1_THEORY_STATUS` and the ideal-geometry gallery remain separate.
