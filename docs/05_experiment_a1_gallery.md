# 05 Experiment A1 — Geometry and BRT gallery

<a id="theory-gallery"></a>
## Primary A1: ideal represented geometry, no detection

**32/32 strict passes.** Compare the actual cached-primitive pipeline with discrete J_h for the same represented geometry. Proofs: [03](03_local_update.md); protocol: [04](04_experiment_a1.md).

The primary view again uses the agreed **2×2 four-panel layout**, with solver diagnostics kept separately:

| Panel | Content |
|---|---|
| A | Full physical scene, actual initial state / footprint / heading and goal; dashed box marks the Detail view |
| B | Physical C-space boundary, ideal C-space faces and represented rectangles; primary A1 has no detection |
| C | Terminal-capped cached union U compared with reference J_h for the same rectangle target |
| D | Complete max/min result W compared with that same J_h |

B–D share one world-coordinate Detail view. C/D fix the nearest initial heading/speed slice; A retains the actual full initial state. Header error/sign metrics cover all interior states. Dark grey consistently denotes physical obstacles; blue solid denotes the physical C-space boundary; orange lines/pale orange fill denote faces/rectangles; purple solid denotes the method contour; teal dashed denotes the matched rectangle-reference BRT. Pale blue/purple/blended fills indicate reference-only/method-only/overlap.

**The physical scene is restored, but the reference target remains unchanged.** Primary A1's teal reference belongs to represented rectangles. The separate physical-reference overlays belong to the [separate A1.1 detection gallery](experiment_a1_1_detection.md#detection-gallery) and are not interchangeable.

Each original 2×4 figure remains a **supplemental solver diagnostic**: initial-state slice above, worst-ordering slice below; columns U / certified B / W and a W−J_h heatmap. Its grey rectangle patches retain the earlier diagnostic style; do not confuse them with the restored four-panel view. Numerical results and original arrays are unchanged.

Redraw only from saved slices (no PDE solves, JSON/NPZ changes or replacement of diagnostic figures):

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a1_certificate --overview-only
```


<details>
<summary>Expand aggregate numerical statistics (not a per-case overview)</summary>

![A1 all cases](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/all_cases.png)

</details>

| Case | Burger | forward-only QBot |
|---|---|---|
| A01 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01_overview.png) |
| A02 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02_overview.png) |
| A03 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03_overview.png) |
| A04 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04_overview.png) |
| A05 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05_overview.png) |
| A06 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06_overview.png) |
| A07 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07_overview.png) |
| A08 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08_overview.png) |
| A09 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09_overview.png) |
| A10 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10_overview.png) |
| A11 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11_overview.png) |
| A12 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12_overview.png) |
| A13 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13_overview.png) |
| A14 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14_overview.png) |
| A15 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15_overview.png) |
| A16 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16_overview.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16_overview.png) |

### Burger

<details>
<summary>Burger A01 — strict pass</summary>

![burger_A01](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01.png)

</details>

<details>
<summary>Burger A02 — strict pass</summary>

![burger_A02](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02.png)

</details>

<details>
<summary>Burger A03 — strict pass</summary>

![burger_A03](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03.png)

</details>

<details>
<summary>Burger A04 — strict pass</summary>

![burger_A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04.png)

</details>

<details>
<summary>Burger A05 — strict pass</summary>

![burger_A05](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05.png)

</details>

<details>
<summary>Burger A06 — strict pass</summary>

![burger_A06](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06.png)

</details>

<details>
<summary>Burger A07 — strict pass</summary>

![burger_A07](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07.png)

</details>

<details>
<summary>Burger A08 — strict pass</summary>

![burger_A08](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08.png)

</details>

<details>
<summary>Burger A09 — strict pass</summary>

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png)

</details>

<details>
<summary>Burger A10 — strict pass</summary>

![burger_A10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10.png)

</details>

<details>
<summary>Burger A11 — strict pass</summary>

![burger_A11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11.png)

</details>

<details>
<summary>Burger A12 — strict pass</summary>

![burger_A12](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12.png)

</details>

<details>
<summary>Burger A13 — strict pass</summary>

![burger_A13](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13.png)

</details>

<details>
<summary>Burger A14 — strict pass</summary>

![burger_A14](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14.png)

</details>

<details>
<summary>Burger A15 — strict pass</summary>

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15.png)

</details>

<details>
<summary>Burger A16 — strict pass</summary>

![burger_A16](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16.png)

</details>


### forward-only QBot

<details>
<summary>forward-only QBot A01 — strict pass</summary>

![qbot_forward_A01](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01.png)

</details>

<details>
<summary>forward-only QBot A02 — strict pass</summary>

![qbot_forward_A02](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02.png)

</details>

<details>
<summary>forward-only QBot A03 — strict pass</summary>

![qbot_forward_A03](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03.png)

</details>

<details>
<summary>forward-only QBot A04 — strict pass</summary>

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png)

</details>

<details>
<summary>forward-only QBot A05 — strict pass</summary>

![qbot_forward_A05](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05.png)

</details>

<details>
<summary>forward-only QBot A06 — strict pass</summary>

![qbot_forward_A06](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06.png)

</details>

<details>
<summary>forward-only QBot A07 — strict pass</summary>

![qbot_forward_A07](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07.png)

</details>

<details>
<summary>forward-only QBot A08 — strict pass</summary>

![qbot_forward_A08](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08.png)

</details>

<details>
<summary>forward-only QBot A09 — strict pass</summary>

![qbot_forward_A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09.png)

</details>

<details>
<summary>forward-only QBot A10 — strict pass</summary>

![qbot_forward_A10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10.png)

</details>

<details>
<summary>forward-only QBot A11 — strict pass</summary>

![qbot_forward_A11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11.png)

</details>

<details>
<summary>forward-only QBot A12 — strict pass</summary>

![qbot_forward_A12](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12.png)

</details>

<details>
<summary>forward-only QBot A13 — strict pass</summary>

![qbot_forward_A13](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13.png)

</details>

<details>
<summary>forward-only QBot A14 — strict pass</summary>

![qbot_forward_A14](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14.png)

</details>

<details>
<summary>forward-only QBot A15 — strict pass</summary>

![qbot_forward_A15](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15.png)

</details>

<details>
<summary>forward-only QBot A16 — strict pass</summary>

![qbot_forward_A16](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16_overview.png)

[Supplemental solver diagnostic: certified B, worst slice and heatmaps (original 2×4)](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16.png)

</details>


The former detected-A1 results, four-panel gallery and physical-reference diagnostics are now in [A1.1 detection / geometry coverage](experiment_a1_1_detection.md#detection-gallery).
