# 05 Experiment A1 — Geometry 与 BRT 图集

<a id="theory-gallery"></a>
## 主 A1：ideal represented geometry，无 detection

**32/32 strict passes。** 本节只比较 actual cached primitive pipeline 与同一 represented geometry 的 discrete J_h。数学证明在 [03](03_local_update.md)，协议在 [04](04_experiment_a1.md)。

主图恢复统一的 **2×2 四图布局**，不把 solver 诊断图作为主视图：

| Panel | 内容 |
|---|---|
| A | 完整 physical scene、实际 initial state / footprint / heading 和 goal；虚线框标出 Detail view |
| B | Physical C-space boundary、ideal C-space faces 与 represented rectangles；主 A1 没有 detection |
| C | Terminal-capped cached union U，与同 rectangle target 的 reference J_h 对比 |
| D | Complete max/min result W，与同一个 J_h 对比 |

B–D 使用相同 world-coordinate Detail view。C/D 固定 nearest initial heading/speed slice；完整 actual initial state 仍在 A 标出。顶部 error / sign counts 统计全部 interior states。深灰始终表示 physical obstacles；蓝实线为 physical C-space boundary；橙线/浅橙填充为 faces/rectangles；紫实线为 method contour；teal 虚线为 matched rectangle-reference BRT。浅蓝/浅紫/混合填充依次表示 reference-only / method-only / overlap。

**Physical scene 已恢复，但 reference 的数学对象没有改回 physical BRT。** 主 A1 的 teal reference 始终对应 represented rectangles；A1.1 的独立 physical-reference overlay 在[独立 A1.1 detection 图集](experiment_a1_1_detection.md#detection-gallery)中，不能互换。

原 2×4 图保留为每个 case 的 **supplemental solver diagnostic**：上排 initial-state slice，下排 worst-ordering slice；三列 U / certified B / W，最后一列 W−J_h heatmap。它使用灰色 rectangle patches，属于保留的旧诊断样式，不与新的四图主视图混读。数值结果与原数组未改变。

仅使用已有保存 slices 重画四图（不运行 PDE、不改 JSON/NPZ 或原诊断图）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a1_certificate --overview-only
```


<details>
<summary>展开 aggregate 数值统计（不是单 case 主图）</summary>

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

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01.png)

</details>

<details>
<summary>Burger A02 — strict pass</summary>

![burger_A02](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02.png)

</details>

<details>
<summary>Burger A03 — strict pass</summary>

![burger_A03](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03.png)

</details>

<details>
<summary>Burger A04 — strict pass</summary>

![burger_A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04.png)

</details>

<details>
<summary>Burger A05 — strict pass</summary>

![burger_A05](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05.png)

</details>

<details>
<summary>Burger A06 — strict pass</summary>

![burger_A06](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06.png)

</details>

<details>
<summary>Burger A07 — strict pass</summary>

![burger_A07](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07.png)

</details>

<details>
<summary>Burger A08 — strict pass</summary>

![burger_A08](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08.png)

</details>

<details>
<summary>Burger A09 — strict pass</summary>

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png)

</details>

<details>
<summary>Burger A10 — strict pass</summary>

![burger_A10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10.png)

</details>

<details>
<summary>Burger A11 — strict pass</summary>

![burger_A11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11.png)

</details>

<details>
<summary>Burger A12 — strict pass</summary>

![burger_A12](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12.png)

</details>

<details>
<summary>Burger A13 — strict pass</summary>

![burger_A13](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13.png)

</details>

<details>
<summary>Burger A14 — strict pass</summary>

![burger_A14](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14.png)

</details>

<details>
<summary>Burger A15 — strict pass</summary>

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15.png)

</details>

<details>
<summary>Burger A16 — strict pass</summary>

![burger_A16](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16.png)

</details>


### forward-only QBot

<details>
<summary>forward-only QBot A01 — strict pass</summary>

![qbot_forward_A01](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01.png)

</details>

<details>
<summary>forward-only QBot A02 — strict pass</summary>

![qbot_forward_A02](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02.png)

</details>

<details>
<summary>forward-only QBot A03 — strict pass</summary>

![qbot_forward_A03](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03.png)

</details>

<details>
<summary>forward-only QBot A04 — strict pass</summary>

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png)

</details>

<details>
<summary>forward-only QBot A05 — strict pass</summary>

![qbot_forward_A05](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05.png)

</details>

<details>
<summary>forward-only QBot A06 — strict pass</summary>

![qbot_forward_A06](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06.png)

</details>

<details>
<summary>forward-only QBot A07 — strict pass</summary>

![qbot_forward_A07](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07.png)

</details>

<details>
<summary>forward-only QBot A08 — strict pass</summary>

![qbot_forward_A08](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08.png)

</details>

<details>
<summary>forward-only QBot A09 — strict pass</summary>

![qbot_forward_A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09.png)

</details>

<details>
<summary>forward-only QBot A10 — strict pass</summary>

![qbot_forward_A10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10.png)

</details>

<details>
<summary>forward-only QBot A11 — strict pass</summary>

![qbot_forward_A11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11.png)

</details>

<details>
<summary>forward-only QBot A12 — strict pass</summary>

![qbot_forward_A12](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12.png)

</details>

<details>
<summary>forward-only QBot A13 — strict pass</summary>

![qbot_forward_A13](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13.png)

</details>

<details>
<summary>forward-only QBot A14 — strict pass</summary>

![qbot_forward_A14](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14.png)

</details>

<details>
<summary>forward-only QBot A15 — strict pass</summary>

![qbot_forward_A15](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15.png)

</details>

<details>
<summary>forward-only QBot A16 — strict pass</summary>

![qbot_forward_A16](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16_overview.png)

[补充 solver 诊断：certified B、worst slice 与 heatmaps（原 2×4）](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16.png)

</details>


旧 detected-A1 的结果、四图图集和 physical-reference diagnostics 已移至 [A1.1 detection / geometry coverage](experiment_a1_1_detection.md#detection-gallery)。
