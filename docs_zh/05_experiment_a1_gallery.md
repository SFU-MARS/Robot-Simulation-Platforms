# 05 Experiment A1 — Geometry 与 BRT 图集

<a id="theory-gallery"></a>
## 主 A1：ideal represented geometry，无 detection

**32/32 strict passes。** 本节只比较 actual cached primitive pipeline 与同一 represented geometry 的 discrete J_h。数学证明在 [03](03_local_update.md)，协议在 [04](04_experiment_a1.md)。

每张图 2×4 panels：四列依次为 terminal-capped cached union U、max certificate 后的 B、complete min update 后的 W、W−J_h；上排为 nearest initial heading/speed slice，下排为初始 ordering deficit 最大处的 slice。标题中的 error/miss/extra 统计全部 interior states，不只这两个 slices。橙线为 ideal C-space faces（未做 detection），灰色为 represented rectangles；紫线是当前 field 的零水平集，teal 虚线是 matched J_h；浅蓝为 reference-only，浅紫为 method-only，重叠区域使用混合色。

![A1 all cases](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/all_cases.png)

| Case | Burger | forward-only QBot |
|---|---|---|
| A01 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01.png) |
| A02 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02.png) |
| A03 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03.png) |
| A04 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png) |
| A05 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05.png) |
| A06 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06.png) |
| A07 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07.png) |
| A08 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08.png) |
| A09 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09.png) |
| A10 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10.png) |
| A11 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11.png) |
| A12 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12.png) |
| A13 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13.png) |
| A14 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14.png) |
| A15 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15.png) |
| A16 | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16.png) | [figure](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16.png) |

### Burger

<details>
<summary>Burger A01 — strict pass</summary>

![burger_A01](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01.png)

</details>

<details>
<summary>Burger A02 — strict pass</summary>

![burger_A02](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02.png)

</details>

<details>
<summary>Burger A03 — strict pass</summary>

![burger_A03](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03.png)

</details>

<details>
<summary>Burger A04 — strict pass</summary>

![burger_A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04.png)

</details>

<details>
<summary>Burger A05 — strict pass</summary>

![burger_A05](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05.png)

</details>

<details>
<summary>Burger A06 — strict pass</summary>

![burger_A06](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06.png)

</details>

<details>
<summary>Burger A07 — strict pass</summary>

![burger_A07](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07.png)

</details>

<details>
<summary>Burger A08 — strict pass</summary>

![burger_A08](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08.png)

</details>

<details>
<summary>Burger A09 — strict pass</summary>

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png)

</details>

<details>
<summary>Burger A10 — strict pass</summary>

![burger_A10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10.png)

</details>

<details>
<summary>Burger A11 — strict pass</summary>

![burger_A11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11.png)

</details>

<details>
<summary>Burger A12 — strict pass</summary>

![burger_A12](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12.png)

</details>

<details>
<summary>Burger A13 — strict pass</summary>

![burger_A13](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13.png)

</details>

<details>
<summary>Burger A14 — strict pass</summary>

![burger_A14](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14.png)

</details>

<details>
<summary>Burger A15 — strict pass</summary>

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15.png)

</details>

<details>
<summary>Burger A16 — strict pass</summary>

![burger_A16](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16.png)

</details>


### forward-only QBot

<details>
<summary>forward-only QBot A01 — strict pass</summary>

![qbot_forward_A01](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01.png)

</details>

<details>
<summary>forward-only QBot A02 — strict pass</summary>

![qbot_forward_A02](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02.png)

</details>

<details>
<summary>forward-only QBot A03 — strict pass</summary>

![qbot_forward_A03](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03.png)

</details>

<details>
<summary>forward-only QBot A04 — strict pass</summary>

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png)

</details>

<details>
<summary>forward-only QBot A05 — strict pass</summary>

![qbot_forward_A05](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05.png)

</details>

<details>
<summary>forward-only QBot A06 — strict pass</summary>

![qbot_forward_A06](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06.png)

</details>

<details>
<summary>forward-only QBot A07 — strict pass</summary>

![qbot_forward_A07](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07.png)

</details>

<details>
<summary>forward-only QBot A08 — strict pass</summary>

![qbot_forward_A08](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08.png)

</details>

<details>
<summary>forward-only QBot A09 — strict pass</summary>

![qbot_forward_A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09.png)

</details>

<details>
<summary>forward-only QBot A10 — strict pass</summary>

![qbot_forward_A10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10.png)

</details>

<details>
<summary>forward-only QBot A11 — strict pass</summary>

![qbot_forward_A11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11.png)

</details>

<details>
<summary>forward-only QBot A12 — strict pass</summary>

![qbot_forward_A12](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12.png)

</details>

<details>
<summary>forward-only QBot A13 — strict pass</summary>

![qbot_forward_A13](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13.png)

</details>

<details>
<summary>forward-only QBot A14 — strict pass</summary>

![qbot_forward_A14](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14.png)

</details>

<details>
<summary>forward-only QBot A15 — strict pass</summary>

![qbot_forward_A15](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15.png)

</details>

<details>
<summary>forward-only QBot A16 — strict pass</summary>

![qbot_forward_A16](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16.png)

</details>

<a id="detection-gallery"></a>
## 后续阶段：detection / geometry coverage

以下所有 detection、physical-reference 与 gap-audit 图保持原始结果，不与上面的主 A1 合并验收。


<a id="gap-certificate-visualization"></a>
## A1 gap audit：不能把全部缺口归为 numerical error

本轮扩大到所有可用 A1 fields，并同时检查“存在安全路径”和“所有 controls 都不可避免碰撞”。结果与逐 case 表见 [04 §5.4](04_experiment_a1.md#gap-certificates)。QBot 的 11 个 physical fields 尚未验收，另 5 个缺失，不计作通过。以下两图聚焦已确认的 Burger A01/A09 反例。

第一张：紫色为我们 update 后的负值区域；绿色点有 physical-safe witness，红叉有 all-control collision certificate，黄色点仍未判定。蓝色点线是 physical C-space obstacle boundary，橙色轮廓是 represented rectangles。下排粉色圆盘包含标注时刻所有 admissible controls 的可能位置，整个圆盘均在 physical C-space collision set 内。

![A1 safe and unsafe certificates](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates/burger_counterexamples.png)

第二张：**绿色轨迹只对橙色 rectangles 安全，不对灰色 physical C-space 安全。** A01/A09 两条轨迹对 rectangles 的连续 clearance 下界分别为 3.606/3.152 mm。这直接证明两个 targets 的可行性不同；我们的 W 与 ODP 的 rectangle-target value 几乎一致，却都不能代表 physical target。这不是只看一条失败 rollout 推断危险，physical-unsafe 结论来自上一张图的 all-control bound。

![Represented geometry versus physical geometry](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates/represented_vs_physical.png)


<a id="independent-safety-visualization"></a>
## 独立安全区域检查：究竟哪个 reference 有问题？

按 physical geometry 独立搜索整个初始-heading slice，找到 A01/A09 **653/1703** 个具有永久安全圆轨迹的 states；所有圆轨迹都留在旧 PDE domain 内。旧 reference 误判 **62/84**，fine ODP T=4 或 8 s 误判 **4/8**。这比上次 11/23 个 witnesses 的检查范围更大，因此不能继续把 0/1 当作扩大测试后的结果。理论判据、clearance 分层和完整数值见 [04 §5.3](04_experiment_a1.md#independent-safety-audit)。

前三图的绿色表示已证安全且 reference 非负，红色表示已证安全却被 reference 判负；蓝色仅表示 reference 判负、圆轨迹搜索未给出安全证明，不能解释成已证危险。色块表示 grid node samples，不是整个 cell 的安全证明。右下图的小绿圆是由 clearance 推出的连续初始位置安全邻域，大绿圆是实际轨迹；两者要区分。所有图固定初始 heading，沿轨迹 heading 会改变。

![Burger A01 independent safety audit](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01_independent_witnesses.png)

![Burger A09 independent safety audit](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_independent_witnesses.png)

<a id="odp-visualization"></a>
## 2026-12-24 独立 ODP visualization：Burger A01 / A09

**本节是 mars-14 新回传的 ODP finite-horizon 结果；下方旧 stationary reference 图保持原样，二者不是同一 field。** 全部 16 jobs 完成。详细数字、counterexample 与复现命令见 [04 §5.2](04_experiment_a1.md#odp-reference-controls)。

读图约定：灰色是 **physical obstacles**；蓝色点线是考虑 robot radius 后的 **physical C-space obstacle boundary**；浅蓝填充是 **ODP `V<0`**，teal 实线是插值绘制的 **`V=0` contour**。填充直接显示 node signs（放大后有阶梯），contour 则由 value 插值，因此两者边缘不必逐像素重合。黑色星号/箭头是 initial position/heading。所有主图均为相同 world-coordinate `Detail view`，不是完整 PDE domain。A01 固定 `theta=60°`，A09 固定 `theta=-132°`，与 actual initial heading 的小差别已写在图脚。

绿色圆点与红色叉号都是已有安全圆轨迹证明的 states；绿点表示 ODP 判断非负，红叉表示 ODP 仍判断负值，即 numerical false-unsafe。它们只是选定的 witnesses，不是所有安全 states。

### Scheme / grid：同一 T=4 s

![Burger A01 ODP scheme/grid](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01.png)

![Burger A09 ODP scheme/grid](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09.png)

### Horizon 与 target geometry controls

每张图前三个 panel 分别为 physical target 的 `T=2/4/8 s`。右下角对比同一 `T=4 s` 下的 physical-target BRT（蓝）和 detected-rectangle-target BRT（紫）；橙色为 frozen detected rectangle approximation 的轮廓，浅紫蓝混合色表示两个负值区域重叠。**这里的紫色也是 ODP 直接求解，不是我们的 cached-primitive update**，因此不能读成 M4/M5 对比。Physical 与 detected target 还使用了不同 terminal encoding。

![Burger A01 ODP horizon/geometry](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01_controls.png)

![Burger A09 ODP horizon/geometry](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_controls.png)

### A09 剩余 false-unsafe witness

红叉是细网格 ODP 仍误判的 state，绿色是 `omega=-1 rad/s` 的安全周期圆轨迹，右图放大该 state 附近。最小 physical clearance 约 **0.163 mm**，ODP `V(T=4)=-0.002734`。绿色轨迹上 heading 会持续改变；背景只画初始 heading 的 slice，不能因为绿线穿过蓝色投影就认定它不安全。

![Burger A09 remaining witness](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_witness_10.png)


<!-- REFERENCE_SCOPE_AUDIT_START -->
<a id="reference-scope-audit"></a>

## 2026-12-24 图与统计核对：蓝色缺口不等于零

**A01、A09 的蓝色缺口真实存在于当前保存的数组中，不是单纯的画图问题。此前 `miss=extra=0` 只检验同一 detected-rectangle problem 的求解一致性，不能解释成 physical obstacle BRT 已被完全覆盖。**

统一区分三个 field：

- $W$：实际 cached $V_0$ → max certificate → complete min update 的结果。
- $J_{h,\mathrm{det}}$：相同 detected rectangles、terminal、grid、operator、boundary 的 numerical reference；当前表格的 `miss=extra=0` 比较 $W$ 与它。
- $J_{h,\mathrm{phys}}$：完整 physical obstacles + circular footprint 的 numerical reference；四图中的 teal 虚线和浅蓝色区域比较 $W$ 与它。它使用 signed-distance terminal 和自己的 XY boundary values，与上一个问题不同；通过 discrete convergence 检查不等于证明 continuum accuracy。

下面每行使用**同一个 $W$**，左图与 $J_{h,\mathrm{det}}$ 比，右图与 $J_{h,\mathrm{phys}}$ 比。灰色区域已处于 physical C-space collision 内；灰色区域外的蓝色才是本次重点关注的 free-space discrepancy。

![A01/A09：相同 update，不同 reference](../nav_core/benchmarks/results/experiment_a/a1_detection_free/reference_scope_audit.png)

**进一步核查：蓝色不是解析 ground truth。** A01 的 46 个 discrepancy states 中至少 11 个、A09 的 58 个中至少 23 个存在可无限重复的安全圆轨迹，physical reference 对它们是 false-unsafe。其中 11/20 个完整留在 PDE domain 内。重新计算 single-face initializer 再完整 update，仍得到与 cached 路径相同的结果；不是换掉 primitive 就会消失的差异。见 [initializer、encoding、boundary controls 与安全 witness](04_experiment_a1.md#physical-reference-controls)。下表保留原始 numerical discrepancy counts，不能读成真实 collision counts。

### 不只 A01、A09：重新检查全部 cases

以下数字都是**离散 state samples 的符号不一致数量**：`miss = count(mask AND V_method >= 0 AND V_reference < 0)`。每行固定为 nearest initial heading/speed 的 XY slice，mask 排除 XY outer boundary，并要求 `physical_clearance >= 0`。`observed_center` 只说明中心被观测，不保证整个 footprint 或未来轨迹均可见。Corner ROI 使用原实验的 rotated ROI；不等同于图像裁剪边框。

| Burger case | Physical-free miss：union → update | Update：observed-center physical-free miss | Corner ROI physical-free miss：union → update |
|---|---:|---:|---:|
| A01 | 239 → 46 | 46 | 55 → 5 |
| A02 | 166 → 7 | 7 | 45 → 7 |
| A03 | 251 → 0 | 0 | 28 → 0 |
| A04 | 165 → 131 | 130 | 92 → 91 |
| A05 | 71 → 18 | 18 | 40 → 13 |
| A06 | 212 → 39 | 39 | 61 → 6 |
| A07 | 142 → 0 | 0 | 40 → 0 |
| A08 | 528 → 531 | 464 | 213 → 213 |
| A09 | 116 → 58 | 58 | 73 → 17 |
| A10 | 140 → 71 | 71 | 59 → 20 |
| A11 | 283 → 278 | 277 | 160 → 159 |
| A12 | 747 → 747 | 369 | 258 → 258 |
| A13 | 1 → 1 | 1 | 0 → 0 |
| A14 | 0 → 0 | 0 | 0 → 0 |
| A15 | 9 → 9 | 0 | 3 → 3 |
| A16 | 1366 → 1366 | 0 | 61 → 61 |

Burger 16 个 cases 的 physical reference 通过独立 discrete convergence 检查，其中 **13/16** 的 physical-free slice 仍有 miss，**11/16** 在 observed-center physical-free mask 中仍有 miss。Forward-only QBot 当前没有通过独立验收的 physical reference，因此本表不将其记为零或通过；same-geometry 的 32-case 结果另计。

A01 的全部 interior XY 蓝色 samples 为 2,753，其中 2,707 已在 physical C-space collision 内，free-space 部分为 46；A09 对应为 2,514、2,456、58。因此大块蓝色不能全称为 leaking corner，但剩余 free-space 缺口也不能忽略。A01/A09 的 same-geometry full-state 最大差异分别为 `6.94e-11`、`3.80e-11`，且 miss/extra 都为零；反复迭代相同 detected-rectangle problem 不能据此期待消除 physical-reference 缺口。

**已定位到的问题层次：** complete update 在求解被表示的 rectangle problem；该问题与 physical-scene problem 仍不同。仅靠这次对照不能进一步分离 geometry coverage、terminal encoding、XY boundary 与 numerical discretization 各自的贡献，也不能直接把 physical reference 当作解析 ground truth。下一步应在 A01/A09 的这些具体缺口上做单因素对照，而不是把它们归为“已经完全解决”。

当前四图 C/D 已直接标出 physical-free slice 的 miss/extra；原有顶部 full-state 数字仍明确指向 same-geometry reference。历史 occupied/window 图保留在下方折叠区域，不能与当前统计混用。历史 renderer 曾对 categorical classes 使用 `contourf`，可能产生额外细色带；本次判定来自原始节点数组，当前图和核对图均用 `pcolormesh`，因此不能用这个历史绘图问题解释上述 46/58 个 samples。

[机器可读 audit 与输入 SHA256](../nav_core/benchmarks/results/experiment_a/a1_detection_free/reference_scope_audit.json)。复现命令（只读已保存 field 并重画，不求解 PDE）：

```bash
cd nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a_detection_certificate
```

<!-- REFERENCE_SCOPE_AUDIT_END -->

<!-- DETECTION_FREE_GALLERY_START -->
## A1.1 detection 图集：unknown=free: detection + complete max/min update

**进度：32/32 已完成，31 个通过 solver 验收，0 个待完成。** Practical agreement：32/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。 A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。 未通过（不能声称收敛）：qbot_forward_A11.

本节链接是新 solver 重新计算的结果，不是给历史图换标签。完整流程和验收见 [Detection follow-up protocol](04_experiment_a1.md#detection-followup)。

主流程现已与 physical diagnostics 拆分；后续 solver-only cases 不等待 physical PDE，也不伪造 physical overlay。已有 diagnostics 保留其独立验收状态。

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

四图：A physical scene；B true/detected C-space geometry；C terminal-capped primitive union；D complete max/min update。沿用配色：橙色 detected boundaries，灰色 frontier（只标观测边界，不进入 BRT），紫色 method zero contour，teal 虚线 **stationary physical numerical reference**。B–D 同一 world-coordinate Detail view，图中明确 nearest grid heading/speed；与 actual initial state 可能略有差异，部分 Burger initial positions 在 archived PDE domain 外，仅在 A 图完整标出。

图中 physical reference 的 geometry / encoding / boundary 数值不同。是否算对要看 same-detected-geometry reference 的验收；不要把紫色未覆盖 teal 的所有区域都解释成 PDE 未收敛。旧图的 finite-horizon reference 和 window solver 保留在下面的历史部分。

**未通过独立收敛验收的 physical reference 已隐藏，并在图内注明 `Physical overlay WITHHELD`。Method field 和 same-geometry solver 验收不受影响；完整验收状态见 [04](04_experiment_a1.md)。**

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

## 以下为历史 gallery（原文与旧图保留）
<!-- DETECTION_FREE_GALLERY_END -->

<!-- HISTORICAL_GALLERY_COLLAPSED -->
<details>
<summary>历史 occupied/window 图集（不是当前 max/min 结果）</summary>

<!-- DETECTION_GALLERY_START -->
**Occupied baseline 状态补充：** Burger 16/16 已通过；QBot A01–A04 的 descending update 已触及 30,000 sweeps 上限但未收敛，references 仍在计算。不是“只剩等待就已经通过”，也不证明 theory 不收敛；它说明目前的 iteration budget 不足以完成这组实际离散问题。Frontier 是否是主要原因需要和 free 组配对检查。

| Case | Descending sweeps | Full F residual | Converged |
|---|---:|---:|---|
| qbot_forward_A01 | 30000 | 3.7871284e-06 | False |
| qbot_forward_A02 | 30000 | 3.6834947e-06 | False |
| qbot_forward_A03 | 30000 | 3.3510025e-06 | False |
| qbot_forward_A04 | 30000 | 3.9139592e-06 | False |

## Occupied baseline：Frozen detection + complete max/min update

**进度：16/32 已完成，16 个通过 solver 验收，16 个待完成。** QBot 完整求解仍在运行；不能把 pending cases 算作通过。这个区域由 batch publisher 随结果更新。

本节链接是新 solver 重新计算的结果，不是给历史图换标签。完整流程和验收见 [49 §9.10](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md)。

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.1e-10 | 0 / 0 |
| forward-only QBot | 0 / 16 | Pending | — | — |

四图：A physical scene；B true/detected C-space geometry；C terminal-capped primitive union；D complete max/min update。沿用配色：橙色 detected boundaries，灰色 frontier，紫色 method zero contour，teal 虚线 **stationary physical numerical reference**。B–D 同一 world-coordinate Detail view，图中明确 nearest grid heading/speed；与 actual initial state 可能略有差异，部分 Burger initial positions 在 archived PDE domain 外，仅在 A 图完整标出。

图中 physical reference 的 geometry / encoding / boundary 数值不同。是否算对要看 same-detected-geometry reference 的验收；不要把紫色未覆盖 teal 的所有区域都解释成 PDE 未收敛。旧图的 finite-horizon reference 和 window solver 保留在下面的历史部分。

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

## 以下为历史 gallery（原文与旧图保留）
<!-- DETECTION_GALLERY_END -->

**2026-12-23 theory-stage 更新：** [49 §9.9](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md) 已记录新的 32/32 actual-V₀ max/min convergence 验证和全部 case figures。新测试冻结 ideal represented geometry；本 gallery 保留原 detection / geometry provenance，不把历史图重新标注为新 solver 的结果。

更新：2026-12-21

**结果 provenance：** 本图集保留 terminal-cap 修复前的归档 fields。初始化修复及新的四例/A15 对照单独记录在 [47 Deployment correctness](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/47_deployment_correctness.md)；不能把本图集视作修复后的 benchmark。

本图集包含 **16 个冻结 cases × 2 种 dynamics = 32 张四图 figures**：Burger 与 forward-only QBot 各 16 张。全部采用已确认的四图布局，用 **initial-scan detected geometry** 重新计算 primitive-union BRT 与 local-update BRT，并在两者上叠加同一份 physical-obstacle numerical reference。

这是原 A1 的 **detected-geometry 补充诊断**。原 A1 的 ideal-geometry arrays、计数和实验结论保留在 [Experiment A](06_navigation_experiments.md)，不把原来的 `miss/extra` 计数移植到新图。本篇先分析 geometry 与固定 state slice，不分析 A2 trajectory。

[Reference 与 local-update 审计](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md) 解释原 A1 计数口径，并分析 Burger A09、forward-only QBot A04/A05/A06 的 geometry、residual、window 和 resolution sensitivity。Reference 是 numerical result，不是解析或已认证的 ground truth。

当前 candidate corners / local windows 的完整实现说明见 [46](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md)：包含配对、grouping、三种半径、seeds、冻结边界、stopping、查询以及残余 miss 的证据。

## 四张图怎么读

| Panel | 内容与读法 |
|---|---|
| **A — Physical scene and initial robot state** | 深灰色是 physical obstacles；红色圆圈是初始 robot footprint，箭头是初始速度方向；绿色星号是 goal。黑色虚线框 `Detail view` 仅标出 B–D 的显示范围，**不是 local-update/PDE window**。 |
| **B — C-space geometry: true vs detected** | 蓝色实线是完整 physical obstacles 按圆形 footprint 膨胀后的 **C-space obstacle boundary**；橙色实线是经过 detection 与 footprint offset 后、用于 primitive placement 的 **Detected C-space obstacle boundary**；半透明橙色区域是对应的 **rectangle approximation**。两种 boundary 在同一坐标和 scale 下比较。 |
| **C — Primitive-union BRT** | 对 B 的 detected geometry 进行 primitive transfer，取 `min_i V_i`；同时保留当前 `unknown=occupied` policy 所产生的 frontier contributions。紫色实线是所得 field 的 `V=0` boundary。 |
| **D — Local-update BRT** | 在 C 的**同一份 detected geometry、同一个 initial heading/speed** 上完成 local update。紫色实线是更新后的 `V=0` boundary。 |

全部 panels 使用 **world coordinates，单位 m**；B、C、D 使用完全相同的显示范围。每张图顶部给出 initial position、heading、speed 和 footprint radius。BRT 是固定 initial heading/speed 的 XY slice，不是所有 heading/speed 的投影。

C/D 上的 **蓝绿色虚线 Physical reference BRT boundary** 完全相同，表示完整 physical obstacles 对应的 numerical BRT reference 的零水平集。它不是 rectangle 的上表面或下表面。图中不再混用原版紫色 rectangle-reference 虚线与黑色 physical-reference 实线。

| 填充或线条 | 含义 |
|---|---|
| 浅蓝填充 `Reference BRT only` | Reference field 非正、方法 field 为正的区域。 |
| 浅紫填充 `Computed BRT only` | 方法 field 非正、reference field 为正的区域。 |
| 灰紫填充 `Overlap of both BRTs` | 两个 field 都非正的区域。 |
| 白色 | 两个 field 都为正的区域。 |
| 灰色点线 `Unknown-space boundary` | 初始 scan 后的 unknown-space frontier，**不是 detected physical obstacle boundary**。 |

这些颜色比较 set membership，不直接等于经过认证的漏判/保守误差：方法与 reference 的 geometry information、terminal encoding 和 horizon 条件仍有区别。窗口外也可能有 BRT，`Detail view` 不代表完整 state-space BRT。

## Geometry 与计算设置

每个 case 使用冻结的 initial state、sensor extrinsic、range、beam count 和 map resolution，只做 **一次 t=0 LiDAR scan**；range noise 为零，pose 已知。沿用 `face_tol_cells=1.5`、`short_face_support`、`inward placement`、`primitive_extension` 和 `window_extension`。当前 `unknown=occupied`，所以 C/D 含 frontier contributions；local solves 按现有配置排除 frontier pairs。未被这一帧观测到的背面不能当成已经检测出的边界。

C/D 的 geometry arrays 在生成时逐项检查相同。D 使用 **synchronous frozen-snapshot diagnostic**，展示 local update 完成后的 field；它并不代表 asynchronous online navigation 在该时刻已经拿到结果。Local update 使用现有 stationary target 与 active-queue stopping rule；queue empty 表示满足当前数值停止规则，不是 continuous/global convergence certificate。每个 case 的窗口数及 queue 状态记录在 manifest 中。

**Physical reference BRT** 从完整 physical collision geometry 出发，包含 room walls，terminal field 为：

`ell_phys(p) = (min_box signed_distance(p, box) - footprint_radius) / model_length`。

它不经过 detection、fitted rectangles 或 primitive initialization。Box distance 可以解析计算，后续 **BRT 仍由一阶 full-grid Lax–Friedrichs solver 数值求解**，不是 analytic ground truth，也不是新增 ODP/mars-14 计算。

| Reference setting | Burger | forward-only QBot |
|---|---:|---:|
| XY spacing | 0.01 m | 0.08 m |
| Heading nodes | 30 | 30 |
| Speed nodes | constant speed | 11 |
| Requested horizon | 2.0 s | 3.2 s |
| 显示用 XY sampling | 301 × 301 | 301 × 301 |

PDE domain 随场景和显示范围调整，在显示区域之外增加 `v.reach + 0.2` model units 的 half-width padding；没有向旧的小 crop 外直接 extrapolate。实际 grid shape、`dt`、steps 和 effective horizon 逐 case 记录。Full-grid solver 运行 `ceil(T/dt)` 步，effective horizon 可能多出不到一个 time step。Local update 的 stationary target 与 reference 的 finite horizon 不同；此处也尚未做 grid/domain refinement，因此不把所有 contour 差异归因于单一 error source。

`ell_0 = max(|x'|, sqrt(alpha)|y'|)`、`ell_L = ell_0 - L/2` 定义的 rectangle 厚度为 `L/sqrt(alpha)`。相同 dynamics/controls/horizon 下，primitive 的 constant-shift identity 是 exact；用这些 rectangles 表示 physical obstacles 是 **geometry approximation**。有限网格求解、interpolation、query-domain continuation 是另外的 numerical/implementation 层面。参见 [primitive accuracy](01_primitive.md)。

建议按 **A → B → C → D** 阅读：先定位 physical scene，再看已观测 boundary 的拟合与未观测部分，最后观察 local update 在同一几何下改变了哪里。D 没变时先检查是否存在 local windows、当前 slice 是否经过其影响区域，不直接推断所有 states 上都没有作用。

## 复现与数据位置

需要当前 frozen manifest、robot profiles 及匹配的 primitive tables。以下命令在 repo 根目录开始：

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache XDG_CACHE_HOME=/private/tmp/rsp-font-cache

# 全部 32 cases；仅在 computation/input hashes 一致时复用已保存的 fields
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --all --workers 2 --reuse

# 已有 fields 时，只重新排版图片，不重新求解 PDE
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --all --workers 2 --render-only

# 单独重算选定 cases
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --cases burger_A01 qbot_forward_A01 --workers 2
```

[生成脚本](../nav_core/benchmarks/a1_overlay.py) · [全部参数与窗口记录](../nav_core/benchmarks/results/experiment_a/a1_overlay.json) · [原始 A1/A2 设计和结果](06_navigation_experiments.md)

新 fields/metadata 位于 `nav_core/outputs/experiment_a1_overlay/`；新 PNG 与可缩放 SVG 位于 `docs/figures/a1_overlay/`。原始 ideal-geometry A1 arrays 与旧六图文件保留。Manifest 中的 wall time 是离线诊断计算耗时，不作为 online timing benchmark。

## Case 索引与全部 32 张图

| Case | Burger | forward-only QBot |
|---|---|---|
| A01 | [Burger A01](#burger-a01) | [forward-only QBot A01](#qbot-forward-a01) |
| A02 | [Burger A02](#burger-a02) | [forward-only QBot A02](#qbot-forward-a02) |
| A03 | [Burger A03](#burger-a03) | [forward-only QBot A03](#qbot-forward-a03) |
| A04 | [Burger A04](#burger-a04) | [forward-only QBot A04](#qbot-forward-a04) |
| A05 | [Burger A05](#burger-a05) | [forward-only QBot A05](#qbot-forward-a05) |
| A06 | [Burger A06](#burger-a06) | [forward-only QBot A06](#qbot-forward-a06) |
| A07 | [Burger A07](#burger-a07) | [forward-only QBot A07](#qbot-forward-a07) |
| A08 | [Burger A08](#burger-a08) | [forward-only QBot A08](#qbot-forward-a08) |
| A09 | [Burger A09](#burger-a09) | [forward-only QBot A09](#qbot-forward-a09) |
| A10 | [Burger A10](#burger-a10) | [forward-only QBot A10](#qbot-forward-a10) |
| A11 | [Burger A11](#burger-a11) | [forward-only QBot A11](#qbot-forward-a11) |
| A12 | [Burger A12](#burger-a12) | [forward-only QBot A12](#qbot-forward-a12) |
| A13 | [Burger A13](#burger-a13) | [forward-only QBot A13](#qbot-forward-a13) |
| A14 | [Burger A14](#burger-a14) | [forward-only QBot A14](#qbot-forward-a14) |
| A15 | [Burger A15](#burger-a15) | [forward-only QBot A15](#qbot-forward-a15) |
| A16 | [Burger A16](#burger-a16) | [forward-only QBot A16](#qbot-forward-a16) |

<a id="burger-a01"></a>

## 历史结果 — Burger A01

`L, angle=74.1°` · initial `(x, y)=(-0.318, -0.525) m`, `heading=58.5°`, `speed=0.100 m/s`.

Initial scan 检出 **7** 个 obstacle faces；local-update windows：**5**；queue-empty windows：**5/5**。

![Burger A01: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A01.png)

[PNG](../docs/figures/a1_overlay/burger_A01.png) · [SVG](../docs/figures/a1_overlay/burger_A01.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a02"></a>

## 历史结果 — Burger A02

`L, angle=70.0°` · initial `(x, y)=(-0.735, -0.280) m`, `heading=0.3°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**4**；queue-empty windows：**4/4**。

![Burger A02: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A02.png)

[PNG](../docs/figures/a1_overlay/burger_A02.png) · [SVG](../docs/figures/a1_overlay/burger_A02.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a03"></a>

## 历史结果 — Burger A03

`L, angle=64.7°` · initial `(x, y)=(0.667, -0.512) m`, `heading=146.4°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**4**；queue-empty windows：**4/4**。

![Burger A03: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A03.png)

[PNG](../docs/figures/a1_overlay/burger_A03.png) · [SVG](../docs/figures/a1_overlay/burger_A03.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a04"></a>

## 历史结果 — Burger A04

`L, angle=79.5°` · initial `(x, y)=(0.615, 0.765) m`, `heading=-97.0°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A04: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A04.png)

[PNG](../docs/figures/a1_overlay/burger_A04.png) · [SVG](../docs/figures/a1_overlay/burger_A04.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a05"></a>

## 历史结果 — Burger A05

`L, angle=91.5°` · initial `(x, y)=(-0.445, 0.432) m`, `heading=-12.4°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A05: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A05.png)

[PNG](../docs/figures/a1_overlay/burger_A05.png) · [SVG](../docs/figures/a1_overlay/burger_A05.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a06"></a>

## 历史结果 — Burger A06

`L, angle=81.3°` · initial `(x, y)=(0.178, 0.690) m`, `heading=-99.9°`, `speed=0.100 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**3**；queue-empty windows：**3/3**。

![Burger A06: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A06.png)

[PNG](../docs/figures/a1_overlay/burger_A06.png) · [SVG](../docs/figures/a1_overlay/burger_A06.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a07"></a>

## 历史结果 — Burger A07

`L, angle=89.0°` · initial `(x, y)=(0.491, -0.687) m`, `heading=111.7°`, `speed=0.100 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**3**；queue-empty windows：**3/3**。

![Burger A07: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A07.png)

[PNG](../docs/figures/a1_overlay/burger_A07.png) · [SVG](../docs/figures/a1_overlay/burger_A07.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a08"></a>

## 历史结果 — Burger A08

`L, angle=96.5°` · initial `(x, y)=(0.005, -0.999) m`, `heading=84.3°`, `speed=0.100 m/s`.

Initial scan 检出 **3** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![Burger A08: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A08.png)

[PNG](../docs/figures/a1_overlay/burger_A08.png) · [SVG](../docs/figures/a1_overlay/burger_A08.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a09"></a>

## 历史结果 — Burger A09

`L, angle=119.6°` · initial `(x, y)=(0.338, 0.483) m`, `heading=-134.3°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A09: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A09.png)

[PNG](../docs/figures/a1_overlay/burger_A09.png) · [SVG](../docs/figures/a1_overlay/burger_A09.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a10"></a>

## 历史结果 — Burger A10

`L, angle=102.7°` · initial `(x, y)=(0.338, -0.559) m`, `heading=90.3°`, `speed=0.100 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**2**；queue-empty windows：**2/2**。

![Burger A10: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A10.png)

[PNG](../docs/figures/a1_overlay/burger_A10.png) · [SVG](../docs/figures/a1_overlay/burger_A10.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a11"></a>

## 历史结果 — Burger A11

`L, angle=106.0°` · initial `(x, y)=(0.147, 0.894) m`, `heading=-91.2°`, `speed=0.100 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![Burger A11: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A11.png)

[PNG](../docs/figures/a1_overlay/burger_A11.png) · [SVG](../docs/figures/a1_overlay/burger_A11.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a12"></a>

## 历史结果 — Burger A12

`L, angle=111.5°` · initial `(x, y)=(-1.040, -0.079) m`, `heading=16.7°`, `speed=0.100 m/s`.

Initial scan 检出 **1** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![Burger A12: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A12.png)

[PNG](../docs/figures/a1_overlay/burger_A12.png) · [SVG](../docs/figures/a1_overlay/burger_A12.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a13"></a>

## 历史结果 — Burger A13

`wall` · initial `(x, y)=(-0.296, 0.394) m`, `heading=-47.6°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A13: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A13.png)

[PNG](../docs/figures/a1_overlay/burger_A13.png) · [SVG](../docs/figures/a1_overlay/burger_A13.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a14"></a>

## 历史结果 — Burger A14

`convex` · initial `(x, y)=(0.004, 0.695) m`, `heading=-89.3°`, `speed=0.100 m/s`.

Initial scan 检出 **3** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A14: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A14.png)

[PNG](../docs/figures/a1_overlay/burger_A14.png) · [SVG](../docs/figures/a1_overlay/burger_A14.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a15"></a>

## 历史结果 — Burger A15


**A15 诊断补充：** initial snapshot 的窄口包含 frontier 与入口 fitting 两种贡献；追加 observation 后还发现 local-grid numerical conservativeness 可真正封住 fixed-heading slice。[查看可行 witness 与 resolution 对照](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。


`corridor` · initial `(x, y)=(-0.857, -0.228) m`, `heading=14.9°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**3**；queue-empty windows：**3/3**。

![Burger A15: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A15.png)

[PNG](../docs/figures/a1_overlay/burger_A15.png) · [SVG](../docs/figures/a1_overlay/burger_A15.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a16"></a>

## 历史结果 — Burger A16

`separated` · initial `(x, y)=(-0.679, -0.804) m`, `heading=42.5°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A16: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A16.png)

[PNG](../docs/figures/a1_overlay/burger_A16.png) · [SVG](../docs/figures/a1_overlay/burger_A16.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a01"></a>

## 历史结果 — forward-only QBot A01

`L, angle=74.7°` · initial `(x, y)=(2.302, 0.080) m`, `heading=-180.0°`, `speed=0.116 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A01: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A01.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A01.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A01.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a02"></a>

## 历史结果 — forward-only QBot A02

`L, angle=69.1°` · initial `(x, y)=(-1.738, -1.305) m`, `heading=7.8°`, `speed=0.402 m/s`.

Initial scan 检出 **8** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A02: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A02.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A02.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A02.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a03"></a>

## 历史结果 — forward-only QBot A03

`L, angle=64.2°` · initial `(x, y)=(-0.101, 2.294) m`, `heading=-83.8°`, `speed=0.539 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A03: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A03.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A03.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A03.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a04"></a>

## 历史结果 — forward-only QBot A04

`L, angle=77.9°` · initial `(x, y)=(-0.932, 1.423) m`, `heading=-22.6°`, `speed=0.669 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A04: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A04.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A04.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A04.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a05"></a>

## 历史结果 — forward-only QBot A05

`L, angle=94.4°` · initial `(x, y)=(-1.717, -0.106) m`, `heading=30.4°`, `speed=0.111 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A05: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A05.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A05.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A05.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a06"></a>

## 历史结果 — forward-only QBot A06

`L, angle=84.8°` · initial `(x, y)=(-1.501, -1.827) m`, `heading=55.2°`, `speed=0.392 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A06: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A06.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A06.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A06.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a07"></a>

## 历史结果 — forward-only QBot A07

`L, angle=85.7°` · initial `(x, y)=(0.101, -1.384) m`, `heading=74.2°`, `speed=0.532 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A07: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A07.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A07.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A07.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a08"></a>

## 历史结果 — forward-only QBot A08

`L, angle=95.1°` · initial `(x, y)=(1.753, 0.777) m`, `heading=-160.5°`, `speed=0.657 m/s`.

Initial scan 检出 **3** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A08: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A08.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A08.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A08.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a09"></a>

## 历史结果 — forward-only QBot A09

`L, angle=116.8°` · initial `(x, y)=(-0.057, 1.724) m`, `heading=-92.9°`, `speed=0.235 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A09: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A09.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A09.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A09.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a10"></a>

## 历史结果 — forward-only QBot A10

`L, angle=103.6°` · initial `(x, y)=(2.302, -0.663) m`, `heading=130.1°`, `speed=0.438 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A10: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A10.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A10.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A10.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a11"></a>

## 历史结果 — forward-only QBot A11

`L, angle=109.9°` · initial `(x, y)=(1.412, -1.613) m`, `heading=135.0°`, `speed=0.463 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A11: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A11.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A11.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A11.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a12"></a>

## 历史结果 — forward-only QBot A12

`L, angle=112.9°` · initial `(x, y)=(0.100, -1.841) m`, `heading=125.4°`, `speed=0.725 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A12: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A12.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A12.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A12.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a13"></a>

## 历史结果 — forward-only QBot A13

`wall` · initial `(x, y)=(1.655, -0.428) m`, `heading=166.1°`, `speed=0.112 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![forward-only QBot A13: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A13.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A13.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A13.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a14"></a>

## 历史结果 — forward-only QBot A14

`convex` · initial `(x, y)=(-1.163, -1.251) m`, `heading=50.3°`, `speed=0.427 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A14: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A14.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A14.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A14.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a15"></a>

## 历史结果 — forward-only QBot A15

`corridor` · initial `(x, y)=(1.983, -0.601) m`, `heading=156.4°`, `speed=0.546 m/s`.

Initial scan 检出 **8** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A15: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A15.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A15.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A15.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a16"></a>

## 历史结果 — forward-only QBot A16

`separated` · initial `(x, y)=(1.437, -1.443) m`, `heading=128.1°`, `speed=0.759 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

**此图是历史 `unknown=occupied` + 旧 local-window solver 的结果，不是当前 `unknown=free` + max/min complete update。** D 只记录 1 个窗口 queue empty，不是新的 complete-domain convergence certificate。Teal 虚线/浅蓝区域来自完整 physical obstacles 的 finite-horizon numerical reference（requested T=3.2 s）；紫色来自单帧 detected rectangles + frontier 和旧 local update。两者 geometry、horizon 与求解流程不同，蓝色未被紫色覆盖不能全部归因为 leaking-corner update failure。当前新 A16 进度见本页顶部表格，不能用此旧图代替新结果。

**新增 physical-reference 反例（2026-12-23）：中间 gap 可以直行穿过，旧蓝色并非精确 ground truth。** 两障碍的 physical gap 为 **0.760 m**，robot diameter 为 **0.570 m**，C-space 净余宽 **0.190 m**。在旧图一个实际存储的 XY sample `(0.304343, -0.390749) m`，取与图相同的 `theta=128.06°`、`v=0.758503 m/s`，旧 reference 为 **−0.0185063**；但 admissible control `a=0, omega=0` 的 exact straight trajectory，在其完整 **3.223820 s** horizon 内、包括 room walls，continuous-time footprint clearance 下界为 **+0.0784173 m**。

验证用 `dt_sample≤0.0005 s`；由于 signed obstacle distance 是 1-Lipschitz，整条直线的 clearance 下界为 `min(sampled clearance) − v*max(dt_sample)/2`，不是仅凭采样点没有碰撞。对应连续问题的 value 至少为 `0.0784173/1.6=+0.0490108`，与旧数值 reference 的负号矛盾。因此旧图包含可证实的 **false-unsafe / over-conservative numerical classification**；不能要求我们的方法覆盖全部旧蓝色，再把未覆盖部分全算作真实 unsafe miss。

这条 witness 从 gap 前上述状态出发，不是从原 scenario initial position 直接沿原 heading 走；后者恒定 control 会碰撞。也只验证旧图的 finite horizon，不是 infinite-horizon viability。Gap 原点 `(0,0)` 的旧 reference bilinear query 约为 **+0.0048676**，所以图中不是每个 gap 点都为负。旧 reference 的 spatial spacing 为 **0.08 m**、30 heading nodes（一格 12°）、11 speed nodes，且使用旧 LF / speed-boundary 路径；后续受控审计已定位：8 cm → 4 cm spatial refinement 消除了这个 witness 的负号；单独修正 speed boundary、细化 theta/speed 或减小 time step 都没有消除。直接 PDE nodes 上也存在 false-unsafe，不只是 query interpolation。完整证据和图见 [45：A16 reference 审计](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。

完整 max/min 收敛到指定 discrete `J_h` 与逼近连续物理 BRT 是两层不同验证。本反例针对旧 physical-reference 的物理准确性，不推翻同一 grid/operator 下的 convergence 检查，也不宣称新 stationary reference 已有同样的问题。

[Witness 数据](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [复现脚本](../nav_core/benchmarks/a16_straight_witness.py)

![A16 safe straight passage versus archived numerical reference](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.png)

![forward-only QBot A16: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A16.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A16.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A16.svg) · [返回索引](#case-索引与全部-32-张图)

</details>
