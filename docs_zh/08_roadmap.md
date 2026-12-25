# 08 Roadmap：当前决策与下一步

<!-- A1_THEORY_STATUS_START -->
**A1 — 理论流程的严格数值验证：32/32 strict passes。** 冻结 ideal represented geometry → 实际 cached V₀ 的 length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h。数学证明见 [03](03_local_update.md)，实验不替代证明，也不直接证明 physical coverage。[A1 协议与结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- A1_THEORY_STATUS_END -->

更新：2026-12-24。

<!-- DETECTION_FREE_STATUS_START -->
**A1.1 detection — unknown=free（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](experiment_a1_1_detection.md#detection-followup) · [图集](experiment_a1_1_detection.md#detection-gallery)。
<!-- DETECTION_FREE_STATUS_END -->

本页只维护当前决策和未完成任务。主线见[阅读入口](README.md)、[总报告](project_progress_report.md)、[local-update 理论](03_local_update.md)、[当前 A1](04_experiment_a1.md)。早期配置表和 investigation milestones 保留在 [roadmap 归档](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/11_roadmap.md)。

<a id="experiment-stages"></a>
## 实验路线：A1 → A1.1 → A1.2 → A2

| 阶段 | 改变什么 | 验证目标与当前状态 |
|---|---|---|
| A1 | Ideal represented geometry；actual cached V₀ → max certificate → complete min | 核心理论流程的严格数值验证；32/32 strict passes |
| A1.1 | 加入实际 LiDAR detection，冻结得到的 geometry；继续完整 max/min | 分开验证 matched solver 与 physical geometry coverage；已有结果和 A01/A09 反例，coverage 尚未通过 |
| A1.2 | 逐项接回 sparse/batched execution、local windows、geometry revisions、asynchronous publication 和实时预算 | 与 complete baseline 配对；已有 sparse execution 对照，不等于 online 阶段已走通 |
| A2 | 上述流程走通后，general online navigation tests | 每 dynamics 120 feasible pairs、3 maps，配对 M0/M4/M5；新 baseline 尚未运行 |

`length reuse` 统一指 **对应长度的 value shift + placement 坐标转换**，不是空间或 dynamics 的等比例缩放。A1.2 可以继续独立 profiling，但在 A1.1 coverage 尚未通过时不能把它当作完整 online 方法验收。旧文档/records 中的 A2（targeted closed-loop）和 B（general navigation）保留为 **legacy A2 / legacy B**；不重命名 artifact paths、旧配置或历史成绩，也不计入新 A2。


## 当前决策

| Item | Decision / scope |
|---|---|
| 研究重点 | Unknown-environment navigation 中复用实际 cached $V_0$，通过 joint local HJ update 处理组合 |
| Terminology | Primitive = $V_0$；local update；Burger、normal-QBot、forward-only QBot |
| Placement / encoding | Inward；linear encoding；$\alpha=20$；保留实际 offline assets |
| Navigation 主比较 | 相同 nominal controller/settings 下的 M0 / M4 / M5 |
| Controller integration | Nominal proposal 后的 external HJ-CBF；不做 HJ-value sampling-cost setting |
| MPPI warm start | Shifted baseline；executed feedback / D_mean 单独做 paired ablations |
| Unknown policy | 新 API/CLI/ROS defaults 和 detection follow-up 使用 free；主 A1 不涉及 unknown policy；冻结 studies 保留原显式 policy |
| Correctness baseline | Fixed ideal represented rectangles + actual $V_0$ + strict max certificate + complete min update |
| Deployment solver | 现有 seeded/windowed downward solver，已有 terminal cap 与 residual reactivation；尚无 certified max stage |
| PDE baseline | 共同 monotone operator、global CFL；Local CFL 保留为 opt-in research |
| Numerical tolerance | 主 A1：discrepancy / reference bracket ≤ $10^{-8}$，full-F residual ≤ $10^{-10}$，strict max certificate；$10^{-3}$ 仅用于 detection follow-up practical comparison |
| Assets / mars-14 | 当前阶段不需要重算 primitive |

**Executable defaults 和 research settings 要分开。** `run_sim.py` 无参数仍默认 `MPPI + hj_backup`；论文 M4/M5 需要显式 HJ-CBF settings。Production `corner_speed_boundary` 仍默认 `legacy`，`constrained` 是 opt-in。冻结 `study.yaml` 是 reproducibility artifact，不是会自动更新的全局 default。

## 已完成阶段

- 明确 continuous length/pose reuse identities 与 numerical transfer 的区别。
- 保留共同 operator 的 T0–T2 controls、actual-cache/grid mismatch 调查和 reference-free initializer constructions。
- Ideal-geometry actual-cache max/min controls 全部 32 cases strict 通过。
- 独立 frozen-detection follow-up 完成 32 cases：max certificates 全通过；practical agreement 32/32，strict acceptance 31/32；A11 保留未收敛的 bracket。
- Solver consistency 与 physical-reference/detection accuracy 分开；unknown-frontier 默认 free，历史 occupied records 保留。
- Overleaf 已包含 max-certificate proof、complete-min corollary 和当前 A1。旧 A2/B 不重新标成新 baseline 的实验。
- 文档整理完成：主文按 `01–08` 编号，中英文同步、链接及数学格式统一；旧文档只保留在 Git history。

## 下一步顺序

**Triangle terminal generality 对照（2026-12-24）：** 规则固定、无 case-specific 调参；cached rectangle `V₀` 只提供 initializer，terminal 使用精确 joint triangle。A09 恢复了大 rectangle 版本误判的 safe samples，但 A01 留有 0.348 mm 的 target gap，且该点已有 occupied-cell collision evidence。保留为 ablation；下一步以明确的 observed collision geometry 建立 coverage 条件。[全部 protocol、结果和反例](experiment_a1_1_detection.md#triangle-terminal-ablation)。

**Joint-aware placement 原型（2026-12-24）：** 已完成 32-case geometry audit 与 Burger A09 / forward-only QBot A04 两例 complete max/min；两例均通过 matched-geometry strict checks。A09 的 4 个已证 unsafe 漏判修复，同时 7 个 physical-safe samples 新变为负值；保留 opt-in，先优化覆盖与保守性的权衡。8 个 negative controls 未触发 patches。详见 [算法、前后图和结果](experiment_a1_1_detection.md#joint-placement-prototype)。


**Sensing-scope correction（2026-12-24）：** 先排除 sensing range / observation 不完整的 cases。完整 physical-obstacle range gate 通过 Burger 6/16、forward-only QBot 7/16；Burger A04/A08/A11 与 QBot A03 移出主诊断组。优先 A09：全部 obstacles 在 0.8 m range 内，两个 front faces 均有无遮挡与 scan evidence，但 represented rectangles 仍有 endcap gap。完整 range、完整 observation、完整 collision-target coverage 分别验收。[筛选标准与结果](experiment_a1_1_detection.md#sensing-scope-gate)。

**A1.1 geometry diagnosis（2026-12-24）：** 32/32 scan snapshots 已复现原 faces。A09 的 faces 共享端点，缺口在有限 inward rectangles 的 endcaps 后方；A04/A11 分属不同 occupancy components，未作 C-space 联合连接；A08 缺 local face。该历史诊断按上方 sensing gate 重新筛选后再决定修复。[证据、逐 case 统计与图](experiment_a1_1_detection.md#endpoint-diagnosis)。

**优先级更新：physical geometry coverage 尚未通过。** A01/A09 已找到同 state 的“physical-unsafe、rectangle-safe”独立反例，且 W 与 ODP rectangle-target value 几乎一致。先检查 detection / face fitting / inward rectangle union 的 containment，再推进 online 恢复；不能用更多 PDE iterations 消除 target 本身的差异。[全 A1 gap audit](experiment_a1_1_detection.md#gap-certificates)。

1. **A1.1：先定位并修正 geometry coverage。** 固定 A01/A09 的 scan 与独立 physical-unsafe / rectangle-safe witnesses，逐层比较 occupancy、fitted faces、footprint offset、endpoint joining 和 inward rectangle union。明确已观测区域与 unknown 的范围；先做单因素对照，再扩大到全部 32 cases。见 [detection 计划](02_online_detection.md#coverage-plan)。
2. **A1.2：以完整 baseline 验证新增 opt-in sparse backend。** Compact-list 与 halo-batched kernels 已实现，完整 32-case full-budget paired run 全部匹配 full baseline；尚未接回 online windows（见 [execution validation](03_local_update.md#sparse-validation)）。 覆盖 initial dependencies、每次 committed dependency change 都 reactivation，保留最后的 complete certificate/residual audit。记录 node evaluations 与 end-to-end latency，不只报告 active-node 数量。
3. **验证 online windows 与 geometry revisions。** 单独隔离 boundary/coverage、caching 变化，与同一 frozen problem 的 full-domain solve 比较。Padding 或真实障碍物没动不自动保证 numerical equivalence。
4. **恢复 asynchronous publication，重跑典型 legacy A2 作为 A1.2 的部署诊断。** 分开 observation、submission、completion、publication、query 和 executed-control events，同时检查 field validity 与 controller-filter interaction。
5. **冻结并运行新 A2 general online navigation。** 每 dynamics 120 feasible pairs、3 maps；固定完整 initial state、position-only goal、seeds/configuration/asset hashes，M0/M4/M5 settings 配对，ablations 分开。
6. **ROS2/Gazebo。** 配置冻结后按 [07](07_reproduction_and_deployment.md) 部署；simulator pilot 不等于 hardware readiness。

## 保留的研究想法与限制

**Physical-reference accuracy gate（2026-12-24）：** A01/A09 的蓝色 discrepancy states 中已找到 11/23 条可无限重复的安全圆轨迹，其中 11/20 完全位于 PDE domain 内；theta/XY refinement 减少但未消除 reference false-unsafe。更换 single-face initializer 不改变 complete-update 结果。继续保留 actual cached V₀ 与 matched solver validation；physical-coverage claims 必须先经过 [reference controls](experiment_a1_1_detection.md#physical-reference-controls)，不能以覆盖所有蓝色为优化目标。

**扩大 independent safety audit：** 对整个初始-heading slice，A01/A09 找到 653/1703 个整圈留在旧 domain 内的永久安全 states；旧 physical-reference 误判 62/84，ODP fine/medium T=4 或 8 s 误判 4/8。旧 reference 甚至误判 clearance 超过 2 cm 的 states。两者均不能称为 exact ground truth。[安全区域判据与配图](experiment_a1_1_detection.md#independent-safety-audit)。

- 保留 Local CFL、`epsilon=adaptive`、deadline-aware scheduling；不能代替 ordering/boundary 条件。
- 如果 planner-filter conflict 值得进一步比较，再独立研究 DualGuard-style sampling。
- 含 zero speed 的 normal-QBot 不在当前 positive-speed initializer comparison proof 的范围内。
- A11 practical agreement 不是 fixed-point error bound；physical coverage、continuous-time safety、任意 online-window equivalence 都是另外的问题。

本轮文档整理不改变 navigation settings、scenarios、solver tolerances 或历史 outcomes。
