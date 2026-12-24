# 08 Roadmap：当前决策与下一步

更新：2026-12-24。

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- DETECTION_FREE_STATUS_END -->

本页只维护当前决策和未完成任务。主线见[阅读入口](README.md)、[总报告](project_progress_report.md)、[local-update 理论](03_local_update.md)、[当前 A1](04_experiment_a1.md)。早期配置表和 investigation milestones 保留在 [roadmap 归档](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/11_roadmap.md)。

## 当前决策

| Item | Decision / scope |
|---|---|
| 研究重点 | Unknown-environment navigation 中复用实际 cached $V_0$，通过 joint local HJ update 处理组合 |
| Terminology | Primitive = $V_0$；local update；Burger、normal-QBot、forward-only QBot |
| Placement / encoding | Inward；linear encoding；$\alpha=20$；保留实际 offline assets |
| Navigation 主比较 | 相同 nominal controller/settings 下的 M0 / M4 / M5 |
| Controller integration | Nominal proposal 后的 external HJ-CBF；不做 HJ-value sampling-cost setting |
| MPPI warm start | Shifted baseline；executed feedback / D_mean 单独做 paired ablations |
| Unknown policy | 新 API/CLI/ROS defaults 和当前 A1 使用 free；冻结 studies 保留原显式 policy |
| Correctness baseline | Frozen detection + actual $V_0$ + strict max certificate + complete min update |
| Deployment solver | 现有 seeded/windowed downward solver，已有 terminal cap 与 residual reactivation；尚无 certified max stage |
| PDE baseline | 共同 monotone operator、global CFL；Local CFL 保留为 opt-in research |
| Numerical tolerance | Practical A1 comparison ≤ $10^{-3}$ 且零符号差异；max certificate 仍严格 |
| Assets / mars-14 | 当前阶段不需要重算 primitive |

**Executable defaults 和 research settings 要分开。** `run_sim.py` 无参数仍默认 `MPPI + hj_backup`；论文 M4/M5 需要显式 HJ-CBF settings。Production `corner_speed_boundary` 仍默认 `legacy`，`constrained` 是 opt-in。冻结 `study.yaml` 是 reproducibility artifact，不是会自动更新的全局 default。

## 已完成阶段

- 明确 continuous length/pose reuse identities 与 numerical transfer 的区别。
- 保留共同 operator 的 T0–T2 controls、actual-cache/grid mismatch 调查和 reference-free initializer constructions。
- Ideal-geometry actual-cache max/min controls 全部 32 cases strict 通过。
- 当前 frozen-detection A1 完成 32 cases：max certificates 全通过；practical agreement 32/32，strict acceptance 31/32；A11 保留未收敛的 bracket。
- Solver consistency 与 physical-reference/detection accuracy 分开；unknown-frontier 默认 free，历史 occupied records 保留。
- Overleaf 已包含 max-certificate proof、complete-min corollary 和当前 A1。旧 A2/B 不重新标成新 baseline 的实验。
- 文档整理完成：主文按 `01–08` 编号，中英文同步、链接及数学格式统一；旧文档只保留在 Git history。

## 下一步顺序

1. **以完整 baseline 验证 sparse computation。** 覆盖 initial dependencies、每次 committed dependency change 都 reactivation，保留最后的 complete certificate/residual audit。记录 node evaluations 与 end-to-end latency，不只报告 active-node 数量。
2. **验证 online windows 与 geometry revisions。** 单独隔离 boundary/coverage、caching 变化，与同一 frozen problem 的 full-domain solve 比较。Padding 或真实障碍物没动不自动保证 numerical equivalence。
3. **恢复 asynchronous publication，重跑典型 A2。** 分开 observation、submission、completion、publication、query 和 executed-control events，同时检查 field validity 与 controller-filter interaction。
4. **冻结并运行 B。** 每 dynamics 120 feasible pairs、3 maps；固定完整 initial state、position-only goal、seeds/configuration/asset hashes，M0/M4/M5 settings 配对，ablations 分开。
5. **ROS2/Gazebo。** 配置冻结后按 [07](07_reproduction_and_deployment.md) 部署；simulator pilot 不等于 hardware readiness。

## 保留的研究想法与限制

- 保留 Local CFL、`epsilon=adaptive`、deadline-aware scheduling；不能代替 ordering/boundary 条件。
- 如果 planner-filter conflict 值得进一步比较，再独立研究 DualGuard-style sampling。
- 含 zero speed 的 normal-QBot 不在当前 positive-speed initializer comparison proof 的范围内。
- A11 practical agreement 不是 fixed-point error bound；physical coverage、continuous-time safety、任意 online-window equivalence 都是另外的问题。

本轮文档整理不改变 navigation settings、scenarios、solver tolerances 或历史 outcomes。
