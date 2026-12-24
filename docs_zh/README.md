# 项目文档

<!-- A1_THEORY_STATUS_START -->
**A1 — 理论流程的严格数值验证：32/32 strict passes。** 冻结 ideal represented geometry → 实际 cached V₀ 的 length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h。数学证明见 [03](03_local_update.md)，实验不替代证明，也不直接证明 physical coverage。[A1 协议与结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- A1_THEORY_STATUS_END -->

**当前路线：A1 核心验证 → A1.1 detection / geometry coverage → A1.2 online 实时性与部署 → A2 general online navigation。** [阶段定义](08_roadmap.md#experiment-stages)。

更新：2026-12-24。

<!-- DETECTION_FREE_STATUS_START -->
**A1.1 detection — unknown=free（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](experiment_a1_1_detection.md#detection-followup) · [图集](experiment_a1_1_detection.md#detection-gallery)。
<!-- DETECTION_FREE_STATUS_END -->

## 阅读顺序

先读不编号的 [Project Progress Report](project_progress_report.md)，再按 `01–08` 查阅细节。总报告保持 Chinese with English terminology 的单份版本，其余主文中英文成对维护。

| 编号 | 文档 | 内容 |
|---|---|---|
| 01 | [Primitive](01_primitive.md) | 定义、offline computation、length/pose reuse 与 numerical error |
| 02 | [Online detection](02_online_detection.md) | LiDAR、C-space boundary、rectangle approximation 与 geometry revisions |
| 03 | [Local update](03_local_update.md) | PDE operator、max certificate、min convergence 与 online conditions |
| 04 | [Experiment A1](04_experiment_a1.md) | Ideal represented-geometry protocol、验收、结果与复现 |
| 05 | [A1 gallery](05_experiment_a1_gallery.md) | 主 A1 ideal-geometry 四图与 solver 补充图 |
| A1.1 | [Detection / geometry coverage](experiment_a1_1_detection.md) | 旧 detected-A1、四图图集、physical coverage 缺口与诊断 |
| 06 | [Navigation experiments](06_navigation_experiments.md) | A2/B 设计、历史结果、paired settings 与运行命令 |
| 07 | [Reproduction & deployment](07_reproduction_and_deployment.md) | 本地环境、assets、mars-14、smoke runs 与 ROS2/Gazebo |
| 08 | [Roadmap](08_roadmap.md) | 当前决策、已完成内容与下一步 |

## 维护约定

- 当前工作目录不再保留 `archive/` 或 `reference/`；旧文档可从 Git history 查看，必要的历史链接固定到整理前 commit。
- 图片和原始 benchmark records 保留；历史图/结果仍标明原配置，不能当作当前 certified max/min pipeline 的结果。
- 修改 `docs/` 时同步 `docs_zh/`，直接更新对应主题，不为每次 investigation 新建编号文档。
- Inline math 使用 `$...$`，display math 使用独立行的 `$$...$$`。VS Code 用 **⇧⌘V** 打开 preview，确保 `markdown.math.enabled` 未关闭；code block 中的公式按原样显示。
- Detection publisher 只维护 `DETECTION_FREE_*` follow-up blocks；主 A1 的 `A1_THEORY_STATUS` 与 ideal-geometry gallery 独立保留。
