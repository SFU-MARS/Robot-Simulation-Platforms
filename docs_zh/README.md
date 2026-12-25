# 项目文档

更新：2026-12-25。

**结论：A1 与当前 A1.1 都完成 32/32 strict PASS。** A1 验证 ideal represented geometry；A1.1 保留实际 cached `V₀`，使用 occupied cells + robot footprint 定义 `ell`，验证冻结观测 geometry 的完整 max/min。两者不等于任意 physical scene 或 online navigation 的安全保证。

下一步 A1.2 先从连续 scan/map revisions 开始，再恢复 sparse/warm start、asynchronous publication 和 moving windows/controller。[当前结果](04.1_experiment_a1.1.md#observed-full32) · [实施顺序](08_roadmap.md#a12-online-order)。

## 阅读顺序

先读不编号的 [Project Progress Report](project_progress_report.md)，再按 `01 → 02 → 03 → 04.0 → 04.1` 查阅细节。总报告保持 Chinese with English terminology 的单份版本，其余主文中英文成对维护。

| 编号 | 文档 | 内容 |
|---|---|---|
| 01 | [Primitive](01_primitive.md) | 定义、offline computation、length/pose reuse 与 numerical error |
| 02 | [Online detection](02_online_detection.md) | LiDAR、C-space boundary、rectangle approximation 与 geometry revisions |
| 03 | [Local update](03_local_update.md) | PDE operator、max certificate、min convergence 与 online conditions |
| 04.0 | [Experiment A1.0](04.0_experiment_a1.0.md) | 已知 geometry 的设置、验收、全部 32 cases 图与复现 |
| 04.1 | [Detection / geometry coverage](04.1_experiment_a1.1.md) | A1.1、四图图集、physical coverage 缺口与诊断 |
| 06 | [Navigation experiments](06_navigation_experiments.md) | A2/B 设计、历史结果、paired settings 与运行命令 |
| 07 | [Reproduction & deployment](07_reproduction_and_deployment.md) | 本地环境、assets、mars-14、smoke runs 与 ROS2/Gazebo |
| 08 | [Roadmap](08_roadmap.md) | 当前决策、已完成内容与下一步 |

## 维护约定

- 当前工作目录不再保留 `archive/` 或 `reference/`；旧文档可从 Git history 查看，必要的历史链接固定到整理前 commit。
- 图片和原始 benchmark records 保留；历史图/结果仍标明原配置，不能当作当前 certified max/min pipeline 的结果。
- 修改 `docs/` 时同步 `docs_zh/`，直接更新对应主题，不为每次 investigation 新建编号文档。
- Inline math 使用 `$...$`，display math 使用独立行的 `$$...$$`。VS Code 用 **⇧⌘V** 打开 preview，确保 `markdown.math.enabled` 未关闭；code block 中的公式按原样显示。
- Detection publisher 只维护 `DETECTION_FREE_*` follow-up blocks；主 A1 的 `A1_THEORY_STATUS` 与 ideal-geometry gallery 独立保留。

维护时先说明本章负责什么，再按流程展开；commands 放在对应 section。方法章节不堆叠实验状态，也不要求读者跳到旧 commit 才能理解当前实现。
