# Robot-Simulation-Platforms 代码文档

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](49_theory_first_a1.md) · [图集](experiment_a1_gallery.md)。
<!-- DETECTION_FREE_STATUS_END -->

**Unknown policy 更新（2026-12-23）：默认 `unknown=free`。** Python safety-filter API、`run_sim.py`、ROS2 node/launch 和新的 detection-A1 runner 使用 free；occupancy map 仍保留 UNKNOWN，只有已检测的 obstacle faces 进入默认 primitive/BRT。Frontier 只表示 observation boundary，不自动作为 physical obstacle。MPPI 本来就把 unknown 当作可通行。Free 不是“未知区域已证明安全”；需要在后续 A2 中检查 sensing range、occlusion 和 dynamics 的组合。`--unknown occupied` 仍可显式选择保守策略。Frozen `benchmarks/study.yaml` 与既有 scenario manifests 保留显式 occupied 以复现旧结果；新的 A1 runner 在相同 cases 上显式 override policy 并写入独立目录。


<!-- DETECTION_STATUS_START -->
**旧 occupied baseline 已停止（2026-12-23）：26/32 已完成，16 通过，10 未通过严格验收，6 未完成。** 已完成数据保留；当前工作转到 unknown=free 的 solver-only 主验证与独立 finite-horizon physical diagnostics，见 [49 §9.12](49_theory_first_a1.md)。
<!-- DETECTION_STATUS_END -->

**A1 stage wrap-up（2026-12-23，§9.9）：** 32/32 frozen cases 全部通过 actual cached V₀ → reference-free upward certificate → 完整 descending update。Burger / forward-only QBot 的 full-interior 最大误差为 5.76e-11 / 3.59e-10，最终 sign miss / extra 均为 0；所有原 initializer hashes 一致。新增 32 张 case figures，并用具体例子区分 lower-order violation 与 leaking-corner sign miss。可以收敛本阶段的固定 represented geometry / common operator 验证；不代表 detection 或 online windows 已完成验证。 [49](49_theory_first_a1.md).

**Reference-free initializer bounds（2026-12-23，§9.8）：** Hybrid controls 将主要 ordering deficit 定位到 oblique cached face，而非 min 操作。已验证 anytime cold envelope 和直接从 actual V₀ union 出发的 warm upward projection；两个 37° warm cases 均通过 outward-rounded supersolution certificate，随后收敛到 matched J_h，最大误差 2.13e-11。已给出 positive-speed / fixed-boundary comparison proof。QBot 完整 sweeps 的 certificate 仍需 102 s，下一步优先做 sparse acceleration；不猜 epsilon，navigation defaults 不变。 [49](49_theory_first_a1.md)。

**Grid compatibility 四步验证（2026-12-23，§9.5）：** 完成 24 个受控主配置、domain/共同平移 controls 和独立 reference brackets。完全匹配通过；没有 rotation/interpolation 的嵌套抽样也可破坏 ordering。共同 grid/operator/boundary 上的 single-face min 构造仍通过，充分条件与反例已写清楚。暂不需要新的 mars-14 export。 [49](49_theory_first_a1.md).

**Production correction 与独立 refinement（2026-12-23，§9.4）：** 已接入 constrained-speed opt-in，完成 32 个 frozen A1 cases。Forward-only QBot 的 terminal-start 在 16/16 cases 达到 full-F residual 容差；actual V₀ reuse 的 initializer compatibility 仍未解决。独立 XY / theta refinement、对照图和复现命令已补齐，暂不需要 mars-14 重算。 [49](49_theory_first_a1.md).

**Primitive 专项验证（2026-12-23）：** [49 §9.3](49_theory_first_a1.md) 已完成本地长度平移、rotation refinement、原始 ODP 文件 replay 和 speed-boundary controls。长度平移达到 float64 roundoff；ODP replay 最大差≤2.87e-6。37° rotation 仍破坏 ordering，QBot speed sign-ghost 另有平移不兼容。下一步分开验证 production speed-boundary correction 与 rotation-compatible initialization。

**实际 V₀ reuse（2026-12-23）：** [49 §9.2](49_theory_first_a1.md#92-实际-exported-v₀-reuse只替换-initializer) 已完成同一 32 cases 的 initializer-only / full-domain 对照。最终 miss 均为 0，但 Burger / forward-only QBot 分别仍有 9,705 / 26,542 个 extra state samples；full fixed-point residual 未消失，并发现 `U<J_h` 的严格反例。先处理 initializer compatibility，再恢复 detection/windows；文中保留四个 case 的新图。

本目录与[英文文档](../docs/README.md)一起纳入 Git 跟踪、commit 和 push；修改 settings、results 或 commands 时同步更新两边。总览见持续维护的 [Project progress report](project_progress_report.md)。

**T0/T1/T2 reference 验证：** [49](49_theory_first_a1.md) 已补齐 operator/active-set 证明，完成 32 个静态 A1 cases 的 tolerance refinement 和 7 个 cases 的加严检查。结果支持给定完整 grid 上的离散理论；不能据此认证 production speed ghost、exported V₀ 或有限 windows。

[47：Deployment correctness](47_deployment_correctness.md) 记录五个问题的核查、terminal-cap 初始化修复、四例配对 regression、仍存在的 A15 closure 和后续验收计划。旧 A1/A2 图表保留修复前 provenance。

[48：Stopping / reactivation](48_stopping_reactivation.md) 修复 queue-empty convergence，验证四例与 A15 的 residual closure，对比完整 Jacobi，并记录计时和剩余数值问题。

当前 candidate corners / local windows 的完整实现说明见 [46](46_candidate_windows.md)：包含配对、grouping、三种半径、seeds、冻结边界、stopping、查询以及残余 miss 的证据。

**术语约定：** primitive = 离线 canonical HJ value function `V₀`；`V_i` 是放置后的 primitive instance；矩形是对应的 obstacle geometry。“2D”指空间几何，`V₀` 定义在完整 state space 上。详见 [primitive 定义与放置公式](10_primitive_alpha_accuracy.md)。

[Project Progress Report](project_progress_report.md) 是持续更新的项目总报告，按 Primitive、Online detection、Local update、Offline → online process、Experiments A / B 组织，汇总设计、已有结果与待讨论问题。

[Experiment A 计时与 Burger 诊断](43_experiment_a_timing.md) 解释 sync、delayed、thread，比较求解开销，并分析最后仍可满舵避障时的持续转向。

[Experiment A](42_experiment_a.md) 比较固定几何的 HJ 数值解，以及 pursuit、local MPPI、geodesic MPPI 的 288 次配对导航。

[Experiment A1 独立图集](experiment_a1_gallery.md) 展示全部 32 个 cases 的四图版：physical scene、真实/detected C-space geometry，以及基于 detected geometry 的 primitive-union/local-update BRT，两者叠加同一份 physical-obstacle numerical reference。

[A1 Reference 与四案例审计](45_a1_reference_audit.md)：统计口径、online pipeline、geometry/residual/window/resolution 对照。

[Forward-only corner 诊断](41_forward_leaks.md) 用真实和拟合几何复核 M4 的 12 次碰撞，并对比 delayed 与同步 M5。

[Forward-only QBot benchmark](40_forward_benchmark.md) 在相同 120 组场景上对比正速度下界、可倒车 M0、MPPI feedback 和 local update。

[Burger 拟合与 MPPI feedback](39_burger_feedback.md) 在相同的 120 组 seed 43 场景中分别对比 short-face support、local update 和三种 MPPI warm start。

[Forward-only QBot](38_qbot_forward_v0.md) 记录正速度下界，以及在 mars-14 计算新 primitive、传回和本地验证的完整命令。

[Seed 43 独立验证](37_replication.md) 包含双平台统一对照、100/200 s 延时检查、Burger 碰撞回放和只能向前的 4D pilot。

[仿真参数与场景覆盖](36_defaults_coverage.md) 对比 QBot warm start，逐例区分 Burger 碰撞组，并记录独立的 seed 43 manifests。

[QBot 拟合和执行动作反馈](35_qbot_feedback.md) 对比三种障碍物拟合和五种 MPPI warm start，包含最后动作反馈的完整配对验证，以及两处空间边界的修复状态。

[QBot controller 诊断](34_qbot_controller.md) 区分两处查询边界、障碍物拟合和 MPPI 停滞，含 120 组配对结果、058 和三个 Burger controller 对照。[离线查看四张图](figures/qbot_controller.html)

[配对回退与连续轨迹检查](33_repair_regressions.md) 解释 padding、两处空间切换、早期预警和 480 条 Burger 轨迹的干预对照。

[Primitive 边界与 CBF feasibility](32_primitive_feasibility.md) 比较 Burger 的两处空间边界修正、reserve 和发布时间，附案例诊断与复现命令。

[窗口切换与 HJ-CBF](31_window_boundary.md) 追踪 Burger 002 和 030，回放全部 240 条 M5 轨迹，并在 8 个失败案例中检验只替换一个 50 ms 动作的影响。

[QBot 拟合对照](30_qbot_fit.md) 包括 216 次 M5 闭环仿真、带噪旋转通道检查、固定状态余量诊断和两组 Gazebo 参数。

[QBot 几何检查](29_qbot_geometry.md) 从扫描轮廓追踪到 inward 矩形，定位窄通道封闭的原因，并在 30 个开发案例上比较两种拟合容差。

本次[完整 MPPI 对照实验](27_filter_benchmark.md)覆盖 M0–M7 和 B_hj，使用相同的 240 对场景，共 2,160 次运行。报告给出 12,773 次局部求解的统计、Global CFL、FIFO 排队示例和分地图结果。

已完成 [26 独立测试集 M4/M5 实验](26_heldout_benchmark.md)。每台车在三个地图族上各跑 120 对，保留了全部 480 次运行。下一步在 Gazebo 中检查真实线程时序。

见 [局部求解加速和 P2 结果](23_repair_and_cbf.md)。两台机器人各 30 个开发案例的配对实验支持继续使用严格 HJ-CBF，`--relax-rate` 仅作诊断。

[Warm start 诊断与研究顺序](22_warm_start.md) 覆盖 QBot 001、017、021。保留 [Option A](20_benchmark.md) 为主实验。[Burger 028 回放及已归档的 soft cost 实验](21_collision_and_guidance.md) 记录此前结果。后续 sampling 对照采用 DualGuard。

这个 repo 研究未知环境中的安全导航。机器人事先不知道障碍位置；运行时，它反复执行下面四步：

1. 用 LiDAR 更新 `OccupancyGrid`；
2. 从地图提取 obstacle faces、corners 和 frontier；
3. 让 nominal controller 提出一个以完成任务为目标的控制；
4. 让 safety filter 检查或修改这个控制。

当前默认组合是 **`MPPI + hj_backup`**。`MPPI` 负责到达目标，HJ primitive 提供避障信息，backup certificate 在 HJ 判断不充分时 fail closed。需要注意：并非所有 filter mode 都提供相同强度的保证，具体边界见 [05](05_safety_filter.md) 和 [16](16_safety_conditions.md)。

## 阅读顺序

| 文档 | 内容 |
| --- | --- |
| [01 整体架构](01_overview.md) | 两个 repo 的分工、数据流、三条设计主线、目录结构 |
| [02 Robot profile](02_robot_profile.md) | `robots/*.yaml`、单位换算、运动能力检查 |
| [03 Mapping](03_mapping.md) | occupancy grid、free region、obstacle layer、obstacle tracking |
| [04 Nominal controller](04_nominal.md) | pursuit、MPPI、cost-to-go |
| [05 Safety filter](05_safety_filter.md) | four filter modes、witness、**2D primitive**、`Scene` |
| [06 仿真与 ROS 2](06_simulation_and_ros.md) | `nav_core.sim`、SDF world、`fastbrt_nav` node |
| [07 MPPI 完整案例](07_mppi_walkthrough.md) | **从加载 map 到 controller 到 2D primitive，走完一个周期** |
| [08 实验结果](08_results.md) | 各组 batch 实验的数字和结论 |
| [09 接入 fast-brt（讨论稿）](09_fast_brt_integration.md) | SFU-MARS/fast-brt 的现状、差距清单、复用方案、待讨论问题 |
| [10 primitive 的放置、α 与精度](10_primitive_alpha_accuracy.md) | 内移放置、离线 `V₀` 精度复核（mars-14）、α 的选择、闭环对比 |
| [11 路线图](11_roadmap.md) | **进度总表**：已定的决策、已完成、进行中、待办、待讨论的问题 |
| [12 local update 的 BRT 版本](12_local_update_brt.md) | BRS 为什么不能避障、为什么不能事后补成 BRT、HJ_local_update 改了什么、验证结果 |
| [13 在线修 leaking corner](13_online_local_update.md) | 稳态 local update（只用收敛的 V₀，不要时间历史）：为什么改计划、收敛证据、插值风险、进度 |
| [14 ROS 2 上机测试指南](14_ros2_desktop_test.md) | 给同事：desktop + Gazebo 上第一次实跑 `fastbrt_nav` 的步骤、测试项和预期、要交回的数据 |
| [15 QBot（Dubins 4D）](15_qbot_dubins4d.md) | 能刹车的车：单位、速度上下限（动力学限幅）、4D 离线 V₀、刹停的后路、新地图、结果 |
| [16 安全条件](16_safety_conditions.md) | **讨论稿**：LiDAR 量程、最大速度、计算延迟之间要满足的两个条件，四个可调的旋钮；4D 拐角修正做了什么、为什么还太慢 |
| [17 Code review 路线](17_code_review_guide.md) | 按运行顺序（离线 primitive → 在线导航）列出命令和经过的文件、函数 |
| [18 障碍检测与边长估计](18_obstacle_detection.md) | 从扫描到面和长度、frontier 面、曲线表面、精度和误差来源、演示脚本 |
| [19 仿真命令、对照实验与 QBot 超时诊断](19_simulation_runs.md) | 运行单次和批量仿真，选择 controller 和 filter，解释 timeout |
| [20 导航 benchmark](20_benchmark.md) | 场景、方法与复现命令 |
| [21 碰撞回放与历史实验](21_collision_and_guidance.md) | Burger 028 与 QBot soft cost 对照 |
| [22 Warm start](22_warm_start.md) | 数学条件、窗口历史、误差与后续研究 |
| [23 加速和 CBF 可行性](23_repair_and_cbf.md) | 配对结果、无解诊断与复现命令 |
| [24 异步修复与预警](24_async_repair.md) | 实际线程时延、PDE 节点与 CBF 预警 |
| [25 选型与复现](25_solver_decision.md) | 主配置、时序消融、调度与干预实验 |
| [26 独立测试集](26_heldout_benchmark.md) | 分地图结果、成对分析、失败案例和复现命令 |
| [27 完整 MPPI 对照](27_filter_benchmark.md) | 九组方法、局部 PDE 求解、排队与计时 |

推荐按目的阅读：

- **想先跑起来**：读 [01](01_overview.md)、[07](07_mppi_walkthrough.md) 和 [14](14_ros2_desktop_test.md)；
- **想 review implementation**：读 [17](17_code_review_guide.md)，再按链接进入代码；
- **想理解 safety claim**：读 [05](05_safety_filter.md)、[13](13_online_local_update.md) 和 [16](16_safety_conditions.md)；
- **想看当前进度**：读 [11](11_roadmap.md)。

## 术语对照

| 术语 | 含义 |
| --- | --- |
| **nominal controller** | 只管往 goal 走、不保证安全的控制器（pursuit 或 MPPI） |
| **safety filter** | 修改或拒绝 nominal 命令；是否带完整 certificate 取决于具体 mode |
| **witness** | 一条已验证的"后路"：一段 rollout + 末端的 loiter circle，全程不碰障碍 |
| **loiter circle** | 恒速机器人"原地等待"的唯一方式：方向打死绕最小圆 |
| **刹停（4D 的后路）** | 能刹车的机器人（QBot）的"原地等待"：刹到 v = 0 停住，见 [15](15_qbot_dubins4d.md) |
| **primitive** | FaST-BRT 的 facing-side primitive，一条障碍边对应一个，见 [05](05_safety_filter.md) |
| **region** | 机器人可用的自由区域（outer ring + 孤立障碍的 inner rings） |
| **face** | 障碍某一面的包裹直线，长度即该面的估计长度 |
| **BRT** | Backward Reachable Tube，在 [0, T] 里**某个时刻**注定要撞的状态集合；避障用它 |
| **BRS** | Backward Reachable Set，**恰好在时刻 T** 注定在障碍里的状态集合；不能用来避障，见 [12](12_local_update_brt.md) |

## 代码入口

```bash
cd nav_core

# 默认：MPPI + HJ-backup
PYTHONPATH=. python scripts/run_sim.py

# nominal-only baseline
PYTHONPATH=. python scripts/run_sim.py --nominal mppi --filter none

# backup-only baseline
PYTHONPATH=. python scripts/run_sim.py --nominal mppi --filter backup --events

# 测试
PYTHONPATH=. python -m pytest -q tests
```
