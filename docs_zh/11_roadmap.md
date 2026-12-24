# 11 路线图：当前状态与下一步

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](49_theory_first_a1.md) · [图集](experiment_a1_gallery.md)。
<!-- DETECTION_FREE_STATUS_END -->

**Unknown policy 更新（2026-12-23）：默认 `unknown=free`。** Python safety-filter API、`run_sim.py`、ROS2 node/launch 和新的 detection-A1 runner 使用 free；occupancy map 仍保留 UNKNOWN，只有已检测的 obstacle faces 进入默认 primitive/BRT。Frontier 只表示 observation boundary，不自动作为 physical obstacle。MPPI 本来就把 unknown 当作可通行。Free 不是“未知区域已证明安全”；需要在后续 A2 中检查 sensing range、occlusion 和 dynamics 的组合。`--unknown occupied` 仍可显式选择保守策略。Frozen `benchmarks/study.yaml` 与既有 scenario manifests 保留显式 occupied 以复现旧结果；新的 A1 runner 在相同 cases 上显式 override policy 并写入独立目录。


<!-- DETECTION_STATUS_START -->
**旧 occupied baseline 已停止（2026-12-23）：26/32 已完成，16 通过，10 未通过严格验收，6 未完成。** 已完成数据保留；当前工作转到 unknown=free 的 solver-only 主验证与独立 finite-horizon physical diagnostics，见 [49 §9.12](49_theory_first_a1.md)。
<!-- DETECTION_STATUS_END -->

**A1 stage wrap-up（2026-12-23，§9.9）：** 32/32 frozen cases 全部通过 actual cached V₀ → reference-free upward certificate → 完整 descending update。Burger / forward-only QBot 的 full-interior 最大误差为 5.76e-11 / 3.59e-10，最终 sign miss / extra 均为 0；所有原 initializer hashes 一致。新增 32 张 case figures，并用具体例子区分 lower-order violation 与 leaking-corner sign miss。可以收敛本阶段的固定 represented geometry / common operator 验证；不代表 detection 或 online windows 已完成验证。 [49](49_theory_first_a1.md).

**Reference-free initializer bounds（2026-12-23，§9.8）：** Hybrid controls 将主要 ordering deficit 定位到 oblique cached face，而非 min 操作。已验证 anytime cold envelope 和直接从 actual V₀ union 出发的 warm upward projection；两个 37° warm cases 均通过 outward-rounded supersolution certificate，随后收敛到 matched J_h，最大误差 2.13e-11。已给出 positive-speed / fixed-boundary comparison proof。QBot 完整 sweeps 的 certificate 仍需 102 s，下一步优先做 sparse acceleration；不猜 epsilon，navigation defaults 不变。 [49](49_theory_first_a1.md)。

**Cached-union convergence（2026-12-23，§9.7）：** 8/8 从 actual V₀ 得到、使用 reference 校准的 ordering controls 均收敛到 matched discrete reference，full-domain 最大误差 4.26e-11。Raw aligned unions 保留约 2e-7 误差；raw 37° pairs 保留 0.1224 / 0.0811。已记录 squeeze proof 和 nonexpansive error bound。保留 cached V₀ 与 local-update mechanism；下一步集中处理不依赖 reference 的 oblique initializer bounds 和 boundary compatibility。Scalar controls 仅用于诊断，不是 production epsilon。[49](49_theory_first_a1.md)。

**实际 V₀ aligned prototype（2026-12-23，§9.6）：** 已完成 Burger / forward-only QBot 的 native-node continuation，以及 parallel / orthogonal / 37° 双-face 检查。使用共同 cached boundary 时，single/aligned 配置与 numerical reference 相差约 1e-7；37° lower-order gaps 仍为 0.1224 / 0.0811。保留 opt-in prototype，下一步集中处理 oblique second-face transfer 与 boundary compatibility。没有改变 online defaults 或 mars-14 assets。[49](49_theory_first_a1.md)。

**Grid compatibility 四步验证（2026-12-23，§9.5）：** 完成 24 个受控主配置、domain/共同平移 controls 和独立 reference brackets。完全匹配通过；没有 rotation/interpolation 的嵌套抽样也可破坏 ordering。共同 grid/operator/boundary 上的 single-face min 构造仍通过，充分条件与反例已写清楚。暂不需要新的 mars-14 export。 [49](49_theory_first_a1.md).

**Production correction 与独立 refinement（2026-12-23，§9.4）：** 已接入 constrained-speed opt-in，完成 32 个 frozen A1 cases。Forward-only QBot 的 terminal-start 在 16/16 cases 达到 full-F residual 容差；actual V₀ reuse 的 initializer compatibility 仍未解决。独立 XY / theta refinement、对照图和复现命令已补齐，暂不需要 mars-14 重算。 [49](49_theory_first_a1.md).

**Primitive 专项验证（2026-12-23）：** [49 §9.3](49_theory_first_a1.md) 已完成本地长度平移、rotation refinement、原始 ODP 文件 replay 和 speed-boundary controls。长度平移达到 float64 roundoff；ODP replay 最大差≤2.87e-6。37° rotation 仍破坏 ordering，QBot speed sign-ghost 另有平移不兼容。Production correction 现已在 §9.4 验证；下一步集中处理 rotation/grid-compatible initialization。

**实际 V₀ reuse（2026-12-23）：** [49 §9.2](49_theory_first_a1.md#92-实际-exported-v₀-reuse只替换-initializer) 已完成同一 32 cases 的 initializer-only / full-domain 对照。最终 miss 均为 0，但 Burger / forward-only QBot 分别仍有 9,705 / 26,542 个 extra state samples；full fixed-point residual 未消失，并发现 `U<J_h` 的严格反例。先处理 initializer compatibility，再恢复 detection/windows；文中保留四个 case 的新图。

**T0/T1/T2 reference 验证：** [49](49_theory_first_a1.md) 已补齐 operator/active-set 证明，完成 32 个静态 A1 cases 的 tolerance refinement 和 7 个 cases 的加严检查。结果支持给定完整 grid 上的离散理论；不能据此认证 production speed ghost、exported V₀ 或有限 windows。 实际 reuse 结果与下一步见上；加速继续后置。

**已完成 runtime 修复继续保留：** [47](47_deployment_correctness.md) 恢复 terminal upper cap；[48](48_stopping_reactivation.md) 实现 residual-checked closure。四例与 A15 windows 均通过 residual 检查，但 miss / false closure 仍在。保留这些修复和原 A1/A2 数据，不把它们当成理论验证已经完成。

本次[完整 MPPI 对照实验](27_filter_benchmark.md)覆盖 M0–M7 和 B_hj，使用相同的 240 对场景，共 2,160 次运行。报告给出 12,773 次局部求解的统计、Global CFL、FIFO 排队示例和分地图结果。

已完成 [26 独立测试集 M4/M5 实验](26_heldout_benchmark.md)。每台车在三个地图族上各跑 120 对，保留了全部 480 次运行。下一步在 Gazebo 中检查真实线程时序。

主实验选择见 [25 求解器与安全过滤器](25_solver_decision.md)。采用 Global CFL、active_set、FIFO 和 strict HJ-CBF，预警仅记录。

见 [局部求解加速和 P2 结果](23_repair_and_cbf.md)。两台机器人各 30 个开发案例的配对实验支持继续使用严格 HJ-CBF，`--relax-rate` 仅作诊断。

启用局部更新时，导航默认使用 `active_set`，冻结的 benchmark v1 仍用 `value`。开发对照指定 `--corner-warm active_set` 或 `--corner-warm cold`。见 [P0.1 结果与复现命令](22_warm_start.md)。

[Warm start 诊断与研究顺序](22_warm_start.md) 覆盖 QBot 001、017、021。保留 [Option A](20_benchmark.md) 为主实验。[Burger 028 回放及已归档的 soft cost 实验](21_collision_and_guidance.md) 记录此前结果。后续 sampling 对照采用 DualGuard。

更新：2026-12-22。

这篇只维护当前决策和未完成工作。实现过程中的历史讨论保留在 [09](09_fast_brt_integration.md)、[10](10_primitive_alpha_accuracy.md)、[12](12_local_update_brt.md) 和 [13](13_online_local_update.md)。

最新检查见 [19](19_simulation_runs.md)。77 项导航测试和 19 项 ROS-free 节点及转换测试通过。单次仿真已验证，统一批量实验和 Gazebo 测试仍待完成。

## 11.1 项目目标

目标不是单独实现一个 controller，而是验证一条完整的 unknown-environment navigation pipeline：

```text
offline reusable full-state BRT primitive
        ↓
online 2D obstacle geometry
        ↓
primitive placement and HJ query
        ↓
local corner repair when needed
        ↓
nominal navigation + safety filter
```

论文主问题暂定为：

> Reusable HJ reachability primitives 能否在 unknown environments 中提供有用的 safety information，并且 online local update 是否能在实际 sensing 和 computation delay 下修复 corner leakage？

评估必须同时报告：

- safety：collision、minimum clearance、certificate failure；
- task performance：reached、timeout、`init_failed`、travel time 和 path efficiency；
- online feasibility：decision latency、corner solve latency、stale-window rate。

## 11.2 当前默认配置

| 项目 | 当前默认 | 原因 |
| --- | --- | --- |
| Nominal controller | `mppi` | 比 pursuit 更能完成任务，仍保留 pursuit 作 stress-test baseline |
| Safety filter | `hj_backup` | HJ 提供 avoidance proposal，backup witness 提供 fail-closed boundary |
| Unknown policy | `free` | 默认只建模 detected obstacles；unknown 仍是未观测，并非已证明安全 |
| Primitive source | `faces` | 直接对应 detected obstacle geometry；frontier 在 unknown occupied 时另加 |
| Placement | `inward` | primitive 的 free-facing side 与 C-space face 重合 |
| Offline `V₀` | linear、`accuracy="low"`、α=20、BRT | 与 stationary local update 使用同一阶格式 |
| Burger corner correction | `hj` / `hj_cbf` 默认开；`hj_backup` 默认关 | 纯 HJ modes 依赖 repair；有 backup 时 repair 未显示 task-completion 收益 |
| QBot corner correction | 默认关 | 能刹车时 primitive union 本身已接近 joint BRT；要开的话用 `corner_grouping="cost"`，每周期求解时间降到 0.06–0.08 s（[16 §16.9](16_safety_conditions.md)） |

默认 `hj_backup` 的 certificate 来自 backup continuation，不来自 local update。Local update 可以改善 HJ proposal，但不能自动表述为完整 safety proof。

## 11.3 已完成的 implementation

### Navigation core

- known-pose LiDAR mapping：counting model、graze protection、REP-117 invalid-range handling；
- `free_region`、frontier 和 C-space obstacle faces；闭合轮廓从真实拐角开始，不再把一条边切成两个面（[18](18_obstacle_detection.md)）；
- stable obstacle IDs、geometry events 和 ROS visualization；
- pursuit、MPPI、3D / 4D robot dynamics；
- ROS-free single-run 与 batch experiments；
- `backup`、`hj`、`hj_backup`、`hj_cbf` 四种 filter modes。

### Reusable HJ primitives

- Dubins 3D 与 Dubins 4D offline `V₀` export；
- release manifest、download 与 sha256 validation；
- arbitrary face length、pose transport、inward placement；
- short-face extension、long-face thickness cap；
- pure-numpy point queries for value、margin、gradient sign 和 optimal control。

### Online local update

- BRT-compatible local-update rule；
- stationary corner update，只依赖 converged `V₀` 最后一层；
- 3D / 4D windows；
- `sync`、`delayed`、`thread` execution modes；
- window reuse、warm start、priority queue、frontier exclusion；
- optional numba backend；
- crossing face pairs 也会被识别为 corners；
- 可选：按代价合并 corner windows（`corner_grouping="cost"`）、区分凸 / 凹 corner（`corner_convex`）、按最近 corner 距离排队（`corner_queue="priority"`）、`delayed` 用模型化的 solve time（`corner_delay="model"`，结果不受机器负载影响），见 [16 §16.9](16_safety_conditions.md)。

### Robots and deployment

- TurtleBot3 Burger / Dubins 3D 全链路；
- QBot / Dubins 4D 的 profile、offline `V₀`、MPPI、刹停 witness 和 batch simulation；
- ROS 2 node、timestamp-aligned scan integration、sensor timeout 和 marker output；
- ROS-free stub test 覆盖 node 的主要 control flow。

## 11.4 当前证据怎样解读

### Primitive + local update 的强证据

在 Burger 的 paired experiments 中，`hj_cbf + MPPI`：

- 不做 local update：18 collisions；
- 做 local update：0 collisions；
- task completion 为 81 / 97，而 backup baseline 为 55 / 97。

这说明 local update 对停不下来的 Dubins 3D 系统确实修复了 primitive-union corner failure，并保留了通过较窄空间的能力。详细配置和限制见 [16 §16.8](16_safety_conditions.md)。

但这仍是 empirical result，不是完整形式保证：`hj_cbf` 使用 discrete candidates、sampled-time condition 和 approximate value。

### 相同 backup certificate 下的结果

当 `backup` / `hj_backup` 使用相同 witness certificate 时，local update 会减少一些 HJ proposal 的 backup rejection，却没有稳定提高到达率、窄通道能力或 trajectory efficiency，还会增加 online query cost。

因此当前默认 `hj_backup` 不自动启用 corner update。若研究 claim 是 local update 的独立贡献，必须与相同 certificate 下的 no-update baseline 做 controlled comparison。

### QBot / Dubins 4D

QBot 可以刹停，因此单个-face BRT union 已经接近 joint BRT，local update 的收益小；同时 4D windows 更大、solve latency 更高。QBot 当前更适合验证 reusable full-state primitives 和 backup navigation，不适合作为 local update 的主证据。按代价合并 windows 后，QBot 的 corner repair 等待少了 8–10 倍、每周期 solve time 低于 0.1 s 的控制周期（[16 §16.9](16_safety_conditions.md)），latency 不再是主要障碍。

## 11.5 进行中的工作

当前研究按 [22](22_warm_start.md) 的顺序进行。P0 验证 warm start，P1 分离数值误差，P2 检查 Relaxed CBF，P3 评估 deadline-aware scheduling，P4 单独对比 DualGuard。以下按项目分组。

### 统一 Benchmark v1

- [x] 两台车各固定 30 个开发和 120 个独立测试案例，保存完整初态、目标、参考控制和随机种子。
- [x] 完成 M0–M7 pilot、CBF 无解统计、冲突诊断和配对分析。见 [20](20_benchmark.md)。
- [ ] 在完整开发集上定位失败，评估量程、unknown policy 和参数。选定 C 的方法。
- [x] 使用固定输入和源码快照完成 M4/M5 独立测试，保留所有失败。见 [26](26_heldout_benchmark.md)。
- [x] 完成全部九组 MPPI 测试，核验原始 M4/M5 控制和轨迹，保存逐窗口计时。

### ROS / Gazebo validation

- [ ] 在 Humble + Gazebo Classic 上完成 [14](14_ros2_desktop_test.md) 的 test matrix；
- [ ] 核对 `/scan` timestamp、sensor offset、`/odom` frame 和 `/cmd_vel` timing；
- [ ] 测量 `thread` corner worker 是否影响 200 ms control deadline；
- [ ] 保存 CSV、bag、terminal log 和 RViz screenshot。

### local update 论文证据

- [ ] 对 `hj_cbf + MPPI` 增加 maps、corner angles、sensing ranges 和 seeds；
- [ ] 把 collision reduction 与 task completion 一起做 paired statistics；
- [ ] 记录 repair-ready deadline：`R >= d_leak + v(T_wait + T_solve)`；
- [ ] 区分 collision 原因：corner leakage、late detection、stale repair、single-face error 或 controller failure。

### certificate 与 performance 的结合

- [ ] 研究 `hj_cbf + backup`，明确 backup 是否会重新引入 narrow-passage conservatism；
- [ ] 降低 corner-window query overhead，只查询覆盖当前 states 的 windows；
- [ ] 明确 local update 在 certified mode 中是否值得默认开启。

## 11.6 尚未完成的平台工作

- [x] QBot ROS / Gazebo adapter 已完成。从 odometry 读取 `v`，把 `(a, w)` 转成平台命令，已提供 Gazebo Classic 模型（[15 §15.9](15_qbot_dubins4d.md)）。
- [ ] 在桌面环境运行 [QBot Gazebo 测试](14_ros2_desktop_test.md)，再检查真机 LiDAR 90° 安装角、Quanser driver topics 和 Jetson 时序。
- [ ] 在 Jetson Orin Nano 上测 4D query 和 corner solve latency；
- [ ] Crazyflie / 6D dynamics、sensor model 与 simulator integration；
- [ ] 3D point cloud 到 2D obstacle geometry 的 height-band projection；
- [ ] 启动时自动检查 sensing range 是否足够支撑 selected certificate。

## 11.7 Claim boundary

当前可以安全地说：

- offline canonical full-state BRT 可以复用于 online detected 2D obstacle geometry；
- stationary local update 可以显著修复 Dubins 3D corner leakage；
- `backup` / `hj_backup` 提供 fail-closed continuation mechanism；
- online feasibility 取决于 sensing range、vehicle speed、queueing 和 local-solve latency。

当前不应直接说：

- local update 单独构成整个 unknown-environment system 的完整 safety certificate；
- 一批 simulations 中 0 collisions 等价于形式证明；
- 只降低 collision 而不报告 completion 就证明 navigation 更好；
- QBot 上的 4D local update 已满足 real-time deployment。
