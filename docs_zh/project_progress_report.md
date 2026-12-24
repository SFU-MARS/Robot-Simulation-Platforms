# Project Progress Report

更新：2026-12-24。

GeoBRT 面向 unknown-environment navigation，核心是 **offline cached primitive $V_0$ 的几何复用 + 联合障碍物的 online local HJ update**。研究目标是让同一个 primitive 适配不同长度、位置和方向的观测面，并处理组合后的 leaking corner；nominal controller 是评估接口，不是这项工作的主要贡献。

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- DETECTION_FREE_STATUS_END -->

当前进展分成三层：长度/pose reuse 的连续数学关系已明确；实际 detection + cached $V_0$ 的 complete-grid max/min 流程已完成 A1 stage closure；online window、加速与闭环效果仍需接回这条正确性基线验证。**新的 certified max/min baseline 尚未用于重跑 A2/B。**

<a id="outline"></a>
## 01　内容 outline

1. [02 Primitive](#primitive)：定义、计算、visualization、numerical error 和坐标转换。
2. [03 Online detection](#online-detection)：LiDAR → C-space boundaries → rectangle approximation。
3. [04 Local update](#local-update)：leaking corner、initializer certificate、完整迭代与 online windows。
4. [05 Offline → online process](#navigation-process)：数据、控制和计算的两条流程。
5. [06 Experiments A](#experiment-a-design)：当前 A1、历史 A2，以及二者的证据边界。
6. [07 Experiments B](#experiment-b)：通用导航设计、已有结果和下一步。

本文保持为 **Chinese with English variables and terminology 的单份总报告**；细节主文 `03`、`04` 等在 `docs/` 和 `docs_zh/` 中成对维护。完整旧报告、逐例分析和旧命令保存在[Git 中的整理前版本](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/project_progress_report.md)。

<a id="primitive"></a>
## 02　Primitive

<a id="terminology"></a>
### 02.1　术语与 dynamics

**Primitive 就是 offline 计算、缓存的 canonical value function $V_0$。** 放置后的 $V_i$ 是它的一个 instance；rectangle 是该 instance 表示的几何，不是另一种 primitive。

| 名称 | Profile | State | Motion |
|---|---|---|---|
| Burger | `burger` | $(x,y,\theta)$ | constant-speed Dubins3D；$v=0.1$ m/s |
| forward-only QBot | `qbot_forward` | $(x,y,\theta,v)$ | Dubins4D；$v\in[0.1,0.8]$ m/s，不能停下或倒车 |
| normal-QBot | `qbot` | $(x,y,\theta,v)$ | 可停下、可倒车；不在当前 positive-speed certificate 的证明范围内 |

QBot 数组轴顺序为 `(x,y,v,theta)`，与表中解释 state 的书写顺序不同。代码中既有 profile ID、文件名和 API 名称保持原样。

### 02.2　定义、长度适配与 offline computation

在 canonical frame 的 model units 中：

$$
\ell_0(x',y')=\max\{|x'|,\sqrt{\alpha}|y'|\},\qquad
\ell_L=\ell_0-L/2,\qquad \alpha=20.
$$

$\{\ell_L\leq0\}$ 是长 $L$、厚 $L/\sqrt{\alpha}$ 的矩形。对相同 dynamics、controls 和 horizon：

$$
V_L(x,t)=V_0(x,t)-L/2.
$$

这条 constant-shift identity 对连续 value function 是精确的，并不要求 $V_0$ 已经 stationary。实际缓存由 mars-14 上的 `optimized_dp` 计算，使用 BRT、linear encoding、first-order `low` scheme；导出的是有限 horizon 的一个 slice。

| Offline asset setting | Burger | forward-only QBot |
|---|---:|---:|
| Grid | $241^2\times60$ | $385^2\times11\times36$ |
| Physical horizon | 2 s | 3.2 s |
| Model length / time unit | 0.1 m / 1 s | 1.6 m / 2 s |

Asset 路径与 SHA256 由 profiles 和 [release manifest](../robots/v0_release.yaml) 管理；获取命令见 [07: forward-only V₀](07_reproduction_and_deployment.md#forward-v0)。物理时间除以 time unit 得到 model time；它与 solver wall time 不同。

### 02.3　Visualization 与 numerical error

![Burger 三种面长的 primitive BRT](figures/study_primitive_lengths.png)

此图展示长度适配及离散 zero contour。解析边界与插值 contour 的细小差别不能直接归因于长度公式；有限 grid、PDE discretization、存储、插值与 boundary 都可能贡献误差。

需要区分三个层次：

- **几何 approximation**：用有限厚度的 placed rectangles 表示 physical C-space obstacle，可能少覆盖或过度覆盖。
- **数值 reuse discrepancy**：实际 table 的旋转/平移查询，与另一套 world-grid PDE 的离散解不必一致；即使连续坐标变换是精确的。
- **joint interaction**：每个 face 单独可避让，不等于它们同时可避让；这正是 local update 要处理的问题。

短 face 的 minimum-length extension、长 face 的 thickness cap/collapse 和表格外 fallback 是额外的实现处理。不要把这些处理都归入 constant-shift 定理。详见 [01](01_primitive.md)、[A1 调查历史](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md)。

### 02.4　坐标转换与 inward placement

令 C-space face endpoints 为 $a_i,b_i$，长度为 $L_i$，朝 free space 的单位 normal 为 $n_i$，tangent angle 为 $\beta_i$。在一致单位下：

$$
c_i=\frac{a_i+b_i}{2}-\frac{L_i}{2\sqrt{\alpha}}n_i,
\quad p'_i=R(-\beta_i)(p-c_i),
\quad \theta'_i=\operatorname{wrap}(\theta-\beta_i).
$$

再查询 $V_i=V_0(p'_i,\theta'_i,v)-L_i/2$；Burger 没有 speed axis。矩形的 free-facing edge 与 detected face 重合，矩形向 obstacle 一侧放置。Physical coordinates 进入该式前需统一换成 model units。

Pose invariance 对连续模型成立；将缓存采样到另一套 PDE grid 后，并不自动保留 discrete ordering。当前做法保留 actual $V_0$，通过下面的 max certificate 建立后续完整迭代需要的 bound。

<a id="online-detection"></a>
## 03　Online detection

### 03.1　从 LiDAR 到 detected geometry

![LiDAR 到 C-space faces](figures/detect_pipeline.png)

Navigation 从 unknown map 开始。每次 scan 在已知 sensor pose 下更新 occupancy evidence，再提取 contour、拟合 segments、判断 free-facing normal、考虑 robot footprint，最终得到 **Detected C-space obstacle boundaries**。沿这些 boundaries 进行 inward rectangle placement，得到 primitive instances。

| 术语 | 指代 |
|---|---|
| Physical obstacle | 环境中的真实障碍物 |
| Physical C-space obstacle boundary | physical obstacle 按 robot footprint 膨胀后的边界 |
| Detected C-space obstacle boundary | 来自当前观测、经过 footprint offset 的拟合面；图中 orange |
| Rectangle approximation | 放置在这些 faces 背后的有限厚度矩形 |
| Unknown frontier | observed/unobserved 的分界；不自动代表 physical obstacle |

完整检测算法、参数和命令见 [02](02_online_detection.md)。

### 03.2　Unknown、fitting 与 geometry revisions

当前 API、CLI 和 ROS default 是 **`unknown=free`**；地图仍保留 UNKNOWN 标签，只是不再把 frontier 默认转成 obstacle primitive。它不意味着未知空间已被证明安全。历史 `study.yaml` 和已冻结的 A2/B 数据仍保留原来的显式 occupied policy。

Fitting tolerance 与 map resolution 配合使用，short-face support 旨在减少入口被短面 extension 过度封闭。normal-QBot 的 `6 cm + short_face_support` 是历史实验中的具体配置，不能当成所有 dynamics 的统一物理长度常量。

累积 occupancy evidence 不保证拟合后的 rectangles 单调增长：refitting、端点变化、normal/face 分组和 frontier 消失都可能引起 field jump。已经充分观测且未变化的 geometry 可以复用，但当前 reuse 判据有容差；其正确性不能仅由“障碍物静止”推出。相关实例见 [29](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/29_qbot_geometry.md)、[30](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/30_qbot_fit.md)、[46](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md)。

<a id="local-update"></a>
## 04　Leaking corner issue 与 local update

### 04.1　两类不同的问题

组合场为 $U_{\rm raw}=\min_iV_i$。精确 single-face values 允许每个 face 选择不同 control，可能遗漏联合避障要求，因此出现 leaking corner。另一方面，cached placement 相对目标 numerical problem 的 discrepancy 也可能让 $U_{\rm raw}<J_h$；这不是同一种误差。

**完整方法可以既向上修正 initializer，又向下进行 joint propagation。** “只要降低 value 就一定更正确”并不成立。详细 operator、证明和数值例子集中在 [03](03_local_update.md)。

### 04.2　当前 correctness baseline

冻结 detected rectangles、grid、operator 和共同 XY boundary，先做 terminal cap，得到 $U_c$。然后：

$$
B^0=U_c,\qquad B^{k+1}=\min\{\ell,\max(B^k,F_\uparrow(B^k))\}.
$$

只有完整检查通过 $F_\uparrow(B)\leq B$ 后，才能在当前 positive-speed stencil 的 comparison 条件下推出 $J_h\leq B\leq\ell$。接着：

$$
W^0=B,\qquad W^{k+1}=\min\{W^k,F_\ell(W^k)\},\qquad
F_\ell(W)=\min\{\ell,S_h(W)\}.
$$

理论保证的是在明确的共同离散问题上完整迭代趋向同一个 $J_h$。Intermediate max iterates、finite tolerance、任意截断 window、physical geometry coverage 与 closed-loop safety 必须分别讨论。

### 04.3　现有 online implementation 与 baseline 的差别

Online `SceneFilter` 仍采用 candidate corners → grouped local windows → geometric seeds → active-set downward updates，不是当前 A1 的完整 max/min 流程。其 initializer 已做 terminal cap，queue exhaustion 后有 full-window downward-residual scan / reactivation，但这还不构成 `max certificate`。

Candidate pairs、window size/padding、initial seeds、usable inset 和 query extension 的逐例解释保留在 [46](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md)。Local window 外的值、冻结的 obstacle interiors、boundary treatment 和缺失 seeds 都可能影响结果。`window_extension` / `primitive_extension` 是查询处的数值连续性处理，不是域外重新求解 PDE。

### 04.4　缓存、计算和发布

Geometry 变化超过 reuse tolerance 才提交相应 window；fresh $U$ 与 previous active-set priority 分开，避免把旧 geometry 的低值直接带进新问题。未完成期间按已有 usable window / primitive field 查询。

- `sync`：先完成求解再使用结果；它不表示多进程并行。
- `delayed`：按规定的 FIFO service-time model 延迟公开结果。
- `thread`：实际 background worker；必须测量 wall time 与 publication latency。

CFL 是 **Courant–Friedrichs–Lewy condition**，限制 PDE pseudo-time step。Global CFL、Local CFL 与 sync/async 是不同轴的选择。Local CFL 保留为 opt-in 研究项，尚不能声称与 baseline 无误差等价；更详细的讨论见 [03](03_local_update.md#cfl)。

<a id="navigation-process"></a>
## 05　Offline → online process

```mermaid
flowchart TD
  O[Offline dynamics + canonical terminal] --> V[Cached primitive V0]
  L[Online LiDAR scan + pose] --> M[Accumulated occupancy map]
  M --> D[Detected C-space boundaries]
  D --> R[Inward rectangles + geometry version]
  V --> U[Placed primitive queries / union]
  R --> U
  U --> A[Frozen A1: full max certificate then complete min update]
  U --> Q[Current online: corner windows + active-set local update]
  Q --> P[Publish usable window values]
  M --> N[Nominal MPPI or pursuit]
  N --> F[External HJ-CBF]
  U --> F
  P --> F
  F --> X[Executed action and true next state]
  X --> L
  X --> N
```

A1 分支用于 correctness validation，尚未替换 online 分支。MPPI 与 HJ 使用同一份累积观测；MPPI 没有初始 ground-truth obstacle map。当前主方案为 **Option A：HJ 在 nominal proposal 之后做 external filtering**，不是把 HJ value 加进 sampling cost。DualGuard-style sampling 留作独立比较。

| Method | Nominal | HJ field |
|---|---|---|
| M0 | 相同 controller | 无 safety filter |
| M4 | 相同 controller | primitive union + HJ-CBF |
| M5 | 相同 controller | primitive union + available local updates + HJ-CBF |

必须配对 controller parameters、warm-start policy、scenarios、seeds 和 timing 设置。当前研究保留 shifted MPPI；executed feedback / `D_mean` 是单独的 controller ablations，不能只对 M5 开启后与未开启的 M4 比较。

`hj_cbf` 检查有限 candidate controls 的 successor condition；无 feasible candidate 时记录 `cbf_infeasible`。离散采样、动态地图、未完成的 update 和有限控制集使它不能单独建立 recursive feasibility。CLI 不带参数仍默认 `hj_backup`；论文 M4/M5 比较必须显式选择 `hj_cbf`，两者不要混称“默认方法”。

<a id="experiment-a-design"></a>
## 06　Experiments A — Safety filter effectiveness

### 06.1　设计和共同场景

每种 dynamics 保留 16 个 cases：12 个 L-shaped obstacles + wall、convex、corridor、separated-endpoint 四个 negative controls。Opening angles、position、heading 和 approach conditions 分层随机；每个 case 固定完整 initial state、position-only goal 与 seeds。Generator 使用 ground truth 检查 feasibility，这与测试 controller 的感知输入分离。

![Burger frozen scenarios](figures/experiment_a_burger.png)

![forward-only QBot frozen scenarios](figures/experiment_a_qbot_forward.png)

### 06.2　当前 A1：Frozen detection + complete max/min

一次 scan → 当前 detection → 冻结 rectangles → actual cached $V_0$ → strict max certificate → complete min update。数值 reference 使用同一 detected geometry、grid、operator、terminal 和 boundary。**它不是 physical obstacle 的 analytic ground truth。**

<!-- A1 results are maintained in 49; the short status above is generated. -->

| Dynamics | Max certificate | Practical agreement | Strict acceptance | 最大 iterate discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16/16 | 16/16 | 16/16 | $1.42\times10^{-10}$ | 0 / 0 |
| forward-only QBot | 16/16 | 16/16 | 15/16 | $4.51\times10^{-4}$ | 0 / 0 |

Practical criterion 是观察本轮结果后确定的 discrepancy ≤ $10^{-3}$、零 sign differences，并要求 max certificate 通过。A11 的 method 与 upper-reference iterate 均触及 30,000 sweeps，reference bracket 仍约 0.755；其差异不能解释为到 fixed $J_h$ 的误差界。其余 15 个 QBot cases 最大差异为 $1.58\times10^{-9}$。

![当前 A1 Burger A09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

图中 A 为 scene/state，B 为 true/detected geometry，C 为 terminal-capped cached union，D 为 complete max/min result。Physical-reference overlay 有独立验收门槛；与紫色 method 区域的差异不等于 same-geometry solver 误差。全部 32 cases、setting、timing、A11 细节和复现命令见 [04](04_experiment_a1.md)，大图见 [gallery](05_experiment_a1_gallery.md)。

### 06.3　历史 A2：Closed-loop effectiveness

以下是已有 288 episodes：2 dynamics × 16 cases × 3 controllers × M0/M4/M5。**它们使用旧 online window solver / timing / unknown policy，不是新的 max/min baseline 的闭环结果。**

L-shaped cases 的 collision counts（每行 12 cases；其余到达）：

| Dynamics | Controller | M0 | M4 | M5 |
|---|---|---:|---:|---:|
| Burger | pursuit | 12 | 12 | 7 |
| Burger | local MPPI | 12 | 12 | 3 |
| Burger | geodesic MPPI | 1 | 1 | 1 |
| forward-only QBot | pursuit | 12 | 12 | 12 |
| forward-only QBot | local MPPI | 10 | 10 | 10 |
| forward-only QBot | geodesic MPPI | 1 | 0 | 0 |

![历史 A2 执行轨迹](figures/experiment_a_paths.png)

QBot delayed runs 中有些 window 在 collision 前未发布。Sync 对照可隔离发布时间，但更早可用仍不保证 controller-filter interaction、geometry 和 future feasibility 正确。Burger 的持续转向 counterfactual 是诊断证据，不是可用于部署的 ground-truth controller。完整 negative-control counts、timelines 和命令见 [06](06_navigation_experiments.md)、[43](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/43_experiment_a_timing.md) 及[旧报告](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/project_progress_report.md)。

### 06.4　当前阶段能说什么

可以说：实际 cached primitive 被保留；reference-free initializer certificate 有明确条件和证明；当前 frozen-detection A1 支持 complete-update pipeline 的离散一致性。还不能说：任意 detected geometry 覆盖真实障碍物、任意 window 等价于完整 solve、online 实时可达，或 M5 对每个 navigation case 都不差于 M0/M4。

<a id="experiment-b"></a>
## 07　Experiments B — General navigation performance

### 07.1　下一版设计

每个 dynamics 使用 **120 feasible initial-goal pairs、3 maps**；initial state 包括所有 dynamics coordinates，goal 只指定 position。配置、seed、cached asset hash、solver version 和 publication mode 必须冻结。所有方法使用相同 pairs；覆盖简单/困难、不同速度、角度、通道和遮挡，不能根据 M5 表现筛选测试集。

报告 collision、success、timeout、clearance、paired recoveries/regressions、controller intervention、`cbf_infeasible`，以及 solve/submission/publication/query timing。固定 controller-filter settings 后，再分别做 local-update、unknown policy、timing 和 feedback ablations。

### 07.2　已有导航结果是历史 pilot

下面是 seed 43 的 120-case 结果，列内为 success / collision / timeout，保留其原始 setting：

| Dynamics / publication | M0 | M4 | M5 |
|---|---:|---:|---:|
| Burger / delayed | 103 / 17 / 0 | 111 / 9 / 0 | 111 / 4 / 5 |
| forward-only QBot / delayed | 105 / 15 / 0 | 108 / 12 / 0 | 108 / 12 / 0 |
| forward-only QBot / sync diagnostic | 同上 | 同上 | 110 / 10 / 0 |

同样的总数可能对应不同失败 cases，必须看 paired outcomes。normal-QBot fitting、executed feedback 和 seed 42 的 2,160 runs 保留在 [27](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/27_filter_benchmark.md)、[35](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/35_qbot_feedback.md)、[37](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/37_replication.md)、[39](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/39_burger_feedback.md)、[40](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/40_forward_benchmark.md)；不要混并成当前 max/min pipeline 的成绩。

### 07.3　下一步顺序

1. 以 frozen-detection A1 的 certificate、共同 operator 和完整 residual checks 为 acceptance baseline。
2. 一次只接回一个因素：dependency-aware sparse execution → window coverage/boundary → geometry revisions/cache → asynchronous publication；每步都与完整 baseline 配对。
3. 先重跑典型 A2 cases，确认可用 field、publication 和 actual action 变化，再冻结 B 的统一配置。
4. 完成 120-case comparisons 后推进 ROS2/Gazebo；环境和部署命令见 [07](07_reproduction_and_deployment.md)。

保留 `epsilon=adaptive`、Local CFL、deadline-aware scheduling 等研究想法，但不让它们替代 initializer/boundary 正确性。现阶段不要求重新计算 mars-14 primitive。
