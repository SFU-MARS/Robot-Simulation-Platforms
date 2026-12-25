# Project Progress Report

<!-- A1_THEORY_STATUS_START -->
**A1 — 理论流程的严格数值验证：32/32 strict passes。** 冻结 ideal represented geometry → 实际 cached V₀ 的 length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h。数学证明见 [03](03_local_update.md)，实验不替代证明，也不直接证明 physical coverage。[A1 协议与结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- A1_THEORY_STATUS_END -->

**优先级更新：physical geometry coverage 尚未通过。** A01/A09 已找到同 state 的“physical-unsafe、rectangle-safe”独立反例，且 W 与 ODP rectangle-target value 几乎一致。先检查 detection / face fitting / inward rectangle union 的 containment，再推进 online 恢复；不能用更多 PDE iterations 消除 target 本身的差异。[全 A1 gap audit](experiment_a1_1_detection.md#gap-certificates)。

**2026-12-24 reference accuracy 核查：** A01/A09 的 physical numerical reference 不是 exact ground truth；已找到 11/23 个 discrepancy states 存在可无限重复的安全圆轨迹，其中 11/20 完全位于 PDE domain 内。更换为 fresh single-face initializer 后，完整 update 与 cached 路径保持一致；theta/XY refinement 减少 reference false-unsafe，但仍有残留。因此 A1 的 matched solver-consistency 成立，不能把所有蓝色-only 区域当作本方法的真实 unsafe misses。[完整对照、图与命令](experiment_a1_1_detection.md#physical-reference-controls)。

**扩大 independent safety audit：** 对整个初始-heading slice，A01/A09 找到 653/1703 个整圈留在旧 domain 内的永久安全 states；旧 physical-reference 误判 62/84，ODP fine/medium T=4 或 8 s 误判 4/8。旧 reference 甚至误判 clearance 超过 2 cm 的 states。两者均不能称为 exact ground truth。[安全区域判据与配图](experiment_a1_1_detection.md#independent-safety-audit)。

更新：2026-12-24。

GeoBRT 面向 unknown-environment navigation，核心是 **offline cached primitive $V_0$ 的几何复用 + 联合障碍物的 online local HJ update**。研究目标是让同一个 primitive 适配不同长度、位置和方向的观测面，并处理组合后的 leaking corner；nominal controller 是评估接口，不是这项工作的主要贡献。

<!-- DETECTION_FREE_STATUS_START -->
**A1.1 detection — unknown=free（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](experiment_a1_1_detection.md#detection-followup) · [图集](experiment_a1_1_detection.md#detection-gallery)。
<!-- DETECTION_FREE_STATUS_END -->

**Sensing-scope correction（2026-12-24）：** 先排除 sensing range / observation 不完整的 cases。完整 physical-obstacle range gate 通过 Burger 6/16、forward-only QBot 7/16；Burger A04/A08/A11 与 QBot A03 移出主诊断组。优先 A09：全部 obstacles 在 0.8 m range 内，两个 front faces 均有无遮挡与 scan evidence，但 represented rectangles 仍有 endcap gap。完整 range、完整 observation、完整 collision-target coverage 分别验收。[筛选标准与结果](experiment_a1_1_detection.md#sensing-scope-gate)。

**A1.1 geometry diagnosis（2026-12-24）：** 32/32 scan snapshots 已复现原 faces。A09 的 faces 共享端点，缺口在有限 inward rectangles 的 endcaps 后方；A04/A11 分属不同 occupancy components，未作 C-space 联合连接；A08 缺 local face。该历史诊断按上方 sensing gate 重新筛选后再决定修复。[证据、逐 case 统计与图](experiment_a1_1_detection.md#endpoint-diagnosis)。



当前进展分成三层：长度/pose reuse 的连续数学关系已明确；ideal represented geometry + cached $V_0$ 的 complete-grid max/min 流程完成 A1 strict numerical validation；加入 detection 后的 physical coverage 尚未通过；online window、加速与闭环效果仍需接回这条正确性基线验证。**新的 certified max/min baseline 尚未用于重跑 A2/B。**

<a id="experiment-stages"></a>
## 实验路线：A1 → A1.1 → A1.2 → A2

| 阶段 | 改变什么 | 验证目标与当前状态 |
|---|---|---|
| A1 | Ideal represented geometry；actual cached V₀ → max certificate → complete min | 核心理论流程的严格数值验证；32/32 strict passes |
| A1.1 | 加入实际 LiDAR detection，冻结得到的 geometry；继续完整 max/min | 分开验证 matched solver 与 physical geometry coverage；已有结果和 A01/A09 反例，coverage 尚未通过 |
| A1.2 | 逐项接回 sparse/batched execution、local windows、geometry revisions、asynchronous publication 和实时预算 | 与 complete baseline 配对；已有 sparse execution 对照，不等于 online 阶段已走通 |
| A2 | 上述流程走通后，general online navigation tests | 每 dynamics 120 feasible pairs、3 maps，配对 M0/M4/M5；新 baseline 尚未运行 |

`length reuse` 统一指 **对应长度的 value shift + placement 坐标转换**，不是空间或 dynamics 的等比例缩放。A1.2 可以继续独立 profiling，但在 A1.1 coverage 尚未通过时不能把它当作完整 online 方法验收。旧文档/records 中的 A2（targeted closed-loop）和 B（general navigation）保留为 **legacy A2 / legacy B**；不重命名 artifact paths、旧配置或历史成绩，也不计入新 A2。


<a id="outline"></a>
## 01　内容 outline

1. [02 Primitive](#primitive)：定义、计算、visualization、numerical error 和坐标转换。
2. [03 Online detection](#online-detection)：LiDAR → C-space boundaries → rectangle approximation。
3. [04 Local update](#local-update)：leaking corner、initializer certificate、完整迭代与 online windows。
4. [05 Offline → online process](#navigation-process)：数据、控制和计算的两条流程。
5. [06 Experiments A](#experiment-a-design)：当前 A1、历史 A2，以及二者的证据边界。
6. [07 新 A2](#experiment-b)：通用导航设计、已有结果和下一步。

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
  I[Fixed ideal represented rectangles] --> IU[Actual cached V0 length / pose reuse and union]
  V --> IU
  IU --> A[Primary A1: max certificate then complete min update]
  A --> J[Matched represented-geometry discrete Jh]
  U --> DA[Detection follow-up: frozen geometry and same max/min pipeline]
  DA --> C[Separate solver and physical-coverage checks]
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

A1 主分支不使用 detection；它与检测后的 follow-up 共享 certified complete-update 方法，分别固定各自的 geometry。两者尚未替换 online 分支。MPPI 与 HJ 使用同一份累积观测；MPPI 没有初始 ground-truth obstacle map。当前主方案为 **Option A：HJ 在 nominal proposal 之后做 external filtering**，不是把 HJ value 加进 sampling cost。DualGuard-style sampling 留作独立比较。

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

### 06.2　主 A1：Primitive reuse + certified complete update

固定 ideal represented rectangles → actual cached $V_0$ 的 length/pose reuse → primitive union → terminal cap / prescribed boundary → strict max certificate → complete min update → matched discrete $J_h$。主 A1 不使用 detection，不使用 online window、截断 seeds 或实时 deadline；它测试给定 rectangle target 的理论流程。

| Dynamics | Max certificate | Strict acceptance | 最大 discrepancy | 最大 full-F residual | 最大 reference bracket | Final miss / extra |
|---|---:|---:|---:|---:|---:|---:|
| Burger | 16/16 | 16/16 | $5.76\times10^{-11}$ | $8.27\times10^{-12}$ | $9.17\times10^{-12}$ | 0 / 0 |
| forward-only QBot | 16/16 | 16/16 | $3.59\times10^{-10}$ | $9.71\times10^{-12}$ | $7.68\times10^{-11}$ | 0 / 0 |

这是已有 ideal-geometry batch 的结果，本轮未重跑 PDE 或放松 tolerance。Strict acceptance 要求 max certificate、method 与 upper/lower references 的 convergence flags，以及 full-F residual、reference bracket 和 discrepancy 检查。数学证明见 [03](03_local_update.md)；有限 cases 是严格数值验证，不代替定理证明。Represented rectangles 也不自动等于完整 physical C-space obstacles。

![主 A1 Burger A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png)

四列分别为 cached union、certified initializer、complete update、与 matched reference 的差值；两排为 initial heading/speed 与最大 initial ordering deficit 对应的 slices。Orange 是 ideal faces，purple 为 method contour，teal 为同 rectangle target 的 reference contour。全部 32 cases 和协议见 [04](04_experiment_a1.md)，大图见 [primary gallery](05_experiment_a1_gallery.md#theory-gallery)。

**A1.1：加入 detection 后的独立验证。** 一次 scan → 当前 detection → 冻结 inward rectangles → 同一 max/min 流程。保留全部结果：32/32 practical agreement、31/32 strict；QBot A11 仍未严格收敛，其 $4.51\times10^{-4}$ iterate discrepancy 不是 fixed-point error bound。更重要的是，Burger A01/A09 已有 physical-unsafe / rectangle-safe 的独立反例，说明求解器对 represented target 算对，也不能自动得到 physical coverage。下一步优先隔离 detection、face fitting、footprint offset、endpoint joining 与 rectangle representation，见 [detection 计划](02_online_detection.md#coverage-plan) 与 [follow-up 图集](experiment_a1_1_detection.md#detection-gallery)。

**A1.1 triangle terminal 对照：** 固定同一 joint rule，保留实际 cached `V₀` initializer，将 terminal 改为精确 triangle。A09 的新增保守性明显减少，但 A01 仍有 0.348 mm target gap；不是任意 geometry coverage 的证明。原始 occupied map 已包含该点的 collision evidence，因此下一步应研究如何在转换中保留 observed collision geometry。[Protocol、完整结果与对照图](experiment_a1_1_detection.md#triangle-terminal-ablation)。

**A1.1 joint prototype：** 同 component 的 connected faces 增加一个 cached primitive patch，补 endcap joint；A09 / QBot A04 完整 max/min 均通过。A09 的 4 个已证 unsafe 漏判消失，但新增 7 个 physical-safe 的负值分类，尚不设为 default。32-case geometry audit 的 8 个 negative controls 不变。[算法、对照图与限制](experiment_a1_1_detection.md#joint-placement-prototype)。

### 06.3　Legacy A2：Closed-loop effectiveness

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

可以说：实际 cached primitive 被保留；reference-free initializer certificate 有明确条件和证明；主 A1 的 32/32 strict results 支持给定 represented geometry 下 complete-update pipeline 的离散一致性；detection follow-up 单独保留未收敛 case 和 physical coverage 反例。还不能说：任意 detected geometry 覆盖真实障碍物、任意 window 等价于完整 solve、online 实时可达，或 M5 对每个 navigation case 都不差于 M0/M4。

<a id="experiment-b"></a>
## 07　新 A2 — General online navigation

### 07.1　A1.1 / A1.2 走通后的新 A2 设计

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

1. 先解决 detection / represented target 的 geometry coverage；保留主 A1 的 certificate、共同 operator 和完整 residual checks 作为 solver acceptance baseline。
2. 一次只接回一个因素：dependency-aware sparse execution → window coverage/boundary → geometry revisions/cache → asynchronous publication；每步都与完整 baseline 配对。
3. 先重跑典型 A2 cases，确认可用 field、publication 和 actual action 变化，再冻结新 A2 的统一配置。
4. 完成 120-case comparisons 后推进 ROS2/Gazebo；环境和部署命令见 [07](07_reproduction_and_deployment.md)。

保留 `epsilon=adaptive`、Local CFL、deadline-aware scheduling 等研究想法，但不让它们替代 initializer/boundary 正确性。现阶段不要求重新计算 mars-14 primitive。
