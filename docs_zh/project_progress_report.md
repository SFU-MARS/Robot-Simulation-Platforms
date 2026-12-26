# Project Progress Report

更新：2026-12-25。

> **当前 A1.2 仍是 blocking replay，尚未实现 online real-time。** `0.1 s` 是 scan 的模拟时间间隔，程序等待每帧求解完成再继续；two workers 只并行不同 cases。

**结论：A1/A1.1 均为 32/32 strict PASS；A1.2 第一步已通过 4 cases / 24 events。** 这一步加入连续 scan 与 map revisions，保留固定 grid 和完整 max/min；所有 full-state 符号一致，最大 value discrepancy 为 `3.764e-10`。Exact geometry reuse、previous-field warm start 和 sparse 对照现已通过 24 events + 4 人工 deletion controls；仍未达到实时预算，async 尚未接入。LEGO-BRT 的核心仍是 offline cached `V₀` reuse 与 online local HJ update。

A1.1 使用 **occupied cells + robot footprint → `ell`**，以及 **detected boundaries → cached `V₀` → initializer**。Burger / forward-only QBot 各 16/16 strict PASS，最大 discrepancy 分别为 `8.45e-11` / `1.53e-09`，full-state 符号差异为零。Rectangle 配置的 A11 practical-only 结果作为历史对照保留，不能与当前结果混用。[完整结果与图](04.1_experiment_a1.1.md#observed-full32)。

A1.2 本轮包括 Burger A09/A15、forward-only QBot A04/A15，16 次实际 scan、15 次完整更新、9 次复用；A15 的 query coverage 已补齐。完整更新尚不满足 0.1 s scan period，不能当作实时导航结果。设置、commands、四组图与完整验收见 [08 §2](08_roadmap.md#a12-step1)。历史 rectangle sparse 与早期 Burger pilot 仍保留为不同配置的证据；新的 certified baseline 尚未重跑闭环 A2。

本轮还验证了 [A1.2 第二步](08_roadmap.md#a12-step2)：16 次实际 scans 的 cell-to-grid contribution 计算次数减少 `71.6%`，每帧 `ell` 与完整重建逐值相同；sparse 与 full warm 的最终 `B/W` 逐值完全相同。具体 cold/warm 耗时对照及删除控制结果见该节；不能把 warm start 直接假设为最快路径。

新增的 [certificate 继承研究](08_roadmap.md#a12-certificate-reuse) 已通过 28 events：11 次新增 geometry 更新都跳过 max，符号差异为零。但严格舍入使 min 更贵，当前四组中位耗时均未改善，因此保留为 opt-in，先优化 kernel，再考虑 asynchronous integration。数学条件见 [03 §4.4](03_local_update.md#certificate-reuse)。

<a id="experiment-stages"></a>
## 实验路线：A1.0 → A1.1 → A1.2 → A2

| 阶段 | 改变什么 | 验证目标与当前状态 |
|---|---|---|
| A1.0 | Ideal represented geometry；actual cached V₀ → max certificate → complete min | 核心理论流程的严格数值验证；32/32 strict passes |
| A1.1 | 实际 LiDAR detection；occupied cells + footprint 定义 ell，cached V₀ 提供初值；冻结后完整 max/min | 32/32 strict PASS，收束 frozen observed-geometry solver correctness；完整 physical coverage 和保守性另验收 |
| A1.2 | 先连续 scan/map revisions，再 sparse/warm start、asynchronous publication、moving windows 与实时预算 | 逐帧对照 complete baseline；旧 rectangle sparse 结果不能代替当前 ell 的验收 |
| A2 | 上述流程走通后，general online navigation tests | 每 dynamics 120 feasible pairs、3 maps，配对 M0/M4/M5；新 baseline 尚未运行 |

`length reuse` 统一指 **对应长度的 value shift + placement 坐标转换**，不是空间或 dynamics 的等比例缩放。A1.1 已收束冻结观测 geometry 的求解正确性；A1.2 单独验收动态观测与 online execution，仍不宣称完整 physical coverage。旧文档/records 中的 A2（targeted closed-loop）和 B（general navigation）保留为 **legacy A2 / legacy B**；不重命名 artifact paths、旧配置或历史成绩，也不计入新 A2。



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
  M --> E[Occupied cells + footprint define ell]
  E --> DA[A1.1: freeze ell, cap, max certificate, complete min]
  U --> DA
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

A1 主分支不使用 detection；A1.1 的 detected boundaries 为实际 cached `V₀` 提供 placement，occupied cells + footprint 独立定义 `ell`。两者共享 certified complete-update 方法，分别固定各自的 geometry。两者尚未替换 online 分支。MPPI 与 HJ 使用同一份累积观测；MPPI 没有初始 ground-truth obstacle map。当前主方案为 **Option A：HJ 在 nominal proposal 之后做 external filtering**，不是把 HJ value 加进 sampling cost。DualGuard-style sampling 留作独立比较。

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

四列分别为 cached union、certified initializer、complete update、与 matched reference 的差值；两排为 initial heading/speed 与最大 initial ordering deficit 对应的 slices。Orange 是 ideal faces，purple 为 method contour，teal 为同 rectangle target 的 reference contour。全部 32 cases 和协议见 [04](04.0_experiment_a1.0.md)，大图见 [primary gallery](04.0_experiment_a1.0.md#theory-gallery)。

**A1.1 rectangle ell 配置对照（保留原结果）。** 一次 scan → 当前 detection → 冻结 inward rectangles → 同一 max/min 流程。保留全部结果：32/32 practical agreement、31/32 strict；QBot A11 仍未严格收敛，其 $4.51\times10^{-4}$ iterate discrepancy 不是 fixed-point error bound。更重要的是，Burger A01/A09 已有 physical-unsafe / rectangle-safe 的独立反例，说明求解器对 represented target 算对，也不能自动得到 physical coverage。下一步优先隔离 detection、face fitting、footprint offset、endpoint joining 与 rectangle representation，见 [detection 计划](02_online_detection.md#coverage-plan) 与 [follow-up 图集](04.1_experiment_a1.1.md#detection-gallery)。

**直接计算 `ell` 的后续结果（2026-12-24）：** 三个 forward-only QBot cases 的 matched full-grid 检查全部通过；Burger A09/A15 累计扫描 replay 为 14/14 events 通过。Faces 不变时 `ell` 仍可能变化，occupied classifications 也会增减。Exact reuse 为 21～42 ms，Burger 完整更新仍需 3～5 s。该 pilot 的 query coverage 与 QBot 连续 observations 已在 [A1.2 第一步](08_roadmap.md#a12-step1) 补齐；上述时间仍是此前 pilot 的数据。当前继续按 roadmap 恢复 sparse/async/windows，physical 保守性单独评估。[结果](04.1_experiment_a1.1.md#observed-qbot-sequence)。

**从已观测障碍物计算 `ell` 的 Burger pilot（2026-12-24）：** 保留原 cached `V₀` initializer，用 occupied 闭合方格 + footprint 定义 target。Burger A01/A09/A15 的 matched-target strict 求解全部通过；A01 缺口被包含，A15 通道 clearance 下界 26.3 mm。A09 的七条 physical-safe 圆轨迹被 cell target 排除。保留 opt-in correctness baseline；完整逐帧验证见上；asynchronous deployment 与 observation uncertainty 尚未验证。[结果与图片](04.1_experiment_a1.1.md#observed-collision-target)。

**A1.1 triangle terminal 对照：** 固定同一 joint rule，保留实际 cached `V₀` initializer，将 terminal 改为精确 triangle。A09 的新增保守性明显减少，但 A01 仍有 0.348 mm target gap；不是任意 geometry coverage 的证明。原始 occupied map 已包含该点的 collision evidence，这促成了当前 occupied-cell `ell` 的修正；不是仍待执行的下一步。[Protocol、完整结果与对照图](04.1_experiment_a1.1.md#triangle-terminal-ablation)。

**A1.1 joint prototype：** 同 component 的 connected faces 增加一个 cached primitive patch，补 endcap joint；A09 / QBot A04 完整 max/min 均通过。A09 的 4 个已证 unsafe 漏判消失，但新增 7 个 physical-safe 的负值分类，尚不设为 default。32-case geometry audit 的 8 个 negative controls 不变。[算法、对照图与限制](04.1_experiment_a1.1.md#joint-placement-prototype)。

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

可以说：实际 cached primitive 被保留；reference-free initializer certificate 有明确条件和证明；A1 与当前 occupied-cell A1.1 均有 32/32 strict results，支持固定 geometry 下 complete-update pipeline 的离散一致性。历史 rectangle 配置的 practical-only case 与 physical coverage 反例保留为独立对照。还不能说：任意 detected geometry 覆盖真实障碍物、任意 window 等价于完整 solve、online 实时可达，或 M5 对每个 navigation case 都不差于 M0/M4。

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

1. 连续 scan/map revisions：robot 沿可复现轨迹运动，固定 grid 覆盖全部 query；每帧仍完整 max/min，并验证相同 `ell` 的 reference。不变问题复用，变化问题重新认证。
2. 在同一 snapshots 上恢复 sparse execution / previous-field warm start，和 cached `V₀`、`ell`-start cold solve 做同精度成本比较。
3. 加入 asynchronous worker、immutable snapshots 与版本化 publication；再验证 moving windows 和 controller integration。
4. 先做代表性闭环 cases，再冻结新 A2 的 120-case / 3-map 配置，最后进入 ROS2/Gazebo。

详细验收和已有 pilot 限制见 [08](08_roadmap.md#a12-online-order)。保留 `epsilon=adaptive`、Local CFL、deadline-aware scheduling 等想法，但不替代 initializer/boundary 正确性。现阶段不需要重新计算 mars-14 primitive。
