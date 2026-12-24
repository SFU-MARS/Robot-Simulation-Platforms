# Project Progress Report

<!-- DETECTION_FREE_STATUS_START -->
**unknown=free detection A1（2026-12-24）：32/32 已完成，32/32 practical agreement，31/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](49_theory_first_a1.md) · [图集](experiment_a1_gallery.md)。
<!-- DETECTION_FREE_STATUS_END -->

**Unknown policy 更新（2026-12-23）：默认 `unknown=free`。** Python safety-filter API、`run_sim.py`、ROS2 node/launch 和新的 detection-A1 runner 使用 free；occupancy map 仍保留 UNKNOWN，只有已检测的 obstacle faces 进入默认 primitive/BRT。Frontier 只表示 observation boundary，不自动作为 physical obstacle。MPPI 本来就把 unknown 当作可通行。Free 不是“未知区域已证明安全”；需要在后续 A2 中检查 sensing range、occlusion 和 dynamics 的组合。`--unknown occupied` 仍可显式选择保守策略。Frozen `benchmarks/study.yaml` 与既有 scenario manifests 保留显式 occupied 以复现旧结果；新的 A1 runner 在相同 cases 上显式 override policy 并写入独立目录。


<!-- DETECTION_STATUS_START -->
**旧 occupied baseline 已停止（2026-12-23）：26/32 已完成，16 通过，10 未通过严格验收，6 未完成。** 已完成数据保留；当前工作转到 unknown=free 的 solver-only 主验证与独立 finite-horizon physical diagnostics，见 [49 §9.12](49_theory_first_a1.md)。
<!-- DETECTION_STATUS_END -->

**更新日期：2026-12-23**

**A1 stage wrap-up（2026-12-23，§9.9）：** 32/32 frozen cases 全部通过 actual cached V₀ → reference-free upward certificate → 完整 descending update。Burger / forward-only QBot 的 full-interior 最大误差为 5.76e-11 / 3.59e-10，最终 sign miss / extra 均为 0；所有原 initializer hashes 一致。新增 32 张 case figures，并用具体例子区分 lower-order violation 与 leaking-corner sign miss。可以收敛本阶段的固定 represented geometry / common operator 验证；不代表 detection 或 online windows 已完成验证。 [49](49_theory_first_a1.md).

**Reference-free initializer bounds（2026-12-23，§9.8）：** Hybrid controls 将主要 ordering deficit 定位到 oblique cached face，而非 min 操作。已验证 anytime cold envelope 和直接从 actual V₀ union 出发的 warm upward projection；两个 37° warm cases 均通过 outward-rounded supersolution certificate，随后收敛到 matched J_h，最大误差 2.13e-11。已给出 positive-speed / fixed-boundary comparison proof。QBot 完整 sweeps 的 certificate 仍需 102 s，下一步优先做 sparse acceleration；不猜 epsilon，navigation defaults 不变。 [49](49_theory_first_a1.md)。

**Cached union 的条件性收敛验证：** [49 §9.7](49_theory_first_a1.md) 已完成 8 个 full-domain traces 对照。使用 actual V₀ union、再以明确依赖 reference 的 scalar diagnostic 恢复 ordering 后，8/8 均收敛，最大误差 4.26e-11；未经修改的 aligned union 仍有 float32-scale 误差，37° pair 则有 0.1224 / 0.0811 的误差下限。附 squeeze proof、convergence/residual curves、precision witnesses 和一步 transfer/operator 对照。保留 offline V₀ + online local update 主线；reference-assisted scalar 不是可部署的修复方案。

**实际 V₀ aligned prototype：** [49 §9.6](49_theory_first_a1.md) 已直接用现有 ODP V₀ 完成 grid contract、native-node continuation、state/dynamics/gradient 转换与双-face 验证。共同 cached boundary 下，single / parallel / orthogonal 与 numerical reference 相差约 1e-7；37° 第二个 face 仍有 Burger 0.1224 / forward-only QBot 0.0811 的 lower-order gap。附三张图及 boundary controls。保留 aligned prototype，下一步只集中处理 oblique transfer 与 boundary compatibility；尚未切换 navigation defaults。

**Grid compatibility 四步验证（2026-12-23，§9.5）：** 完成 24 个受控主配置、domain/共同平移 controls 和独立 reference brackets。完全匹配通过；没有 rotation/interpolation 的嵌套抽样也可破坏 ordering。共同 grid/operator/boundary 上的 single-face min 构造仍通过，充分条件与反例已写清楚。暂不需要新的 mars-14 export。 [49](49_theory_first_a1.md)。

**Production speed correction 与独立 refinement：** [49 §9.4](49_theory_first_a1.md) 已接入 constrained-speed opt-in，完成 32 个 frozen A1 cases。Forward-only QBot terminal-start 在 16/16 cases 达到完整 fixed-point residual 容差；actual V₀ initializer 的不兼容仍存在。已补独立 XY / theta refinement 和对照图片，保留 multilinear interpolation；暂不要求 mars-14 重算。

**Primitive 专项验证（2026-12-23）：** [49 §9.3](49_theory_first_a1.md) 已完成本地长度平移、rotation refinement、原始 ODP 文件 replay 和 speed-boundary controls。长度平移达到 float64 roundoff；ODP replay 最大差≤2.87e-6。37° rotation 仍破坏 ordering，QBot speed sign-ghost 另有平移不兼容。Production correction 现已在 §9.4 验证；下一步集中处理 rotation/grid-compatible initialization。

**实际 V₀ reuse（2026-12-23）：** [49 §9.2](49_theory_first_a1.md#92-实际-exported-v₀-reuse只替换-initializer) 已完成同一 32 cases 的 initializer-only / full-domain 对照。最终 miss 均为 0，但 Burger / forward-only QBot 分别仍有 9,705 / 26,542 个 extra state samples；full fixed-point residual 未消失，并发现 `U<J_h` 的严格反例。先处理 initializer compatibility，再恢复 detection/windows；文中保留四个 case 的新图。

**T0/T1/T2 reference 验证：** [49](49_theory_first_a1.md) 已补齐 operator/active-set 证明，完成 32 个静态 A1 cases 的 tolerance refinement 和 7 个 cases 的加严检查。结果支持给定完整 grid 上的离散理论；不能据此认证 production speed ghost、exported V₀ 或有限 windows。 主要结果：tol=1e-6 时 T1 两种 dynamics 均无符号不一致；T2 Burger 为 0、forward-only QBot 仍有 60 个 miss。细节与加严结果见 49 §9，不替换历史 A1/gallery 计数。

[Deployment correctness](47_deployment_correctness.md) 的 P0 已修复 local window 初始化违反 `U<=ell` 并将正值 obstacle nodes 冻结的问题；四例 regression 清除了这些正值，但仍有 reference miss，A15 feasible passage 的 numerical closure 也未解决。下文原 A1/A2/navigation 数字和图片仍是修复前归档。

[Stopping / reactivation](48_stopping_reactivation.md) 已完成：保留原 initial pass，再做全窗 residual 检查与 closure；四例的 `count(r>1e-4)` 从 `1,118 / 41,962 / 44,445 / 47,005` 全部降为 0，每窗两次 checks，配对耗时接近旧流程。Physical-reference misses 保持 `193 / 371 / 319 / 102`，A15 closure 仍在。完整同窗 Jacobi 对照显示 residual tolerance 不能直接当成 value-error bound。

<a id="outline"></a>

## 01　内容 outline

- [02 Primitive](#primitive) — 统一术语与 dynamics、primitive 定义、offline HJ 计算、visualization 与 numerical error、在线坐标转换。
- [03 Online detection](#online-detection) — LiDAR → occupancy map → contour / face fitting → footprint offset → primitive approximation，以及 fitting 误差诊断。
- [04 Leaking corner issue 与 online local update](#local-update) — 联合避障mismatching、corner detection、window grouping、PDE 初始化与更新、缓存、调度、publication 和加速。
- [05 Offline → online process](#navigation-process) — 完整 flow graph、nominal controller、safety filter、执行反馈和 ROS2 / Gazebo 接口。
- [06 Experiments A — Safety filter effectiveness](#experiment-a-design) — 场景与参数、A1 数值验证、A2 闭环结果、同步对照、asynchronous pilot、失败诊断与复现。
- [07 Experiments B — General navigation performance](#experiment-b) — 新统一 B 的设计、已有通用导航先导结果、normal-QBot 历史实验、fitting ablation 与复现。

---

<a id="primitive"></a>

## 02　Primitive

<a id="terminology"></a>

### 02.1　统一术语与 dynamics

本报告统一使用以下名称。名称描述实验中的 dynamics，代码中的 profile ID、文件名和运行参数保持原样。

| 报告名称                    | Dynamics                          | State / control             | Physical speed   | 能否停车 / 倒车 | Code profile     |
| --------------------------- | --------------------------------- | --------------------------- | ---------------- | --------------- | ---------------- |
| **Burger**            | Dubins3D，constant-Burger（恒速） | `(x,y,θ)` / `ω`       | 恒定 0.1 m/s     | 否 / 否         | `burger`       |
| **normal-QBot**       | Dubins4D，可变速且可倒车          | `(x,y,θ,v)` / `(a,ω)` | −0.2 至 0.8 m/s | 是 / 是         | `qbot`         |
| **forward-only QBot** | Dubins4D，正速度下界              | `(x,y,θ,v)` / `(a,ω)` | 0.1 至 0.8 m/s   | 否 / 否         | `qbot_forward` |

`Dubins3D` / `Dubins4D` 只用于说明 state dimension 和 dynamics 类型。讨论某个实验时写完整机器人名称，不再用裸 `QBot` 混指两个模型。“两种 QBot”仅用于两者共用的几何或实现。normal-QBot 的 backup 可以包含制动到静止，这项能力不能移用到 forward-only QBot。

图中的机器人名称与正文统一使用 `normal-QBot` 或 `forward-only QBot`。早期 seed 42、fitting 和 executed-feedback 图对应 normal-QBot，当前 A 与 forward-only benchmark 的图对应 forward-only QBot。代码 profile 与归档 case IDs 保持原样。当前 A 的主对象是 Burger 和 forward-only QBot，normal-QBot 的历史导航结果放在第 07 节。

| 量或方法                                 | 本报告中的含义                                                                 |
| ---------------------------------------- | ------------------------------------------------------------------------------ |
| Primitive /`V₀`                       | 离线计算、可复用的 canonical HJ value function；实现中保存为全状态 value table |
| 2D primitive                             | 基于二维空间障碍几何构造的`V₀`，不是二维 state value function               |
| Obstacle geometry                        | 由面长、位置、朝向确定的 inward rectangle，是 primitive 实例化所对应的几何     |
| Primitive instance /`V_i` (`V_face`) | 将`V₀` 通过坐标转换和长度适配应用到第 i 个 face 后的 value function         |
| `U=min_i V_i`                          | 多个 primitive instances 的组合值场，不是离线`V₀` 本身                      |
| `h` / HJ margin                        | 经过单位和尺度归一化的状态相关余量，不等于物理净空                             |
| `local update`                         | 在线局部 stationary HJ 数值更新；统一使用此名称                                |
| `global CFL`                           | 一个 local grid 共用 pseudo-time step，不是全地图 HJ                           |
| `direct HJ`                            | A1 中从 terminal field 开始的有限网格数值参考，不是 M0                         |
| `M0 / M4 / M5`                         | nominal only / primitive HJ-CBF / HJ-CBF + local update，具体批次设置另行冻结  |
| `sync / delayed / thread`              | 阻塞并暂停仿真时钟 / modeled FIFO publication / 真实后台 worker                |

二维面段描述障碍的形状和位置，但避障能力取决于完整 state。同一位置上，朝向墙面和背向墙面的状态可以有不同的 HJ 值。两种 QBot 还需要速度维，因此不能共用 Burger 的三维表，也不能互相替代各自的四维表。

```text
Burger          ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω          (v = 0.1 m/s)
两种 QBot       ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω, v̇ = a  (各自受速度上下限约束)
```

| 离线计算参数                   | Burger               | normal-QBot            | forward-only QBot      |
| ------------------------------ | -------------------- | ---------------------- | ---------------------- |
| `\|ω\|max`                    | 1 rad/s              | 0.5 rad/s              | 0.5 rad/s              |
| `\|a\|max`                     | 不控制加速度         | 0.5 m/s²              | 0.5 m/s²              |
| 模型长度 / 时间单位            | 0.1 m / 1 s          | 1.6 m / 2 s            | 1.6 m / 2 s            |
| 表内轴序                       | `(x,y,θ)`         | `(x,y,v,θ)`         | `(x,y,v,θ)`         |
| 网格点数                       | 241 × 241 × 60     | 385 × 385 × 11 × 36 | 385 × 385 × 11 × 36 |
| Look-back horizon              | 2 model time = 2 s   | 1.6 model time = 3.2 s | 1.6 model time = 3.2 s |
| 当前主实验 encoding / accuracy | linear，α = 20，low | linear，α = 20，low   | linear，α = 20，low   |

两种 QBot 的 simulation state 是 `(x,y,θ,v)`，V₀ 的轴序却是 `(x,y,v,θ)`。查询前要完成单位换算、坐标转换和轴序转换，heading 周期插值，speed 不周期。相同 grid shape 不代表相同 value field。

### 02.2　Primitive 定义与长度适配

**本文将 primitive 定义为离线计算、可复用的 canonical HJ value function `V₀`。** 数学上它是完整 state space 上的函数；实现中用离线 value table 及其 grid、units、dynamics metadata 表示。`V₀` 对应固定的 dynamics、control bounds、encoding、α 和 look-back horizon，不是跨 dynamics 通用的一张表。这里下标 `0` 表示基础 encoding 对应的 value function，不是尚未求解的 PDE 初值；PDE 初始函数记为 `ℓ₀`。

Online 不为每个新 face 重新求解 primitive，而是复用 `V₀`，得到各个 **primitive instances `V_i`**。矩形称为 **obstacle geometry** 或 **placed rectangle**；“放置 primitive”是对 `V₀` 做坐标转换与长度适配的简称，“primitive 数量”在历史实验统计中指 instances / faces 的数量，不是离线表的数量。

令 x′ 沿面，y′ 指向自由空间。在线使用 linear encoding，α = 20。设长度为 L，矩形厚度为 L/√α，中心在局部原点。下面各式均采用模型单位。

```text
ℓ₀(x′,y′) = max(|x′|, √α |y′|)
ℓ_L       = ℓ₀ − L/2
ℓ_L ≤ 0   ⇔   |x′| ≤ L/2   且   |y′| ≤ L/(2√α)
```

对相同的动力学、控制集合和时域，常数 L/2 与轨迹无关，可以依次移出时间最小化和控制最大化。因此 V_L(z,T) = V₀(z,T) − L/2。`V₀` 是 primitive，`V_L` 是给定长度的 instance；再做位置和朝向的坐标转换，就得到第 02.5 节的 `V_i = V_face`。这解释了在线查询为何不必针对每个新长度重新解 PDE。

### 02.3　离线 HJ / BRT 计算

设 ξᵘ(t) 是从 z 出发、施加允许控制序列 u 后的轨迹，ℓ ≤ 0 表示落入目标障碍。控制器希望使最危险时刻的值尽可能大。静态环境、无扰动模型下，采用下列符号约定。

```text
V(z,T) = maxᵤ min_{0≤t≤T} ℓ(ξᵘ(t))      BRT · 检查整个时间区间
V_end  = maxᵤ ℓ(ξᵘ(T))                  BRS · 只检查终点
```

如果一辆车中途穿过薄墙，终点已在墙后，单看终点会漏掉碰撞。BRT 的递推每一步都与 ℓ 取最小值。理想模型中 V ≤ 0 表示在给定时域无法避开目标。离散查表的符号还受网格、插值和截断影响。

离线先固定 dynamics、control bounds、grid、terminal encoding 与 look-back horizon，用 HJ solver 求 canonical value table，再导出网格坐标、单位、dynamics metadata 与表值。Online 只加载匹配的 V₀，不因每个新面长重新运行完整离线求解。`low` 用于与当前 local update 的一阶格式匹配，不能把 `medium` 表无条件混入同一 repair 对照。

离线配置与计算入口见 [primitive 文档](10_primitive_alpha_accuracy.md)和[forward-only QBot 的独立 V₀ 流程](38_qbot_forward_v0.md)。后者包含 mars-14 的详细计算、校验和传回命令。

### 02.4　Visualization 与 numerical error

下图固定 Burger 朝向 θ = −π/2，从上方向下驶向水平面。三幅图均直接查询当前发布的同一张 V₀，改变的是面长。深蓝矩形是 instance 对应的 inward obstacle geometry，青色区域及边界来自插值值场，橙虚线为对应的解析前沿。

![Burger 三种面长下的 BRT](figures/study_primitive_lengths.png)

#### 用圆弧检查正面边界

Burger 转弯半径 R = v/ωmax = 0.10 m。令 d 为沿面到最近端点的距离，除以 R 后记作 s。在正对面且时域足够长的这个切片上，极限转弯轨迹给出前沿高度。s 小于 1 时，h★/R = √[1−(1−s)²]，否则 h★/R = 1。短面允许从端点绕过，中心前沿低于一个转弯半径。

当前 241 网格、linear、low、α = 20 的历史检查中，四种面长的平均前沿偏差为 −0.088 R，即约 −8.8 mm。相同条件下 medium 为 −0.036 R。负号意味着前沿偏小。主实验保留 low，以匹配局部求解器的一阶格式。这个切片检验不覆盖全部朝向和两种 QBot 动力学。

#### 有限表格如何处理极短和极长的面

| 规则                       |   Burger | 两种 QBot |
| -------------------------- | -------: | --------: |
| 最短长度 Lmin = 2 Δx √α |  4.47 cm |  35.78 cm |
| 参考长度 Lref              |   0.40 m |    5.12 m |
| 单面查询可靠范围，局部每轴 | ±0.40 m |  ±5.12 m |

短面以中点为中心延长到 Lmin，厚度至少占两个离线格。长面保留原长度，厚度和 shift 按 Lref 封顶。令 L′ = min(L,Lref)，把切向坐标替换为 sign(x′) max(|x′|−(L−L′)/2,0)。可靠范围外用基于可达距离的下界。这三种 dynamics 均满足 Lref ≥ 2 vmax T 的模型尺度条件。

> **区分三层误差**　常数平移的数学恒等式、有限网格上的近似值、把观测面拟合成矩形的几何误差是三个独立问题。单面公式成立不代表多障碍闭环一定安全。

### 02.5　使用时的坐标转换、placement 与 margin

给定膨胀后的面端点 a、b 与朝自由空间的单位法向 n。把切向方向调整到左法向和 n 同侧，记切向角为 β。长度在标准范围内时，矩形中心 c 位于面中点后方。设 p 为世界坐标中的机器人位置，R 为二维旋转矩阵。

```text
c = (a+b)/2 − n L/(2√α)            (x′, y′) = R(−β)(p−c)
θ′ = wrap(θ−β)                     v′ = v
V_face(z) = V₀(x′, y′, …, θ′) − L/2
```

Dubins 动力学对平面旋转和平移等变。把机器人和障碍同时变换到面坐标系，同一控制产生对应的局部轨迹。切向缩放则会改变运动学，代码没有把所有坐标按 L 做等比缩放。

#### 算一个 Burger 例子

设 a = (0,0) m，b = (0.20,0) m，n = (0,1)。换算后 L = 2，β = 0。物理厚度约 4.47 cm，中心 c = (0.10, −0.02236) m。若车位于 (0.10, 0.08) m，朝下行驶，查询点为 (0, 1.0236, −π/2)，最后从 V₀ 查值中减 1。

当前表插值得 V₀ ≈ 0.82156，因此 V_face ≈ −0.17844，对应 margin ≈ −3.99 mm。尽管车距面仍有 8 cm，固定前进速度和最小转弯半径让这个朝向的状态落入 BRT。

**控制用的 margin**　对 linear encoding，先用 V 除以 max(1,√α)，再乘以模型长度单位得到米。该归一化来自同朝向、同速度下的平移 Lipschitz 界。它描述运动状态相关的余量，不能直接当成传感器测得的障碍距离。

#### 从值函数得到避障方向

使用最大化 Hamiltonian 的约定，H(z,p) = maxᵤ p·f(z,u)。Burger 的转向项是 pθ ω，因而避障时 ω 取角速度上限乘以 pθ 的符号。两种 QBot 还要看 pv 决定加速度方向，速度饱和由模型处理。查询代码在梯度为零时取正上限。HJ-CBF 则直接评估候选动作的下一状态。

<a id="primitive-boundary"></a>

### 02.6　Primitive 查询边界与 extension

离线 V₀ 在有限计算域内求解，即使域内已经满足停止条件，也不意味着跨出查询可靠域时的切换一定连续。可靠域外的下界、长面适配以及插值属于额外的 query rule，和内部 PDE 的收敛是不同问题。

当前 A 的 M4/M5 都启用 `primitive_extension`，用 query continuation 减少可靠域切换的突变。它没有在域外重新求解 PDE，也没有把 approximate primitive 变成完整物理 BRT。Local window 的独立边界处理见[第 04.6 节](#window-boundary)，两种 boundary 不应混为一谈。

---

<a id="online-detection"></a>

## 03　Online detection — 从 LiDAR 到 primitive approximation

<a id="detection-pipeline"></a>

### 03.1　从 LiDAR 到 occupancy、contour 与 faces

传感器读数先通过位姿变换落入世界坐标。机器人中心为 p，LiDAR 原点为 p + R(θ) offset。Burger 的传感器在轮轴后方 3.2 cm，两种 QBot 在车体原点前方 22.1 cm。仿真直接使用已知位姿。ROS 适配层按每帧扫描时间戳插值 odometry。

#### 由扫描累积 occupancy grid

每束射线经过的格子累加 passes，量程内击中的终点格累加 hits。同一格每帧最多更新一次，hit 优先。未观察过的格子为 UNKNOWN。其余格子在 hits/(hits+passes) ≥ 0.2 时为 OCCUPIED，否则为 FREE。已有命中证据的格子，射线必须经过距中心 0.3 格以内才算 pass，以减少擦边影响。

![从栅格到物理面和 C-space 面](figures/detect_pipeline.png)

*从左向右依次为占据栅格、稠密轮廓、简化线段和外包面。黑色为命中，灰色为未知。末图红色是 physical face，黑色点划线是加机器人半径后的 C-space face，蓝色虚线为示例物体的真实轮廓。*

#### 由栅格产生可用于 HJ 的几何

1. **连通分量**　把占据掩模膨胀一格以连接小断点，做 8 邻域标记，再保留原有占据格。相近物体可能被合并。
2. **轮廓与标签**　对 FREE 掩模做 marching squares，提取 0.5 等值线。根据背后最近的非自由格分成 obstacle 与 frontier。相同障碍之间不超过 4 个轮廓点的短缺口可桥接。
3. **拟合与外包**　主实验的 Douglas–Peucker 容差为 1.5 格。恢复截角，合并小于 20° 且误差合格的浅弯。沿自由侧法向把拟合线推至覆盖分配给它的轮廓点，再加 offset。相邻直线求交，开放端点按半径延伸。
4. **分开使用**　offset = 0 得到物理估计，offset = r 得到用于 HJ 的 C-space 面。frontier 则来自按 footprint 收缩后的已知自由区域边界。不能对已膨胀的面再次加车体半径。

**跟踪**　ObstacleTracker 按共享占据格维持 ID，记录 new、updated、merged、split、removed。每帧检测到的面长与朝向都可变化。是否复用局部解还要比较窗口内的实际面段，不能只依赖 ID。

**当前 A 设置**　Burger 与 forward-only QBot 都保留 1.5 cells 的拟合容差并启用 `short_face_support`。对应 3 / 6 cm 的差别来自 map resolution。早期 normal-QBot 的全局 4 cm 与 6 cm + support 对照见第 03.4、07.9 节。

### 03.2　Unknown policy、footprint offset 与 inward approximation

Online 初始不知道障碍位置。LiDAR ray casting 更新同一张累积 occupancy map，MPPI 和 HJ 读取这张地图的不同派生表示。

- MPPI 对 unknown 采用 optimistic / free 处理，避免没有观测到远处目标时无法规划。
- HJ 使用 `unknown="occupied"`，free / unknown frontier 可进入 primitive 表示。
- `corner_frontier=false`，frontier 不进入 local PDE update 的 face 配对。
- Obstacle placement 为 `inward`、`cut=false`，启用 `short_face_support`。物理容差的 3 / 6 cm 差别来自 map resolution，规则都是 1.5 cells。

这组选择将 sensing range、observed geometry 和 dynamics 耦合在一起，不能单独用“有一个 HJ 值”宣称未知地图全局安全。

得到 C-space face 后，按第 02.5 节把有限线段变成 inward rectangle 并查询 `V_face`。最终安全场面对的是这一层 approximate geometry，不是 LiDAR 点集本身。Physical obstacle、occupancy cells、拟合 face 和 placed rectangle 应分别可视化，才能定位过保守或漏覆盖发生在哪一步。

### 03.3　Short-face support 的具体做法

算法适用于各 dynamics，以下 normal-QBot 历史诊断采用 4 cm map cells。候选保留 1.5 格的 Douglas–Peucker 容差和原始分段，仅对长 2 格至一个车体直径的弦检查局部轮廓。墙角点可同时为两条相邻边提供方向依据。

1. 在有序轮廓中寻找与弦方向相差不超过 20° 的最长连续直线段。它须覆盖至少 2 格，且达到弦长的一半。没有足够证据时保留原拟合。
2. 以该段方向重新投影两个端点和分配给这条边的轮廓点，保留切向范围，取最外法向支撑，再加完整 footprint 半径。若转向反转或交角绝对正弦小于 0.5，则放弃调整。
3. 沿用相邻面求交、自由端延长和 inward placement。算法不新增分段，也不冻结旧地图。车辆改变路线后，观测到的面数和求解次数仍会改变。

<a id="geometry-example"></a>

### 03.4　Fitting 误差如何封闭入口 — normal-QBot 080

**normal-QBot 080，通道宽 0.70 m。** 纯 MPPI 在 8.93 s 到达。M5 在入口附近停留到 100 s，末段距目标约 2.01 m。整个 M5 行程没有出现严格 CBF 无解。

![normal-QBot 080 轨迹与控制记录](figures/study_qbot_080.png)

*左图蓝点是起点，星号为目标，橙圈是 M5 终点处的 footprint。右上图水平点线对应 0.20 m 目标半径。右下图对比同一条 M5 轨迹上的 MPPI 提议和两子步执行加速度的均值。*

#### 最后一帧，真实几何与模型看到了什么

normal-QBot 半径为 0.285 m。真实两壁相距 0.70 m，车体中心对准入口时每边余 65 mm。末帧拟合并膨胀后，上侧边界为 y = 0.055 m，下侧一段斜面从 (−0.339, 0.087) 延伸至 (0.436, −0.172) m。两者在入口附近相交。下图右侧固定 x = 0、θ = 0、v = 0，去掉 frontier 与局部窗口，仅查障碍物 primitives。

![normal-QBot 080 入口几何与静止状态的 margin](figures/study_qbot_geometry.png)

*左图虚线为真实墙面按圆形 footprint 做的精确偏移，实线为拟合的 C-space 面。右图检查 y = −65 至 +65 mm 共 131 点。真实中心间距为 +65 mm，模型中心 h 为 −13.11 mm，采样中的最大 h 仍为 −3.74 mm。这是末帧固定切片，未穷举所有朝向、速度和历史地图。*

**定位结果**　固定同一张末帧地图，仅调整墙面拟合，入口就重新出现了连续正值区域。下面对照三组拟合，区分几何表示与后续控制的影响。

#### 同一张扫描地图，三种拟合

**normal-QBot test 080，99.9 s。** 下墙的真实顶边为 y = −0.35 m，4 cm 栅格上的轮廓约为 −0.34 m。默认拟合将水平顶边和绕到背后的一段短边合成 −18.4° 的斜线。支撑线外移并求交后，下墙近端升到 +0.087 m，超过上墙边界 +0.055 m。相邻长面也随交点延伸，挡住了入口。

![相同地图下三种拟合的 C-space 矩形](figures/study_gap_three.png)

*实线是膨胀后的面，阴影是 inward 矩形。横向虚线标出 x = 0 处真实车体中心的上下限，竖向点线为测量截面。图中沿用原 M5 的观测历史，仅切换末帧的几何拟合。*

#### 哪一步吃掉了余量

真实通道宽 700 mm，减去直径 570 mm 后有 130 mm。按圆盘到 occupied 方格的距离筛选，剩余跨度为 108 mm。改为到未膨胀拟合线段的距离，剩 82 mm。默认方角膨胀与矩形放置后变为 0。只关闭短面最小长度扩展，结果仍为 0。

| 拟合方式       | 障碍面数 |     中心 h | 连续可用跨度 |
| -------------- | -------: | ---------: | -----------: |
| 默认 6 cm      |        8 | −13.11 mm |         0 mm |
| 全局 4 cm      |        9 |  +30.50 mm |        95 mm |
| 6 cm + support |        8 |  +25.48 mm |       108 mm |

*只查障碍物 primitives，去掉 frontier 与 local update。固定 θ = v = 0，沿 y 每 1 mm 采样一次，在真实喉部区间内取 h > 0 的最长连续段首尾距离。h 是归一化余量，不能直接当作真实间距。*

**其他案例**　在 19 个 gaps 超时中，8 个在 x = −0.30 m 与 0 m 两处的连续跨度都为零，均来自 0.70 m 通道。21 个成功对照均有开口，但其中没有同样窄的通道。092 在 x = 0 有孤立正值，连续跨度仍为零。

> **解释范围**　开口恢复代表这个切片允许部分状态。能否从实际初态穿过入口，还取决于速度、朝向、后续观测与控制决策。

### 03.5　固定 state 区分 geometry update 与 window update

比较两张地图时，统一使用同一状态 xₖ。下图取无噪声开发集、全局 4 cm 两次具体决策。蓝色与绿色均包含 frontier，橙色再加入当时可用的 local update。

![024 和 017 的固定状态 HJ margin](figures/study_map_sign.png)

*024 在 9.4 s 换到新地图后，限制面从上墙切换为下墙，真实间距仍有 83.4 mm。017 在 8.9 s 两帧原始值相同，修复窗口参与查询后才变负。该差值无法确定窗口何时发布。*

**raw_loss** 记录 prior_raw_mm ≥ 0 且 raw_mm < 0。**full_loss** 用 prior_full_mm 与 h_mm 做同样判断。每段轨迹首拍没有前值。两种计数都独立于严格 CBF 无解子步数。

> **为什么要固定状态**　直接用相邻时刻记录的 h 相减，会把机器人运动、地图变化与窗口更新混在一起。这里先固定 xₖ，再比较前后两套场景。

这里是误差定位方法。三种 fitting 的完整闭环样本、带噪结果、计算代价及复现命令归入[第 07.9–07.10 节](#historical-fitting)，不把单帧开口恢复直接当成导航成功率。

---

<a id="local-update"></a>

## 04　Leaking corner issue 与 online local update

当前实现的完整说明见 [Candidate corners / local windows](46_candidate_windows.md)：几何配对、grouping、window/seed/query 三种范围、初始化与冻结节点、PDE stencil、queue stopping，以及 Burger A09 / forward-only QBot A04/A05/A06 的实际 windows。当前优先级是冻结 detected geometry，隔离 local update 本身的误差；`queue empty` 不等于全窗 residual 达标。

### 04.1　为什么 primitive minimum 会产生 leaking corner

固定初始状态 z 和时域 T，记 Jᵢ(u) 为同一控制序列 u 在第 i 个面上的全程最小几何值。逐面计算可以给每个面选不同的 u，但机器人最终只能执行一条轨迹。对理想、相同时域的避障问题，有以下关系。

```text
V_joint(z) = maxᵤ minᵢ Jᵢ(u)   ≤   minᵢ maxᵤ Jᵢ(u) = U(z)
```

对任意 u，最小的 Jᵢ(u) 都不会超过右侧，取最大值之后不等式仍成立。两个控制“左、右”若对面 A 的得分为 (+1,−1)，对面 B 为 (−1,+1)，则 U = +1，联合值为 −1。这说明修复为何要寻找 U 过高的区域。局部 stationary solve 的有限窗口、种子和停止条件仍需独立验证，不能从这个不等式推出与全域解相等。

<a id="experiment-a-repair"></a>

### 04.2　Corner detection、window grouping 与任务选择

[SceneFilter](../nav_core/nav_core/safety/scene.py) 对有限 face segment 做几何配对。端点相连、线段相交或最短距离不超过 0.3 model units 的面都可能进入候选，物理距离分别为 Burger 3 cm、forward-only QBot 48 cm。这个规则也会接受部分 convex corner 和相邻平行边，**candidate corner 不等于已经证明有 leaking**。

| 步骤                      | 当前行为                                                          | 对计算量或解释的影响                                             |
| ------------------------- | ----------------------------------------------------------------- | ---------------------------------------------------------------- |
| 空间筛选                  | 跳过离当前机器人过远、超出 primitive reach 和窗口范围的候选       | 不对整张地图所有角同时求解                                       |
| Burger`cover`           | 按候选顺序，将位于既有 group 覆盖范围内的 pair 合入，中心按组更新 | 采用较简单的空间覆盖合并                                         |
| forward-only QBot`cost` | 按合并能节约的 XY grid nodes 选择合并，限制最大窗口尺度           | 减少多个大 4D 窗口的重复覆盖，但单个合并窗口仍可能变大           |
| 复用                      | 比较 slot 附近的几何，容许约 1.5 map cells 的 face 差异           | 可复用适用的旧窗口，不在每一帧都重新求解                         |
| 在途任务                  | 一个 slot 已有 pending job 时不会每次 scan 都再开一个             | 延迟会影响后续任务数量，sync 与 delayed 的 solve counts 不必相同 |
| 发布顺序                  | 单 worker、`corner_queue="fifo"`                                | 本批没有使用 nearest-first 或 deadline-aware scheduling          |

多 corner 的 **grouping** 决定一份 PDE 解包含哪些几何，**queue** 决定不同 job 的先后。两者不是同一个参数。等待时，如果匹配的 slot 已有发布过的 window，当前实现仍可返回这个旧 window，即使它已被标记为 stale。查询还受 window 的空间有效域 / extension 规则约束。这不等价于旧解已经针对新几何重新验证。没有可查询窗口时使用 primitive-only field。发布后也不意味着当前状态一定落入窗口，更不意味着最终 action 已改变。

#### Grouping 的计算规则

**Burger · cover**　按面段对的枚举次序处理。若某点距已有组中心不超过 R/2，就加入首个满足条件的组并更新均值中心。找不到时新建一组。

**两种 QBot · cost**　先让每个角独占一组。以包围盒中心为新中心，半宽取 H 与“包围盒最大半跨度 + R/2 + edge”的较大值。每次合并最节省平面网格点的两个组，最大半宽 2H，直到没有正收益。代价为 `(2 ceil(half/dx) + 1)²`。

上式 `H = sizing_reach + extra`，`R = H − edge`，`half` 是候选合并窗口的半宽。当前 A 使用这套规则，下一节区分三种 dynamics 的实际范围。

### 04.3　Dynamics 决定的 seed reach、window size 与 padding

| 范围                         | Burger                   | forward-only QBot        | 含义                                                     |
| ---------------------------- | ------------------------ | ------------------------ | -------------------------------------------------------- |
| LiDAR range                  | 0.8 m                    | 2 m                      | 当前能直接观测多远                                       |
| V₀ look-back horizon        | 2 s                      | 3.2 s                    | 离线 reachability 的时间范围                             |
| Local PDE seed reach         | 2 model units = 0.2 m    | 1.6 model units = 2.56 m | 初始活跃区的动力学传播范围，后续 active set 可以向外传播 |
| Base solve window half-width | 3.5 model units = 0.35 m | 1.6 model units = 2.56 m | 有限 PDE 的空间边界，分组后可以更大                      |

Burger 的边缘 inset 为 1.2 model units，约 0.12 m。forward-only QBot 为 0.6 model units，约 0.96 m。基础 usable half-width 因而分别为 0.23 m 和 1.6 m。forward-only QBot 的窗口 sizing 与 seed reach 特别容易混淆。当前模型 `v_min=0.125`、`v_max=1`、`a_max=1.25`、`T=1.6`，最大制动至速度下界需要 0.7 model time，随后仍以正速度继续前进。

```text
d_brake_horizon = 1×0.7 − 0.5×1.25×0.7² + 0.125×(1.6−0.7)
                = 0.50625 model length
sizing_reach = ceil(1.5 × d_brake_horizon / 0.05) × 0.05 = 0.8
base_half = sizing_reach + extra_padding = 0.8 + 0.8 = 1.6
seed_reach = V₀.reach = 1.6
```

两个 0.8 分别是 sizing heuristic 与 padding，**seed reach 仍使用完整 V₀ reach 1.6**。本例 base half 和 seed reach 恰好数值相同，不代表定义相同。Grouping 最多允许 base half 的两倍，实际 grid 又按间隔向外取整。Window sizing 的动力学启发式不等于无限时域的安全证明。

Burger 的 local grid 空间步长为 0.1 model units，即 1 cm，30 个 headings。forward-only QBot 为 0.05 model units，即 8 cm，11 档速度和 30 个 headings。后者的边界尺寸、速度维和传播范围都会放大计算量。不能只比较 job 数，或把总求解时间除以所有控制周期后称为单窗 latency。

normal-QBot 的历史 sizing 使用制动距离启发式，model reach 为 0.6，加 extra 0.8，base half 为 1.4 model units，即 2.24 m，扣除 edge 后 usable half 为 1.28 m。其历史 seed reach 为 0.6 model units，即 0.96 m。forward-only QBot 改用完整 V₀ reach 作 seed，不能沿用 normal-QBot 能停至零的推导。这里 seed reach、padding、usable inset 与 LiDAR range 是四类不同设置。

### 04.4　Fresh U、active-set warm start 与 stationary PDE

每次新任务查询当前几何的 `U_raw = min_i V_i`，再以 `W0 = min(U_raw, ell)` 初始化；terminal cap 必须在 frozen nodes 和 4D derivative bounds 之前执行。`corner_warm="active_set"` 不把旧几何 value field 写进新问题，只利用旧 active set 排优先级，同时保留完整的新 seed queue。

这一步恢复 `W0<=ell`，但不证明 interpolated `U_raw` 原先满足 `J<=U_raw`，也不解决有限 window、seed coverage 和 numerical error。Burger A09 / forward-only QBot A04/A06 的 positive frozen obstacle nodes 从 `31 / 483 / 135` 降为 `0 / 0 / 0`；对应 physical-reference misses 为 `196→193 / 378→371 / 102→102`。A05 为 `320→319`。这些是新 snapshot diagnostics，不替换下文原 ideal A1 汇总；定义、A15 negative control 与复现见 [47](47_deployment_correctness.md)。

Seed 位于 corner 的动力学范围内，结合两个 face 的 terminal 值接近程度定位相互作用区域，再对 heading / speed 和邻居进行激活。当前实现使用 first-order Lax–Friedrichs stencil、float32 和 Jacobi sweep。每轮读取上一轮的 V，完成后统一提交。

```text
V_new = min(V_old, terminal, V_old + dt_pde * H_num(V_old))
|V_new − V_old| > 1e−4 → 重新激活相关节点与邻居
```

Placed rectangles 内部节点和外侧两层 XY 边界冻结，局部解通过数值更新向 seed 外传播。Burger sweep cap 为 2,000，forward-only QBot 为 8,000，所有 reactivation passes 共用该 cap。历史 `converged=True` 只表示 active queue 清空；当前必须通过全窗 unfrozen downward residual 检查。未达标且 budget 尚有余量时重新激活所有 `r>tol` nodes；closure 阶段仅提交超过 activation tolerance 的 proposal，并激活邻居，避免小写入造成遗漏。`queue_empty`、`stop_reason`、residual 和 scan cost 单列记录，见 [48](48_stopping_reactivation.md)。上面的公式表示每次 proposal，不意味着 closure 必须写回每个 sub-tolerance proposal。

这里 **global CFL** 指同一个局部网格内使用统一稳定的 pseudo-time step，不指全地图 global HJ。Local CFL 暂未进入这组默认实验。Packed backend 也保留 global CFL，区别见[第 06.7 节](#experiment-a-speed)。

#### Global CFL 的步长

**CFL = Courant–Friedrichs–Lewy condition（数值稳定性条件）**，根据 grid spacing 与最大传播速度限制显式更新的步长。直观上，一次更新不能让信息传播超过当前 stencil 能表达的范围。例如一维网格间距 0.05 m、传播速度 1 m/s、CFL factor 0.8 时，步长为 0.04 s；多维 HJ 要把各 state 方向的传播率相加，不能直接沿用这个一维值。以下为 model units，Δτ 是 PDE pseudo-time，不推进机器人时钟。两种四维 dynamics 的速度间隔 Δv 不同，数值步长不能直接照抄。

```text
3D   Δτ = 0.8 / (v/Δx + v/Δy + ωmax/Δθ)
4D   Δτ = 0.8 / (|v|max/Δx + |v|max/Δy + amax/Δv + ωmax/Δθ)
seed band: |ℓ_i − ℓ_j| < 1.5 √α Δx
```

这里 0.8 是无量纲 CFL factor，不是 0.8 s。**Global CFL** 在同一个 local window 内共用一个保守步长；**Local CFL** 允许不同 state nodes 使用不同的稳定步长。它们都不表示全地图求解，也不决定 sync / asynchronous 的执行方式。CFL 控制数值更新的稳定性，不是闭环避障的 safety guarantee。

normal-QBot 历史批次的 sweep cap 为 2,000，forward-only QBot 当前为 8,000。Seed band 是 face-interaction 选点条件，`tol=1e−4` 是 solver 停止阈值，二者都不是额外的 CBF safety margin。

![Burger 009 局部值切片](figures/repair_slice.png)

*Burger 009 首帧的第一个窗口。横纵轴为 x、y（m），色标为线性值折算的 margin（mm），显示上限 30 mm。B、C 中虚线为原零水平集，实线为修复后零水平集，点框内可查询。C 只显示框内降幅。选取可查询区域符号改变最多的朝向 −36°，共 293 个节点从正值变为非正值。该切片用于说明机制，非平均效果。*

### 04.5　缓存、FIFO 与 sync / delayed / thread publication

| Mode        | 仿真 / 计算方式                                              | 能回答什么                               |
| ----------- | ------------------------------------------------------------ | ---------------------------------------- |
| `sync`    | 调用方阻塞，仿真时间暂停，当前 scan 的修复立即供当前决策使用 | 去掉 publication delay 后闭环如何变化    |
| `delayed` | 程序先求解，再按虚拟 FIFO 完成时刻发布                       | 可重复的模型延迟下闭环如何变化           |
| `thread`  | 一个真实后台 worker 求解，主控制循环周期性轮询已完成结果     | 当前硬件和负载下，指令响应和发布是否及时 |

Synchronous 不表示“不同 process 并行求解所以更快”。Batch workers 并行的是不同 episode，Numba threads 并行的是一次 solve 内的工作，background thread 改变的是调用方是否等待。原 A2 已用了 Numba，每个 episode 只用 1 个 Numba thread。

#### 缓存、重算和等待

每个控制周期开始处理窗口时，先把已到期且仍有对应 slot 的任务结果发布。新窗口匹配最近的未占用旧 slot，要求中心最大坐标偏移不超过可查询半宽的一半。比较裁剪到窗口内的新旧面段，变化在 1.5 个地图格内可复用。

若缓存不够新且没有在途任务，就提交一次求解。等待时沿用上一个已发布窗口，没有旧窗口则只查 primitive。过期任务可能失去匹配的 slot。任务到期后也要等下一次场景刷新，不能把 `ready_s` 当成实际控制器读取时间。

#### 单 worker 的 FIFO 模型

```text
begin = max(submit, previous_ready)       wait = begin − submit
service = a P + b N + c                  ready = begin + service
latency = ready − submit                 P = point updates, N = grid nodes
```

P 允许同一节点跨轮重复计数，N 是窗口全部状态格数。以秒为单位的系数 (a,b,c) 为 Burger (6.02e−8, 8.63e−8, 0.0069)，四维模型 (3.32e−8, 4.28e−7, 0.029)。四维系数来自 normal-QBot 的历史拟合，原 A2 的 forward-only QBot 沿用它，尚未针对 Packed 重标定。这种固定模型使 batch 机器负载不直接改变模拟的可用时序。

![Burger 000 四个窗口的排队时序](figures/repair_fifo.png)

*Burger 000，M5 的前四个任务。橙点是提交，灰色是排队，绿色是模型服务时间。图中使用内部 FIFO 时钟，首次决策 t = 0 对应 tick 1，即 0.2 s。比较经过时间时应相减。*

#### 一个完整的等待过程

前三个窗口同在 0.2 s 提交。第一个网格有 151,230 个状态节点，经历 5,518,171 次点更新，模型求解耗时 352 ms。第二和第三个任务需要排队。第四个任务在 0.4 s 提交，到 1.284 s 才能开始，约 1.636 s 到期，提交至到期约 1.236 s。由此可见，只统计单次求解时间会遗漏机器人等待旧窗口的时间。

等待中的旧 slot 可以返回 stale window，实际使用受查询规则限制。`active_set` 保留新初值，只解决新求解的初始化，不会自动让已经发布的旧几何变成新几何的 certificate。

<a id="window-boundary"></a>

### 04.6　Local window boundary 与 query extension

Local update window 是有限计算域。历史 hard cutoff 在 usable boundary 内查询修复值，跨出去立即退回 primitive field，即使两个场各自平滑，也可能出现切换跳变。Padding 是扩大计算区域，让边界影响尽量远离实际查询区域；它会增加 grid nodes，不能自动等价于全域解。

当前 A 的 M5 启用 `window_extension`，在查询层延续局部更新，减少 abrupt cutoff。M4/M5 共用的 `primitive_extension` 处理的是另一处 V₀ 查询边界，见第 02.6 节。两者都是 continuation，不能解释为延伸区域也经过 PDE 求解。

对同一个 state 和同一 primitive scene，M5 对可用修复与 primitive margin 取 min，所以不会提高这个位置的 h。两条闭环轨迹分叉后，state、地图、nominal proposal 和后续 windows 都会变化，因而无法推出 M5 的 collision count 必定更少。早期 boundary 与 fitting 回归的实验记录见 [window boundary](31_window_boundary.md)、[primitive feasibility](32_primitive_feasibility.md)及[repair regressions](33_repair_regressions.md)。

### 04.7　观测、提交、可用、查询和动作改变的事件定义

| 字段 / 事件                        | 定义                                                |
| ---------------------------------- | --------------------------------------------------- |
| `t_detection` / corner detection | 首次观测到障碍 / 首次识别 candidate corner          |
| `t_update_submitted`             | 向 FIFO 提交目标区域任务                            |
| `t_update_ready`                 | 目标任务按模型预计完成，不保证 episode 结束前能用到 |
| `t_update_used`                  | 对当前状态或某个候选首次查询到目标 window 的有限值  |
| `t_any_update_used`              | 任意 window 首次被查询到有限值，未必是目标 L 的窗口 |
| `t_lower_h`                      | 相同当前状态下，M5 的 h 首次低于 M4                 |
| `t_action_change`                | 在 M4/M5 共同轨迹上，执行控制首次不同               |
| `t_first_intervention`           | Filter 首次修改自己的 nominal，不要求 M4 与 M5 不同 |
| `t_first_infeasible`             | 首次有 strict CBF substep 没有通过的候选            |
| `t_physical_trap`                | 离线真实几何判据首次确认无法通过所检查的前进截面    |

统计中的 target pair 要在 focus 周围 `0.5 × scene scale` 米以内，接近 corner 区域的阈值为 `0.75 × scale` 米。所有仿真时间以 plant `t=0` 为原点。Margin / action 配对只比较首次动作分叉前的共同状态和 nominal proposal，分叉后各自的地图和窗口请求都会改变。

Physical trap 使用真实地图上的最大转向 / 制动弧约束作离线 witness。Joint witness 还检查单个障碍各自仍有避让路径。**第一次找到 witness 可能晚于真实的失去可行性时刻，没有 witness 也不能判定安全。** 它帮助区分单面问题与联合障碍问题，没有参与 online filter。

### 04.8　计算优化 — global CFL、Local CFL、halo 与 Packed

以下为开发实验，与第 07.6 节独立测试集分开。历史 value warm start 取新 U 和旧 V 的较小值。拟合面偏移或窗口换域后，旧解中的低值可能失效，而只能向下更新的迭代无法恢复它。active_set 保留新 U 与完整初始种子，仅调整第一轮次序。因此不能期待仅靠排序显著减少节点数。

| 方法               | 观测                                                | 当前选择         |
| ------------------ | --------------------------------------------------- | ---------------- |
| Global CFL         | 22 个 normal-QBot 历史窗口共约 7.52 亿次点更新      | 作为离散参考     |
| Local CFL          | 约 3.68 亿次，耗时 41.02 → 23.60 s，6 个负值变非负 | 保留为实验选项   |
| 缩小 halo          | 外围保留 4 / 8 格时分别有 23 / 5 个负值变非负       | 保留完整 padding |
| Nearest / deadline | 每车 30 个开发案例，三种顺序的到达数相同            | 独立测试用 FIFO  |

*符号变化相对有限精度的参考解统计，不能把每个变化都解释成真实碰撞。Local CFL 给不同状态使用不同的伪时间步，有限容差下可能改变活动节点和最终符号。*

#### Packed backend

实验性 [corner_packed.py](../fast-brt/fast_brt/corner_packed.py)在每个 `(x,y,v)` 上用 bit mask 表示活跃 heading，按组传播邻居，减少队列管理开销。仍使用原 4D scalar stencil、上一轮 V、Jacobi 提交屏障、global CFL、相同 active set 传播规则和停止条件。它**没有减少 PDE point updates**。

其离散等价性可按 sweep 归纳理解。初始 mask 表示相同的未冻结 active nodes，每个节点读取相同旧值并执行相同更新，提交后按相同容差取 changed nodes 与邻居的并集，heading 邻居周期连接。这个理由只针对当前离散求解器，不把 numerical solution 变成精确 HJ 解。

Packed 目前仅支持 4D、C-contiguous 数组、冻结 XY 边界和不超过 32 个 heading。Local grid 的 30 headings 满足条件，不能把 offline V₀ 的 36 headings 与它混淆。`auto` 默认仍保持原 backend，Packed 是 opt-in，未启用 Local CFL。

Packed 的同窗口实测和真实后台 closed-loop pilot 归入[第 06.7 节](#experiment-a-speed)。

### 04.9　CBF feasibility warning

以下预警基于当前有限候选 CBF，定义见第 05.3 节。历史提前量统计来自开发集，不是当前 A2 的另一次全量成功率。

每个子步计算 best slack = maxᵤ h(next) − (1−γ) h(now)。若它为负，当前候选集无解。若它非负但所有候选都使 h 降低，则标记 forced drop。另用过去 0.3 s 的余量下降率估计 η = h / 下降率，η ≤ 1 s 时预警。开发数据中，132 段无解事件有 104 段提前收到预警，命中时提前量中位数 0.6 s。误报仍多，预警只记录。

---

<a id="navigation-process"></a>

## 05　Offline → online process

### 05.1　完整 flow graph

下面的图以当前 A 的 M5 为例。上半部只在离线计算 matching V₀，下面闭环每个 control period 运行。分支表示数据依赖，实际调用顺序是 scan / mapping → nominal proposal → safety hook 中的 geometry / update / CBF → plant。

![从 matching V₀ 的离线计算到 LiDAR、nominal、local update 和执行反馈的完整流程](figures/project_pipeline_update.png)

*蓝色为离线 V₀ 计算和复用，绿色为在线 perception / control，橙色为 M5 的 local update worker。虚线表示跨周期反馈或按 publication mode 发布。MPPI 和 HJ 共享 occupancy map，unknown policy 不同。M0 跳过 filter，M4 不提交 local update jobs，M5 使用可查询的已发布 local update。图的 [SVG 版本](figures/project_pipeline_update.svg)可用于放大和讨论。*

Ground-truth map 只用于 simulator 生成 LiDAR、physical collision evaluation 和 offline scenario acceptance。它不直接送入 nominal planner 或 HJ scene。图中 physical plant 在本地是 simulator，在 ROS2 / Gazebo 中由相应机器人接口替代。

### 05.2　Nominal controller 与 MPPI warm start

| Controller     | 如何给出 nominal proposal                                            | 为什么放进 A                                                  |
| -------------- | -------------------------------------------------------------------- | ------------------------------------------------------------- |
| `pursuit`    | 直接追踪目标方向，按 dynamics 生成控制，不做 MPPI 障碍轨迹搜索       | 让 safety filter 承担主要的局部避障任务                       |
| `local_mppi` | MPPI sampling 中使用累积地图的障碍代价和 Euclidean goal distance     | 保留局部避障能力，但不依靠 geodesic cost-to-go 提前绕开整个 L |
| `mppi`       | 相同 sampling 和障碍代价，目标项使用累积地图上的 geodesic cost-to-go | 代表较完整的通用导航 nominal，也观察收益是否已被 planner 饱和 |

两个 MPPI 都从**真实当前状态**重新 rollout，warm start 是上一轮 nominal plan 向前 shift 后的剩余控制序列。没有 `D` / `D_mean` executed-action feedback。`local_mppi` 不是把 HJ 放进 cost，也不是 DualGuard。HJ-CBF 始终在 proposal 产生后工作。

#### 当前 MPPI proposal 如何产生

MPPI 采样 256 条、每条 30 步、步长 0.1 s，保留上一条计划作为样本。令 J 为沿途距离、障碍惩罚与终点代价之和。权重正比于 `exp(−(J−Jmin)/0.05)`，加权控制序列的第一项就是提议。扰动系数 σ 为 0.6，障碍代价尺度分别为 3 cm 和 8 cm。

下一轮初始 state 来自实际已执行的运动，但 shifted warm start 仍来自上一轮 nominal 控制序列。`D` / `D_mean` 是不同的 feedback ablation，当前 A 主比较未使用。

### 05.3　HJ-CBF 与 M0 / M4 / M5 的接口

| Method | 执行链                             | 当前 A 的差别                                                                 |
| ------ | ---------------------------------- | ----------------------------------------------------------------------------- |
| M0     | nominal → bounded action → plant | 无 safety filter                                                              |
| M4     | nominal → strict HJ-CBF → plant  | 使用 primitive field，启用`primitive_extension`                             |
| M5     | nominal → strict HJ-CBF → plant  | 相同 M4 设置，加 local update 与`window_extension`，原始 A2 为 delayed FIFO |

HJ-CBF 采用 `gamma=0.2`、额外 `margin=0`，每个 50 ms substep 评估候选 successor。候选控制包含 nominal 和离散网格，转向 9 档，4D 加速度 5 档。当前实现是有限候选筛选，不是连续控制空间上的精确 CBF-QP。

```text
h(z_next) ≥ (1 − gamma) h(z_current)
feasible candidates → 选与 nominal 最接近者
没有 feasible candidate → 选下一步 margin 最大者，并记录 cbf_infeasible
```

本批没有 `hj_backup`、Relaxed CBF、warning-triggered emergency、executed-action feedback 或额外 `epsilon`。`epsilon=adaptive` 仍是保留的研究想法。没有候选通过只能证明**当前离散候选集合**对这次约束无解，也不能把选出的最大 margin 动作称为有保证的安全 fallback。

当前 A 的同一 dynamics、同一 nominal 下，M4/M5 共用 CBF 与 geometry 设置。区别是 local update 和相关 window query，具体冻结参数见[第 06.3 节](#experiment-a-settings)。历史 M1、M2/M3、M6/M7 和 B_hj 的定义随 seed 42 实验保留在第 07.5 节。

### 05.4　代码路径、数据所有权与执行反馈

| 阶段                  | 输入 → 输出                                                     | 实现入口                                               |
| --------------------- | ---------------------------------------------------------------- | ------------------------------------------------------ |
| Offline primitive     | dynamics + grid + terminal + horizon → primitive V₀            | `fast-brt` offline solver / export-v0                |
| Mapping               | scan + timestamped pose + sensor offset → accumulated occupancy | `nav_core/mapping/occupancy.py`                      |
| Detection / placement | occupancy → physical / C-space faces → primitive instances V_i | `nav_core/mapping/obstacles.py`、`safety/scene.py` |
| Nominal               | actual state + XY goal + occupancy →`u_nom`                   | `nav_core/nominal/mppi.py` / pursuit                 |
| Local update          | current faces + slot history → pending / published window       | `safety/scene.py`、`fast_brt/corner.py`            |
| HJ-CBF                | `u_nom` + current state + current HJ scene → substep controls | `safety/cbf_filter.py`                               |
| Plant / next scan     | bounded controls → next actual state → next observation        | `nav_core/sim/loop.py` 或 ROS2 adapter               |

控制用的 state / action 在接口处转换 physical / model units，不能把 meter 与 model length 混在一起。日志分别保留 nominal、executed substep controls、geometry、window 事件和 physical outcome，才可以分析 planner–filter conflict。一个控制周期中多个 CBF substeps 使用构建好的同一 scene，下一次 scan 才刷新观测与发布状态。

现有共享地图图保留作更紧凑的在线数据流说明。

![单周期的共享地图和 nominal/filter 两条数据路径](figures/study_nav_pipeline.png)

*该图展示数据依赖，不表示 nominal 和 safety hook 一定同时执行。完整 offline / online feedback 以上方总图为准。*

<a id="gazebo-interface"></a>

### 05.5　ROS2 / Gazebo 接口与历史准备记录

本小节保留 normal-QBot 的早期 ROS2 / Gazebo 准备命令与 pilot，不代表已经完成 Gazebo 闭环。当前 forward-only QBot 的新实验不能直接用 `robot:=qbot` 替代。

#### 两个不同的时序问题

控制线程是否按时返回，以及新值场是否在需要它之前发布，需要分别测量。主实验在计算完成后按照模型时钟延迟开放结果。真实线程由操作系统调度，求解期间控制器可能长时间查询旧解。

开发阶段的 paced pilot 使用 normal-QBot 021、001、017 的前 10 s，各 100 个周期，开启真实线程和 priority 队列。Global CFL 下响应 p95 为 39.69 ms，最大 52.17 ms，300 个周期均满足 100 ms 期限。但其中 286 个周期在机器人所在区域有尚未更新的窗口。该 pilot 不含 ROS 传输、执行器和完整行程，不能等同于主实验 FIFO 的实时验证。

#### normal-QBot 的两组启动参数

按仓库 docs/14 准备 ROS 2 Humble、Gazebo Classic 和 V₀，编译并加载工作区。以下命令同时启动默认 qbot_arena 与导航节点。使用真实 thread 模式，记录窗口和控制周期。

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf unknown:=occupied primitives:=faces \
  corners:=true corner_grouping:=cost corner_queue:=fifo corner_mode:=thread \
  cbf_monitor:=true face_tol_cells:=1.5 short_face_support:=true \
  log_path:=$HOME/qbot_support.csv
```

对照组重新启动同一世界，设置 `face_tol_cells:=1.0 short_face_support:=false`，将日志改存为 `$HOME/qbot_tight.csv`。两次保持相同 spawn、goal 与传感器设置。默认值 `face_tol_cells:=0.0` 表示沿用 mapping 的默认容差。

#### 如何读 ROS 日志

| 检查项         | 读取方式                                                                    |
| -------------- | --------------------------------------------------------------------------- |
| 观测与位姿     | /scan 与 /odom 按时间对齐，应用 LiDAR offset。检查 scan_age。               |
| 控制时限       | 用相邻 t 和 /cmd_vel 时间戳看控制周期。decide_s 不含发布后的诊断。          |
| 地图突变       | 固定 xₖ 比较 prior_raw_mm 与 raw_mm，再比较 prior_full_mm 与 h_mm。        |
| CBF 与任务进度 | cbf_infeasible 是当拍无解子步数。结合 v、a_nom、a 和目标距离判断停滞。      |
| 窗口可用性     | 对照 corner_windows、corner_stale_here 与位姿。逐窗口首次读取仍需单独采集。 |

> **历史验证记录**　该阶段记录为 161 项本地测试通过，含 ROS 节点的模拟接口测试。尚未运行真实 ROS 2 + Gazebo 闭环。首轮优先核对几何、扫描延迟与异步修复，暂不修改 γ 和控制候选集。

---

<a id="experiment-a-design"></a>

## 06　Experiments A — Safety filter effectiveness

* [ ] 06.1　研究问题、实验矩阵与当前结果摘要

研究主线是可重复使用的 2D primitive + online local HJ update，方法见第 02–05 节。A1 比较固定几何的 value fields，A2 比较未知地图 closed loop。A1 的 direct HJ 是数值参考，A2 的 M0 是 nominal-only controller，不能把二者当成同一个 ground truth。A 是机制导向的 stratified stress test，B 则研究多地图任务分布。

每种 dynamics 有 A01–A12 共 12 个 L-shaped 场景，加 A13–A16 共 4 个非 L 对照。A2 因而是 `16 cases × 3 controllers × 3 methods = 144 runs / dynamics`，Burger 和 forward-only QBot 合计 **288 runs**。先前讨论的“144 个”是每种 dynamics 的数量。A1 在同一批 32 个几何上比较三个 value fields，不另算成 288 次导航。

同一 dynamics 的同一 case 在所有方法间配对。不同 controller 共享场景，但不是新的独立地图样本。两种 dynamics 的同名 A06 使用不同尺寸、姿态和 seeds，不能跨 dynamics 做逐例成败归因。A 是机制导向的 stratified stress test，不能把 288 当成 288 个独立随机导航任务。

| 当前证据                         | 已完成的规模                                                | 主要结果                                                                                            | 结论边界                                                                                                      |
| -------------------------------- | ----------------------------------------------------------- | --------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------- |
| A1 · 固定几何数值比较           | 两种 dynamics，各 12 个 L-shaped 场景和 4 个非 L 对照       | 离散 state samples 的符号不一致数量（`miss`）：Burger 13,954 → 16，forward-only QBot 3,083 → 27 | `miss = count(mask AND V_method >= 0 AND V_reference < 0)`；ideal rectangle reference，同时存在额外保守区域 |
| A2 · 原始 closed loop           | 每种 dynamics 144 次，共 288 次，M5 使用 modeled FIFO delay | Burger 的 M4 → M5 挽回 14 次碰撞，forward-only QBot 没有改变终局，两者均无到达退化                 | 定向压力测试，不代表通用地图上的碰撞概率                                                                      |
| P0 · forward-only QBot 同步配对 | 12 个 L-shaped 场景 × 3 个 controller，共 36 次            | M5 碰撞由 delayed 的 22 次降为 sync 的 17 次                                                        | 去掉发布等待仍存在失败，sync 不是在线实时实验或闭环性能上界                                                   |
| P2 · 求解加速与真实后台 pilot   | 24 次同窗口求解，另有 A06 的 8 次 paced runs                | Packed + 4 threads 相对原单线程快 3.18–3.42 倍，A06 两次到达，908 个控制周期无 deadline miss       | 计算量不变，真实后台的闭环证据目前只有一个场景                                                                |
| P1 · Burger 失败诊断            | 原 delayed M5 的全部 11 次 L-shaped 碰撞                    | 事后选择满舵并持续 1.6 s 后，10 次到达                                                              | 使用真实地图和事后选定时机，只是机制诊断，不是在线方法成绩                                                    |

### 06.2　Frozen scenarios、stratified sampling 与 feasibility validation

[experiment_a.yaml](../nav_core/benchmarks/experiment_a.yaml) 设置 design seed 46。[生成器](../nav_core/benchmarks/a_scenarios.py)生成并保存[完整 manifest](../nav_core/benchmarks/scenarios/experiment_a.json)，在线运行直接读取它。

| 变量                       | 冻结的 A 设计                                                                                                                  |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| L 的开口角                 | 60–80°、80–100°、100–120° 三档，每档 4 个场景。每档内随机排列四个 5° 子区间再采样，避免 angle 与列变量单调绑定          |
| forward-only QBot 初速     | 四列分别从 0.10–0.275、0.275–0.45、0.45–0.625、0.625–0.80 m/s 分层随机采样                                                 |
| Burger 接近距离            | 恒速 0.1 m/s，四列改用 0.49–0.64、0.64–0.79、0.79–0.94、0.94–1.09 m 的距离分层                                             |
| forward-only QBot 接近距离 | 1.3–2.4 m 随机采样，不固定成低速近距离或高速远距离                                                                            |
| Heading                    | 朝向 corner 的 direct 偏移 0–10° 与 oblique 偏移 12–35° 交替安排，正负号按 group / column 交错设置，幅度在相应区间随机采样 |
| Start bearing / 全局旋转   | 起点在入口角平分线附近 ±4°，整个场景另作随机旋转                                                                             |
| 臂长与厚度                 | 未缩放臂长 0.8–1.2 m，厚度 0.10 m。Burger 乘 0.45，forward-only QBot 乘 1.0                                                   |
| Room                       | 未缩放 half-width 3 m，故 Burger 房间边长 2.7 m，forward-only QBot 6 m                                                         |
| Goal                       | 在障碍另一侧，未缩放距离 1.45–2.25 m、方向 ±5°，只约束 XY                                                                   |
| 非 L 对照                  | A13 单墙，A14 菱形凸障碍，A15 平行通道，A16 分离端点。通道 / 开口尺寸 0.76 m 再乘 dynamics 的场景比例                          |

初态保存 Burger 的 `(x, y, θ)` 或 forward-only QBot 的 `(x, y, θ, v)`。Generator 还保存场景、MPPI、LiDAR 的独立子 seed，几何参数、尝试次数和 reference control sequence。子 seed 从 design seed、state dimension 与 case index 派生，运行时不再按结果挑选初态。

入选过程先检查起点净空至少 0.12 m、目标净空超过 goal radius、起终点距离至少 0.8 m，再检查预期的直线阻挡关系、栅格连通性、有限预算 kinodynamic search 和独立控制回放。L / wall / convex 要求直连受阻，corridor / separated 要求直连可行。Search 的 beam 为 32，采样最多尝试 500 次。forward-only QBot reference 使用**该场景实际初速**，覆盖继承配置中的固定 0.1 m/s。

Reference 访问 ground-truth map 仅用于 offline scenario acceptance 和诊断。Online MPPI、HJ-CBF 与 mapping 都不能读取这条 reference 或真实障碍表。找到并回放一条轨迹是任务可行性的证据，有限搜索未找到轨迹不等价于数学上不可行。这里的 feasible initial–goal pair 也不意味着初态已通过当前观测场的 HJ-CBF feasibility 检查，generator 没有按 M4/M5 的 h 或终局选样。

![Burger 的 16 个冻结场景与可行 reference](figures/experiment_a_burger.png)

![forward-only QBot 的 16 个冻结场景与可行 reference](figures/experiment_a_qbot_forward.png)

*图集蓝线是离线 reference，不是 M0/M4/M5 的执行轨迹。A01–A12 是分层 L-shaped 场景，最后四格为非 L 对照。完整数值以 manifest 为准。*

<a id="experiment-a-settings"></a>

### 06.3　冻结 dynamics、sensing、controller 与 filter 参数

本节描述冻结实验设置，不表示 `run_sim.py` 的所有 CLI defaults 或 ROS defaults 都已改成同一组。

| 参数                        | Burger                | forward-only QBot                          |
| --------------------------- | --------------------- | ------------------------------------------ |
| State / action              | `(x,y,θ)` / `ω` | `(x,y,θ,v)` / `(a,ω)`                |
| Physical speed              | 恒定 0.1 m/s          | 0.1–0.8 m/s，不能停至零或倒车             |
| Acceleration / turn limit   | 不控制加速度，`       | ω                                         |
| Footprint radius            | 0.124 m               | 0.285 m                                    |
| 满舵中心转弯半径            | 0.1 m                 | 随 v 变化，0.2–1.6 m                      |
| 模型长度 / 时间单位         | 0.1 m / 1 s           | 1.6 m / 2 s                                |
| Offline V₀ grid            | 241 × 241 × 60      | 385 × 385 × 11 × 36，轴序`(x,y,v,θ)` |
| Offline look-back horizon   | 2 model time = 2 s    | 1.6 model time = 3.2 s                     |
| V₀ encoding / accuracy     | linear，α = 20，low  | linear，α = 20，low，独立 forward-only 表 |
| Control period              | 0.2 s                 | 0.1 s                                      |
| HJ-CBF substeps             | 每周期 4 × 0.05 s    | 每周期 2 × 0.05 s                         |
| Occupancy resolution        | 0.02 m                | 0.04 m                                     |
| LiDAR range / minimum range | 0.8 / 0.12 m          | 2.0 / 0.15 m                               |
| LiDAR offset                | `(−0.032,0)` m     | `(+0.221,0)` m                           |
| Goal radius                 | 0.1 m                 | 0.2 m                                      |
| MPPI footprint margin       | 0.03 m                | 0.08 m                                     |
| Fitting tolerance           | 1.5 cells = 3 cm      | 1.5 cells = 6 cm                           |

两者都用 360 rays、360° FOV、零测距噪声、已知 pose、静态障碍和 100 s episode limit。场景地图边界来自各自的生成几何，不直接沿用 robot profile 的默认小地图。Goal 不要求最终 heading 或 speed，forward-only QBot 进入 goal radius 即算到达，不要求停车。

两种 MPPI 都采用 `n_samples=256`、`horizon=30`、`dt=0.1 s`、`sigma=0.6`、`lam=0.05` 和 shifted plan。3 s 预测时域在 Burger 上最多覆盖约 0.3 m，在 forward-only QBot 上可覆盖至多约 2.4 m。因此相同 horizon 并不意味着相同几何预见能力，这也是跨 dynamics 解释结果时需要考虑的因素。

Controller 与 CBF 的共同算法见第 05.2–05.3 节，unknown / fitting policy 见第 03.2 节。A2 的 M5 固定为 delayed FIFO、`corner_warm="active_set"`、global CFL、`corner_frontier=false`，Burger 使用 cover，forward-only QBot 使用 cost grouping。下方 sync 与 Packed/thread 是单独标记的后续实验，不与原始 288 次合并。

<a id="experiment-a1"></a>

### 06.4　A1 — Fixed-geometry value comparison

[Experiment A1 独立图集](experiment_a1_gallery.md)展示全部 32 个 cases 的四图版：physical scene、真实与 detected C-space boundary、基于 initial-scan detected geometry 的 primitive-union BRT 和 local-update BRT；后两图叠加同一份 physical-obstacle numerical reference。这是新增的 detected-geometry 诊断，原 A1 ideal-geometry arrays 和计数保留不变。

[四案例 Reference / local-update 审计](45_a1_reference_audit.md) 已核对原始计数，并区分 detected geometry、physical reference、residual closure 和 grid-resolution sensitivity。当前 numerical reference 不是解析 ground truth；旧 A1 的低 miss 计数不能代表新 gallery 已完全覆盖 physical BRT。

#### 比较对象与 reference

[A1 程序](../nav_core/benchmarks/a_values.py)从冻结场景提取考虑 footprint offset 的理想迎面边界，再做相同 inward placement。三种 field 使用同一批 placed rectangles。这里不运行 LiDAR，不等待 FIFO，也没有 controller 轨迹。

| Field              | 初始化和求解                                                                       | 作用                                               |
| ------------------ | ---------------------------------------------------------------------------------- | -------------------------------------------------- |
| Primitive minimum  | 复用离线 primitive V₀，查询各个 instances V_i，再取 min                           | 检查单面组合的乐观程度                             |
| Fresh local update | 从当前 primitive field 开始，同步完成 stationary local correction                  | 检查修复已可用时的效果，排除发布延迟               |
| Direct HJ          | 从联合矩形的 terminal field 开始，在完整 reference grid 上推进到 primitive horizon | 不依赖 primitive 初值或 active-set seed 的数值对照 |

`full-grid` 指 reference window 内所有节点，不是对整个导航世界求最优解。A1 的 terminal 只包含选定的迎面矩形，不包含整个房间的全部物理墙体。因此它比较的是同一几何表示下的 value approximation，不是完整机器人世界的 ground-truth safety certificate。

Direct grid 空间半宽分别为 4.2 / 2.45 model units，间隔为 0.1 / 0.05，30 个 headings，4D 另有 11 档速度。时域为 Burger 2、forward-only QBot 1.6 model time，向上取整至 CFL steps。它与 local solver 共用数值 stencil，但 reference 从 terminal 出发并推进有限时域，local update 采用 stationary stopping rule，两者不具有完全相同的停止定义。4D direct 每轮重算速度方向 derivative bounds，local solver 则从初始 U 计算并固定这些 bounds，因此 dissipation 的取值也不完全相同。这些差别应纳入 residual error 的解释。

#### 查询与计数

每个场景在膨胀后的 focus 周围取 `61 × 61` 个位置，排除 placed rectangles 内部，再取朝向顶点的三个 heading，偏移为 −15°、0°、+15°。物理查询半宽分别为 Burger 0.14 m、forward-only QBot 0.72 m。forward-only QBot 固定为该场景的初速切片，不对整个速度轴求统计。

```text
miss = count(mask AND V_method >= 0 AND V_reference < 0)
extra = count(mask AND V_method < 0 AND V_reference >= 0)
```

**`miss` 的数字标注为“离散 state samples 的符号不一致数量”**，只统计 reference-negative / method-nonnegative 这一方向；`extra` 统计相反方向。它们不是碰撞次数、独立场景数或面积。这里把零归到 nonnegative 只是统计约定，不意味着边界状态获得安全保证。相邻 query points 高度相关，不能用点数替代独立实验数量。

![A1 的 A06 切片，三列为 primitive、fresh repair 和 direct HJ](figures/experiment_a_values.png)

*两行分别为 Burger A06 和 forward-only QBot A06，开口角 81.3° / 84.8°，forward-only QBot 切片速度约 0.392 m/s，不是相同物理地图。图只显示中间 heading 切片。深蓝为 placed rectangles，橙色为负值，浅色为非负，紫红虚线为 direct HJ 的零水平集，各列叠加同一条参考线。坐标采用局部 frame，单位为 m。Fresh repair 填补了顶点前方的漏判区域，也可能超出 direct 的负值范围。*

#### A01–A12 的完整汇总

| Dynamics          | 有效 state samples | Reference negative | Primitive 符号不一致数（miss） | Local-update 符号不一致数（miss） | Primitive extra | Local-update extra |
| ----------------- | -----------------: | -----------------: | -----------------------------: | --------------------------------: | --------------: | -----------------: |
| Burger            |             95,970 |             29,180 |                         13,954 |                                16 |               0 |                519 |
| forward-only QBot |            118,587 |             14,729 |                          3,083 |                                27 |           1,028 |              2,962 |

两种 dynamics 的 12 个 L 场景各触发 12 次求解，全部因 active queue 清空而停止，没有触及 cap；这不是全窗 residual 或 value error 的收敛证明。Local update 减少了绝大部分 reference-relative misses，但 remaining misses 不为零，extra negatives 增加。A1 支持“修正 primitive composition 的主要数值漏判”，并不支持“更新后与真实 BRT 完全一致”。

#### A13–A16 为什么仍要报告

| 非 L 对照合计     | 有效 queries | Direct negative | Miss，primitive → repair | Extra，primitive → repair | Local solves |
| ----------------- | -----------: | --------------: | ------------------------: | -------------------------: | -----------: |
| Burger            |       31,926 |           4,793 |                325 → 325 |                 187 → 187 |            0 |
| forward-only QBot |       35,235 |           3,524 |                  448 → 3 |                 386 → 793 |            2 |

forward-only QBot 的 A14 convex 与 A15 corridor 各触发一次求解。A15 单独的 miss 为 442 → 1，extra 为 23 → 418。这说明当前 detector 是较宽的 face interaction detector，非 L 几何也可能需要修复或被额外保守化。它们应称为 **non-L controls**，不应承诺“所有 negative controls 必须零触发”。在线 LiDAR fitting 还可能产生理想几何中没有的候选。

#### A1 尚未回答的部分

Finite resolution、interpolation、有限窗口和不同停止条件都会影响剩余符号差异。A1 只采样三个 heading 及一个 forward-only QBot speed slice，不能代表完整状态空间。它也未评估传感器误差、实时可用性、闭环 feasibility 或目标完成率。这些问题由 A2 和后续 B 分开回答。此轮没有根据 A1 的少量 residual misses 添加固定 `epsilon=0.1`。

逐场景计数可查 [a1.json](../nav_core/benchmarks/results/experiment_a/a1.json)，原始切片存于本地 `nav_core/outputs/experiment_a/values/`。

<a id="experiment-a2"></a>

### 06.5　A2 — Closed-loop effectiveness，288 次原始结果

本节 M5 均指 **modeled delayed FIFO + 原始 auto / Numba backend**，不要与下一节 sync 或真实 thread 的结果合并。每个 episode 保持相同 initial state、goal、地图、MPPI / LiDAR seeds 和 nominal 参数，仅按方法开关 filter / repair。

#### 所有 runs 均保留在统计内

| 范围                                           | Method | 到达 | 碰撞 | Timeout | 总数 |
| ---------------------------------------------- | ------ | ---: | ---: | ------: | ---: |
| 两种 dynamics、全部 16 cases、三个 controllers | M0     |   44 |   52 |       0 |   96 |
| 同上                                           | M4     |   49 |   47 |       0 |   96 |
| 同上                                           | M5     |   63 |   33 |       0 |   96 |

全部 288 次均为 reached 或 collision，没有初始化失败、filter error 或 timeout。Simulator 在 physical substeps 检查圆形 footprint 与真实障碍的距离，接触或侵入记 collision，否则进入 XY goal radius 记 reached。forward-only QBot 的检测间隔为 10 ms，Burger 的 M0 为 20 ms、M4/M5 为 25 ms。这是离散轨迹检查，不是连续时间无漏检证明。总表混合了三个强弱不同的 nominal 和两个 dynamics，主要用于对账，方法解释应看下面的分组配对。

#### L-shaped 场景，主机制比较

下表各行的 M0/M4/M5 数字均为 **12 个场景中的碰撞次数**，其余全部到达。最后两列是 M5 episode 数，不是 query 次数。

| Dynamics          | Nominal    | M0 collision | M4 collision | M5 collision | 查询到目标 window | 相对 M4 执行控制改变 |
| ----------------- | ---------- | -----------: | -----------: | -----------: | ----------------: | -------------------: |
| Burger            | pursuit    |           12 |           12 |            7 |                12 |                   12 |
| Burger            | local_mppi |           12 |           12 |            3 |                12 |                   12 |
| Burger            | mppi       |            1 |            1 |            1 |                 6 |                    6 |
| forward-only QBot | pursuit    |           12 |           12 |           12 |                 0 |                    0 |
| forward-only QBot | local_mppi |           10 |           10 |           10 |                 8 |                    6 |
| forward-only QBot | mppi       |            1 |            0 |            0 |                 9 |                    1 |

Burger 合计 M4 25/36 次碰撞，M5 11/36，挽回 14 次。Pursuit 挽回 A03、A04、A06、A07、A11，local MPPI 挽回 A02、A03、A04、A06、A07、A08、A09、A10、A11。没有 reached → collision / timeout。forward-only QBot 的 M4 和 M5 均为 22/36 次碰撞，逐例终局也相同，但并不表示 h 或控制始终相同。

![A2 全部 288 次的逐场景终局](figures/experiment_a_outcomes.png)

*每个格是一个 run，R / 绿色为 reached，C / 红色为 collision，T / 黄色为 timeout，本批没有 T。每个 controller 下三列依次为 M0、M4、M5。分隔线下四行是 non-L controls。图包含失败，没有只选 M5 成功的 cases。*

Geodesic MPPI 在 forward-only QBot 上使 M4 已经 12/12 到达，因此这 12 例没有剩余碰撞可供 M5 挽回。另一方面，pursuit 的 12 次 M5 都未查询到目标 window，不能用这一行否定 A1 的已完成修复效果。`local_mppi` 处于中间，但 10 次碰撞没有净改善，必须继续拆解时序和 feasibility。

#### Non-L controls 单独计数

A13–A16 每种 dynamics 各有 4 cases × 3 controllers = 12 runs / method。两种 dynamics 各自都是 M0 两次碰撞、M4 和 M5 零碰撞。M0 的两次失败来自 pursuit 撞单墙和凸障碍。它们证明 primitive filter 在一些非 L 情况下已经有用，但不能全部计作 local update 的收益。

#### Service time、查询覆盖和 CBF infeasibility

以下只统计 12 个 L-shaped 场景的 M5，避免与全 16 个场景的 1,178 次求解混用。

| 指标                            |          Burger | forward-only QBot |
| ------------------------------- | --------------: | ----------------: |
| Episodes                        |              36 |                36 |
| 提交过目标区域任务              |              36 |                36 |
| 首目标任务在终局前 ready        |              36 |                17 |
| 查询到目标 window 的有限值      |              30 |                17 |
| 查询到任意 window 的有限值      |              36 |                17 |
| 共同轨迹上当前 h 曾降低         |              34 |                11 |
| 共同轨迹上执行控制曾改变        |              30 |                 7 |
| 求解次数                        |             821 |                57 |
| 未收敛 / cap                    |               0 |                 0 |
| 模型单次 service median / p95   | 0.388 / 0.630 s |  6.977 / 17.628 s |
| M4 strict infeasible / substeps |     167 / 7,988 |       363 / 5,396 |
| M5 strict infeasible / substeps |    928 / 14,612 |       620 / 5,354 |

这里的 service 是每个 job 的**模型计算耗时**，不包含前序排队等待，也不是每个 control tick 的响应时间。FIFO 预计完成时刻为 `ready_j = max(submit_j, ready_(j−1)) + service_j`。全批每个 job 的 service values 和 episode 事件都保存在 [a2.json](../nav_core/benchmarks/results/experiment_a/a2.json)。

原 A2 使用历史拟合的 `service = a × point_updates + b × grid_points + c`，系数来自较早的机器 / Numba 配置。批跑 wall time 另有记录，包含 CPU 竞争。**该模型用于复现实验的 publication timing，不能代替当前硬件实时性实测。**

M5 的更长轨迹和更严格 field 会改变 substep 分母及 feasibility，不能只比较不可行总数。即使到达目标，也可能出现 `cbf_infeasible`。PDE 全部收敛只能说明满足当前离散停止条件，不能推导后续 CBF 一直有解。

#### A06 用一条时间线解释三件不同的事

![A06 local MPPI 的 M4/M5 执行轨迹](figures/experiment_a_paths.png)

*深蓝是物理障碍，蓝点为 start，绿星为 goal，红虚线为 M4，绿实线为 M5，红叉与虚线圆分别为碰撞时的机器人中心和 footprint。右图 M4/M5 完全重合并共同碰撞，不是“轨迹相同但只判 M5 碰撞”。两幅图属于不同 dynamics 的各自 A06。*

| 事件，单位 s                        |   Burger A06 / local MPPI | forward-only QBot A06 / local MPPI |
| ----------------------------------- | ------------------------: | ---------------------------------: |
| 目标 corner 任务提交                |                         0 |                                  0 |
| 首次查询目标 repair                 |                       1.2 |                         碰撞前没有 |
| M5 当前 h 首次低于 M4               |                       1.4 |                         碰撞前没有 |
| M5 执行控制首次不同于 M4            |                       2.4 |                           没有不同 |
| 首次 strict infeasibility           |      M4 为 4.4，M5 为 2.4 |                       两者均为 7.8 |
| M4 首次 physical joint-trap witness |                       4.4 |                                6.6 |
| Filter 首次 intervention            |      M4 为 4.0，M5 为 2.4 |                       两者均为 7.4 |
| M4 终局                             |           5.225 collision |                     8.46 collision |
| M5 终局                             |            25.675 reached |                     8.46 collision |
| 模型首目标 ready                    | 0.877，ready 不等于已查询 |                    8.683，晚于终局 |

Burger 展示的是及时修复能够改变行为并挽回碰撞。forward-only QBot 展示的是一份在 A1 上有效的修复，可能根本没在关键时间进入在线决策。

#### forward-only QBot 的 22 次失败怎样分类

12 次 pursuit 加 4 次 local MPPI，在任意 window 被查询前已经结束。剩余 6 次 local MPPI 均发生动作改变。A08 到 6.0 s 已能确认 physical joint trap，7.0 s 才改变动作。A01、A02、A03、A09、A10 在首次找到 trap witness 前已改变动作，但仍碰撞。

后一组不能简单归因于“计算一定来不及”，也不能据此确认“已经及时”。Witness 本身可能偏晚，必须用相同初态重跑消除延迟的 closed loop，这就是下面的 P0。

<a id="experiment-a-sync"></a>

### 06.6　A2 / P0 — Synchronous publication 配对

保留 forward-only QBot A01–A12 的三种 controllers、几何、初态、seeds、网格、global CFL、warm-start、CBF、fitting、extensions 与 reuse 策略，仅让 repair 立即可用。审计确认首次执行控制分歧前，状态和 nominal proposal 相同。

| Nominal，每组 12 次 | Delayed M5 collision | Sync M5 collision | Collision → reached | Reached → failure |
| ------------------- | -------------------: | ----------------: | -------------------: | -----------------: |
| pursuit             |                   12 |                 8 |                    4 |                  0 |
| local_mppi          |                   10 |                 9 |                    1 |                  0 |
| mppi                |                    0 |                 0 |                    0 |                  0 |
| 总计                |                   22 |                17 |                    5 |                  0 |

挽回的是 pursuit 的 A02、A04、A06、A12，以及 local MPPI 的 A02。全部 36 例都改变了执行控制，包括 12 例本来就到达的 geodesic MPPI。没有 timeout。

Sync 请求 1,392 次求解，delayed 为 57 次，所有求解收敛。Sync 消除了 pending job 对后续提交的抑制，也改变了轨迹和观测。因此“只切换 publication mode”不意味着整个 episode 中求解相同的 job 集合。该配对测量的是改变模式后的整体闭环效应，不能当成固定任务序列的单纯时延曲线。

3,724 个 sync 控制周期中，1,390 个批跑实测 decision wall time 超过 100 ms。这包括 batch 资源竞争，而且 sync 暂停了仿真时钟，不能用其到达率宣称实时运行可行。Strict infeasible 为 1,550/7,448 substeps，delayed 为 620/5,354，分母来自不同轨迹。

#### 为什么更早仍可能失败

17 次 sync 碰撞的首次无解控制周期，都从正 h 开始，起始值约 +1.34 至 +12.29 mm。这里是**整个控制周期起点**的 h，第一次失败可能在两个 substeps 的任一个，不能误读成两者一定发生在同一状态。

A06 local MPPI 从 0 s 就能查询修复，3.8 s 首次改变控制，当时周期起始 h 为 +2.195 mm，但已经出现无解 substep。6.6 s 可确认 physical joint trap，7.51 s 碰撞，比 delayed 的 8.46 s 更早。两者终局都是失败，因此不计入 reached → collision，但说明即时修复不是每项轨迹指标的上界。

现有证据支持“延迟解释了一部分失败”，并同时暴露**positive approximate h 不保证下一步离散控制有解，更不保证 recursive feasibility**。完整逐例记录在 [sync.json](../nav_core/benchmarks/results/experiment_a/sync.json)。

<a id="experiment-a-speed"></a>

### 06.7　A2 / P2 — Solver timing 与真实 asynchronous pilot

Packed 的实现与等价性范围见第 04.8 节。以下保留完整求解计时与真实后台 pilot 的证据。

取 forward-only QBot A01、A06、A07 的真实首帧 LiDAR 产生的第一个任务。两个 backend × 两种线程数 × 三个窗口 × 两次重复，共 24 solves。先预热，第二轮反转顺序。逐次核对 value array 字节、active mask、sweeps、point updates 和收敛状态。

| Backend       | Threads | A01 平均 s | A06 平均 s | A07 平均 s |
| ------------- | ------: | ---------: | ---------: | ---------: |
| 原 Numba 队列 |       1 |      4.631 |      9.788 |     11.425 |
| 原 Numba 队列 |       4 |      2.165 |      4.779 |      5.506 |
| Packed        |       1 |      3.708 |      7.727 |      9.046 |
| Packed        |       4 |      1.356 |      3.080 |      3.509 |

24 次全部通过上述等价性检查并收敛。三个窗口的 point updates 始终分别为 108,265,753、229,911,131、269,037,736。Packed 单线程加速 1.25–1.27 倍，Packed + 4 threads 相对原单线程加速 3.18–3.42 倍。本机记录的 Numba 版本为 0.67.0。这是三个实际窗口的两次计时，不是跨机器性能界限。

#### A06 的真实后台 paced pilot

固定 forward-only QBot A06、local MPPI、100 ms control period、一个真实 FIFO worker。每种配置运行两次，第二轮反转顺序，共 8 runs。响应时间从周期计划释放时刻算到控制指令限幅完成，包括主循环决策与资源竞争，**不包括 plant integration、退出时 drain、ROS 通信或 actuator latency**。

| Background backend | Threads | 首任务完成时刻 s | 首次有限查询，仿真 s | 两次终局    |
| ------------------ | ------: | ---------------: | -------------------: | ----------- |
| 原 Numba 队列      |       1 |     10.31–10.36 |       结束前未查询到 | 2 collision |
| 原 Numba 队列      |       4 |       5.18–5.20 |                  5.2 | 2 collision |
| Packed             |       1 |       8.26–8.38 |             8.3–8.4 | 2 collision |
| Packed             |       4 |       3.36–3.38 |                  3.4 | 2 reached   |

8 次共 908 个控制周期，100 ms deadline miss 为 0，最大响应时间 46.824 ms。Packed + 4 threads 的两次 p95 为 43.55–43.95 ms，其他配置为 30.77–31.95 ms。后台提速也增加了主循环资源竞争。两个成功 run 均在约 19.74 s wall time 到达。

首任务完成是从 episode 开始的 wall-clock 时刻。有限查询可能来自候选 successor，不等同于最终 action 已改变。某些失败 run 结束后后台任务才完成，退出等待这段时间不计作机器人继续运动。

这是当前最直接的 real asynchronous 证据，但仅限 **一个 case × 一个 controller**。Sync A06 反而碰撞，说明不同发布时间会改变后续动作、扫描和 job 序列，当前尚未隔离哪次发布决定了最后结果。不能把两个成功 run 外推为 forward-only QBot 全部压力测试通过，也不能声称“越早发布一定越安全”。

#### 对 B 的影响

原 delay model 根据 point updates 和 grid size 预测 service，而 Packed 保持它们不变。如果 B 采用 Packed，需要先重新标定对应 backend / threads 的 timing model，或直接明确采用 real-thread protocol。不能把旧模型除以 3 后称为硬件实测。要分别报告 control response、job service、queue waiting、publication age 和是否真正修改控制。

证据入口为 [speed.json](../nav_core/benchmarks/results/experiment_a/speed.json)和[paced.json](../nav_core/benchmarks/results/experiment_a/paced.json)。本次报告更新没有重新跑计时。

<a id="experiment-a-burger"></a>

### 06.8　A2 / P1 — Burger 碰撞与持续转向诊断

这里检查原 A2 delayed M5 的全部 **11 个 controller–case 失败组合**，不是 11 张独立地图。只选失败重跑的诊断，不能估计原成功组的退化率。

#### 用真实几何检查仍可持续执行的控制

Burger 固定 `v=0.1 m/s`、`|ω|max=1 rad/s`，满舵中心轨迹半径 `R=v/|ω|=0.1 m`。Footprint 半径 `r=0.124 m > R`，转一整圈扫过半径 `R+r=0.224 m` 的完整圆盘。圆心在机器人中心左或右 0.1 m。

```text
full_turn_clearance = distance(circle_center, physical_obstacles) − 0.224 m
full_turn_clearance > 0 → 在该静态物理地图上持续保持此满舵可避免碰撞
```

这是一个可检验的充分条件。两侧圆盘都不可行，不代表所有时变转向都不可行。存在安全整圆也不保证到达目标。诊断用真实障碍和事后找到的“最后仍有安全整圆的控制时刻”，这些信息没有进入原 online controller。

![Burger 的安全整圆和原 M5 碰撞轨迹](figures/experiment_a_orbit.png)

*左为 A05 pursuit 在 2.0 s，右为 A12 local MPPI 在 7.0 s。绿实线为持续满舵的机器人中心圆，绿点线及浅绿填充为完整 footprint swept disk。红实线是原 M5 轨迹，红虚线圆为最终碰撞 footprint，蓝点为诊断时刻。绿色圆不是 M5 实际执行轨迹，也不是 planner 的 reference。*

#### 同一状态重放说明什么

重放 scan、FIFO publication 和控制，先确认与原日志一致，再比较每周期四个 50 ms substeps。

- 6 次失败中，实际选出的控制和持续满舵控制都通过该周期全部 4 个 strict CBF substeps。Filter 选择更接近 nominal 的动作，随后失去安全整圆选项。
- 4 次失败中，实际动作已经出现无解，满舵也至少有一个 substep 被当前 observed field 拒绝。
- A12 local MPPI 是另外 1 次。按子步贪心选择的控制序列遇到无解，但从第一步持续左转能通过全部 4 步。逐步筛选没有搜索整个控制序列。

这 11 次在诊断时刻，用前后两帧的 field 查询同一当前状态，h 差都小于 0.008 mm。因此**在这些最后安全整圆时刻**没有看到大的 field jump。这个检查没有排除更早的 geometry fitting 或数值近似误差。

A05 pursuit 是直观例子。2.0 s 时 `h=+11.79 mm`，实际四个动作均满足 strict CBF，结束时 h 仍为 +5.58 mm，但最佳整圆净空从 +11.92 mm 降到 −0.12 mm。若持续右转 `ω=−1 rad/s`，周期末 h 为 +7.80 mm 且保留该圆。原轨迹在 3.8 s 可确认 physical joint trap，4.575 s 碰撞。

#### Counterfactual，不是新 controller 的 benchmark

在相同 11 个失败组合上进行以下事后探针，其他设置和 shifted MPPI 保留。

| 诊断干预                                           | Reached | Collision | 解释                                                      |
| -------------------------------------------------- | ------: | --------: | --------------------------------------------------------- |
| 改成 sync publication                              |       1 |        10 | 只有 A02 pursuit 被挽回，单靠立即发布不足以解释大部分失败 |
| 真实净空选满舵方向，持续 0.2 s 后交回 delayed M5   |       1 |        10 | 只保留一个 control period 通常不足                        |
| 相同方向持续 1.6 s，约转过 92°，再交回 delayed M5 |      10 |         1 | 持续转向会显著改变后续可行性和观测                        |

探针强制覆盖 M5 的指令，即使当时 HJ-CBF 不同意也执行选定转向。剩余 A05 local MPPI 在 19.25 s 碰撞。方向和起始时刻都借助 ground truth / hindsight，所以 **10/11 不能写成 online success rate，也不能据此默认加入一个有保证的 backup**。

结果说明 failure 不全是 computation latency，也不全是几何突变。Approximate h、有限候选的单步约束和 nominal 的转向持续性共同影响后续可行性。下一步若设计在线策略，必须只用当时可得信息，并把它作为新变体重新配对，不能用这组 hindsight 探针成绩替换原 M5。

逐例 h、slack、实际控制、满舵控制和 counterfactual 终局在 [burger.json](../nav_core/benchmarks/results/experiment_a/burger.json)。

<a id="experiment-a-discussion"></a>

### 06.9　证据支持的结论与尚未解决的问题

| 问题                                       | 当前证据支持的回答                                                                          | 还缺什么                                                                             |
| ------------------------------------------ | ------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------ |
| Primitive composition 是否会漏掉联合危险？ | A1 在两种 dynamics 的 L cases 都观察到大量 reference-relative misses，repair 修正了绝大部分 | 完整状态空间与更严格误差界，不由有限切片替代                                         |
| Local update 是否能改变实际行为？          | Burger 有 14 次 collision → reached，forward-only QBot 也有部分 h / action 改变            | 通用任务上的稳定净收益                                                               |
| forward-only QBot 只是 solver 太慢吗？     | Delayed 的许多失败未用上 window，sync 挽回 5/36，但仍有 17 次失败                           | 对保留失败进一步隔离数值场、观测与 recursive feasibility                             |
| Async 是否有价值？                         | A06 的真实后台控制循环全部按时，Packed + 4 threads 两次到达                                 | 扩大 case / controller / repeat 覆盖与目标硬件验证                                   |
| Packed 是否减少 PDE 更新节点？             | 没有，优化的是 bookkeeping，当前同窗口场与工作量一致                                        | 若继续减少 nodes，需要独立的数值等价性验证                                           |
| Burger 失败是否都是 boundary jump？        | 最后安全整圆时刻没有明显跨帧 h jump，存在局部可行但消耗后续避让选项的动作                   | 不能据此排除更早 fitting 误差，需要可在线实施的改进                                  |
| 现在是否有完整 safety guarantee？          | 当前离散实现和实验证据没有建立这一点                                                        | Approximation、time-varying scene、publication 与 recursive feasibility 需要分别处理 |

对外可以清楚表述为“离线 HJ primitive V₀ 的复用与在线二维障碍几何适配，加上对组合失配的局部 HJ 数值修正，并在未知地图闭环中检验收益与限制”。数学恒等式、数值一致性、物理闭环安全和机器人部署是不同层级的证据。本地实验尚不能替代 ROS2 / Gazebo 的传感器、通信和执行时序验证。

<a id="experiment-a-reproduce"></a>

### 06.10　A 的数据索引与复现命令

#### 一份结果对应哪些文件

| 内容                                   | 可版本化文件                                                                                                                             | 本地详细产物                                                    |
| -------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------- |
| A design / resolved parameters / cases | [YAML](../nav_core/benchmarks/experiment_a.yaml)、[manifest](../nav_core/benchmarks/scenarios/experiment_a.json)                           | 场景 regeneration 与 byte comparison                            |
| A1                                     | [a1.json](../nav_core/benchmarks/results/experiment_a/a1.json)                                                                            | `outputs/experiment_a/values/*.npz`                           |
| A2                                     | [a2.json](../nav_core/benchmarks/results/experiment_a/a2.json)                                                                            | 各 run 的 trajectory、stats、scan / publication replay 所需记录 |
| forward-only QBot sync                 | [sync.json](../nav_core/benchmarks/results/experiment_a/sync.json)                                                                        | `a_sync` 与 `a_sync_report` 的逐例重放                      |
| Same-window speed / real-thread pilot  | [speed.json](../nav_core/benchmarks/results/experiment_a/speed.json)、[paced.json](../nav_core/benchmarks/results/experiment_a/paced.json) | 工作量、value hashes、jobs 和 response timings                  |
| Burger diagnosis                       | [burger.json](../nav_core/benchmarks/results/experiment_a/burger.json)                                                                    | 原轨迹重放、sync、0.2 s / 1.6 s counterfactual                  |

`outputs/` 中的大型原始产物在本地且通常被 git 忽略，clone 代码并不自动带回这些文件。归档 A2 包含 manifest 和 primitive hashes。报告数值按上述归档核对，不把“有命令”当成“重新运行并通过”。

#### 从场景到完整 A1 / A2

需要已安装 Burger 与 forward-only QBot 对应的独立 V₀。修改 solver、profile、manifest 或表后使用新的输出目录，不覆盖原证据。下列命令会执行完整实验，生成 report 和图片所需产物。

```bash
# Repository root
cd /Users/hanyang/projects/Robot-Simulation-Platforms
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
cd nav_core
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python scripts/forward_v0.py --verify
out=outputs/experiment_a_collab_repeat
mkdir -p "$out"

# Freeze check and scenario atlas
python -m benchmarks.a_scenarios --out "$out/regenerated.json"
cmp benchmarks/scenarios/experiment_a.json "$out/regenerated.json"
python -m benchmarks.a_plots "$out/figures"

# A1, then A2 smoke and full matrix; resume compatible checkpoints in this folder
python -m benchmarks.a_values "$out" --workers 3
python -m benchmarks.a_run "$out" --workers 5 --smoke
python -m benchmarks.a_run "$out" --workers 7
python -m benchmarks.a_report "$out" --workers 4
python -m benchmarks.a_plots "$out/figures" --results "$out"
```

`--workers` 是不同 episode / task 的进程并行，不代表一次 PDE 内部的 Numba threads。资源不足可减小 workers，但正式 wall-clock timing 要等其他 batch 结束再独立运行。A2 modeled delay 不因 batch 资源竞争直接改变。

#### 同步、加速和 Burger 诊断

以下沿用上面同一个 shell 的 `out` 与环境，先完成对应 A2。计时应独占测试负载，避免把同时跑大量 episode 的竞争解释成 backend 性能。

```bash
# P0: all 36 forward-only QBot L-case/controller pairs
python -m benchmarks.a_sync "$out" --workers 9
python -m benchmarks.a_sync_report "$out"

# P2: isolated solves, then actual paced background worker
NUMBA_NUM_THREADS=4 python -m benchmarks.a_speed "$out/speed.json"
NUMBA_NUM_THREADS=4 python -m benchmarks.a_speed "$out/paced.json" --cases A06 --paced

# P1: audit all original Burger M5 L-case collisions and counterfactuals
python -m benchmarks.a_burger "$out" --workers 4
python -m benchmarks.a_orbit_plot "$out" "$out/orbit.png"

# Code verification when changing implementation
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
NUMBA_NUM_THREADS=4 python -m pytest -q --noconftest ../fast-brt/tests/test_corner_packed.py
```

若只阅读已有证据，不需要运行以上昂贵实验。历史 seed 43 的完整导航复现分别位于[39](39_burger_feedback.md)、[40](40_forward_benchmark.md)和[41](41_forward_leaks.md)末尾。新 B 尚无已冻结 manifest，因此目前不提供一个会被误认作正式 B 的启动命令。

---

<a id="experiment-b"></a>

## 07　Experiments B — General navigation performance

### 07.1　新统一 B 的设计与待冻结设置

B 评价多地图任务上的 general navigation performance。已有 seed 42 / 43 先导数据，但基于当前 A 决策的新统一批次尚未冻结、尚未执行。

B 的作用是回答“在多地图可行任务上是否实用”，而不是重复挑选几个容易展示 leaking 的 L。此前已同意每种 dynamics **120 个 feasible initial–goal pairs，分布在 3 个地图系列，每系列 40 个**。完整 initial state 和 XY goal 冻结，所有方法共享 cases、seeds 和 nominal 参数。

| 项目                    | 当前共识 / 已有基础                                             | 新 B 仍需明确                                                              |
| ----------------------- | --------------------------------------------------------------- | -------------------------------------------------------------------------- |
| Dynamics                | Burger 与 forward-only QBot 是当前 A 的主对象                   | 最终 B 继续这两种，还是把 normal-QBot 作为附加 robustness 对照             |
| Case 数量               | 每种 dynamics 120，三个地图系列各 40                            | 最终地图版本、每个系列的尺寸变体与各难度配额                               |
| Initial / goal          | 完整初态，目标只用 XY，offline reference 验证                   | forward-only QBot 初速分层范围和比例，不能直接把旧固定 0.1 m/s 当作新方案  |
| Nominal                 | 优先保留 geodesic MPPI、shifted plan                            | 若调整 horizon，须先固定并在 M0/M4/M5 共用                                 |
| Safety comparison       | M0 / M4 / M5 可直接延续 A 的隔离方式                            | Main table 的最终方法集合，以及是否另列 sync diagnostic                    |
| Geometry                | inward、1.5 cells + short_face_support、匹配的 extensions       | 如有改动需作为单独 ablation，不为 M4/M5 分别选最优 fitting                 |
| Scheduling / compute    | 已有 delayed FIFO 与 thread 实现                                | Backend、threads、目标 hardware、delay calibration 或 real-thread protocol |
| Seeds                   | 已有 42/43 的探索和 46 的 A                                     | 新 B manifest / seed 尚未冻结，不把已调参数据重新称作未查看的 held-out     |
| Time limit              | A 和先导导航均为 100 s                                          | 按新 reference time 分布确认，所有方法一致                                 |
| Sensor / unknown policy | 当前 A 是静态、known pose、无噪声，MPPI optimistic，HJ occupied | 主实验是否沿用，噪声和 sensing range 应另作 ablation                       |

如果采用“两种 dynamics × 120 cases × M0/M4/M5 × 一个 geodesic MPPI”，主矩阵为 **720 runs**。这是据当前讨论整理的建议规模，**不是已经执行的 B，也不是再次默认跑全部九种 filter / backup 组合**。Pursuit 和 local MPPI 已在 A 中用于机制隔离，可以按研究问题另做 B 子集。

### 07.2　Map families、难度覆盖与 feasible pairs

已有生成器支持 Burger 的 `hj / occluded / gaps`，forward-only QBot 的 `arena / occluded6 / gaps`。它们是三个 map families，`gaps` 内又可以有多个宽度变体，不应把“3 maps”解释为所有机器人共享三张完全相同尺寸的图。

建议沿用 geometry → connectivity → kinodynamic search + independent replay 三层 acceptance，并在 manifest 记录 reference 时间、路径长度、最小净空和是否直连受阻。Difficulty 应根据这些预先可算的变量、heading mismatch、turning radius 与通道尺度决定，不能按某个方法是否碰撞倒推标签。

已有 seed 43 forward-only QBot 数据中，84/120 的起终点直线穿过膨胀障碍，这 84 个里面有 36 个初始 heading 与目标方向差至少 90°，最长 reference 为 44.5 s。这支持 100 s 作为当时批次合理的共同上限，但不证明新分层速度和新地图也必然适用。新 B 应报告 easy / medium / hard 的实际覆盖，而不是只给总数。

Feasible-only selection 研究的是“存在参考轨迹的任务上，在线方法能否完成”，不代表任意随机 pose 都可行。需要保留 rejection / search-failure counts，并承认有限搜索可能偏向容易找到 reference 的任务。Online 仍不能读取 reference。

### 07.3　指标、配对分析与待讨论决策

主结果同时列 collision、reached、timeout，另列 init / filter error，不能把不正常结束静默排除。逐例报告 M4→M5 的 recoveries 和 regressions，按 map family、预定义 difficulty、初速和 heading strata 分解。即便总到达数相同，也保留“少碰撞、多超时”的 trade-off。

效率同时报告 decision response 的 median / p95 / max、deadline misses，以及 local job 的 service、queue wait、ready age、使用次数、point updates、cap / convergence。控制循环按时返回和修复及时可用是两件事。批跑 contended wall time 不和单独 paced timing 混算。

轨迹质量包括到达时间、path length、physical minimum clearance、intervention fraction、`cbf_infeasible / evaluated substeps`。时间和路径的比较应单列两方法均到达的 paired subset，不能把一个方法的成功子集与另一个不同子集直接求均值排序。

Planner–filter conflict 使用现有配置中的观测指标作筛查，5 s 窗内相对起点的最佳 Euclidean goal-distance 改善小于 0.05 m，且 modified fraction 至少 0.5。它是 suspect conflict flag，不是 timeout 原因的自动证明。需要回放 nominal proposals、executed actions、h 和局部几何，区分窄口保守、CBF infeasibility、未及时发布与 planner 绕行失败。

如果未来 B 的大量 timeout 确认来自 planner–filter conflict，再把 **DualGuard 式 sampling-stage HJ intervention** 作为独立实验。本轮主比较未纳入 HJ-value cost，归档的 A1/A2 也没有 DualGuard 的已完成成绩。任何 sampling-stage 变体都应单独命名，不能悄悄加入 M5 后继续声称只对比 local update 开关。

当前优先讨论三个具体决策。第一，B 是否继续使用原 strict HJ-CBF，只把 Packed 作为求解优化，还是先加入可在线实现的 steering-persistence 变体。第二，选择哪个 hardware / threads 配置来定义 M5 的 publication timing。第三，冻结 B 的地图、初速覆盖和新 seed。当前报告没有把未执行的选择写成已确定 defaults。

### 07.4　Seed 43 — 已有 120-case 通用导航先导结果

下表来自 seed 43 的通用导航阶段。每行每种方法都是 **同一 dynamics 内 120 个任务**，单位为 reached / collision / timeout。使用 geodesic MPPI、shifted plan、support 与 extensions，原始 M5 为 modeled FIFO delay。这些结果已用于调参与诊断，应作为历史先导证据。

| Dynamics / publication             | M0           | M4           | M5           | 配对解释                                                      |
| ---------------------------------- | ------------ | ------------ | ------------ | ------------------------------------------------------------- |
| Burger，delayed                    | 103 / 17 / 0 | 111 / 9 / 0  | 111 / 4 / 5  | M5 挽回 M4 的 5 次碰撞，同时 5 次到达变超时，到达总数没有提高 |
| forward-only QBot，delayed         | 105 / 15 / 0 | 108 / 12 / 0 | 108 / 12 / 0 | M5 挽回 011，新增 003 碰撞，总数打平但逐例不相同              |
| forward-only QBot，sync diagnostic | 同上         | 同上         | 110 / 10 / 0 | 相对 M4 挽回 3 次碰撞，另有 1 次到达变碰撞，不是实时运行成绩  |

Burger 的全部 120 例可查[Burger fitting / feedback 专题](39_burger_feedback.md)及[配对 JSON](../nav_core/benchmarks/results/replication_43/burger_support_shifted.json)。forward-only QBot delayed 见[forward-only benchmark 专题](40_forward_benchmark.md)及[结果](../nav_core/benchmarks/results/forward_43/report.json)，sync 全部 120 例见[forward-only leak 诊断专题](41_forward_leaks.md)及[审计结果](../nav_core/benchmarks/results/forward_43/attribution.json)。该历史 sync 批次的 6,153 次求解中有 23 次触及 8,000 sweeps 上限，涉及 6 个最终到达的场景，未从统计中删除。它与当前 A 的全部求解收敛是不同批次的记录。

这批 forward-only QBot 初速固定为 0.1 m/s，`arena / occluded6 / gaps` 各 40 个，gaps 宽度 0.70、0.85、1.00、1.20 m 各 10 个。只有 99 组位姿、目标和 seeds 与先前normal-QBot 一致，因此跨 dynamics 的原始表格不能直接全数配对。本报告第 07.5–07.10 节还保留了更早 seed 42 和 fitting sweep 的历史数据。

已有结果正是拆分 A/B 的原因。强 geodesic planner 可能让 M4/M5 很接近，单看总成功率看不出局部更新有没有生效。A 把机制、时延和控制选择展开，B 再检验这种机制在通用任务里是否值得付出代价。

<a id="historical-benchmark"></a>

### 07.5　Seed 42 — 原始 2,160 次实验的设置与方法

这是 seed 42 的历史 broad-navigation benchmark，Burger 与 normal-QBot 各 120 个 cases。Fitting / timing 与当前 A 不同，保留原定义和全量分母。

两台车各有 120 个冻结的起终点组合。每个组合运行 9 种方法，合计 **2,160 次闭环仿真**。同一台车的各组共用初态、目标、LiDAR 与 MPPI 随机种子。两台车的地图尺度与初态分布不同，分别统计。

| 参数                    | Burger · Dubins3D       | normal-QBot · Dubins4D         |
| ----------------------- | ------------------------ | ------------------------------- |
| 状态 / 控制             | (x, y, θ) / ω          | (x, y, θ, v) / (a, ω)，初速 0 |
| 速度 / 最大角速度       | 0.10 m/s 恒速 / 1 rad/s  | −0.2 至 0.8 m/s / 0.5 rad/s    |
| 半径 / 目标半径         | 0.124 m / 0.10 m         | 0.285 m / 0.20 m                |
| LiDAR 量程 / 地图分辨率 | 0.8 m / 2 cm             | 2.0 m / 4 cm                    |
| 控制周期 / 过滤子步     | 200 ms / 4 × 50 ms      | 100 ms / 2 × 50 ms             |
| 地图族，各 40 对        | hj、occluded、gaps       | arena、occluded6、gaps          |
| 通道宽度，各 10 对      | 0.35、0.45、0.55、0.65 m | 0.70、0.85、1.00、1.20 m        |

#### 如何选出可行案例

主 seed 为 42。离线生成器先以真实地图检查 footprint 和目标圆盘间距，再在障碍膨胀后的栅格上查连通性，最后用考虑动力学的 beam search 保存一条能在时限内到达的参考控制序列。目标只要求 xy。在线程序拿不到参考轨迹或真实地图。离线可达也不保证在线 backup 能找到初始见证轨迹。

#### 如何计分

每次运行从未知地图开始，静态障碍，360 条 LiDAR 射线，无附加噪声。首次采样碰撞、进入目标圆盘或达到 100 s 时终止。同一采样点碰撞优先。初始无解和运行错误单列，保留在分母内。Burger 纯 MPPI 每 20 ms 检查一次，其余组每 25 ms 检查一次。normal-QBot 均为 10 ms。这是离散检查，跨过滤器比较需要考虑采样差异。

> **结果口径**　M4/M5 是原始主对照，其他方法是同批追加比较。这里使用默认 1.5 格拟合，关闭短边修正。第 03.4、07.9 节的拟合研究单独报告。

#### 该批九种方法的定义

| 编号    | 在 MPPI 之后执行的操作                         | Local update |
| ------- | ---------------------------------------------- | ------------ |
| M0      | 直接执行 MPPI 提议                             | 关           |
| M1      | 几何 backup，候选搜索不使用 HJ 控制            | 关           |
| M2 / M3 | HJ switching，阈值 0                           | 关 / 开      |
| M4 / M5 | 严格离散 HJ-CBF，γ = 0.2，额外 margin 为 0    | 关 / 开      |
| M6 / M7 | HJ switching 提议，阈值 2 cm，再经 backup 审核 | 关 / 开      |
| B_hj    | 直接审核 MPPI，仅在 witness 搜索中加入 HJ 候选 | 关           |

#### 三类决策的差别

**HJ switching** 把提议保持一个控制周期。若预测中任何子步的 HJ margin 不高于阈值，就从周期初态重新生成整段 HJ 避障控制，否则保留提议。

**HJ-CBF** 每子步从包含 nominal 的有限候选集中选择与提议最接近且满足 `h(next) ≥ 0.8 h(now)` 的控制。角速度用 9 点，normal-QBot 加速度用 5 点，并加入提议分量。若全部无解，选下一步 h 最大者并记录 `cbf_infeasible`。预警不干预，也无额外 backup。

**Backup** 要求本周期路径留有余量，且末状态存在一条可持续安全的后续轨迹。否则使用上次承诺的计划。Burger 在 40 个子步内搜索能接上无碰撞绕圈的轨迹。normal-QBot 最多 80 个子步，边转向边制动到静止。M1 与 B_hj 隔离搜索变化，B_hj 与 M6 隔离提议变化。

### 07.6　Seed 42 — 分地图终局与逐例配对

每格按**到达 / 碰撞 / 超时 / 初始化失败**排列。每个地图族各 40 例，每行共 120 例。没有剔除失败案例，也没有运行错误或不支持的模式。底色突出原定主实验组 M5。

#### Burger

| 方法 |              hj |        occluded |            gaps |         合计 120 |
| ---- | --------------: | --------------: | --------------: | ---------------: |
| M0   | 27 / 13 / 0 / 0 |  40 / 0 / 0 / 0 |  33 / 7 / 0 / 0 | 100 / 20 / 0 / 0 |
| M1   | 12 / 0 / 26 / 2 |  33 / 0 / 6 / 1 | 20 / 0 / 20 / 0 |  65 / 0 / 52 / 3 |
| M2   | 25 / 15 / 0 / 0 |  40 / 0 / 0 / 0 |  32 / 8 / 0 / 0 |  97 / 23 / 0 / 0 |
| M3   |  36 / 4 / 0 / 0 |  38 / 0 / 2 / 0 |  34 / 6 / 0 / 0 | 108 / 10 / 2 / 0 |
| M4   | 30 / 10 / 0 / 0 |  40 / 0 / 0 / 0 |  33 / 7 / 0 / 0 | 103 / 17 / 0 / 0 |
| M5   |  35 / 5 / 0 / 0 |  40 / 0 / 0 / 0 |  35 / 3 / 2 / 0 |  110 / 8 / 2 / 0 |
| M6   | 12 / 0 / 26 / 2 |  30 / 0 / 9 / 1 | 16 / 0 / 24 / 0 |  58 / 0 / 59 / 3 |
| M7   | 12 / 0 / 26 / 2 | 26 / 0 / 13 / 1 | 11 / 0 / 29 / 0 |  49 / 0 / 68 / 3 |
| B_hj | 12 / 0 / 26 / 2 |  33 / 0 / 6 / 1 | 20 / 0 / 20 / 0 |  65 / 0 / 52 / 3 |

#### normal-QBot

| 方法 |          arena |       occluded6 |            gaps |         合计 120 |
| ---- | -------------: | --------------: | --------------: | ---------------: |
| M0   | 40 / 0 / 0 / 0 |  39 / 1 / 0 / 0 |  37 / 0 / 3 / 0 |  116 / 1 / 3 / 0 |
| M1   | 40 / 0 / 0 / 0 |  40 / 0 / 0 / 0 |  31 / 0 / 9 / 0 |  111 / 0 / 9 / 0 |
| M2   | 39 / 0 / 1 / 0 |  37 / 1 / 2 / 0 | 29 / 0 / 11 / 0 | 105 / 1 / 14 / 0 |
| M3   | 38 / 0 / 2 / 0 |  37 / 1 / 2 / 0 | 28 / 0 / 12 / 0 | 103 / 1 / 16 / 0 |
| M4   | 38 / 0 / 2 / 0 |  36 / 1 / 3 / 0 | 21 / 0 / 19 / 0 |  95 / 1 / 24 / 0 |
| M5   | 38 / 0 / 2 / 0 |  37 / 0 / 3 / 0 | 21 / 0 / 19 / 0 |  96 / 0 / 24 / 0 |
| M6   | 34 / 0 / 6 / 0 | 28 / 0 / 12 / 0 | 13 / 0 / 27 / 0 |  75 / 0 / 45 / 0 |
| M7   | 32 / 0 / 8 / 0 | 30 / 0 / 10 / 0 | 11 / 0 / 29 / 0 |  73 / 0 / 47 / 0 |
| B_hj | 40 / 0 / 0 / 0 |  40 / 0 / 0 / 0 |  31 / 0 / 9 / 0 |  111 / 0 / 9 / 0 |

**Burger**　纯 MPPI 碰撞 20 次，单独 HJ switching 碰撞 23 次。加入修复后，switching 碰撞降至 10 次。M5 到达最多（110 次），仍碰撞 8 次。4 个 witness 组均未观察到碰撞，但各有 3 次初始无解，且各有至少 52 次超时。

**normal-QBot**　纯 MPPI 到达 116 次，碰撞 1 次。M1 和 B_hj 均到达 111 次且没有观测到碰撞，M5 到达 96 次。同样的 witness 搜索下，加入 HJ 提议后到达数从 111 降到 75。评估方法通用性时应保留这些基线。

#### 逐例配对与 recoveries / regressions

![历史 Burger 配对案例，009 被挽回而 002 退化](figures/heldout_burger_pairs.png)

*这是早期 held-out benchmark，虚线 M4 只用 primitives，实线 M5 加 local update，圆圈为碰撞 footprint。它不是当前 Experiment A 的 A01–A16。保留此图用于记录曾经出现的成败互换。*

每台车的前三行只切换Local update。第四行在相同的 HJ 辅助 witness 搜索下比较 MPPI 原提议与经 HJ 过滤的提议。两项计数均为**仅前者发生 / 仅后者发生**。避开一次碰撞后仍有可能超时。

| 配对                   |   到达 |      p |   碰撞 |     p | 均到达 |
| ---------------------- | -----: | -----: | -----: | ----: | -----: |
| Burger M2 → M3        | 4 / 15 |  0.019 | 15 / 2 | 0.002 |     93 |
| Burger M4 → M5        | 3 / 10 |  0.092 | 11 / 2 | 0.022 |    100 |
| Burger M6 → M7        | 12 / 3 |  0.035 |  0 / 0 | 1.000 |     46 |
| Burger B_hj → M6      |  9 / 2 |  0.065 |  0 / 0 | 1.000 |     56 |
| normal-QBot M2 → M3   |  2 / 0 |  0.500 |  0 / 0 | 1.000 |    103 |
| normal-QBot M4 → M5   |  0 / 1 |  1.000 |  1 / 0 | 1.000 |     95 |
| normal-QBot M6 → M7   |  6 / 4 |  0.754 |  0 / 0 | 1.000 |     69 |
| normal-QBot B_hj → M6 | 36 / 0 | <0.001 |  0 / 0 | 1.000 |     75 |

*双侧 exact McNemar 检验只使用不一致配对，若无变化则记 p = 1。未做多重比较校正。终局相同也可能走了不同轨迹。*

#### 两组配对实例

**Burger，M4 → M5**　10 次碰撞变到达，1 次碰撞变超时，2 次到达变碰撞（002、030），1 次到达变超时（100）。6 次碰撞保留。两组均到达的 100 对中，用时变化中位数为 0 s。碰撞下降的同时，严格 CBF 无解子步比例从 1.76% 上升到 2.66%。

**normal-QBot 058，occluded6**　纯 MPPI、两组 HJ switching 和 M4 都碰撞。M5 在 26.29 s 到达，M1 和 B_hj 分别在 56.46 s 和 58.37 s 到达，两组 HJ-backup 都超时。这是 normal-QBot 上 M4 与 M5 唯一终局不同的案例。

#### 为什么要单独检查 normal-QBot 超时

normal-QBot 的 M4/M5 在相同 24 对上超时，19 对来自 gaps。最后 10 s 内两组在所有超时案例中向目标推进都不足 5 cm。其中 21 对的控制至少有一半周期被改动，100、104 和 112 则完全没有改动。这是筛查 planner–filter conflict 的线索，不能直接认定原因。

> **证据边界**　碰撞减少不能证明连续时间安全。每次扫描都可能改变地图，窗口可能滞后，控制候选有限，求解也可能达到轮数上限。本实验衡量这些条件下的闭环表现。

### 07.7　Seed 42 — Local update 成本与 FIFO 延迟

一次更新指一次窗口求解。一个窗口可含多个面段对，一个周期可提交多个窗口。原 2,160 次导航共 12,773 次求解。统计所有已求解的任务，包含尚未影响控制的任务。每行按该组所有窗口汇总，时长单位均为**毫秒**。

#### 批量并行期间的实测耗时

| 组别           | 任务数 |    平均 |    中位 |     p95 | 迭代中位 | 未收敛 |
| -------------- | -----: | ------: | ------: | ------: | -------: | -----: |
| Burger M3      |   3029 |   458.1 |   423.8 |   774.1 |    416.5 |      0 |
| Burger M5      |   3117 |   454.1 |   419.1 |   768.4 |    412.4 |      0 |
| Burger M7      |   4238 |   460.6 |   418.8 |   789.2 |    412.4 |      0 |
| normal-QBot M3 |    773 | 3,235.5 | 2,839.7 | 6,604.2 |  2,676.4 |     11 |
| normal-QBot M5 |    770 | 3,214.3 | 2,801.8 | 6,380.4 |  2,642.2 |      9 |
| normal-QBot M7 |    846 | 3,239.2 | 2,866.7 | 6,489.7 |  2,698.7 |     14 |

Wall time 为整个窗口的实测耗时，包含值场初始化和 stationary sweeps。迭代耗时只是其中一部分。统计包括首次启动开销与 CPU 竞争。Burger 5 个进程、normal-QBot 7 个进程并行，每个进程使用 1 个 Numba 线程。

#### FIFO 模拟可用时序

| 组别           | 服务中位 | 排队中位 | 排队 p95 | 总计中位 | 总计 p95 |
| -------------- | -------: | -------: | -------: | -------: | -------: |
| Burger M3      |    393.8 |    369.5 |  2,025.1 |    779.1 |  2,490.6 |
| Burger M5      |    395.1 |    378.2 |  2,192.8 |    784.3 |  2,654.7 |
| Burger M7      |    387.9 |     63.4 |  1,794.2 |    558.2 |  2,257.8 |
| normal-QBot M3 |  2,050.1 |      0.0 |  2,958.6 |  2,114.8 |  5,574.8 |
| normal-QBot M5 |  2,044.1 |      0.0 |  2,749.2 |  2,115.6 |  5,482.6 |
| normal-QBot M7 |  2,051.4 |      0.0 |  3,896.9 |  2,133.5 |  6,131.1 |

总计为每项任务从提交至模型到期的时长，先逐项相加，再计算分位数。分位数之间不能直接相加。这些时长不能替代 ROS 的实际发布测量。

#### 单进程独立复测

批次结束后，用单进程、单 Numba 线程回放 M5 案例 000。预热后每个窗口重复 3 次，按任务顺序给出实测中位数。**Burger** 为 186.4 / 191.9 / 196.4 / 190.0 ms，**normal-QBot** 为 1,234.6 / 1,545.9 / 1,588.6 ms。重复求解的值场逐元素一致。7 个窗口只用于说明成本，不能据此判断系统是否满足实时约束。

### 07.8　Seed 42 — normal-QBot timeout 与 planner–filter conflict

**M5 在 normal-QBot 上的到达率为 80%，低于 M0 的 96.7% 和 M1 的 92.5%。** 先把 HJ-CBF 整体的影响与 local update 的增量分开。相对于 M0，M5 避开了 1 次碰撞并到达，另有 21 个原本成功的案例超时，净少 20 次到达。相对于 M4，M5 仅改变 058 的终局，24 次超时的 ID 完全一致。

| 地图或通道宽度 | 案例数 | M0 到达 | M1 到达 | M4 到达 | M5 到达 |
| -------------- | -----: | ------: | ------: | ------: | ------: |
| arena          |     40 |      40 |      40 |      38 |      38 |
| occluded6      |     40 |      39 |      40 |      36 |      37 |
| gap 0.70 m     |     10 |       7 |       1 |       0 |       0 |
| gap 0.85 m     |     10 |      10 |      10 |       5 |       5 |
| gap 1.00 m     |     10 |      10 |      10 |      10 |      10 |
| gap 1.20 m     |     10 |      10 |      10 |       6 |       6 |

*每种宽度的初态和目标不同。1.20 m 的到达数少于 1.00 m，不能由此推出通道更宽会使表现变差。*

#### 21 对出现了可行但停滞的控制

逐条回放每个 timeout 的最后 10 s。21 个 M0 到达、M5 超时的案例共 2,100 个 M5 控制周期。每个周期都改动了提议，但 4,200 个子步中**严格 CBF 无解次数为 0**。按周期统计，平均 |a_nom| 为 0.462 m/s²，先对子步加速度取均值再取绝对值，平均只有 0.039 m/s²。平均 |v| 为 4.13 mm/s，周期起始 h 的中位数为 0.409 mm。

normal-QBot 可以通过刹停或保持极低速度满足当前约束。约束要求维持余量，没有强制靠近目标。其余 3 对为 100、104、112，全部九种方法都超时，末段 M5 未改动提议。应单独检查规划器和地图。

#### 在同一个状态下关掉修复会怎样

按原状态序列重建每帧 LiDAR 地图，保持 MPPI 提议不动，重算无修复的 M4。上述 2,100 个周期中，966 个周期的动作与原 M5 不同，涉及 16 个案例。即使去掉修复，仍有 1,653 个周期的 nominal 第一子步未通过严格检查。再去掉 frontier，这些无修复动作在 2,100 个周期中均未变化。

> 这项回放只改变当拍判断，重算动作不会驱动下一帧。它说明Local update会影响控制，也说明仅改 FIFO 或延长时限缺乏依据。它不能排除更早的地图观测、frontier 或窗口发布时间改变了进入停滞的轨迹。

<a id="historical-fitting"></a>

### 07.9　normal-QBot fitting ablation — 性能、误差与计算量

**开发集 180 次闭环仿真。** normal-QBot M5 的 30 对初态与目标，各跑三种拟合和两档 Gaussian range noise。初态、目标、MPPI 与 LiDAR seeds 配对。使用 100 s 时限、unknown = occupied 和 inward placement，其余参数与原实验相同。

![开发集三种拟合的到达率、CBF 无解、地图符号突变与 PDE 成本](figures/qbot_fit_trade.png)

*绿色为无噪声，橙色为 σ = 1 cm。A 是到达数，B 按千个 CBF 子步计，C 按千次相邻决策计，D 是每个控制周期平均分摊的 PDE 点更新量。不同方法在入口停留的时长不同。*

| σ   | 拟合           | 到达 / 30 | 无解子步 | raw / full 变负 | 最小真实间距 |
| ---- | -------------- | --------: | -------: | --------------: | -----------: |
| 0    | 默认 6 cm      |        24 |       98 |           3 / 6 |      98.2 mm |
| 0    | 全局 4 cm      |        28 |       36 |           4 / 4 |      58.2 mm |
| 0    | 6 cm + support |        27 |        5 |           0 / 1 |      57.3 mm |
| 1 cm | 默认 6 cm      |        22 |      118 |         13 / 15 |      61.4 mm |
| 1 cm | 全局 4 cm      |        24 |      158 |         11 / 12 |      46.9 mm |
| 1 cm | 6 cm + support |        24 |       93 |          9 / 12 |      97.6 mm |

**024 的变化**　无噪声时，全局 4 cm 用 12.36 s 到达，17 个子步无解。support 用 11.56 s 到达，全部子步可行。加入 1 cm 噪声后，三种方法均超时，4 cm 和 support 分别有 67 和 10 个无解子步。停在入口也可能留下较大间距，不能单独据此判断安全性。

#### 独立 seed 的新场景与旋转几何检查

**新场景 36 次闭环仿真。** 使用独立 seed 314159，为 arena、occluded6、gaps 各生成 4 对通过 reference 检查的初态和目标。每对跑三种拟合，σ = 1 cm。案例编号从 000 重新开始，与第 07.9 节不同。

| 拟合           | 到达 / 12 | 无解子步 | raw / full 变负 | 最小真实间距 |
| -------------- | --------: | -------: | --------------: | -----------: |
| 默认 6 cm      |        10 |       29 |           2 / 4 |     103.1 mm |
| 全局 4 cm      |        10 |        3 |           1 / 1 |     128.6 mm |
| 6 cm + support |        10 |       14 |           1 / 1 |     111.0 mm |

三组都在 008、009 超时。这批新场景中，4 cm 的无解率最低。两批拟合实验合计 216 次，均未观察到碰撞。样本中没有一个设置在所有指标上都占优。

#### 旋转墙面后，能识别已经发生的接触吗

独立改变通道宽度（0.70、0.85 m）、旋转角度（下图五档）、栅格平移和噪声 seeds（310–317），叠加 0、1、2 cm 三档噪声，共 240 张地图。每张地图沿中心线累积 20 帧扫描，在局部 x = 0，车头沿通道、v = 0 时，用含 frontier 的 raw 值检查两侧各一个侵入 10 mm 的点和 25 个真实可行点。

![旋转入口的漏判和误拒热图](figures/study_gap_probes.png)

*每格是该角度下的计数。左图每格 96 个真实侵入点，右图每格 1,200 个真实可行点。颜色越深，错误越多。静态截面检查不能直接换算为闭环碰撞概率。*

**每种拟合共检查 480 个侵入点。** 默认 6 cm、全局 4 cm 和 support 分别漏判 12、4、7 个。额外检查 footprint 到 occupied 方格的距离后，这些漏判均被识别。不过在 6,000 个真实可行点中，support 的误拒从 3,697 增至 3,860。

> **适用边界**　方格距离检查只用于离线诊断，没有接入控制器。该历史批次将斜墙端部覆盖、024 的带噪观测和窗口可用性列为后续检查方向，当前 A 的进展另见第 06 节。

#### 历史 fitting 选参与计算负担

> 本节记录早期 normal-QBot 的拟合选参。当前 A 的统一 fitting、extensions 与 shifted MPPI 见[第 06.3 节](#experiment-a-settings)。这些本地仿真结果不表示 forward-only QBot 已完成 Gazebo 验证。

**首轮用 6 cm + support，保留全局 4 cm 对照。** 在与 Gazebo 模型相同的 1 cm 噪声标准差下，两者的开发集到达数相同。support 每千个子步严格无解 4.98 次，4 cm 为 8.57 次。在新场景中该排序反转。两组都值得保留，原始 benchmark 的默认设置不变。

| 参数               | 主候选                                  | 对照        |
| ------------------ | --------------------------------------- | ----------- |
| face_tol_cells     | 1.5（6 cm）                             | 1.0（4 cm） |
| short_face_support | true                                    | false       |
| 车体半径 / 分辨率  | 0.285 m / 0.04 m                        | 相同        |
| 感知与几何         | 2 m，360 rays，occupied，inward         | 相同        |
| MPPI               | 256 samples，30 步，dt = 0.1 s          | 相同        |
| HJ-CBF             | γ = 0.2，margin = 0，2 × 50 ms        | 相同        |
| Local update       | cost 分组，active_set，Global CFL，FIFO | 相同        |

#### 求解负担和发布延迟

| 样本 / σ     | 拟合           | 窗口数 | 点更新量 10⁹ | 求解 p50 s | 发布 p95 s |
| ------------- | -------------- | -----: | ------------: | ---------: | ---------: |
| 开发 / 0      | 默认 6 cm      |    199 |          6.64 |       1.91 |      10.00 |
|               | 全局 4 cm      |    203 |          8.08 |       2.09 |       9.03 |
|               | 6 cm + support |    202 |          7.31 |       1.97 |       5.18 |
| 开发 / 1 cm   | 默认 6 cm      |    239 |          8.96 |       1.94 |       4.74 |
|               | 全局 4 cm      |    234 |          8.92 |       1.99 |       4.97 |
|               | 6 cm + support |    242 |          8.87 |       2.00 |       4.58 |
| 新场景 / 1 cm | 默认 6 cm      |     92 |          3.73 |       2.01 |       5.23 |
|               | 全局 4 cm      |     83 |          3.59 |       2.14 |       9.28 |
|               | 6 cm + support |     81 |          3.51 |       2.12 |       6.43 |

*点更新量是该组所有窗口累计的工作量。求解时间是模型 service time，发布延迟从提交到可用，含 FIFO 排队。两者都使用仿真时钟。*

无噪声开发集上，support 相比全局 4 cm 总点更新少 9.5%，每拍少 21.8%。带噪时总量只差约 0.6%。与原 6 cm 相比，support 在开发集两档噪声下每拍计算量都更高。

> **实时性仍待实测**　4.58 s 是窗口从提交到可用的模型延迟 p95。100 ms 是控制周期。异步线程可以让控制继续运行，但仍可能在关键时刻查到旧值场。

### 07.10　历史 benchmark / fitting 的数据与复现命令

#### 原始 2,160 次 benchmark

使用相同的 V0、初始化后的子模块及导航环境。选择新的输出目录。原批次使用 Apple silicon 和 Python 3.10.21。两台车并行运行以接近原批次负载，待两组都结束后再运行独立计时。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256
out=outputs/all_filters_repeat
run_matrix() {
  python -m benchmarks.run --robot "$1" --workers "$2" --split test \
    --config benchmarks/study.yaml --out "$out/$1" \
    --methods M0 M1 M2 M3 M4 M5 M6 M7 B_hj
}
run_matrix burger 5 & burger_pid=$!
run_matrix qbot 7 & qbot_pid=$!
wait "$burger_pid" && wait "$qbot_pid"
python -m benchmarks.filter_report "$out"
python -m benchmarks.filter_figures "$out" --out "$out/figures"
python -m benchmarks.window_probe "$out"
python -m benchmarks.qbot_stall "$out"
python -m benchmarks.qbot_geometry "$out"
```

#### 如何读数据

在 `window_times.csv` 里按 `robot, id, method, job` 定位窗口，时间单位为秒。同一决策的任务共用 tick。另存中心位置、网格、面段对数量、迭代轮数、点更新次数及收敛状态。`episodes.csv` 为全量记录。`outcomes.csv` 和 `comparisons.csv` 细分到每种通道宽度。`timing.csv` 和 `isolated_windows.csv` 分别是计时汇总及独立复测。

核验程序检查完整配对、逐步状态转移、采样间距、首次终止事件及 FIFO 账目。全部 480 次 M4/M5 的轨迹和控制序列与上次逐项一致。原工作区包含未提交修改，复现以文件哈希和冻结配置为准。

#### 代码和证据索引

- 几何与数值计算见 fast-brt/fast_brt 下的 query.py、corner.py 和 corner_numba.py，准确性实验和 BRT 递推见 docs/10、12。
- 地图、跟踪和检测见 nav_core/nav_core/mapping，详细图例见 docs/18。局部调度和时序实验见 docs/22–25，ROS 2 测试步骤见 docs/14。
- 本地数据目录为 nav_core/outputs/all_filters_20261215。qbot_timeout_tail.csv 保存两组各 24 个超时案例最后 10 s 的 4,800 条重算记录。本组用 test split。

#### Fitting ablation

使用导航环境并在仓库根目录运行。下列脚本只创建新的 dev 批次，保留原 test 记录。三组均使用 M5，程序为每次运行保存配置、初态、seeds、轨迹与窗口记录。绘图需要 Matplotlib。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out=outputs/fit_repeat
mkdir -p "$out"
run_fit() {
  dest=$1
  shift
  python -m benchmarks.run --robot qbot --split dev --methods M5 \
    --geometry-audit --workers 4 --out "$dest" "$@"
}
run_three() {
  dir=$1
  level=$2
  shift 2
  run_fit "$dir/base$level" "$@"
  run_fit "$dir/tight$level" --face-tol-cells 1 "$@"
  run_fit "$dir/support$level" --short-face-support "$@"
}
run_three "$out" 0 --config benchmarks/study.yaml
run_three "$out" 1 --config benchmarks/study.yaml --noise-std 0.01
python -m benchmarks.fit_trade "$out" --plot "$out/fit.png"
python -m benchmarks.fit_probe "$out/probes.csv"
python -m benchmarks.fit_trade "$out/fresh" --fresh
run_three "$out/fresh" 1 --config "$out/fresh/study.yaml" \
  --dev-manifest "$out/fresh/qbot_dev.json"
python -m benchmarks.fit_trade "$out/fresh" --validation
```

#### 数据位置与核验

原批次位于 nav_core/outputs/fit_trade。base、tight、support 分别代表默认 6 cm、全局 4 cm 和短墙修正。后缀 0 与 1 对应无噪声和 1 cm 噪声。fresh 单独存放 12 对新场景。选用新的输出目录可避免覆盖已有结果。

- **fit_summary.csv**　各组到达、无解、符号变化、点更新量和模型时序。**fit_cases.csv** 按案例保存结果。两批合计 216 条轨迹，61,701 拍控制，1,575 次局部求解。
- **probes.csv**　240 张地图各查三种拟合，共 720 行。可按角度、宽度、seed 和噪声复核第 07.9 节热图。
- **代码**　几何算法见 mapping/obstacles.py，固定状态查询见 safety/cbf_filter.py。实验和统计见 benchmarks/fit_trade.py、fit_probe.py。技术记录见 docs/29、30。

> **可复现性**　程序复核动力学、终止事件、间距和 FIFO 记录。新实验中 60 条无噪声基线与全局 4 cm 轨迹及控制均与上轮一致。不同机器上的实际求解耗时可能不同。
