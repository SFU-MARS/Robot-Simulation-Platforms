# 05 Safety filter：backup filter、witness 与 2D primitive

## 能否提前发现 strict HJ-CBF 即将不可行？

[主实验配置](../nav_core/benchmarks/study.yaml)只记录这些量，不改变控制。见[决策和实验](25_solver_decision.md)、[60 个案例的预警评估](24_async_repair.md)。以下 margin 均基于当前 scene，单位为物理毫米。代码在输出时从模型长度单位换算。

对一次控制决策内的每个 substep，记 `z` 为该步预测起点，`U` 为加入 nominal 各轴取值的有限候选控制集。当前场包含 primitive union 和已经发布的 corner 修复。定义为

```text
h           = HJ_margin(z) - margin
best        = max over u in U of h(step(z,u))
target      = (1 - gamma) * h
slack       = best - target
forced_drop = best < h
```

周期日志中的 `h_mm` 取第一步起点，`best_slack_mm` 取所有 substep 的最小 slack，`forced_drop` 表示**至少一步**出现强制下降。这几个量的极值可能来自不同 substep。负 slack 说明采样控制集当前已经不可行。正 slack 也可以伴随强制下降。例如 `h=10 mm`、`gamma=0.2` 时，阈值为 8 mm。若最优后继为 9 mm，slack 为 1 mm，全部候选仍会损失 margin。若最优后继为 7 mm，即使它非负，严格条件也已失败。常规 fallback 选择后继 margin 最大的候选，同时记录失败。

[Monitor](../nav_core/nav_core/safety/feasibility.py) 取过去 0.3 s 内最早的可行样本。净下降率 `r=(h_old-h_now)/(t_now-t_old)` 为正时，输出 `eta_s=h_now/r`。观测缺失、h 为负或严格条件失败时清空历史。计算使用名义决策周期。外推包含已经观测到的地图跳变，不能预知新障碍物。它估计的是按近期趋势耗尽 margin 的时间，和最优 slack 首次变负的时刻可能不同。

| 信号 | 含义与用法 |
|---|---|
| `warning` | 当前周期可行，ETA 至多一秒。回看首次失败前的接近过程。 |
| `stale_warning` | 预警且存在任意滞后窗口。再看 `stale_here` 判断是否覆盖当前位置，并对同一状态比较新旧场。 |
| `warning && forced_drop` | 更有选择性地定位控制余量下降。直接切换贪心控制的实验降低了到达率。 |
| `best_slack_mm < 0` | 采样集已不可行。进一步区分下降过快、最优后继为负和当前已为负。 |

Filter 只能检查当前场。两个周期之间有 `h_new(x_next) = h_old(x_next) + delta_scene(x_next)`。一次向下的场跳变可以超过严格可行控制留下的 margin。应先借助 audit 定位跳变，再讨论 gamma 或额外 buffer。仅凭 stale warning 无法判断是哪一个窗口导致了跳变。

---

[19 仿真命令、对照实验与 QBot 超时诊断](19_simulation_runs.md)

代码：[`nav_core/safety/backup_filter.py`](../nav_core/nav_core/safety/backup_filter.py)（`BackupFilter`、`Scene`、从地图到面）+ [`nav_core/safety/witness.py`](../nav_core/nav_core/safety/witness.py)（后路搜索）。primitive 的 value 来自离线导出的 `V₀`，由 fast-brt 的 [`fast_brt/query.py`](../fast-brt/fast_brt/query.py) 查询（纯 numpy）。

> 2026-11-22 从 Hu-Hanyang/FaST-BRT 迁过来（roadmap 第 4 步），原名 witness gatekeeper / `FastBrtGatekeeper`。旧仓库不再使用。

先给出当前选择：默认运行 **`MPPI + hj_backup`**。这里的 HJ 部分负责根据 reusable primitives 提出避障控制，backup 部分负责检查执行后是否仍有一条可承诺的 safe continuation。`hj` 和 `hj_cbf` 是重要的研究对照，但没有同等的 backup certificate。

| mode          | 主要作用                           | 当前 claim                                                  |
| ------------- | ---------------------------------- | ----------------------------------------------------------- |
| `backup`    | 只用 witness gate 检查 nominal     | 有几何 backup certificate，但可能过于保守                   |
| `hj`        | 用 HJ value 做经典 switch          | 无完整保证；对 corner leakage 和数值误差敏感                |
| `hj_cbf`    | 用离散 HJ-CBF 条件尽量少改 nominal | 实验性；没有完整形式保证                                    |
| `hj_backup` | HJ 提议，backup 最终验收           | 当前默认；certificate 来自 backup，而不是 local update 本身 |

## 5.1 安全是怎么定义的

机器人恒速前进、**停不下来**。所以"安全"不能定义成"来得及刹车"，只能定义成：

> **永远存在一条可以一直走下去而不碰障碍的路。**

最简单的"一直走下去"是**绕最小圆**（loiter circle）：方向打死，绕半径 R 的圆一直转。于是得到 backup filter 的规则：

> 接受 nominal 的命令，当且仅当执行完之后，能找到一条 **witness**：
> 一段 rollout 轨迹，全程保持 clearance，**末端停在一个完全自由的 loiter circle 上**。
>
> 找不到就拒绝，改为执行上一周期已经验证过的 witness。

在静态环境、conservative mapping 和 robot 没有偏离 committed plan 的假设下，这形成 **recursive feasibility**：只要出发时有一条 witness，之后每一步要么接受新命令并提交新 witness，要么继续执行旧 witness。Sensor interruption 导致 robot 停车后，ROS node 会丢弃旧 commitment，并从恢复位置重新认证。

**安全不依赖 HJ value 算得准不准。** value 只用来提供候选控制、加速搜索；最终放行与否由 witness 的几何验证决定。

## 5.2 一个周期里 backup filter 做什么

`BackupFilter.__call__(x, w_nom, grid)`：

```
1. scene(x, grid)              构造这一帧的 Scene（region + primitive）
2. 首次调用：在起点先找一条 witness；找不到 → RuntimeError（机器人不出发）
3. 模拟 nominal 的这 0.2 秒    arc_step 走 n_sub 个 sub-step，记录最低 margin
4. 从终点找新 witness
      找到 → 放行 w_nom，存下新 witness
      没找到 → 拒绝，返回上一周期存的 witness 的前 n_sub 步（之后接着绕 loiter circle）
5. 返回 n_sub 个 turn rate（物理单位）
```

`n_sub = ctrl_dt / sub_dt`，Burger 是 `0.2 / 0.05 = 4`。所以每个控制周期输出 4 个 zero-order-hold 的 turn rate。

### witness 搜索（`witness.find_witness`）

从给定状态出发，按优先级把一批候选控制序列**一次性批量 rollout**（`arc_step` 是精确的圆弧积分）：

1. **HJ 控制**：最近的那个 primitive 的 `ω = w_max · sign(∂V/∂θ)`（`Scene.hj_control`，闭环，每步重新查询）；
2. 恒定左转 `+1`、恒定右转 `−1`、直行 `0`；
3. "先直行 k 步再打死"的组合（k = 5, 10, 15, …）。

Burger 的配置下 horizon = 2.0 模型时间、`sub_dt = 0.05`，所以 K = 40 步，一共 **17 条几何候选 + 1 条 HJ 候选**。

对每条 rollout：

- 全程 `margin > clearance`（margin 来自 scene，见 §5.4）；
- 终点状态的 **loiter circle**（左右各试一次，72 个采样点）整圈都 `margin > clearance`。

第一条同时满足的就是 witness。都不满足则返回 `None`。clearance 必须盖住采样间隙（`witness_slack`：圆弧上 `dt/2`，圆上 `2R·sin(π/144)`），否则直接报错。

旧仓库里的 B&B 搜索、prefix witness、deadline 等选项没有迁过来（实验里一直用的是 dive）。

## 5.3 2D primitive：一条边一个，value 从同一个 V₀ 查出来

### 为什么需要它

直接对整个场景解一次 HJ value function 是很贵的，而且地图每个周期都在变。做法是：

> 把障碍拆成一条条**面（face）**，每个面对应一个 primitive；
> 所有 primitive 的 value **由同一个离线 `V₀` 平移旋转得到，不用重新求解**。

### 标准 primitive 和长度平移

长度为 L 的 primitive 是一个沿局部 x 轴、很薄的矩形 `|p_x| ≤ L/2, |p_y| ≤ L/(2√α)`，**线性编码**：

```
ℓ_L(p) = max(|p_x|, √α |p_y|) − L/2
```

L 只以常数 `L/2` 出现，所以 `V_L = V₀ − L/2`（`V₀` 是 L = 0 的核），对任意 L 精确成立；位姿平移 `V(x) = V₀(g⁻¹x) − L/2`，`g = (c, β)`。二次编码（`max(p_x², α p_y²) − L²/4`）保留成选项（导出时 `--encoding quadratic`，filter 用 `v0=` 指定文件），用来比较两种编码的差距；它的数值误差大，见 [10 §10.3](10_primitive_alpha_accuracy.md)。

### 离线 V₀

**精度规则**：要进 local update 的 primitive 必须用 `accuracy="low"`（local update 的 kernel 是一阶格式，两边格式不一致时修正区域会扩张到整张网格）。`medium` 的 `V₀` 更准（线性编码前沿平均误差 0.036 R，low 是 0.088 R），只用于点查询，暂时不能用于 local update。backup filter 的安全不依赖 `V₀` 的精度，两种都能用。

`V₀` 在 mars-14 上用 odp 解一次（fast-brt：`python -m fast_brt export-v0 --config configs/v0_dubins_3d.json`），只存最后一层：线性编码、`accuracy="low"`（默认）、241×241×60 网格、[−6, 6]²、α = 20、BRT、T = 2。文件约 14 MB，路径写在 `robots/burger.yaml` 的 `base_value`（`fast-brt/results/v0/…npz`，不进 git）。α 由 `V₀` 决定。在线只做插值，40 个面 × 2000 个状态约 7 ms。

### 内移放置（默认）

对面 `(a, b, n)`（n 指向自由空间），矩形朝向自由空间的那条边和面重合，厚度全在障碍内：`c = (a+b)/2 − n·L/(2√α)`。BRT 朝自由空间一侧的范围只由 L 决定，长面不用切段（[10 §10.2](10_primitive_alpha_accuracy.md)）。`fast_brt.query.PrimitiveV0.place` 还做两件事：

- **短面延长**：短于 `l_min = 2·dx·√α`（0.45 R，Burger 上 4.5 cm）的面对称延长到 `l_min`；
- **长面厚度封顶**：长于 `l_ref`（V₀ 网格可靠区能放下的最长面，4 R = 0.4 m）的面长度不变，厚度封顶为 `l_ref/√α`，面中段取长度 `l_ref` 的面中心处的值。对封顶后的矩形这是精确的，实测 L = 8、16 R 的前沿误差和 L = 4 R 相同。二次编码用 `ℓ_q = ℓ_l(ℓ_l + L)`（严格递增）从参考面换算，连续意义下同样精确；但二次编码的数值误差随 L 变（面越长越准），换算只能沿用 L = 4 R 参考面的误差，所以长面会比直接求解多低估约 0.04–0.06 R（81 网格一阶格式的测试）。线性编码没有这个问题。

离网格边缘 vT 以内的值会被边界条件扭曲，落在这里的点返回下界 `min_{可达范围} ℓ`（保守，且 ≥ 0）。

旧的放法（`placement="centered"`，以面为中线，配合 `cut=True` 把面切成 ≤ `2 h_max √α` 的小段）仍然保留成选项，用来对比。

## 5.4 Scene：把 region 和 primitive 粘起来

累积地图里自由区域可能带洞（孤立的柱子），所以 `Scene` 同时带着 region 的 ring 和 primitive：

| 接口                   | 来源                                                                           | 作用                                       |
| ---------------------- | ------------------------------------------------------------------------------ | ------------------------------------------ |
| `margin(xy)`         | 到 region boundary 的 signed distance；3D 默认再和 primitive rectangles 取 min | witness 的 geometric clearance check       |
| `value(states)`      | **primitive**：`V₀` 查询，各面取 min                                  | HJ value（`hj` / `hj_backup` mode 用） |
| `hj_control(states)` | 最小值对应的 primitive 或修正窗口的`∂V/∂θ` 符号                           | HJ 候选                                    |
| `frames`             | primitive 矩形 (center, half_len, half_wid, β)                                | 画图、检查                                 |
| `clearance`, `T`   | profile 的 1.5 cell；horizon                                                   | 采样余量；rollout 长度                     |

Region 是 witness certificate 的基础几何。Burger 默认还把 primitive rectangles 加入 `margin`，只会进一步缩小可接受区域；QBot 默认 `rect_margin=False`，因为大 footprint 下 rectangles 过于保守。HJ values 则负责 proposal 和 search ordering。

## 5.5 关键参数

```python
BackupFilter(profile,
             v0=None,               # PrimitiveV0 或 V₀ 文件；None：profile 的 base_value
             unknown="occupied",    # occupied | free
             primitives="faces",    # faces | rings
             placement="inward",    # inward | centered
             cut=False,             # 只配合 centered 用
             horizon=2.0,           # 模型时间单位
             sub_dt=0.05,
             clearance=None,        # 默认 1.5 cell
             h_max=None,            # cut 时每段伸出的上限，默认 1 cell
             use_hj=True)           # HJ 候选放在最前面
```

| 参数          | Burger 实际值                  | 说明                                                                                            |
| ------------- | ------------------------------ | ----------------------------------------------------------------------------------------------- |
| `clearance` | 1.5 cell = 3 cm = 0.3 模型单位 | 覆盖栅格分辨率带来的误差：marching squares 的等值线和格心距离可能比真实自由空间多出约 1 个 cell |
| `horizon`   | 2.0 模型单位 = 2.0 s           | witness 的 rollout 长度，K = 40 步                                                              |
| loiter 半径 R | 1 模型单位 = 0.1 m             | 等于转弯半径                                                                                    |

`primitives` 的两个取值：

- **`"faces"`（默认）**：primitive 来自障碍层的 face（已按 footprint 外推），`unknown="occupied"` 时再加上 frontier 边。同时 `filter.obstacles` / `filter.events` 带稳定 ID，给 leaking-corner 用。
- **`"rings"`**：primitive 直接取 region 每条 ring 的边（早期做法，保留做对比）。

## 5.6 结构性限制：窄通道进不去

loiter circle 需要的自由空间：

```
   圆直径              2R = 0.2 m
 + 车身两侧            2 × 0.124 m
 + clearance 余量      ≈ 0.04 m
 ≈ 0.49 m 宽
```

`hj_reach_target` 里 obstacle 1 和北墙之间只有 **0.4 m**。机器人（半径 0.124 m 的圆）只要 0.25 m 宽，物理上过得去，但进去之后放不下 loiter circle，后路断了，**backup filter 永远不放行**。于是机器人在入口外绕圈直到超时。

这不是 bug，是 constant-speed 模型加 loiter 终端集合的固有保守性。**能刹车的 Dubins4D（QBot）没有这个问题**：它的后路可以是"直接停下"，不需要一块能绕圈的空地。

同理，`unknown="occupied"` 要求**第一帧扫出的自由空间就能放下 loiter circle**，于是 lidar 量程有下限：

```
range ≳ footprint_radius + 2 × 转弯半径 + 余量 ≈ 0.36 m（Burger）
```

量程 0.3 m 时遮挡场景 23 次实验全部 `init_failed`（机器人不出发，这是安全的失败方式）。

## 5.7 失败状态

| 状态             | 触发                                                        | 含义                                                       |
| ---------------- | ----------------------------------------------------------- | ---------------------------------------------------------- |
| `init_failed`  | 第一个周期在起点找不到 witness（`backup`、`hj_backup`） | 起点无法认证，机器人不出发                                 |
| `filter_error` | 后续周期 filter 抛`RuntimeError`                          | 例如机器人跑到 region 外面                                 |
| `unsupported`  | `NotImplementedError`                                     | profile 使用了尚未接入的 dynamics（Dubins 3D / 4D 已支持） |

这三种都**不会悄悄降级**，而是让 episode 停下来并记录原因，避免把"没检查"当成"安全"。

## 5.8 四种 filter mode

代码：`backup` 在 [`backup_filter.py`](../nav_core/nav_core/safety/backup_filter.py)，`hj` 和 `hj_backup` 在 [`hj_filter.py`](../nav_core/nav_core/safety/hj_filter.py)，`hj_cbf` 在 [`cbf_filter.py`](../nav_core/nav_core/safety/cbf_filter.py)。四者共用 [`scene.py`](../nav_core/nav_core/safety/scene.py)，通过 `make_filter(profile, kind)` 构造。

| mode          | 每个周期做什么                                                                                                                                                      | 安全                               |
| ------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------- |
| `backup`    | nominal 走完之后有 witness → 放行；否则执行已提交的 witness                                                                                                        | 有保证（几何）                     |
| `hj`        | 预测 nominal 这一周期的 n_sub 个子步，**距离余量**都大于 `margin` → 放行；否则执行最近那个 primitive 的 `u* = w_max·sign(∂V/∂θ)`（每个子步重新查询） | **没有保证**                 |
| `hj_backup` | 先按`hj` 得到这一周期的候选控制（nominal 或 `u*`），再交给 backup：候选走完之后有 witness → 执行候选；否则执行已提交的 witness                                 | 有保证（backup 兜底）              |
| `hj_cbf`    | 每个 sub-step 在有限 control candidates 中，选择满足离散 barrier condition 且最接近 nominal 的控制                                                                  | 实验中更平滑，但没有完整 guarantee |

**距离余量**（`Scene.hj_margin`，fast-brt 的 `PrimitiveV0.margin`）：每个面的值先换回线性编码（二次编码用 `z = (√(L²+4V) − L)/2`），再除以 `max(1, √α)`，单位是长度。线性编码的 ℓ 在位置上是 √α-Lipschitz 的；同一控制下，从两个只差一个平移的状态出发，轨迹也只差这个平移，所以 V 也是 √α-Lipschitz 的。于是余量 d 表示：同朝向、位置偏差 d 以内的状态都在 BRT 外。两种编码含义相同，`margin` 用米给。

- `hj` 只看 primitive，**不构造 region**（离开 region 不会中止 run，一直走到真正碰撞）；`unknown="occupied"` 时 frontier 边也是 primitive。默认 `margin = 0`（经典 HJ filter）。
- `robust=True`：余量再加上 clearance（1.5 格）和子步之间的采样间隙 `(v + v·T·ω_max)·dt/2`（`|∂V/∂θ| ≤ √α·v·T`：同一控制下转过 Δθ 的初始朝向给出转过 Δθ 的轨迹）。Burger 上是 3 cm + 7.5 mm。
- `hj_backup` 默认使用 2 cm margin（约 0.2 R）。在早期 Burger experiments 中，`margin = 0` 时 backup 总是先介入，行为与 `backup` 相同；正 margin 才能让 HJ proposal 更早产生可观察的作用。

Burger 默认场景（pursuit，(−0.8, −0.8, 0.2) → (0.7, 0.2)）的余量扫描（`hj`：结果、介入次数、最小距离；`hj_backup`：结果、HJ 介入 / backup 介入、最小距离）：

| margin | `hj`           | `hj` + robust    | `hj_backup`                       | `hj_backup` + robust |
| ------ | ---------------- | ------------------ | ----------------------------------- | ---------------------- |
| 0      | 到达，8，1.3 cm  | **碰撞**，55 | 到达，0 / 10，4.3 cm（=`backup`） | 到达，53 / 14          |
| 1 cm   | 到达，33，1.4 cm | 超时，117          | 到达，20 / 16                       | 超时，105 / 12         |
| 2 cm   | 到达，48，1.3 cm | 超时，123          | 到达，24 / 17（默认）               | 到达，98 / 7           |
| 5 cm   | 超时，115        | 超时，137          | 到达，83 / 19                       | 到达，106 / 10         |
| 10 cm  | 超时，139        | 超时，142          | 到达，109 / 9                       | 超时，132 / 10         |

`hj_backup` 在这组实验中没有碰撞，余量越大 HJ 越早介入，太大时会超时。`hj` 的余量加大**不会变安全**：它一直处在逃逸模式里，`u*` 只顾最近的面，在拐角处被困住（下面的诊断）。

批量对比（`experiments/filter_batch.py --filters backup hj hj_backup --nominals pursuit mppi`，unknown occupied，默认 `V₀`，默认 margin，**不加拐角修正**，机器人半径 0.124 m，2026-11-23），到达 / 碰撞 / 超时，括号里是介入率；原始数据 [`figures/batch_filter_modes.csv`](figures/batch_filter_modes.csv)：

| 场景          | nominal | `backup`           | `hj`                       | `hj_backup`（margin 2 cm） |
| ------------- | ------- | -------------------- | ---------------------------- | ---------------------------- |
| hj（26 次）   | pursuit | 15 / 0 / 11（0.26）  | 17 /**9** / 0（0.20）  | 15 / 0 / 11（0.45）          |
|               | MPPI    | 15 / 0 / 11（0.080） | 19 /**7** / 0（0.029） | 15 / 0 / 11（0.34）          |
| 柱子（28 次） | pursuit | 28 / 0 / 0（0.072）  | 27 /**1** / 0（0.069） | 28 / 0 / 0（0.22）           |
|               | MPPI    | 28 / 0 / 0（0.015）  | 28 / 0 / 0（0.003）          | 28 / 0 / 0（0.19）           |
| 遮挡（23 次） | pursuit | 19 / 0 / 4（0.19）   | 20 /**3** / 0（0.16）  | 13 / 0 / 10（0.46）          |
|               | MPPI    | 17 / 0 / 6（0.048）  | 22 /**1** / 0（0.019） | 15 / 0 / 8（0.34）           |

- **`hj` 会撞**：hj 和遮挡场景都有碰撞，柱子场景（只有一个孤立障碍）pursuit 也撞了 1 次。它从不超时，也最快（6–20 ms/step，backup 19–35 ms）。这就是 local update 要修的情况。
- **两种 backup 模式均未记录到碰撞**：三个场景都没有碰撞，到达数和 `backup` 接近（遮挡场景少 2–6 次）。介入率高（0.19–0.46），因为 HJ 在 BRT 外 2 cm 就开始避让，每次 HJ 逃逸都算一次介入。
- 加上拐角修正（local update）以后的对比见 [13](13_online_local_update.md) §13.7。

### `hj` 为什么会撞（`experiments/hj_failures.py`）

对 MPPI + `hj` 在 hj 和遮挡场景里的每次碰撞，找出机器人**进入真实 BRT** 的那个周期（从那以后，任何控制在 T = 2 内都会撞；用 315 条 rollout 检查：先保持 w₁ 走 k 步再换 w₂，精确圆弧），在那个状态上看：

| 分类                     | 判据                                                                          | margin 0            | margin 0 + robust |
| ------------------------ | ----------------------------------------------------------------------------- | ------------------- | ----------------- |
| **leaking corner** | `U > 0`，而且**每个面单独**（只有它的矩形）都还能逃，但合在一起逃不掉 | **9**         | **27**      |
| 单个面（`V₀` 算小了） | `U > 0`，但某一个面单独就已经逃不掉                                         | 1（`U = +0.051`） | 0                 |
| filter 已经知道          | `U ≤ 0`，逃逸来得太晚                                                      | 1                   | 1                 |

- 进入真实 BRT 的时候，`U` 大多在 +0.05 到 +1.8 之间（robust 时 +0.2 到 +2.8），filter 认为安全；之后 4–12 个周期（0.8–2.4 s）才撞上；
- 进入之后"最近的面"在 2–6 个面之间切换：机器人卡在拐角里，`u*` 每次只躲最近的那个面；
- robust 让 `hj` 更早、更久地处在逃逸模式里，失败从 11 次变成 28 次，几乎全是拐角；
- 所以 `hj` 碰撞的主因是**并集 `min_i V_i` 在拐角处漏，加上只躲最近的面**，不是 `V₀` 的精度，也不是余量不够。这正是 local update 要修的：在拐角附近重算 value，让 `U` 在进入真实 BRT 之前就变成负的。

"逃不掉"用的是有限条 rollout，是下界（漏掉的逃路会算成逃不掉），但每个面单独"能逃"是找到了具体的逃路，所以"每个面单独都能逃"这一条是可靠的。

## 5.9 Backup 到底预测多久？

[BackupFilter](../nav_core/nav_core/safety/backup_filter.py) 保存一条**可执行的后续轨迹**。启动时 `_start` 必须从实测状态找到一条，否则拒绝出发。每个周期，`_gate` 先模拟提议的一个控制周期，每个子步后都要求 `Scene.margin > clearance`。再从预测终点用 `_find` 找新后路。找到就保存新计划并执行提议。任一检查失败，就执行旧计划前 `n_sub` 步，移除已执行部分，用终端动作补齐尾部。下周期再试。

`backup` 直接检查 nominal command，`hj_backup` 检查 [HJ switching](../nav_core/nav_core/safety/hj_filter.py) 的输出。两者默认都用 `use_hj=True`，把 HJ 候选排在 witness 搜索首位。设为 false 只移除该候选。搜索独立于 MPPI 采样，[witness.py](../nav_core/nav_core/safety/witness.py) 批量 rollout 候选，再按优先级选第一条可行轨迹。

| [SceneFilter 默认值](../nav_core/nav_core/safety/scene.py) | Burger        | QBot           |
| --------------------------------------------------------- | ------------- | -------------- |
| 控制周期 / 物理子步                                       | 0.20 / 0.05 s | 0.10 / 0.05 s  |
| 提议步数`n_sub`                                         | 4             | 2              |
| 一个模型时间单位                                          | 1 s           | 2 s            |
| 模型单位下`horizon / sub_dt`                            | 2 / 0.05      | 2 / 0.025      |
| `K = round(horizon / sub_dt)`                           | 40（2 s）     | 80（最多 4 s） |
| 默认`clearance`（1.5 格）                               | 0.03 m        | 0.06 m         |

- **Burger** 先试每步更新的 HJ feedback，再试最大左转、最大右转、直行，最后试直行 5、10、…、35 步后最大左转或右转。共 18 条。终点还须能持续向左或向右绕圈（半径 0.10 m，每侧采样 72 点）。即使前 2 秒畅通，终点没地方绕圈也会被拒绝。
- **QBot** 六条候选都用 `a = clip(-v / sub_dt, -a_max, a_max)`，各变量单位须一致。转向先试 HJ feedback，再试 `[1, -1, 0, 0.5, -0.5] * w_max`。必须在 K 步内停下。以 0.8 m/s 直行、0.5 m/s² 制动为例，32 步即 1.6 s 后停下，行驶 0.64 m。其余控制补零。倒车也能制动。

下面的 Python factory 可以调整 `horizon`、`sub_dt`、`clearance` 和 `use_hj`。子步须整除控制周期，余量须覆盖采样间隙。延长 horizon 会改变搜索和开销，未必提高通过率。候选集合见 `candidate_controls` 和 `W_BRAKE`。搜索失败只能说明这些候选不可行。

witness 的安全论证依赖静态场景、已知自由空间持续有效、定位与动力学跟踪准确和足够的余量。建图误差、延迟和障碍物变化可能破坏这些条件。即使 HJ 判断可行，几何检查也可能拒绝，尤其是 Burger 没有空间绕圈时。对照结果见 [16 §§16.6–16.8](16_safety_conditions.md)。

```python
from nav_core.robots import load_profile
from nav_core.safety import make_filter

gate = make_filter(load_profile("qbot"), "hj_backup", unknown="occupied",
                   placement="inward", horizon=2.0, sub_dt=0.025,
                   clearance=0.06, use_hj=True, corners=False)
assert (gate.n_sub, gate.K) == (2, 80)
```
