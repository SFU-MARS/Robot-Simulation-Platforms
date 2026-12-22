# 15 QBot（Dubins 4D）：从离线 V₀ 到在线导航

[19 仿真命令、对照实验与 QBot 超时诊断](19_simulation_runs.md)

2026-11-23 开始。Burger（恒速 Dubins 3D）的整条链路跑通以后，把同一套方法搬到 QBot：车能加速、刹车、倒车，状态多了速度 v 这一维。

先看结论：QBot 已经支持 offline 4D `V₀`、4D MPPI、four filter modes 和刹停 witness。`backup` / `hj_backup` 在记录的 batches 中没有 collision。4D corner correction 已实现；按代价合并 windows 以后（[16 §16.9](16_safety_conditions.md)），每个 control period 的 solve time 已低于 0.1 s，但能刹车时收益小，因此仍默认关闭；ROS adapter 和 Gazebo Classic 模型已完成，待桌面验证（§15.9）。

## 15.1 机器人和单位

**QBot = Quanser QBot Platform**（hj_nav 论文的实验平台）。

| 项 | 值 | 来源 |
| --- | --- | --- |
| 底盘 | 六边形，对边 570 mm，高 227 mm；两轮差速 + 万向轮 | Quanser 规格表 |
| 机器人半径 `footprint_radius` | 0.285 m（以两驱动轮中点为圆心） | 同上；QLabs：底盘坐标系在两驱动轮中间 |
| 轮距 | 0.390 m | QLabs QBot Platform 文档 |
| LiDAR | 在底盘坐标系前方 0.221 m、离地 0.207 m；每秒 16,800 点 | QLabs、规格表 |
| 加速度 a | [−0.5, 0.5] m/s² | hj_nav 论文 `sections/Simulation.tex` |
| 转向率 ω | [−0.5, 0.5] rad/s | 同上 |
| 速度 v | [−0.2, 0.8] m/s | 同上 |

profile 在 `robots/qbot.yaml`：软件截断量程 2.0 m，控制周期 0.1 s（10 Hz），地图分辨率 4 cm。

**模型单位**（fast-brt 解 V₀ 用的无量纲单位）：时间单位 1/ω_max = 2 s，长度单位 v_max/ω_max = 1.6 m。于是 ω_max = 1、v_max = 1、v_min = −0.25、a_max = 1.25。速度的单位是 1.6 m / 2 s = 0.8 m/s，所以 −0.2 m/s 在模型里是 −0.25（第一版配置误写成 −0.125，已改正）。

**状态顺序**：nav_core 里 4D 的状态是 (x, y, θ, v)，前三维仍是位姿，建图、LiDAR、ROS 的代码都不用改；fast-brt 的 V₀ 是 (x, y, v, θ)，只在查询 V₀ 时换顺序（`Scene._v0_states`）。控制是 (a, ω)。

## 15.2 速度上下限怎么进 HJ

odp 的 `DubinsCar4D` 对 v 没有任何限制。有两种做法：

| 做法 | 怎么做 | 问题 |
| --- | --- | --- |
| **动力学限幅**（采用） | v 到了 v_min 就不能再减速、到了 v_max 就不能再加速（HJ_local_update 的 `dubins_4d`）；v 轴正好是 [v_min, v_max] | 疑点只有 v 边界上外推的虚拟格点，已验证没影响 |
| hj_nav 的速度带 | v 轴取宽，把 v < v_min − 0.05 和 v > v_max + 0.05 两条带子当障碍并进 avoid set，再乘 λ = 10⁴ | 单位混用（m/s 和 m² 取 min），λ = 1 时不安全集被数值误差撑大约 1 m（`~/Codes/hj_nav/BRT_payoff_fix_record.md`）；还允许用到 0.85 m/s |

`fast-brt/experiments/speed_limits_4d.py` 在半平面墙和一个 primitive 线段上比了三种设置（限幅、限幅且 v 轴加宽、λ 速度带），以 rollout（枚举一大批 bang-bang 控制序列模拟出的最好结果）为真值：**三者的值相差 < 10⁻⁴**。限幅最简单，V 一直是长度单位，所以用它。

同一实验发现一阶格式（odp 的 `low`）在粗网格上对少数状态**偏乐观**，集中在 v = v_max、加速冲过线段端点的那类逃法上：

| 网格（模型单位） | 误判为安全的比例 | v_max 处偏差的中位数 |
| --- | --- | --- |
| dx 0.05，θ 36，v 11 | 0.10% | +0.0073 |
| dx 0.05，θ 72，v 21 | 0.17% | +0.0075 |
| dx 0.025，θ 36，v 11 | 0.03% | +0.0017 |

误差主要随 x、y 的网格收敛，θ、v 加密几乎没用。α 越大误差越大（α 5 / 10 / 20 / 40：误判 0.03 / 0.00 / 0.10 / 0.23%），差别不大，**4D 也用 α = 20**，和 3D 一致。

## 15.3 离线 V₀

`fast-brt/configs/v0_dubins_4d.json`：

- **时域 T = 1.6**（3.2 s）：numpy 实测，t = 1.6 时值的变化 < 10⁻⁵，1.81 以后不再变化（3D 是 2）。能刹车，所以收敛得快。
- **网格** 385 × 385 × 11 × 36：x、y ∈ [−4.8, 4.8]，取 3T 宽，使长面截断长度 l_ref ≥ 2vT（长面中间段的值才精确）；dx = 0.025（4 cm）；短于 l_min = 0.224（36 cm）的面延长到 l_min。
- mars-14 上解 143 s、192 步，文件 235 MB，在 release `v0-2026-11-23`（`robots/v0_release.yaml`，`python scripts/fetch_v0.py --all`）。

**两项核对**：

1. **odp 和 numpy 一致**：97 × 97 的小配置（`v0_dubins_4d_coarse.json`），odp 解的和 `export-v0 --solver numpy`（`fast_brt.corner.Stepper4D`，逐位等于 HJ_local_update 的 `value_change_numpy`）解的，最大差 1.9 × 10⁻⁶（float32 舍入），零水平集附近没有一个点符号不同。
2. **物理上合理**：正对一面墙全速冲过去，能躲开的最近距离：

| 速度 | V₀ | 只直线刹车需要 |
| --- | --- | --- |
| 0.8 m/s | 0.636 m | 0.640 m |
| 0.6 m/s | 0.388 m | 0.360 m |
| 0.4 m/s | 0.192 m | 0.160 m |

全速时边刹边转能多躲一点；低速时多出的 2–3 cm 是一阶格式往安全一侧的误差。最优控制 u* 是全力刹车加转向。

## 15.4 在线：nav_core 改了什么

| 部分 | 3D（Burger） | 4D（QBot） |
| --- | --- | --- |
| 车（`robots/dynamics.py`） | 恒速圆弧 | 精确解：v 线性变化到上下限为止，位置是 v(cos θ, sin θ) 的解析积分 |
| pursuit | 转向对准目标 | 同上，期望速度 v_max·cos(航向误差)，近目标减速，加速度去追 |
| MPPI | 采样 ω | 采样 (a, ω)；软障碍代价的衰减距离放宽到 filter 的 clearance + 2 cm（见下） |
| 后路（witness） | 进入一个空闲的 loiter circle 绕圈 | **刹停**：每个子步 a = clip(−v/dt, ±a_max)，速度恰好停在 0；候选之间只是转向不同（HJ 的闭环转向，再试 ±1、0、±0.5）。停下就永远安全（障碍不动、地图只会多出空地） |
| `hj` / `hj_backup` | HJ 逃逸 ω = sign(∂V/∂θ) | (a, ω) = (a_max sign(∂V/∂v), sign(∂V/∂θ)) |
| 拐角修正 | 有（[13](13_online_local_update.md)） | 已实现；需要 numba。默认关（收益小）；要开的话用 `corner_grouping="cost"`（[16 §16.9](16_safety_conditions.md)） |

**后路的建模障碍只用可行区域**（`rect_margin`，4D 默认 False）。backup filter 检查后路时，原来的建模障碍是"可行区域之外 ∪ primitive 矩形"。可行区域是地图做距离变换得到的（离任何非空闲格都超过机器人半径的点），本身就是圆角的真实 C 空间，单独用已经安全；矩形只是更保守。对半径 0.285 m 的 QBot，矩形太保守了：

- face 两端各延长一个车半径（方角）；
- 一段边界挨着未知区时，它断开的一端也延长一个车半径；
- 矩形的厚度在面端点之外伸进了空地。

实测：车在离真实障碍 9.7 cm 的地方停下，地图更新后 L 形底边的矩形长到了车身上（建模余量 −0.02 m），从此再也找不到后路，永远停着。只用可行区域以后，MPPI + backup 在竞技场里基本不再介入。3D 的默认值不变。

**MPPI 和 filter 要对得上**：MPPI 原来只对离障碍 3 cm 以内重罚，会规划一条贴边的路，而 filter 要求留 6 cm（1.5 个栅格）的 clearance；4D 的后路是停下，停下后 MPPI 还提同一条路，就僵住了。所以 QBot 的 MPPI 软惩罚衰减距离改成 clearance + 2 cm。

## 15.5 地图

`nav_core/scripts/make_qbot_worlds.py` 生成，放在 `turtlebot3/turtlebot3_controls/worlds/`：

| world | batch 里的名字 | 布局 | 起点、局数 | 主要测什么 |
| --- | --- | --- | --- | --- |
| **`qbot_arena.world`**（竞技场） | `arena` | 照 Quanser 的 3.6 m × 3.6 m 场地。中间一个 L 形（凹角朝左上），西北角附近一根柱子 | 西北角 (−1.4, 1.4)；5 个目标（另外三个角、L 形凹角里、北墙边）× 8 = 40 局 | **凹角**：L 形内角是 primitive union 漏得最多的地方，corner repair 主要修这里 |
| **`qbot_occluded.world`**（遮挡） | `occluded6` | 6 m × 6 m。三面挡墙，每面一端背后藏一个箱子；两根柱子 | (−2.6, 2.6)；6 个目标，35 局 | **late detection**：箱子要绕过挡墙端点才看得到，repair 必须及时算好；拐角多，queue 最长 |

障碍都是 0.4 m 高的 box，LiDAR 扫描平面在 0.207 m。另有窄通道 `gap0.7`–`gap1.2`（一堵墙中间一个缺口），由 `filter_batch.py` 生成。

QBot 宽 0.57 m，障碍又按方角膨胀，所以通道要么约 1 m 宽，要么彻底堵死（小于 0.75 m 的只出现在挡墙背后的口袋和柱子与墙角之间）。最早一版用了 0.75–0.8 m 的通道，扣掉车宽和两侧 clearance 只剩约 6 cm 的活动余量，filter 几乎一直在拦。

## 15.6 结果

批量（`filter_batch.py --robot qbot --filters none backup hj hj_backup --nominals pursuit mppi --t-max 60`，unknown occupied，到达半径 0.2 m，2026-11-23），到达 / 碰撞 / 超时，括号里是介入率；原始数据 [`figures/batch_qbot.csv`](figures/batch_qbot.csv)：

| 场景 | nominal | 不加 filter | `backup` | `hj` | `hj_backup` |
| --- | --- | --- | --- | --- | --- |
| 竞技场（40 次） | pursuit | 14 / **26** / 0 | 20 / 0 / 20（0.52） | 28 / **2** / 10（0.24） | 14 / 0 / 26（0.60） |
| | MPPI | 34 / 0 / 6 | 34 / 0 / 6（0.0） | 34 / 0 / 6（0.019） | 29 / 0 / 11（0.099） |
| 遮挡 6 × 6（35 次） | pursuit | 8 / **27** / 0 | 11 / 0 / 24（0.67） | 14 / **2** / 19（0.36） | 9 / 0 / 26（0.66） |
| | MPPI | 35 / 0 / 0 | 35 / 0 / 0（0.0） | 32 / 0 / 3（0.043） | 24 / 0 / 11（0.15） |

- **`backup` 和 `hj_backup` 都没有碰撞**；`hj` 跟着 pursuit 会撞。这批 runs 没有启用 4D corner correction；该功能后来实现，但默认仍关闭，见 §15.8。
- **MPPI 本身就不撞**，filter 几乎不介入（`backup` 介入率 0），到达数和不加 filter 一样；竞技场剩下的 6 次超时不加 filter 也有，是 MPPI 停在目标附近（障碍软惩罚和到目标的代价平衡住了），不是 filter 造成的。
- **`hj_backup` 超时更多**（MPPI：竞技场 11、遮挡 11）：HJ 在离 BRT 2 cm 时就开始逃逸（刹车加转向），这和 3D 时一样（[05](05_safety_filter.md) §5.8）。
- **pursuit 加 filter 超时很多**：见 15.7 第一条。
- 计算：每步 10–25 ms（不含拐角修正），控制周期 100 ms。

第一轮批量用的是 Burger 的到达半径 0.1 m，终点之一离北墙只有 0.4 m：MPPI 有 17 次停在离目标 0.13–0.31 m 处被算成超时。改成 0.2 m、终点挪到 (−0.4, 1.2) 后重跑，就是上表。

单次（`run_sim.py --robot qbot --x0 -1.2 0 0 --goal 1.2 -1.2`，竞技场，MPPI）：`backup`、`hj`、`hj_backup` 都到达、不撞；没有 filter 时 pursuit 冲进 L 形。`hj` 加 pursuit 从 L 形凹角里出发会撞：和 3D 一样，经典 `hj` 在凹角处漏；这一 run 使用默认设置，没有开启 4D corner correction。

## 15.7 已知问题和下一步

- **pursuit 容易僵住**：pursuit 不看地图，一直朝障碍冲；4D 的后路是停下，停下以后 pursuit 还是同一个方向，于是一直停着（超时）。3D 不会这样，因为后路是绕圈，车一直在动。这是名义控制器的问题。
- **4D 拐角修正的 latency**：一个 window 0.6–1.2 s（numba），见 15.8；按代价合并 windows 以后，等待少了 8–10 倍，每周期 solve time 0.06–0.08 s（[16 §16.9](16_safety_conditions.md)）。
- **ROS 节点**：见 §15.9 和 [14 §14.8](14_ros2_desktop_test.md)。真机需补 LiDAR 安装 yaw（90°），核实 Quanser driver 是否使用 `/cmd_vel` 的 Twist 和从零开始、含前向速度的 `/odom`。在 Jetson 上测每圈约 1680 个点时的建图和 `decide_s`，与 0.1 s 周期比较。

## 15.8 4D 拐角修正（2026-11-23）

**和同事的 4D local update 的关系**：HJ_local_update 里同事（2026-11-16）做完了 4D 的"逐时间步" local update（`numpy_impl/local_update_4d.py`、`hcl_impl/local_update_4d.py`、`compute/direct_4d.py`）。它要每个面每个时间步、和网格严格对齐的值，在线不用（[13](13_online_local_update.md) 的决定）。我们复用的是它的数值格式：`fast_brt.corner.Stepper4D` 逐位等于它的 `value_change_numpy`（`dubins_4d`）。在线用的仍是拐角窗口里的稳态 local update，现在推广到了 4D。

**窗口**：3D 的窗口半宽 = reach（v·T）+ 1.5。4D 若照搬，reach = v_max·T = 1.6 个单位（2.6 m），太大；而且车能刹车，单个面的 BRT 只伸出约 0.4 个单位（刹车距离）。所以 4D 的窗口按刹车距离定（`fast_brt.corner.window_defaults`）：影响范围 1.5·v_max²/(2a_max) = 0.6，半宽 0.6 + 0.8 = 1.4，边缘冻结带 0.6，dx 0.05（8 cm），v 和 θ 用 V₀ 的 11 和 30 个点：每个窗口约 107 万个点。dV/dv 的上下界（决定 v 方向的耗散）在一次求解里只从 U 算一次。

**L 形凹角**（两面 3.2 m 长的墙，真实 V₀，和同一窗口上推进到收敛的直接求解比）：

| 窗口（θ、v、dx） | 点数 | 稳态更新 | 并集漏的状态 | 修正后 | 零水平集附近 \|V − 联合\| 平均 / 最大 |
| --- | --- | --- | --- | --- | --- |
| 30、11、0.05（默认） | 107 万 | 1.1 s（直接求解 11.5 s） | 493（0.19%），U 最大 0.17 | 3 | 0.0032 / 0.069 |
| 20、6、0.05 | 39 万 | 0.7 s | 320 | 8 | 0.0038 / 0.087 |
| 20、6、0.0625 | 27 万 | 0.5 s | 182 | 4 | 0.0053 / 0.113 |

漏只在 30–80 cm/s 的速度上出现，全部在拐角 0.65 个单位（1 m）以内，在可用区里面。修正后 V ≤ U 处处成立；剩下的几个点只差 0.0002–0.006。粗窗口快不到一倍，误差也变大，不划算。

**问题是速度**：真实地图上的窗口要 5–6 s（竞技场里一个窗口包进了 24 个面、37 对拐角，并集 U 的插值和 1271 轮更新各占一半）。为此加了 `PrimitiveV0.min_value`：面按由近到远处理，一个面在某点不可能低于当前最小值（V₀ ≥ ℓ₀ − drop，drop = 网格上 ℓ₀ − V₀ 的最大值）就不插值，结果和 `value()` 逐位相同，U 从 11.1 s 降到 2.9 s。QBot 的控制周期 0.1 s、全速 0.8 m/s，5 s 的求解即使放到后台线程也赶不上。

**闭环**（`hj` + pursuit，从 L 形凹角出发到 (−1.3, 0.2)）：不修正时到达，最近 2.0 cm；修正、`delayed`（如实算入求解时间）时到达，最近 4.7 cm，17 次求解共 142 s；修正、`sync` 时 276 次求解共 1800 s，而且超时。

**numba 编译**（2026-11-23，用户选的方向：方法不变、任意角度都能用）：`fast_brt/corner_numba.py` 把稳态更新的循环（同样的 Jacobi 轮次、同样的 32 位算术）和窗口初值 U 的剪枝插值编译成多线程代码，和 numpy 版**逐位相同**（测试 `test_numba_backend_is_bit_for_bit_numpy`，3D 和 4D）。numba 是可选依赖：装了就自动用（`backend="auto"`），没装照旧走 numpy。另外起始区域的矩形代价改成只在 x-y 平面上算。在 Humble 的 Python（3.10、numpy 1.21.5）上装 `numba==0.56.4`，12 线程：

| 竞技场里最大的窗口（24 个面、37 对拐角） | numpy | numba |
| --- | --- | --- |
| 整个窗口 | 12.9 s | **0.95 s** |
| 其中稳态更新（1271 轮） | 9.2 s | 0.77 s |
| 其中初值 U 等其余部分 | 3.6 s | 单线程 1.0 s；并行后整个窗口减去更新只剩 0.18 s |
| 竞技场全部 12 个窗口 | — | 14.1 s |

闭环（`hj` + pursuit，从凹角出发）：`delayed` 24 次求解、平均 1.24 s，到达，最近 4.7 cm（numpy 版 145 s，现在 34 s）；`sync` 276 次求解、平均 0.59 s。

**还剩两个问题**：

1. **重算太频繁**：`sync` 时 300 个周期重算了 276 次。地图提取出的面每个周期都在抖，超过 `corner_reuse`（4D 是 0.02 个单位 = 3.2 cm）就重算。
2. **延迟约 1 s**：QBot 全速 0.8 m/s 时，一次求解期间车走 0.8 m，后台线程拿到的窗口总是旧的（`delayed` 时 1118 个"拐角 × 周期"用的是过时的窗口）。

`hj` 的默认仍是 3D 开、4D 关。

2026-12-01：第 2 个问题（排队和延迟）主要靠按代价合并 windows 解决：一个障碍一个较大的 window，比好几个标准 window 便宜，等待少了 8–10 倍，见 [16 §16.9](16_safety_conditions.md)。

重算规则改了以后（frontier 面不进窗口、只比较窗口里的几何、容差 1.5 个格子）的批量和量程 / 速度 / 延迟的分析，见 [16](16_safety_conditions.md)。

## 15.9 ROS 节点和 Gazebo（2026-12-01）

[nav_node.py](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py) 共用 Burger 的导航循环。ROS-free 模拟中 MPPI + `hj_backup` 无碰撞通过 Arena。下一步按 [14 §14.8](14_ros2_desktop_test.md) 在 Gazebo Classic 验证。

| 环节 | Burger（3D） | QBot（4D） |
| --- | --- | --- |
| 状态 | `/odom` 位姿 | 位姿和 twist 前向速度 |
| 每子步 filter 输出 | ω | (a, ω) |
| 每子步 `/cmd_vel` | (恒速 v, ω) | (考虑速度限幅的子步平均速度, ω) |
| 下一周期速度 | — | 里程计速度 + 模型末速 − 命令均速 |

速度驱动底盘跟踪子步均速，模型状态却是子步末速。加速时测量值最多偏低 a·h/2 = 1.25 cm/s，在 0.8 m/s 时会低估制动距离约 v·h/2 = 2 cm。未修正时，模拟中 `pursuit + hj_backup` 和 `pursuit + hj` 分别侵入 L 形障碍物 0.5 和 2.4 cm。修正后最小间距分别为 7.6 和 1.4 cm。直接命令末速也能避免这两次接触，但实际运动超前于模型，测试全部超时。

节点模拟使用 Arena，起点 (−1.2, 0, 0)，目标 (1.2, −1.2)，半径 0.2 m，时限 40 s。

| nominal + filter | 结果 | 时间 (s) | 干预次数 | 最小间距 (cm) |
| --- | --- | --- | --- | --- |
| pursuit + none | 首次接触 1.9 s | — | 0 | −15.1 |
| MPPI + none | 到达 | 5.0 | 0 | 5.9 |
| MPPI + backup | 到达 | 5.0 | 1 | 6.9 |
| MPPI + hj | 到达 | 6.7 | 11 | 9.5 |
| MPPI + hj_backup | 到达 | 7.2 | 21 | 8.3 |
| pursuit + backup | 超时 | — | 387 | 7.9 |
| pursuit + hj_backup | 超时 | — | 371 | 7.6 |

Pursuit 停下后仍指向障碍物，因此出现 §15.7 描述的停滞。Gazebo Classic 模型用半径 0.285 m 的圆柱、轮距 0.390 m、轮半径 0.04445 m、编码器里程计和前向 360 束 10 Hz LiDAR，传感器位置 (0.221, 0, 0.207) m。启动命令为 `ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic`。

Burger 的 Classic launch 也改用了 `odometry_source=0`。默认值 1 输出世界位姿，会让节点重复叠加出生位姿。
