# 01 整体架构

**Unknown policy 更新（2026-12-23）：默认 `unknown=free`。** Python safety-filter API、`run_sim.py`、ROS2 node/launch 和新的 detection-A1 runner 使用 free；occupancy map 仍保留 UNKNOWN，只有已检测的 obstacle faces 进入默认 primitive/BRT。Frontier 只表示 observation boundary，不自动作为 physical obstacle。MPPI 本来就把 unknown 当作可通行。Free 不是“未知区域已证明安全”；需要在后续 A2 中检查 sensing range、occlusion 和 dynamics 的组合。`--unknown occupied` 仍可显式选择保守策略。Frozen `benchmarks/study.yaml` 与既有 scenario manifests 保留显式 occupied 以复现旧结果；新的 A1 runner 在相同 cases 上显式 override policy 并写入独立目录。


这篇文档回答三个问题：系统每个 control period 做什么、`fast-brt` 与本 repo 怎样分工，以及不同 filter mode 的 safety claim 到哪里为止。

## 1.1 要解决的问题

任务是让机器人在**事先不知道的地图**里从起点走到 goal：

- 只有一个 2D lidar，看不到的地方就是不知道；
- Burger baseline 是 **constant-speed Dubins car**（恒速，只能转向，停不下来）；QBot 使用带速度的 Dubins 4D，可以加速、刹车和倒车；
- 同时记录 safety 和 task completion：只做到“不碰撞”但无法到达目标，不算完整成功；
- 对已经观测到的障碍，在线估计 faces、长度和 corners，为 HJ primitives 与 local update 提供几何输入。

最后一点是给师妹的 leaking-corner 工作准备输入；拐角正是 primitive 组合会 leak 的地方。

**术语约定（2026-12-20）。** **Primitive 就是离线计算、可复用的 canonical HJ value function `V₀`**。实现中，它是带有 grid、units 和 dynamics metadata 的完整状态 value table，对应固定的 dynamics、control bounds、encoding、α 和 look-back horizon。**Primitive instance `V_i`** 是把 `V₀` 经坐标转换和长度适配用于某个检测到的 face 后的 value function。对应的矩形称为 **obstacle geometry**，不把矩形本身定义为 primitive。“2D”指构造及实例化 primitive 时使用的二维空间障碍几何；`V₀` 仍包含 heading，QBot 还包含 speed。历史实验中的“primitive 数量”指 instances / faces 的数量，不是离线表的数量。下标 `0` 表示基础 encoding，不是尚未求解的 PDE 初始函数 `ℓ₀`。

## 1.2 两个 repo 的分工

| | [`fast-brt`](../fast-brt/) submodule | 本 repo |
| --- | --- | --- |
| 负责 | offline `V₀`、primitive query / placement、corner local update | robot profile、mapping、nominal controllers、safety filters、simulation、ROS 2 / Gazebo adapter |
| 在线依赖 | query 和 corner modules 主要使用 numpy；4D corner update 可选 numba | `nav_core` 不依赖 ROS；ROS adapter 依赖 `nav_core` |

**依赖是单向的**：本 repo import `fast-brt`，`fast-brt` 不 import navigation 或 ROS 代码。Canonical primitive `V₀` 离线求解，在线通过坐标转换、随长度变化的 value shift 和插值生成 instances `V_i`，并应用 [10](10_primitive_alpha_accuracy.md) 中的查询域规则。启用 corner correction 时，在线还会在小窗口内做 stationary local HJ update；它不会重新求解整张地图的 BRT。

## 1.3 一个 control period 的数据流

主循环在 [`nav_core/sim/loop.py`](../nav_core/nav_core/sim/loop.py) 的 `run_episode`，ROS 版本在 [`nav_node.py`](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py) 的 `on_control`，两者顺序完全一致：

```
          ┌─ lidar scan（仿真 raycast / 真实 /scan）
          ▼
   ① OccupancyGrid.integrate_scan      累积地图：hit / pass 计数
          │
          ├──► ② free_region            机器人可用区域（按 footprint 收缩）─┐
          │                                                                │
          ├──► ③ extract_obstacles      障碍 → face（长度）、corner       │
          │         │                                                      │
          │         └──► ④ ObstacleTracker  稳定 ID + 变化事件            │
          │                                                                │
          └──► ⑤ nominal.control        MPPI / pursuit → w_nom            │
                        │                                                  │
                        ▼                                                  ▼
                  ⑥ safety filter ◄──────────── primitive（来自 face）+ region
                        │   放行、修改，或切换到已提交的 witness
                        ▼
                  ⑦ /cmd_vel（4 个 sub-step 的 turn rate）
```

## 1.4 三条设计主线

### (A) 安全与感知分两层

先把两个几何层分清楚：

| 层                    | 产物                                     | 负责                                                                |
| --------------------- | ---------------------------------------- | ------------------------------------------------------------------- |
| **region 层**   | outer ring + 每个孤立障碍的 inner ring   | **安全**：覆盖所有 detected 格子、frontier、witness 的 margin |
| **obstacle 层** | 每个障碍的 face（长度）、corner、稳定 ID | **primitive**：HJ 候选控制；以及给 leaking-corner 的拐角列表  |

对 `backup` / `hj_backup`，最终 certificate 来自 witness 的几何验证；HJ face value 主要影响候选控制和效率。因此 local HJ update 本身不是完整 certificate。纯 `hj` / `hj_cbf` 没有 backup 兜底，它们更直接依赖 primitive、corner correction、离散时间条件和数值误差，不能沿用同样的保证。

为什么不只用 region：没有障碍身份、没有边长、没有拐角列表，而且边是在任意位置切开的，对不上"检测到障碍 → primitive → BRT"这条论文叙事。

为什么不只用 obstacle：覆盖性、遮挡、unknown 空间都要重新设计和重新证明。

### (B) 对停不下来的 Burger，安全意味着永远有后路

机器人恒速前进，不能停。所以 safety filter 的规则不是"别撞"，而是：

> 接受一个命令，当且仅当执行完之后，**仍然存在一条已验证的后路**，能让机器人无限期地安全走下去。

最简单的"无限期安全走下去"就是**绕最小圆**（loiter circle）。所以每一步都要确认：执行完这 0.2 秒后，还能开到一块足够大的已知自由空间里绕圈。

这条规则带来一个结构性限制：绕圈需要约 0.49 m 宽的空地（圆直径 0.2 m + 车身 2×0.124 m + 余量），所以**机器人永远不会进入比这更窄的通道**，即使它物理上过得去。能刹车的 Dubins4D（QBot）没有这个限制。

### (C) 两种 unknown 模式并存，用来对比

| 模式                           | unknown 空间                        | 安全性                                                   |
| ------------------------------ | ----------------------------------- | -------------------------------------------------------- |
| `unknown="occupied"`（显式选项） | 当作障碍，frontier 边也放 primitive | 对 unseen space fail closed；但要求 lidar 量程足以容纳 backup |
| `unknown="free"`（默认） | 当作可走，只有 detected 障碍算数    | 基于已知地图的 optimistic model；不保证 unseen obstacles 的安全性        |

实验结论见 [08 实验结果](08_results.md)：量程 0.3 m 时 `free` 会撞，`occupied` 则根本启动不了（也是安全的）。

## 1.5 目录结构

```
Robot-Simulation-Platforms/
  robots/                       # 每个机器人一个 profile
    burger.yaml                 #   TurtleBot3 Burger，dubins3d，ready
    qbot.yaml                   #   Quanser QBot Platform，dubins4d（见 15）
    crazyflie.yaml              #   Crazyflie，6D，placeholder
  nav_core/                     # 不依赖 ROS 的导航核心（可 pip 安装）
    nav_core/
      robots/                   #   profile 加载、物理 ↔ 模型单位换算
      mapping/                  #   occupancy grid、region、obstacle layer、tracking
      nominal/                  #   pursuit、MPPI
      safety/                   #   filter implementations 和 fast-brt adapter
      sim/                      #   SDF world、合成 lidar、unicycle plant、闭环
    scripts/run_sim.py          # 命令行入口，出图
    tests/                      # nav_core unit / integration tests
  ros2/fastbrt_nav/             # ROS 2 节点（很薄）
  turtlebot3/
    turtlebot3_controls/        #   world、launch、bridge 参数、legacy 脚本
    turtlebot3_simulations/     #   submodule（ROBOTIS），不改
  mujoco/, unitree_mujoco/      # submodule（Unitree，MuJoCo）
  docs/                         # 本文档
```

两处值得注意：

- **`nav_core` 刻意不 import `rclpy`。** 三个机器人将来跑在不同的仿真器上（Gazebo、Crazyflie 自己的 sim），核心逻辑只写一份；而且在没有 ROS 的 laptop 上就能跑完整测试。
- **`nav_core/nav_core` 是两层同名目录**，这是 Python 包的标准布局：外层是项目（放 `pyproject.toml` 和 `tests/`），内层才是被 import 的 package。`turtlebot3_controls` 也是这个模式。

## 1.6 支持的机器人

| 机器人            | Dynamics                      | 仿真器 | 状态                      |
| ----------------- | ----------------------------- | ------ | ------------------------- |
| TurtleBot3 Burger | Dubins 3D`(x, y, θ)`，恒速 | Gazebo | profile ready，全流程跑通 |
| Quanser QBot | Dubins 4D `(x, y, θ, v)` | ROS-free + Gazebo Classic | 离线 V₀、四种 filter、4D corner correction 和 ROS 节点已实现，待 Gazebo 验证 ([15](15_qbot_dubins4d.md)) |
| Crazyflie         | 6D                            | 待定   | placeholder，等 dynamics  |

Dynamics 由师妹在 FaST-BRT 侧提供。本 repo 只负责把 profile 里的参数接上去。

Burger 是当前 local-update 证据最强的平台；QBot 用来验证方法向 Dubins 4D 和可刹停系统的扩展；Crazyflie 仍是后续平台。

## 1.7 当前进度

当前已经具备：

- 不依赖 ROS 的闭环仿真，场景直接读 Gazebo 的 SDF world；
- 累积建图 + 障碍层（face、长度、拐角）+ 稳定 ID 和检测事件；
- pursuit 和 map-aware MPPI 两个 nominal controller；
- `backup`、`hj`、`hj_backup`、`hj_cbf` 四种 filter mode，两种 unknown 模式，两种 primitive 来源；
- ROS 2 节点 `fastbrt_nav`（**尚未在 Gazebo 里跑过**）。

待办（README 的 TODO 有完整列表）：

- 在仿真机上验证 ROS / Gazebo 的接口和时序；
- 继续验证 local update 对 safety、task completion 和 deadline 的独立贡献；
- Crazyflie（6D）的 dynamics 与 profile；QBot（4D）的 Gazebo 验证与实机计算预算。
