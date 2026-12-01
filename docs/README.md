# Robot-Simulation-Platforms 代码文档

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
