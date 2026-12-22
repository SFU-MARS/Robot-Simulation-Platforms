# 24 异步修复、PDE 节点工作量与 CBF 预警

主实验选择见 [25 求解器与安全过滤器](25_solver_decision.md)。采用 Global CFL、active_set、FIFO 和 strict HJ-CBF，预警仅记录。

继续采用 MPPI 后接 strict HJ-CBF。开启修复时，从 fresh U 开始，用 global CFL 和 `active_set`。没有新增 epsilon、backup 或控制干预。下文只涉及开发集。[冻结的 v1](20_benchmark.md) 保留原 delay model 和初始化方式。

## 什么赶上了 deadline？

[按实际时间运行的脚本](../nav_core/benchmarks/async_repair.py) 使用一个真实 worker、`corner_mode=thread`、`corner_queue=priority`、QBot 的 cost grouping 和一个 Numba 线程。编译后的 PDE sweeps 和 primitive placement 释放 GIL。等待中的任务用最新几何。控制器在决策边界读取已完成的窗口，未完成时继续使用旧窗口或仅用 primitives。只在退出时等待 worker。另跑一个初始周期预热 kernel。

每个配置分别运行 QBot 021、001、017 的前 10 s。每 100 ms 在模拟 raycast 前释放一次控制任务。响应时间包括唤醒抖动、传感、建图、MPPI、filter 和控制限幅，不含决策后的动力学仿真、ROS 通信和执行器。这里的短时截断不能计作导航 timeout。固定 seed 后，实际线程调度仍会影响轨迹。

| 配置 | P95 / 最大响应时间 | 超时 / 300 | 当前位置 stale 周期 | 启动求解数 | 严格不可行 substeps |
|---|---:|---:|---:|---:|---:|
| Global CFL | 39.69 / 52.17 ms | 0 | 286 | 18 | 5 |
| Local CFL | 41.22 / 56.76 ms | 0 | 285 | 29 | 62 |

表中为单独运行的一轮。所有不可行 substeps 都来自 021。另两轮的 global / local 分别为 4 / 45、3 / 24。三轮共 1,800 次决策，无 deadline miss，最慢一次 97.37 ms。异步发布时刻和数值解都发生变化，不能只归因于其中之一。

`corner_stale_here > 0` 表示至少一个待更新窗口的可查询 XY 区域覆盖机器人当前位置。还不能据此断定新窗口会改变最小值。几何不断变化时，多提交求解也可能一直滞后。数据支持在这个仿真里异步运行控制环，尚无最坏时延上界，也无法保证修复及时到达。

[固定发布时间的回放](../nav_core/benchmarks/publication_replay.py)从 seed 重建 021 的两条 100 周期轨迹，逐拍核对窗口工作量、h 和 best slack。在各自轨迹上，shadow filter 看到相同几何、发布时间、状态和 MPPI proposal，只替换数值求解器。在 global 轨迹上两种 filter 均有 5 次不可行，7 拍控制不同。在 local 轨迹上均有 62 次不可行，6 拍控制不同。两组 h 最大绝对差分别为 0.066 和 0.070 mm。固定状态后，单独换场没有复现这个差距。shadow 控制没有驱动机器人，仍需闭环区分发布时间和控制反馈的作用。脚本会拒绝无法辨认丢弃任务的调度记录。

## 哪些改动真的减少 PDE 工作量？

[配对脚本](../nav_core/benchmarks/repair_work.py) 复用 [22 个 QBot 窗口](22_warm_start.md)的几何和网格。历史 `value` 只用来重建输入。每组从 fresh primitives 开始，独立保留 activity mask，交替测试顺序。`unique_nodes` 对单个窗口内实际访问的状态索引去重后跨窗口求和。`point_updates` 包含重复访问。计时包含 placement 和计数开销，排除编译。不同批次机器负载有变化，应在同一行内比较。

| 方案 | 不同节点 | 总更新次数 | 完整求解时间，对照为 global | 可查询区负值变为非负值 |
|---|---:|---:|---:|---:|
| Global 参考 | 17,300,054 | 751,742,392 | 参考 | — |
| Local CFL | 17,547,312 | 368,331,111 | 23.60 对 41.02 s | 6 |
| 4 格 halo | 12,678,081 | 585,028,683 | 29.12 对 37.23 s | 23 |
| 8 格 halo | 15,706,210 | 690,991,087 | 33.33 对 36.47 s | 5 |

* **Local CFL** 给 stationary sweeps 使用 `dt_i = 0.8 / (|v cos θ|/dx + |v sin θ|/dy + a_max/dv + w_max/dθ)`，3D 去掉加速度项。传播阈值为 `tol * dt_i / dt_global`，用于比较单位伪时间增量。机器人时钟和 CBF substeps 不变。总更新减少 51.0%，不同节点增加 1.4%。六处偏乐观翻转的最大差为 0.0003261，单位是模型的 value。完整网格上还有 3,237 处反向翻转。
* **Halo** 把 XY 外侧更多节点冻结在 fresh U，保持可查询区域、分辨率和 primitive placement 不变。分别减少 26.7% 和 9.2% 的不同节点。边界误差会传回可查询区域，暂限离线实验。
* Global 参考有两个窗口跑到 2,000 次上限。三个实验配置的 22 个窗口都达到了停止条件。比较依据是有限精度参考解，不能把它当作真实安全标签。所有近似均默认关闭。

## 哪些预警能提前发出？

[FeasibilityMonitor](../nav_core/nav_core/safety/feasibility.py) 只读取已知 margin。CBF 候选搜索同时记录各 substep 中最小的 `best_slack_mm = max_u h(next) - (1-gamma) h(now)`。负值表示当前候选控制集已无法满足严格约束。`forced_drop` 表示至少一个 substep 中所有候选都会让 h 下降，此时严格条件仍可能可行。

在当前可行、h 非负时，取过去 0.3 s 内最早的可用观测计算净下降率。只有下降率为正才估计 `eta_s = h / depletion_rate`。缺失、负值或已不可行时清空历史。按名义控制周期计时，`eta_s <= 1` 发出提醒。`stale_warning` 还要求存在任一滞后窗口。参数用于探索，突发的地图变化可能无法外推。

[Strict M5 开发集](23_repair_and_cbf.md)重跑 60 条轨迹、13,102 次决策，命令和审计事件与旧记录一致。连续不可行的决策只算一个起点。只统计起点前一秒内的预警，排除事件当拍。窗口 crossing 单独计数，要求窗口变化、primitive margin 非负，且在同一状态下旧场非负、新场为负。Crossing 不一定导致严格条件失败。

| 触发条件 | 提前覆盖起点 / 132 | 命中时提前量中位数 | 提前覆盖 crossing / 5 | 预警周期 | 后一秒无起点 | 剩余观测不足一秒且未命中 |
|---|---:|---:|---:|---:|---:|---:|
| 下降趋势 | 104 | 0.6 s | 5 | 1,782 | 1,531 | 29 |
| 趋势且 forced drop | 97 | 0.6 s | 3 | 699 | 502 | 18 |
| 趋势且 stale | 54 | 0.8 s | 5 | 801 | 656 | 20 |

QBot 021 在 5.0 s 时 h 为 24.33 mm、best slack 为 4.35 mm、ETA 为 0.94 s，5.5 s 首次出现严格条件不可行。6.2 s 再次预警，此时 h 为 3.02 mm、slack 为 0.33 mm。6.3 s 窗口切换后 h 变为 −2.81 mm。5.3 s 的预警也在该 crossing 的评分窗口内。能提前预警不代表有可行的避让动作。误报仍多，先保留为观测信号。固定求解器的闭环发布实验见 [25](25_solver_decision.md)。

## 复现

使用[仿真环境](19_simulation_runs.md)、两份 V0 和新输出路径。实时节拍实验与其他批量计算分开运行。桌面日志参数见 [ROS launch](14_ros2_desktop_test.md)。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

python -m benchmarks.async_repair --robot qbot --indices 21 1 17 --seconds 10 --out outputs/paced
python -m benchmarks.publication_replay outputs/paced/qbot_dev_021_global.json
python -m benchmarks.publication_replay outputs/paced/qbot_dev_021_local.json

python -m benchmarks.run --robot qbot --methods M5 --indices 1 17 21 \
  --corner-warm value --out outputs/history
python -m benchmarks.repair_work --run outputs/history --out outputs/cfl.json
for n in 4 8; do
  python -m benchmarks.repair_work --run outputs/history --halo-cells "$n" --out "outputs/halo$n.json"
done

for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --methods M5 --corner-warm active_set \
    --audit-cbf --out "outputs/audit_$robot"
done
python -m benchmarks.early_warning outputs/audit_burger outputs/audit_qbot --out outputs/trend.json
python -m benchmarks.early_warning outputs/audit_burger outputs/audit_qbot --forced-only --out outputs/forced.json
python -m benchmarks.early_warning outputs/audit_burger outputs/audit_qbot --stale-only --out outputs/stale.json
```

ROS 2 Humble 和 Gazebo Classic 的日志命令如下。该命令未在本机运行。ROS 的默认 grouping 为 cover，计时脚本对 QBot 使用 cost。

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf corners:=true corner_mode:=thread corner_queue:=priority \
  cbf_monitor:=true log_path:=$HOME/qbot_cbf.csv
```
