# 25 求解器与 safety filter 选型

**M4/M5 主实验使用 [study.yaml](../nav_core/benchmarks/study.yaml)。** 两组都让 MPPI 读取 LiDAR 累积地图，再由 strict HJ-CBF 过滤。M4 用 primitive union，M5 加异步 local update。保持 inward、unknown occupied、相同的 seeds 和 `gamma=0.2`。M5 使用 fresh `active_set`、Global CFL、原有外围区域、30 个朝向和 FIFO。Burger 使用 `cover`，QBot 使用 `cost`。可复现实验用 modeled delay，在线测试用真实 thread。预警只记录。

这是当前研究基线。[配对实验](23_repair_and_cbf.md)尚不能说明 M5 总是优于 M4，也没有给出安全保证。[独立测试集](26_heldout_benchmark.md)已完成，Gazebo 仍待验证。冻结的 v1 保持历史初始化，请显式指定新配置文件。

## P0. 窗口提前发布会改变什么？

[上一次回放](24_async_repair.md)固定了状态。这次[闭环实验](../nav_core/benchmarks/publication_ablation.py)让每次控制驱动机器人，重新产生扫描和后续求解任务。虚拟 worker 只在[指定扫描时刻](../nav_core/benchmarks/publications.yaml)发布已完成任务。两种求解器分别有三轮按真实节拍运行的 QBot 021 记录。六个原始组合都复现了逐拍 margin、已发布的工作量和不可行计数。交叉替换时间表是离线干预，较慢的 worker 在线时未必能满足指定时刻。

表中统计第 0 至 88 拍（含）的 strict infeasible substeps，共 8.9 s、178 个 substeps。这段共同前缀的所有发布时间都匹配。`local2` 配合 global solver 时，第 89 拍没有待发布的任务。脚本分别记录计划时刻、worker 释放结果的时刻和真正发布的时刻，不会虚构窗口。

| 记录的时间表 | Global solver | Local solver |
|---|---:|---:|
| global1 / global2 / global3 | 4 / 3 / 5 | 4 / 3 / 4 |
| local1 / local2 / local3 | 46 / 24 / 48 | 45 / 24 / 48 |

**该案例对时序敏感。** 固定 Global CFL，使用完整 10 s 的 `local3` 时间表时，70 个失败 substeps 中有 68 个所在的控制周期一开始 h 就为负。只把 6.6 s 的发布改到 6.5、6.7 或 7.1 s，失败数分别为 72、64 和 60。反过来，把 `global3` 的 7.1 s 发布改到 6.6 s，失败数从 5 降到 4。之前的窗口历史和后续闭环反馈也会影响结果。没有证据支持统一推迟修复。这些短时截断不用于统计导航成败。

## P1. 值得启用 deadline scheduling 吗？

[实验调度器](../nav_core/nav_core/safety/scheduling.py)在单个 worker 空闲时对待处理任务排序。单位为秒。

```text
arrival = max(0, nearest_corner_distance - repair_radius) / max_speed
if window covers the robot and the last tick warned:
    arrival = min(arrival, max(0, eta_s - control_period))
if window covers the robot and the last tick had negative h or slack:
    arrival = 0
latest_start = arrival - estimated_service_time
```

距离先换算成米。求解耗时由固定开销和网格节点数乘以每节点估计耗时组成。初始值用现有延迟模型的网格系数。只从已发布结果学习，第一次直接采用，之后新观测权重为 0.25。优先选 latest start 最小的窗口，相同时按距离和提交时间排序。不抢占运行中的任务。几何估计忽略朝向，不能证明距碰撞还有多长时间。

每个机器人 30 个 M5 开发案例。三种队列下，Burger 都是 28 次到达、2 次超时，QBot 都是 24 次到达、6 次超时，没有观测到碰撞。表中为 strict 失败次数 / 总 substeps，以及 stale 窗口和周期的配对数。

| 机器人 | FIFO | Nearest priority | Deadline |
|---|---|---|---|
| Burger | 351 / 16,460 · 3,744 stale | 428 / 16,432 · 3,124 stale | 428 / 16,432 · 3,124 stale |
| QBot | 98 / 17,974 · 3,572 stale | 98 / 17,974 · 3,580 stale | 98 / 17,974 · 3,580 stale |

有多个窗口可选时，Deadline 在 Burger 的 310 次调度中改变了 0 次最近距离选择，在 QBot 的 4 次中改变了 1 次。60 条轨迹全部与 nearest priority 一致。FIFO 简单，Burger 违反严格条件的次数更少，因此保留 FIFO。另一次独立的 FIFO 真实节拍试验分别运行 QBot 021、001 和 017 的前 10 s，响应时间 P95 为 38.61 ms，最大 52.84 ms。300 拍均赶上 100 ms deadline，但有 287 拍的当前位置被 stale 窗口覆盖。后台修复延迟仍然值得关注。

## P2. 怎么用预警？

用 [margin、slack 和 forced drop](05_safety_filter.md) 标记失去可行性之前的过程。检查前一秒有哪些待发布窗口、同一状态下新旧场的 h、最优候选能否保住 margin，从而区分控制余量下降和场跳变。可以据此收集困难案例做回放。

可选实验用上一拍的 `warning && forced_drop` 触发下一周期最大化后继 margin，保留严格约束和原有 fallback。在 priority 队列的七个指定案例中，普通 filter 能完成 Burger 024、028 和 QBot 021。开启干预后七个案例全部超时。QBot 021 从 85 次失败、16.77 s 到达变为零次失败、100 s 超时。不采用这种贪心干预。这是诊断子集，不能用来估计总体成功率。

## P3/P4. 何时重新考虑求解器？

讨论等价性前可以先看 [Local CFL 和稳态条件](13_online_local_update.md)。在 [22 个配对窗口](24_async_repair.md)中，4 格和 8 格 halo 分别让可查询区出现 23 和 5 个偏乐观翻转。即使排除两次参考解触及迭代上限的窗口，仍有 22 和 4 个。保留完整外围区域。

Local CFL 的六个偏乐观翻转都来自四个参考解达到停止条件的窗口。把 `tol` 改成 `5e-5`，上限改为 4,000 轮后，偏乐观翻转降至零，但可查询域仍有 18、18、20、390 个反向翻转，依次对应 021 的第 38、50、65 拍和 001 的第 457 拍。两种求解器均在上限内停止，没有一对数组完全相等。选出的四个案例给不出通用误差上界，不能仅凭速度切换。

## 命令

使用新输出路径和[仿真环境](19_simulation_runs.md)，真实节拍试验与其他测试分开运行。这里求解工作量可复现，实测时延依赖机器。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p outputs/decision

# Selected development comparison. Leave the historical v1.yaml untouched.
for robot in burger qbot; do
  python -m benchmarks.run --config benchmarks/study.yaml --robot "$robot" \
    --methods M4 M5 --audit-cbf --out "outputs/decision/study_$robot"
done
python -m benchmarks.async_repair --robot qbot --indices 21 1 17 --seconds 10 \
  --queue fifo --global-only --out outputs/decision/paced

# P0. The schedule names refer to the recording, independent of the current solver.
for s in global1 global2 global3 local1 local2 local3; do
  python -m benchmarks.publication_ablation --schedule "$s" --out "outputs/decision/g-$s.json"
  python -m benchmarks.publication_ablation --schedule "$s" --local-cfl --out "outputs/decision/l-$s.json"
done
for s in local3_at65 local3_at67 local3_at71 global3_at66; do
  python -m benchmarks.publication_ablation --schedule "$s" --out "outputs/decision/g-$s.json"
done

# P1. Use the selected M5 rows above for FIFO.
for robot in burger qbot; do
  for q in priority deadline; do
    python -m benchmarks.run --config benchmarks/study.yaml --robot "$robot" --methods M5 \
      --corner-queue "$q" --audit-cbf --out "outputs/decision/${robot}_$q"
  done
done

# P2. Compare with the same priority cases.
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --methods M5 \
  --indices 21 24 27 --corner-queue priority --guard-on-warning --out outputs/decision/guard_qbot
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --methods M5 \
  --indices 24 28 13 20 --corner-queue priority --guard-on-warning --out outputs/decision/guard_burger

# P3/P4. Reconstruct the historical windows, then solve both arms from fresh U.
python -m benchmarks.run --robot qbot --methods M5 --indices 1 17 21 \
  --corner-warm value --out outputs/decision/history
for n in 4 8; do
  python -m benchmarks.repair_work --run outputs/decision/history --halo-cells "$n" \
    --out "outputs/decision/halo$n.json"
done
python -m benchmarks.repair_work --run outputs/decision/history --indices 21 1 \
  --periods 38 50 65 457 --tol 0.00005 --max-sweeps 4000 --out outputs/decision/tight.json
```

ROS 2 Humble 桌面端重建工作区后，在 Gazebo Classic 中测试 M5。此命令未在本机运行。M4 改为 `corners:=false`。

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf unknown:=occupied corners:=true corner_mode:=thread \
  corner_grouping:=cost corner_queue:=fifo cbf_monitor:=true log_path:=$HOME/qbot_m5.csv
```
