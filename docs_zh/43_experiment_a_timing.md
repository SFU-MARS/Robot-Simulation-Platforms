# 43 · Experiment A2 | 修复何时能改变控制？

[原始实验和冻结场景](42_experiment_a.md) · [同步配对](../nav_core/benchmarks/results/experiment_a/sync.json) · [同窗口计时](../nav_core/benchmarks/results/experiment_a/speed.json) · [真实后台测试](../nav_core/benchmarks/results/experiment_a/paced.json) · [Burger 诊断](../nav_core/benchmarks/results/experiment_a/burger.json)

## 三个时间尺度

Numerical operator、queue 停止条件与 A06 residual-reactivation pilot 见 [Local update convergence](44_local_update_convergence.md)。

控制周期、单次求解耗时、到首次改变动作的时间是三个不同的量。即使一次修复要数秒，后台计算仍可能让控制循环按时返回。

| `corner_mode` | [SceneFilter](../nav_core/nav_core/safety/scene.py) 的执行方式 | 回答的问题 |
|---|---|---|
| `sync` | 调用方阻塞求解，仿真时钟暂停，本次 scan 就能用新结果 | 消除发布延迟后，闭环表现如何？ |
| `delayed` | 调用方算完，按虚拟 FIFO worker 的完成时间延后发布 | 固定延迟模型下，闭环表现如何？ |
| `thread` | 提交给一个后台 worker，在控制周期边界轮询 | 在本机的真实负载和时钟下表现如何？ |

FIFO 任务 j 的模型完成时刻为 `max(submit_j, ready_(j-1)) + service_j`。A2 用节点更新数、网格大小与固定开销估算 service。等待时，delayed 和 thread 可以使用已发布的旧窗口或 primitive union。即使窗口已经可用，也可能没有覆盖当前位置、没有降低最小值，或已改变 h 却没有改变控制。

原 A2 在当前环境自动选择 Numba backend，每个仿真进程使用 1 个 Numba 线程。多个进程并行跑不同 episode。单次求解内部能用几个线程由 Numba 独立控制。编译后的 sweep 释放 GIL，其中的并行部分可以分给多个线程。

## P0 · 同步对照

[配对重跑](../nav_core/benchmarks/a_sync.py) 保留 forward-only QBot A01–A12 的初始状态、seed、地图、nominal controller、global CFL、active-set 顺序、未裁切几何、网格、容差和窗口复用策略。相同的 strict HJ-CBF 立即获得修复。[审计脚本](../nav_core/benchmarks/a_sync_report.py) 验证首次执行动作不同之前的状态和 nominal proposal 一致。分叉后，位姿、观测与后续求解请求都可以改变。同步模式也消除了已有任务在等待时对新任务的抑制。因此这个实验用于观察消除发布延迟后的闭环行为，不能当作性能上界。

36 次全部完成。下表统计每个 controller 的 12 个场景中碰撞次数，其余均到达，没有 timeout。

| Nominal | Delayed M5 | Synchronous M5 | 碰撞 → 到达 |
|---|---:|---:|---:|
| pursuit | 12 | 8 | 4 |
| local_mppi | 10 | 9 | 1 |
| mppi | 0 | 0 | 0 |
| 总计 | 22 | 17 | 5 |

救回的场景包括 pursuit 的 A02、A04、A06、A12，以及 local MPPI 的 A02。没有到达变为失败。全部 36 条轨迹都改变了控制，包括 geodesic MPPI 的 12 次到达。

同步 M5 共请求 1,392 次求解，全部收敛，同一批 L-shaped 场景的 delayed M5 为 57 次。在 3,724 个控制周期中，1,390 次实测决策时间超过 100 ms。这些批处理 wall time 包含 CPU 竞争，不能当作独立硬件延迟。立即可用确实改善了一部分终局，但没有消除 CBF infeasibility。Strict 约束无解为 1,550/7,448 substeps，delayed 为 620/5,354，各组闭环轨迹不同。

17 次同步碰撞中，首次存在无解子步的控制周期都从正 h 开始（0.00134–0.01229 m）。这里记录的是周期起始 h，无解可能发生在任一个子步。A06 local MPPI 在 0 s 已查询到新窗口，3.8 s 首次改变控制，当时起始 h = +2.195 mm，但已出现无解子步，7.51 s 碰撞。6.6 s 已能确认物理 joint trap。原 delayed 碰撞发生在 8.46 s。这个例子说明，加快发布本身还不能建立 recursive feasibility。

## P2 · 求解加速与后台计时

实验性 [packed backend](../fast-brt/fast_brt/corner_packed.py) 在每个 (x, y, v) 上用 bit mask 记录活跃 heading，按组把它们传播到邻居。每轮依然用相同的 4D 标量 stencil 读取上一轮数据，完成后统一写回。保留 global CFL、活跃节点与停止条件。优化的是队列管理开销，需要更新的节点次数保持不变。仅支持 XY 边界冻结且 heading 不超过 32 个的 4D 网格。默认 `auto` 没有变化。

等价性的理由可以按 Jacobi sweep 逐轮看。初始 mask 精确表示原队列中未冻结的节点。每个活跃节点用原来的标量 stencil 读取旧 V。两种实现提交相同的新值，再按相同容差，取变化节点及邻居的并集。位移操作表示周期 heading 邻居。因此，即使队列顺序不同，活跃节点集合和 value field 也可按归纳保持一致。这个等价性针对现有离散求解器，也包含它已有的数值限制。

[计时脚本](../nav_core/benchmarks/a_speed.py) 取 A01、A06、A07 实际首帧 LiDAR 生成的第一个任务。预热后，每种配置在每个窗口跑两次，第二次反转顺序。若 value 数组字节、active mask、sweep 次数、节点更新数或收敛状态不同，脚本会报错。时间覆盖完整求解。另用 A06 的 local MPPI、100 ms 控制周期和单个真实 FIFO worker 做 paced 测试。从周期计划释放时刻计到控制指令限幅完成，不包括 plant integration、退出时等待后台结束、ROS 通信和执行器。首次查询到有限值可能发生在候选状态上，不一定改变最终动作。

24 次独立求解的 value 数组字节、active mask 和计算量均相同。下表每格为两次完整求解耗时的均值，单位为秒。

| Backend | Numba threads | A01 | A06 | A07 |
|---|---:|---:|---:|---:|
| 原 Numba 队列 | 1 | 4.631 | 9.788 | 11.425 |
| 原 Numba 队列 | 4 | 2.165 | 4.779 | 5.506 |
| Packed 队列 | 1 | 3.708 | 7.727 | 9.046 |
| Packed 队列 | 4 | 1.356 | 3.080 | 3.509 |

Packed 单线程把完整求解加快了 1.25–1.27 倍，加上 4 个线程后，相对原单线程加快 3.18–3.42 倍。三个窗口全部收敛，节点更新次数分别始终为 108,265,753、229,911,131、269,037,736。这只覆盖三个场景的首帧任务，两次重复无法给出适用于所有硬件的性能界限。

A06 的真实后台测试每种配置跑两次，第二轮反转顺序。所有求解均收敛。全部 908 个控制周期都满足 100 ms deadline，最大响应时间为 46.824 ms。

| 后台求解器 | Threads | 首任务完成时刻，s | 首次有限查询，仿真 s | 两次运行的终局 |
|---|---:|---:|---:|---|
| 原 Numba 队列 | 1 | 10.31–10.36 | 终局前未查询到 | 2 次碰撞 |
| 原 Numba 队列 | 4 | 5.18–5.20 | 5.2 | 2 次碰撞 |
| Packed 队列 | 1 | 8.26–8.38 | 8.3–8.4 | 2 次碰撞 |
| Packed 队列 | 4 | 3.36–3.38 | 3.4 | 2 次到达 |

Packed 加 4 线程两次均在约 19.74 s wall time 到达。每轮 p95 响应时间为 43.55–43.95 ms，其他配置为 30.77–31.95 ms。更快的后台求解仍会增加资源竞争。实际发布、后续几何快照和轨迹都依赖 wall-clock 调度。同一场景的同步版本却发生碰撞，因此“发布越早就越安全”并不单调成立。这个 pilot 支持继续采用该优化做验证，也记录了一个随发布时间变化的有效结果。它无法证明所有场景都有相同改善，也没有隔离出决定结果的具体一次发布。

现有 deterministic delay model 根据节点更新数和网格大小计时，而 packed 保持这两者不变。因此使用它预测该优化时，需要重新测量系数。不能把模型直接除以观察到的加速比就称为硬件结果。Packed 继续保持 opt-in，保留 global CFL 和原 A2 数据。

## P1 · Burger 碰撞诊断

[离线诊断](../nav_core/benchmarks/a_burger.py) 包含原 delayed M5 的全部 11 次 Burger 碰撞，A01 的三种 controller 分别计数。相同场景改成同步发布后，只有 A02 pursuit 从碰撞变为到达。这个子集无法衡量原来成功的场景是否会退化。

![Burger 在 A05 和 A12 可以选择的满舵轨迹](figures/experiment_a_orbit.png)

Burger 恒速 v = 0.1 m/s，最大角速度为 1 rad/s，因此满舵时机器人中心沿半径 R = 0.1 m 的圆运动。车身半径 r = 0.124 m 大于 R，转一整圈的 footprint 会扫过半径 R + r = 0.224 m 的完整圆盘，圆心位于车轴中心左侧或右侧 R 处。每个控制时刻计算各圆心到物理障碍的距离，再减 0.224 m。净空为正证明在静态地图上一直保持这个转向可以避障。两侧整圆都不可行时，仍可能存在其他避障轨迹。能安全绕圈也不等于能到达目标。

诊断在原轨迹上找到最后一个存在上述安全圆的控制时刻。重放扫描与 FIFO 发布，验证 h 和执行控制与原日志一致，再在相同的观测场上对比四个 50 ms 子步。物理地图和事后选定的时刻只供离线分析。

在最后仍有安全整圆的时刻，6 次回放中实际动作和满舵动作均通过全部 4 个 strict CBF 子步。Filter 选择了更接近 nominal 的控制。另有 4 次实际动作中存在无解子步，满舵在当前观测场中也至少有一步不满足约束。A12 local MPPI 是剩下的特殊情况。按子步选出的序列遇到无解，而从第一步起持续左转可以通过全部 4 步。逐步贪心选择没有搜索整段控制序列。11 次在此时刻对同一状态查询前后两帧的 h，差值都小于 0.008 mm。这个检查不能排除更早的几何误差。

以 A05 pursuit 为例，2.0 s 时 h 为 +11.79 mm。实际四个动作都满足局部约束，最后 h 仍有 +5.58 mm，但最佳满舵整圆净空从 +11.92 mm 降到 −0.12 mm。若一直以 −1 rad/s 右转，最后 h 为 +7.80 mm，仍保留这个整圆。3.8 s 已能确认物理 joint trap，4.575 s 碰撞。

| 相同 11 次失败上的事后诊断 | 到达 | 碰撞 |
|---|---:|---:|
| 立即发布修复 | 1 | 10 |
| 按真实净空选择满舵方向，保持 0.2 s 后交还 delayed M5 | 1 | 10 |
| 按相同方向保持 1.6 s（约 92°）后交还 delayed M5 | 10 | 1 |

干预前的控制、地图和 seed 保持相同。探针强制覆盖 M5 的指令，即使当时 HJ-CBF 不同意，也会按指定方向执行。MPPI 依然采用 shifted plan。剩下的 A05 local MPPI 在 19.25 s 碰撞。在线无法直接知道真实几何给出的方向和事后选出的时机。这个诊断支持继续研究转向持续性与 recursive feasibility，不能当成可部署的成功率或安全保证。

## 复现

从[已完成的 A2](42_experiment_a.md#本地复现) 和对应原始轨迹开始，沿用其环境、路径和单线程环境变量。正式计时在批处理全部结束后依次进行。更换求解器代码后请使用新目录。

```bash
# From nav_core, using the A2 output folder
out=outputs/experiment_a
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python -m benchmarks.a_sync "$out" --workers 9
python -m benchmarks.a_sync_report "$out"
NUMBA_NUM_THREADS=4 python -m benchmarks.a_speed "$out/speed.json"
NUMBA_NUM_THREADS=4 python -m benchmarks.a_speed "$out/paced.json" --cases A06 --paced
python -m benchmarks.a_burger "$out" --workers 4
python -m benchmarks.a_orbit_plot "$out" "$out/orbit.png"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
NUMBA_NUM_THREADS=4 python -m pytest -q --noconftest ../fast-brt/tests/test_corner_packed.py
```
