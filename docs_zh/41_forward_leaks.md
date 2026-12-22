# 41 · Forward-only QBot | 为什么修正 corner 后仍会碰撞

[Benchmark 设置](40_forward_benchmark.md) · [碰撞证据](../nav_core/benchmarks/results/forward_43/leak_evidence.json) · [计算量对照](../nav_core/benchmarks/results/forward_43/matched_work.json) · [专项场景](../nav_core/benchmarks/results/forward_43/corner_suite.json)

固定 seed 43、累积 LiDAR map、inward placement、6 cm 拟合容差和 short-face support、unknown occupied、primitive extension、γ = 0.2 和 **shifted MPPI**。M4 使用 primitive union 对 nominal control 做 CBF projection。M5 额外读取 local correction，开启 window extension。以下实验只在离线分析里使用 ground truth。

## Online local update 怎么做

1. [地图接口](../nav_core/nav_core/safety/scene.py)按 285 mm 机器人半径膨胀观测到的障碍，提取 faces 并放置矩形。[find_corners](../fast-brt/fast_brt/corner.py) 枚举矩形朝向自由空间的有限线段，两两计算最短距离。距离 ≤ 0.3 model units（48 cm）就入选，包括端点相接、交叉、靠近的平行线和凸角。这只是候选筛选，是否 leak 还取决于状态和可行控制。
2. Cost grouping 用 XY 网格点数估计成本，贪心合并更划算的相邻窗口。分组后，PDE 只保留障碍物自身的 pairs 和 faces，未知区域 frontier 仍参与基础 HJ 查询。机器人到窗口中心的无穷范数距离超过窗口半宽加 primitive reach 时跳过。匹配到已有 slot，且裁剪后的线段在 1.5 个地图格（6 cm）内相符，就复用解。当前 benchmark 用 FIFO，未开启距离优先或 deadline 调度。
3. 归一化后，1 个长度单位是 1.6 m，1 个时间单位是 2 s。原 QBot 可以停车和倒车，用 1.5 倍制动距离 0.6 估计窗口和初始更新半径。forward-only 制动到底后还会继续走，[窗口尺寸估算](40_forward_benchmark.md)为 0.8，再加 0.8 padding，最小半宽为 1.6。forward-only 初始更新半径单独设为完整 primitive reach 1.6。查询区域向内缩 0.6，外层 padding 采用连续延拓。
4. Local grid 的 XY 间距 8 cm，11 档速度、30 个朝向。每次从当前 U = minᵢ Vᵢ 开始，在半径内、至少一个面前方、满足 |ℓᵢ − ℓⱼ| < 1.5 √α Δx 的自由栅格上启动更新，覆盖所有速度和朝向并膨胀一层。冻结障碍内部和最外两层 XY。用 global CFL 进行 stationary Jacobi sweeps，变化超过 10⁻⁴ 时让相邻节点继续入队。forward-only 上限 8,000 sweeps。Active-set warm start 只让旧修正区域里的新种子先算，不复用旧数值。
5. Delayed 仿真先算出窗口，等模拟 FIFO 时钟到达 ready time 才发布。期间可以继续查询旧窗口或只用 U。真实后台执行对应 thread 模式。Sync 在仿真时间里立即发布，仍然允许 6 cm 几何复用。Fresh snapshot 清空全部 slot 重算。这几种数字都不能直接当作硬件实机时延。

### 三种计时口径

| M5，每组 120 | 启动过求解的案例 | 求解次数 | 每窗更新量中位数 | 模拟服务中位数 | 提交至发布中位数 | 批跑每窗墙钟中位数 | 总模拟服务时间 / 总控制周期数 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 原 QBot，mean | 120 | 746 | 3,344 万 | 2.01 s | 2.15 s | 2.72 s | 72 ms |
| Forward，mean | 120 | 342 | 1.3202 亿 | 5.42 s | 6.26 s | 7.91 s | 152 ms |
| Forward，shifted | 120 | 329 | 1.3169 亿 | 5.43 s | 6.15 s | 8.81 s | 160 ms |

[旧报告](16_safety_conditions.md)的摊销时间包括许多没有启动求解的周期。每周期平均低于 100 ms 时，单窗仍可能要等几秒。模型沿用历史标定系数，墙钟时间受并行负载影响。FIFO slot 有任务在途时无法为每次几何变化新开一次求解，轨迹长度也会影响总次数。两种 dynamics 的 120 组里只有 99 组共享位姿、目标和 seeds。

另取 6 个 dev scans，固定 faces、XY 网格、窗口、11 档速度、30 个朝向和迭代上限。24 次全部收敛。半径从 0.6 改为 1.6 后，原 QBot 更新量中位数 **2,791 万 → 2,870 万**，forward-only **1.2472 亿 → 1.2610 亿**。半径 1.6 下，两者 sweeps 中位数分别为 980.5 和 1,612。速度范围、速度网格间距、dynamics 和 V₀ 一起改变。缩小 seed 后，大部分额外计算量仍在，stationary correction 可以传播到 seed 外。

## P0 · M4 有多少碰撞经过 leaking corner

固定初态和 horizon。每个障碍物分别都有一条能避开的控制轨迹，但没有一条轨迹能同时避开所有障碍，称为物理上的联合避障死角。单个 primitive 本身也可能有误差，因此用与 h 独立的几何方法判别。

M4 的 **12 次碰撞**在碰撞前都经过联合死角。首次确认时，12 条轨迹的速度都是 0.1 m/s，最小转弯半径 0.2 m。**11/12** 的 h₄ 和最佳 CBF slack 仍为正。064 的 h₄ 已为 −4.68 mm。回看拟合的障碍矩形，12 条轨迹都曾在此前或同时出现 h₄ 为正的联合死角。064 的这个区间在 6.7–7.7 s，早于真实地图的 7.9 s。这些证据不能直接推导出 12 次碰撞都可由 M5 消除。

| ID | 首次确认物理联合死角 (s) | 此时 h₄ (mm) | 前一周期 h₄ → fresh h₅ (mm) | delayed 首次改变动作 (s) |
|---|---:|---:|---:|---:|
| 011 | 9.2 | 54.0 | 63.2 → −13.0 | 6.5 |
| 027 | 2.7 | 30.1 | 36.2 → −12.8 | 3.3 |
| 043 | 17.7 | 45.8 | 46.2 → −12.6 | 无 |
| 059 | 0.9 | 7.8 | 9.3 → −42.5 | 无 |
| 064 | 7.9 | −4.7 | −2.3 → −63.9 | 8.5 |
| 068 | 16.7 | 36.6 | 44.0 → −8.8 | 15.7 |
| 071 | 23.1 | 50.7 | 59.0 → −12.8 | 无 |
| 080 | 12.6 | 35.8 | 43.0 → −11.7 | 10.7 |
| 092 | 21.7 | 46.4 | 48.1 → −13.9 | 19.7 |
| 105 | 11.1 | 47.9 | 54.0 → −11.0 | 9.9 |
| 108 | 22.5 | 47.1 | 52.0 → −12.3 | 20.6 |
| 115 | 3.5 | 40.5 | 47.7 → −12.4 | 2.9 |

7 组 delayed 在 M4 进入死角前就已经改变动作，2 组首次改变较晚，3 组始终相同。分叉后，表中的死角时间只属于 M4。前一周期的 fresh M5 在全部 12 个快照上改变了动作。首次确认时间只是实际进入死角时间的上界，往前一帧也可能已经来不及。

![两种互不兼容的避障方向和拟合几何](figures/forward_027.png)

### 独立验证及局限

[几何判别](../nav_core/benchmarks/forward_leak.py) · [Scan replay](../nav_core/benchmarks/forward_evidence.py)

用初始朝向作为 s 轴。在 t < π/(2ωₘₐₓ) 内，任何可行轨迹的前向投影都单调增加。速度至少等于最大制动时的速度，同时 cos(Δθ) ≥ cos(ωₘₐₓ t)，所以到达投影距离 s 的时间不会晚于最大制动加最大转弯的极限圆弧。横向斜率的绝对值受 tan(ωₘₐₓ t_arc(s)) 限制，积分后可知所有轨迹都必须在两条极限弧之间穿过该截面。若整个截面都在膨胀障碍并集内，所有轨迹都被堵住。两个端点在同一个凸障碍内时，单个障碍已经足够。否则用 129 个采样点和半个采样间距的 signed-distance 余量检查覆盖。对只在自由侧端点相接的 inward rectangles，在共同顶点处分开检查两段的凸覆盖，10⁻¹² m 内的重合端点视为同一顶点。11 个匹配的拟合案例中有 10 个使用了此约定，真实地图检查无需合并端点。

极限弧检查到 3.14 s，采样 10 ms，扣除半个采样周期的行驶距离。另外在真实地图上用 41 种固定角速度配合最大制动，以 5 ms 采样检查每个物理障碍分别都能避开 3.2 s。搜不到轨迹本身不能证明无解。截面检查是充分条件，可能漏掉更晚的死角。12 个真实地图样本均通过两种检查。

在前一周期 M4 快照上，对比 fresh repair 和从障碍并集 terminal field 开始的 full-grid BRT。后者不使用 V₀、seed、slot 或 stationary stopping rule。以查询点为中心，网格 73×73×11×30，间距 0.05 model units，求解 1.6 model 时间，向上取整至 CFL 步。每轮重算速度方向导数界，取 min(上一轮值，terminal，Euler step)。与 fast-brt 共用数值 stencil。在 12 个快照上，真实地图膨胀后的 signed distance 和观测拟合矩形两种 terminal 都给出负值。只比较符号。这是有限网格上的辅助证据，有别于 direct_solve 仅用 terminal 限制 Euler step 的实现。

## P1 · 零发布延迟

[重点样本](../nav_core/benchmarks/results/forward_43/sync_pilot.json)包括 M4 的 12 个碰撞和 delayed 退化案例 003。Sync 恢复了 011、059 和 064，003 也成功到达。还剩 9 次碰撞。043、068、071、092、108 首次确认的是联合死角，027、080、105、115 则是单障碍死角。往前一个控制周期看，9 个里面已有 8 个 h₅ 和最佳 slack 都为负。这批样本按失败筛选，净收益需看下面的完整 120 组。

[068 重放](../nav_core/benchmarks/results/forward_43/sync_reuse.json)从最后一次求解的 11.8 s 开始，每帧控制与 h 都复现了记录。16.7 和 16.8 s 按当前 scan 清空缓存重算，h 和动作都与复用结果相同。16.7 s 时，h 为 +0.77 mm、最佳 slack 为 +0.013 mm。16.8 s 真实地图已确认存在联合死角，h 仍为 +0.59 mm，最佳 slack 已为 −0.235 mm。Full grid 对真实几何给负值，对端点相接且已验证有联合死角的拟合几何给正值。这里去掉发布延迟和复用仍有 false-safe sign，拟合、离散化与插值各占多少还有待区分。

[完整 120 组配对结果](../nav_core/benchmarks/results/forward_43/attribution.json)逐条核对了初态、控制、plant transitions、终止事件和最小净空。重点样本与完整报告中对应记录完全相同。

| Shifted MPPI | 到达 | 碰撞 | 超时 | 相对 M4 曾改变动作的案例 | 窗口求解次数 |
|---|---:|---:|---:|---:|---:|
| M4 | 108 | 12 | 0 | — | 0 |
| M5 delayed FIFO | 108 | 12 | 0 | 26 | 329 |
| M5 sync | 110 | 10 | 0 | 73 | 6,153 |

相对 M4，sync 有 107 组共同到达、9 组共同碰撞，救回 011、059、064，损失 112。净增加 2 次到达，只有 4 组结局不同，双侧 exact McNemar p = 0.625。Delayed 救回 011、损失 003。更快发布也改变了哪些几何会得到求解以及后续 scans，因此本对照测量的是整个调度变化。不能保证结果单调改善或具备实机实时性。

112 的通道宽 0.70 m，M4 在 7.89 s 到达，delayed 也到达。Sync 的 20 次求解全部收敛。3.8 s 的共同状态下，h 从 32.27 降至 5.67 mm，第二个 substep 的角速度从 −0.308 改成 −0.125 rad/s。3.9 s 首次 CBF infeasible。之后机器人逐渐远离目标，在 21.3 s 确认进入联合死角，22.55 s 碰撞。这能定位首次分叉，但不足以把碰撞完全归因于这一个动作。

**计算限制。** Sync 每个 case 求解次数中位数 41.5。在并行实验的 13,590 个控制周期里，6,223 个周期的墙钟耗时超过 100 ms。6,153 个窗口中有 23 个触及固定的 8,000 sweeps 上限，分布在 045、050、051、055、065 和 073。六组在三个方法下都到达，去掉后剩余 114 组的碰撞数仍为 12、12、10。045、050 和 051 重跑得到完全一致的轨迹与控制。结果中保留了未收敛标记。Delayed 的窗口都在上限内收敛。

![毫米级轨迹分叉和扣除机器人半径后的真实净空](figures/forward_003.png)

003 的 M4 和 delayed M5 到 5.10 s 时仍共享状态和 nominal proposal。两者都已 infeasible。使用 5.1 s 前的窗口后，ω 从 −0.5 变成 +0.5 rad/s。同一个 scan 现场重算会选回 −0.5。5.66 s 两车中心只差 15.58 mm，真实净空分别为 +13.74 和 −0.41 mm。M4 在 16.40 s 到达。Sync M5 从第一步开始轨迹就不同，8.32 s 到达，最小净空 95.95 mm。单独的同步闭环不能把整段结果归结为某一个动作。

**为什么 h₅ ≤ h₄ 不能保证闭环结果更好。** 在相同状态和场景下写成 h₅ = h₄ − δ。CBF slack 的变化是 0.8 δ(x) − δ(x⁺)，可正可负。所有候选都失败时，filter 选取下一步 h 最大的控制。[同步 027](../nav_core/benchmarks/results/forward_43/sync_turn.json) 在 2.15 s 的 h 为 −11.29 mm。直行 50 ms 的得分为 −13.46 mm，继续最大左转为 −13.84 mm。直行后单面墙就足以堵死。继续左转则存在至少 3.2 s 的避障轨迹，最小采样净空 2.22 mm，扣掉采样间行驶量后仍至少 1.72 mm。这只证明存在短期出口，无法保证最终到达。

## P2 · 专项 corner 状态

[场景生成器](../nav_core/benchmarks/forward_corners.py)。4 种已膨胀的固定几何，45 个位置从 65 至 505 mm，间距 10 mm。速度取 0.1、0.2、0.4、0.6 m/s。L 和 U 沿对角线以 −135° 入射。Offset 把两面墙的端点各缩短 40 mm。平行通道宽 360 mm，沿中心线直行。共 720 个状态查询，隔离 MPPI、LiDAR fitting 和队列影响。L 和 U 共享局部几何，样本有相关性。

| 布局 | 联合死角 | 检出数 M4 / fresh M5 / full grid | 已验证可避开 3.14 s | 这些状态中 h < 0 的数量 M4 / fresh M5 / full grid |
|---|---:|---:|---:|---:|
| L | 34 | 0 / 34 / 34 | 90 | 0 / 29 / 10 |
| U | 34 | 0 / 34 / 34 | 90 | 0 / 43 / 10 |
| 错开端点 | 0 | — | 180 | 0 / 72 / 33 |
| 平行通道 | 0 | — | 180 | 0 / 0 / 0 |

L 和 U 各还有 21 个单障碍死角、35 个未定状态。可避开轨迹的验证时长为 3.14 s，full grid 约 3.2 s，local update 则求 stationary 解。短期可避开的状态被判负提示可能过保守，不能据此断言无限时域解错误。建议把 infeasible 后丢失可行转向与窗口发布延迟分开研究，期间固定 controller 和部署默认设置。

## 复现

先生成[基准实验](40_forward_benchmark.md)中的 shifted 和 mean 原始轨迹，以及同级目录下的 [replication_43/qbot_common 轨迹](37_replication.md)。同一环境下，每个进程只用一个 Numba 线程。Sync runner 复用前会重新校验已有轨迹。如果 solver、profile 或离线表有变动，请使用新的输出根目录。

```bash
cd nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
out=outputs/forward_43
python -m benchmarks.forward_work "$out" --workers 2 > "$out/work.json"
python -m benchmarks.forward_leak "$out" --workers 3
python -m benchmarks.forward_evidence "$out" > "$out/evidence.json"
python -m benchmarks.forward_sync "$out" --workers 7
python -m benchmarks.forward_turn "$out" > "$out/turn.json"
python -m benchmarks.forward_reuse "$out" > "$out/reuse.json"
python -m benchmarks.forward_attribution "$out" --pilot-only > "$out/pilot.json"
python -m benchmarks.forward_sync "$out" --all --workers 9
python -m benchmarks.forward_attribution "$out" > "$out/attribution.json"
python -m benchmarks.forward_corners --workers 2 > "$out/corners.json"
python -m benchmarks.forward_detail "$out" ../docs/figures
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
