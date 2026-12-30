# 08 Roadmap：A1.2 的结论、复现与实施顺序

> [A1.4 在线导航](04.4_experiment_a1.4.md) 记录 GPU 迭代、CPU 查询上下界、primitive 复用、固定时钟和 Gazebo Classic 试验。[最新制动实验](04.4_experiment_a1.4.md#braking) 提高了离线干预动作认证率。固定时钟下稳定到达仍待验证。

更新：2026-12-27。

> [04.2 实验报告](04.2_experimenta_1.2.md) 统一说明 A1.0–A1.2 和 M0–M5，包含[初值的双向反例](04.2_experimenta_1.2.md#ordering)、[M5（Split）复核](04.2_experimenta_1.2.md#split)和 [16 次闭环仿真](04.2_experimenta_1.2.md#nav)。固定时钟下 8 次均提前中止。

> [§2.12](#m0m4) 比较 M0–M4 的固定网格求解与单步控制。保留[上次阶段归档](#a12-pause)，尚未验收实时闭环。

> **mars-13 上的 A1.2。** [§2.7](#a12-mars13) 记录 native CPU 求解、CUDA 验收与 bounded asynchronous replay。§2.1–2.6 保留原 blocking replay。[§2.10](#a12-motion) 给出首帧与后续更新的消融，以及 ROS-free 闭环仿真遇到的版本不匹配和控制不可行问题。实时性尚未通过验收。

**结论：A1/A1.1 均为 32/32 strict PASS；A1.2 第一步的连续 scan + 固定 grid + 完整更新已通过 4 cases / 24 events。** Exact geometry reuse、previous-field warm start 和 sparse 对照也已通过，见 [§2.5](#a12-step2)；仍未达到实时预算。当前 production navigation 尚未接入 certified max/min，实时性尚未验收。

**与先前证据的关系：** rectangle `ell` 的 sparse scheduling 32/32 结果保留；早期 Burger A09/A15 14-event pilot 的 A15 query 越界限制，已在本轮扩展固定 grid 后重新验收。四个 cases 的新结果见 [§2](#a12-step1)，不能把它写成完整 A1.2 或 navigation 已通过。

## 1. 阅读与验收顺序

按 [02 detection](02_online_detection.md) → [03 operator / certificate / scheduling](03_local_update.md) → [A1.1 完整结果](04.1_experiment_a1.1.md#observed-full32) → [07 commands](07_reproduction_and_deployment.md#a12-reproduction) 阅读，然后执行下方 A1.2 顺序。总览在 [Project Progress Report](project_progress_report.md)。

<a id="experiment-stages"></a>
## 实验路线：A1.0 → A1.1 → A1.2 → A2

| 阶段 | 改变什么 | 验证目标与当前状态 |
|---|---|---|
| A1.0 | Ideal represented geometry；actual cached V₀ → max certificate → complete min | 核心理论流程的严格数值验证；32/32 strict passes |
| A1.1 | 实际 LiDAR detection；occupied cells + footprint 定义 ell，cached V₀ 提供初值；冻结后完整 max/min | 32/32 strict PASS，收束 frozen observed-geometry solver correctness；完整 physical coverage 和保守性另验收 |
| A1.2 | 先连续 scan/map revisions，再 sparse/warm start、asynchronous publication、moving windows 与实时预算 | 逐帧对照 complete baseline；旧 rectangle sparse 结果不能代替当前 ell 的验收 |
| A2 | 上述流程走通后，general online navigation tests | 每 dynamics 120 feasible pairs、3 maps，配对 M0/M4/M5；新 baseline 尚未运行 |

`length reuse` 统一指 **对应长度的 value shift + placement 坐标转换**，不是空间或 dynamics 的等比例缩放。A1.1 已收束冻结观测 geometry 的求解正确性；A1.2 单独验收动态观测与 online execution，仍不宣称完整 physical coverage。旧文档/records 中的 A2（targeted closed-loop）和 B（general navigation）保留为 **legacy A2 / legacy B**；不重命名 artifact paths、旧配置或历史成绩，也不计入新 A2。


<a id="a12-online-order"></a>
## A1.2 实施顺序：先让 observation 随机器人运动变化

A1.1 固定的是一次 scan 后的 `ell`；下一步先放开这个条件。以下顺序已开始执行，第 1 步的具体设置与结果见下文；完整 online integration 尚未完成。所有步骤继续使用实际 cached `V₀`，新 occupied-cell `ell`，相同 dynamics/operator/CFL；逐步保留可比较的完整求解基线。

| 顺序 | 唯一新增的 online 条件 | 暂时保留 | 验收 |
|---|---|---|---|
| 1 | Robot 沿固定可复现短轨迹运动，连续 scan，累计 occupancy，并产生逐帧 `ell` | 固定 PDE grid、完整 max/min、无 deadline、blocking replay；不接 MPPI/CBF | 每个 snapshot 与同一 `ell` 的完整 reference 一致；不变问题正确复用，变化问题不冒充旧解 |
| 2 | 在相同 snapshots 上减少更新 nodes，评估 previous-field warm start | 相同 grid/boundary 和完整验收；完整求解仍作为 evaluator | 覆盖所有初始 residual 与 reverse dependencies；新增和删除 obstacles 都重新建立 certificate；全部耗时与 `ell`-start cold solve 配对 |
| 3 | Asynchronous worker 与固定 scan/control period | 先保留固定 grid；job 输入是 immutable snapshot | 记录 observation/submission/completion/publication/query 的版本与时间；旧版本结果不能冒充新地图结果；测 backlog、field age、publish latency 与超时行为 |
| 4 | Moving/local spatial windows 与 controller integration | 相同 observations 的完整-domain reference | 检查窗口 boundary、缺失 dependencies、切换和 query coverage；然后进入 A2 的闭环导航比较 |

第 1 步的固定 grid 要覆盖约定的 robot replay path、查询点与待验证区域。早期 Burger A15 replay 的 robot 在原 detail window 外，因此它只验证 field revisions，不能当作机器人当前位置 query 已通过；本轮 replay 已显式检查 `inside_grid`，不得静默 extrapolate。必要时预先固定更大的 domain，并在该 domain 上重新生成相同配置的 baseline，这与 online 移动窗口是不同条件。

每个 snapshot 记录 `map_version`、`ell_hash`、faces/raw-initializer hash、grid/operator/boundary contract、strict certificate、full residual 和 matched sign counts。是否复用依据整个离散问题，不只看 faces 或 physical obstacles 是否移动。已有 A09/A15 的 14-event replay 是先导结果：faces 不变仍可新增 occupied cell；occupied classifications 也可能删除。

**已观测障碍物删除时尤其不能只做 min update。** 旧 field 可能低于新问题的 `J_h`，需要重新构造/认证 initializer。新增障碍物也必须先用 `min(raw U, ell)` 满足 `U ≤ ell`，再检查 certificate；不假设任意旧 field 自动有效。

**Primitive reuse 的收益另立同精度 ablation。** 对同一 snapshots 比较实际 cached `V₀` 路径与 `ell`-start cold solve，记录 raw query、max、min、queue 和 final audit 的总耗时及 node evaluations。已有 sparse scheduling 的 32-case equivalence 是 rectangle `ell` 下的结果，不能直接当作新 occupied-cell 配置已验收。先把效率问题量化，再决定 sparse/window/asynchronous 的组合；不会为追求速度放松本轮 correctness thresholds。

<a id="a12-step1"></a>
## 2. A1.2 第一步：连续 scan，固定 grid，完整更新

这一步已完成首轮四个 cases。先不接 controller，也不加入 deadline：我们让 robot 沿固定 control 产生的短轨迹运动，每隔 0.1 s 接收一次 scan，累积 occupancy，然后对新的 `ell` 求完整 max/min。这样先回答一个问题：**地图随着观测改变后，我们还能否得到当前地图对应的 discrete `J_h`？**

### 2.1 这轮固定了哪些 cases？

| Case | 为什么选它 | Scan times | Fixed PDE grid |
|---|---|---|---|
| Burger A09 | 已定位过 connected-face geometry gap；观察 map revisions | 0、0.1、0.2、0.3、0.4 s | 91 × 91 × 30 |
| Burger A15 | Passage；此前 robot query 在 detail grid 外 | 同上 | 开始前扩展为 177 × 177 × 30 |
| forward-only QBot A04 | 4D corner 对照 | 0、0.1、0.2 s | 99 × 99 × 11 × 30 |
| forward-only QBot A15 | 4D passage 对照 | 同上 | 99 × 99 × 11 × 30 |

使用原 scenario 的完整 initial state，angular rate 和 acceleration 设为零，按实际 dynamics 推进；不改初始速度。Burger A15 只扩展 domain，保留原 spacing、grid phase、heading nodes、operator 和 CFL；所有 robot queries 至少在 boundary 内侧两个 cells。扩展发生在 replay 开始前，过程中 grid 固定。新的 boundary 问题重新计算 reference，不与原小 grid 的 value 混比。

### 2.2 怎样区分“继续观测”和“可以复用”？

每个 case 的初始与最终 scan 后，额外查询一次**完全相同的 snapshot**，不再次 integrate scan。这样明确检查 identical problem 是否复用。重新 integrate 同一 scan 会增加 hits/passes，不能当作 identical snapshot。

每帧记录 map/ell version、faces/hash、实际 cached `V₀` 的 raw union hash，以及当前 grid/operator/boundary。只有完整 `ell` 与固定问题一致才复用；faces 不变不足以判断。新问题仍从 cached `V₀` 开始完整 max/min；本轮还没有接 previous-field warm start。

除了 full-state sign counts、value discrepancy、reference bracket 和 strict max certificate，还检查实际 robot state 的 interpolated value，与同一个 reference 在同一 state 的 query 比较。`checked_query()` 拒绝 XY/speed 越界，不能静默 clip 到边界。

### 2.3 复现本轮

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
# 使用新的输出目录；已有同源码完整 checkpoint 可以继续使用。
$PY -m benchmarks.a12_observation --preflight-only --out outputs/a12_step1_repro
$PY -m benchmarks.a12_observation --workers 2 --out outputs/a12_step1_repro
# 重新 replay sensing，并检查保存的完整 arrays；不再运行 PDE。
$PY -m benchmarks.a12_observation_audit --out outputs/a12_step1_repro
$PY -m benchmarks.a12_observation_plot --out outputs/a12_step1_repro
```

实际 `V₀` assets 先按 [07](07_reproduction_and_deployment.md) 安装。Protocol、JSON 和 PNG 保留在 [本轮目录](../nav_core/benchmarks/results/experiment_a/a12_observation)；完整 arrays 为本地 `.npz`，不随 Git 提交。每个已完成 solve 有 checkpoint，source/参数变化时必须换新目录，不覆盖原结果。

### 2.4 当前结果

<!-- A12_STEP1_RESULTS_START -->
**第一步通过：4 个 cases，24/24 events 通过。** 其中 16 次实际 scan，15 次完整更新，9 次复用已有 field。

| Case | Events | 完整更新 / 复用 | 最大 value discrepancy | 完整更新总耗时 (s) | 复用检查耗时 (s) |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 7 | 4 / 3 | `4.151e-11` | 2.955–3.335 | 0.021–0.024 |
| Burger A15 | 7 | 5 / 2 | `5.830e-11` | 15.559–20.882 | 0.093–0.113 |
| forward-only QBot A04 | 5 | 3 / 2 | `3.764e-10` | 135.192–141.108 | 0.241–0.273 |
| forward-only QBot A15 | 5 | 3 / 2 | `3.739e-10` | 148.087–153.590 | 0.255–0.301 |

所有完整 state-grid 检查的 `miss = extra = 0`；mask 包含全部 interior XY nodes × theta/speed nodes，排除固定 XY boundary。最大 full residual 为 `9.675e-12`，独立 upper/lower reference bracket 为 `8.303e-11`。机器人实际完整 state 的插值 query 也全部符号一致，最大 value discrepancy 为 `2.442e-11`；不存在越界 clipping。

**这轮具体确认了什么：**

- Burger A15 开始前把 grid 从 `107×107×30` 扩展为 `177×177×30`，保留原 spacing/phase/axes/operator；解决了此前 query 不在 grid 内的缺口。
- Burger A09 的 `t=0.1 s` 新 scan 没改变离散问题，可以复用；`t=0.2 s` faces 没变，但新增 occupied cell，必须更新。判断依据是 `ell + grid/operator/boundary`，不能只看 faces。
- 同一份 snapshot 的 8 次重复检查都正确复用，不把重复积分一次 scan 当成“地图不变”。
- 完整更新仍远慢于 0.1 s scan period。这轮验证了有限 cases 的连续观测求解一致性，不是 online real-time 或闭环安全验收。

**随后开展的 sparse update / previous-field warm start 已完成本轮对照，见 §2.5。** 固定这轮 snapshots 与 grid，比较实际 cached `V₀`、previous field、`ell`-start cold solve；每条路径均重新通过 certificate，并使用同精度停止条件。记录 max/min 的 node evaluations 和总耗时后，再接 asynchronous publication。

完整记录见 [acceptance.json](../nav_core/benchmarks/results/experiment_a/a12_observation/acceptance.json)；逐帧 map/ell versions、hashes、controls、stale-field diagnostics 和时间分解见同目录 `*_trace.json`。下面三列依次为初始、中间、最后一次 scan；上排橙色为 occupied cells + footprint 对应的 `ell<0`，下排紫色为更新后的 BRT，青色虚线为**同一 `ell` 的 numerical reference**。灰色为 physical obstacles，红色为 robot path/heading。BRT 图是最邻近 heading/speed node 的 slice，表中的验收覆盖完整 state grid 和实际 robot query。

本轮短轨迹没有触发 occupied cell 删除，因此尚未覆盖 obstacle deletion 的动态场景；下一步 warm-start 验证要补这个方向。

![Burger A09 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/burger_A09_sequence.png)

![Burger A15 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/burger_A15_sequence.png)

![forward-only QBot A04 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/qbot_forward_A04_sequence.png)

![forward-only QBot A15 successive scans](../nav_core/benchmarks/results/experiment_a/a12_observation/qbot_forward_A15_sequence.png)

<!-- A12_STEP1_RESULTS_END -->

本轮是 **blocking observation replay**，不是实时闭环。Method timing 包括 detection、raw query、max/min 和最终 field audit；reference、checkpoint I/O、plot 和 hindsight stale-field diagnostics 另计。两 worker 并发运行，不能把这个时间当作 isolated real-time service latency。复用 events 也会重新 query raw `U`、计算 hash 并检查 full-grid residual，这是本轮诊断的开销，不等于 production 中读取已缓存 field 的最小成本。后续才在这些相同 snapshots 上比较 sparse / warm start / cold start。


<a id="a12-step2"></a>
## 2.5 A1.2 第二步：复用 geometry、previous-field warm start，再恢复 sparse execution

**执行模式仍是 blocking replay，不是 online real-time。** 这一轮冻结第一步保存的同一批 observations/grid/`ell`，改变计算方式。首帧使用第一步由实际 cached `V₀` 得到并通过验收的 method field `W`，不把 reference `J_h` 喂给方法。首帧求解成本没有消失，沿用第一步记录，不能计作 warm-start 的零成本收益。

1. **Geometry reuse：** 用 [02 §6](02_online_detection.md#geometry-reuse) 的 exact occupied-mask cache。不变时跳过 `ell` 重建；仅新增时只计算新增 cells；删除时完整重建。逐帧另算完整 `ell` 作为 evaluator，要求数组逐值相同。
2. **Full warm update：** 地图改变时，用上一帧本方法输出的 `W` 构造 `U=min(W,ell_new)`，边界设为新 `ell`，重新执行 max certificate → complete min。初始 snapshot 之外，不再重新从 raw primitive union 开始。相同问题仍直接复用 field。
3. **Cold 对照：** 在同一 `ell`、同一 tolerance 下从 `ell` 开始完整求解，单独计时。它是收益对照，不是取代 cached `V₀` 的新 default。
4. **Sparse warm update：** Full 对照完成后，在同样的 warm initializer 上恢复现有 `solve_sparse()`。首轮完整扫描，之后追踪每个实际改变的 node 及 reverse dependencies；不使用正的 activation threshold。Grid、operator、CFL、boundary 和停止精度都不变，最终 `B` 与 `W` 必须和 full warm 路径逐值完全相同。

Sparse 参数固定为 `batch_sweeps=1`、max `dense_fraction=0.5`、min `dense_fraction=0.1`。它减少某些 sweeps 的更新 nodes；不是缩小 spatial window，也不是 Local CFL。Max 仍要求 strict certificate，min tolerance 为 `1e-11`；value discrepancy / full residual thresholds 分别为 `1e-8` / `1e-10`，full-state 符号差异须为零。

**Deletion control 单独标记：** 每个 case 最后额外把已观测 geometry 从最后一帧退回第一帧，保留最后的 robot query state，强制使用最后的 method field 做 warm start，关闭该 control 的 whole-field cache shortcut。这样检查移除 occupied cells 后，max 能否解除旧 field 的过度保守。它是人工构造的 geometry revision，不是一次新的 LiDAR scan，也不是动态障碍物导航实验。

在已有第一步本地完整 arrays 的工作区执行（不需要重新算 reference）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -m benchmarks.a12_warm_update --stage full --workers 2
$PY -m benchmarks.a12_warm_update --stage sparse --workers 2
$PY -m benchmarks.a12_warm_audit
$PY -m benchmarks.a12_warm_report
```

这些命令依赖第一步的 `a12_observation/*.npz`，并非只下载 Git 内 JSON 就能求解。结果写入独立 `a12_warm_update/`；source/input hashes 不匹配时拒绝继续，不能用不同配置覆盖记录。Two workers 只并行不同 cases。计时分别报告 geometry、max、min、audit；reference load/checkpoint I/O 与 JIT warmup 不计入 solver time。

<!-- A12_WARM_RESULTS_START -->
**第二步通过：四个 cases 的 24 个原始 events + 4 个人工 deletion controls，full warm 与 sparse warm 两条路径均通过独立 audit。** 所有 method/reference 符号一致，最大 value discrepancy 为 `5.655e-10`。Sparse 与 full warm 的最终 `B`、`W` 逐值完全相同。

**地图改变时的 solver 耗时中位数**（秒；不含首帧、exact reuse 和人工 deletion control）：

| Case | Changed scans | ell-start cold | Full warm | Sparse warm |
|---|---:|---:|---:|---:|
| Burger A09 | 3 | 0.755 | 1.652 | 1.006 |
| Burger A15 | 4 | 4.251 | 7.727 | 4.324 |
| forward-only QBot A04 | 2 | 48.718 | 72.386 | 35.778 |
| forward-only QBot A15 | 2 | 56.149 | 93.871 | 46.395 |

Sparse 的 update-node evaluations / full warm（不含 certificate checks、queue 和 audit 开销）：

| Case | Max phase | Min phase |
|---|---:|---:|
| Burger A09 | 21.6% | 82.6% |
| Burger A15 | 15.1% | 82.2% |
| forward-only QBot A04 | 15.8% | 42.4% |
| forward-only QBot A15 | 6.9% | 70.2% |

**Geometry reuse 确实生效：** 在 16 次实际 scans 中（不把 8 次人为重复 snapshot 算进收益），cell-to-grid level evaluations 从完整重建的 1,381 次降到 392 次，减少 `71.6%`；每帧 `ell` 都与完整重建逐值一致。这个计数是一整个 cell 对 query grid 的 contribution，不是 PDE state-node count。全部四个 deletion controls 都走完整 geometry rebuild，旧 minimum 被正确撤销。

**Warm start 不应直接假设最快。** 上表保留同精度 cold 对照；首帧仍有实际 cached `V₀` 的初始化成本，未重跑首帧不能被统计成零成本加速。已有 field 在数值上很接近 `J_h`，但 strict outward-rounded max certificate 仍可能出现 roundoff-scale 正 residual。Full warm 的记录中已保存初始 certificate 诊断；不能把这种耗时算成新增 obstacle 的真实影响范围，也没有用 epsilon 放松 certificate。

**本轮还没有达到 real-time。** 稀疏调度减少了部分 PDE 工作，但改图时仍需秒级求解，不能满足 0.1 s scan period；two-worker case parallelism 不等于 asynchronous navigation。接下来应针对 max 重新认证和仍占主要工作量的传播做优化，再验证 bounded asynchronous worker 的版本、backlog 和 publication latency。Production navigation 尚未接入这条新路径。

| Deletion control | Removed cells | Full warm (s) | Sparse warm (s) |
|---|---:|---:|---:|
| Burger A09 | 3 | 2.488 | 1.080 |
| Burger A15 | 21 | 13.561 | 8.271 |
| forward-only QBot A04 | 5 | 170.427 | 60.854 |
| forward-only QBot A15 | 25 | 170.930 | 89.840 |

![A1.2 blocking replay cost comparison](../nav_core/benchmarks/results/experiment_a/a12_warm_update/cost_comparison.png)

[完整验收](../nav_core/benchmarks/results/experiment_a/a12_warm_update/acceptance.json) · [时间和工作量汇总](../nav_core/benchmarks/results/experiment_a/a12_warm_update/comparison.json)
<!-- A12_WARM_RESULTS_END -->

<a id="a12-certificate-reuse"></a>
## 2.6 新增障碍物时继承 certificate：正确性通过，当前实现尚未加速

**这轮把一个条件落实了：上一帧输出仍通过 certificate 时，只新增 occupied cells 可以跳过下一帧的 max iteration。** 4 cases 的 24 events + 4 人工 deletion controls 全部通过；其中 11 次新增 geometry 更新都使用 `max_sweeps=0`。但当前逐次向上舍入的 min kernel 更贵，四个 cases 的更新耗时中位数都没有改善，因此暂不作为默认路径。仍是 blocking replay，没有接 controller 或 asynchronous worker。

### 做了什么？

继续使用 §2.1 的同一批 scan snapshots、固定 grid、同一个 stored-coefficient PDE stencil、相同的精度阈值。首帧从原来**实际 cached `V₀` 路径得到的 method field**开始，不用 reference 作初值；先做一次转换，建立新的、下降后仍能保持的 certificate。原有 `V₀` 初始化成本单独继承，转换成本另外计时。

后续分三种情况：

- **离散问题完全相同：** 直接复用 field，继续检查当前 robot query。
- **只有新增：** 检查整张 array 的 `ell_new <= ell_old`，并验证旧 field 的 certificate；取 `U=min(previous_field,ell_new)`，直接进入新的 min update。复用前后仍做完整 certificate check，并计入 solver time。
- **有删除：** 不用上述 shortcut。重新执行 max certificate，再做 min；四个人工 deletion controls 均走了这个分支。

[03 §4.4](03_local_update.md#certificate-reuse) 给出继承证明和 floating-point 做法。核心区别是：普通 min 的小 roundoff residual 不能当成严格 certificate；新原型用同一个 monotone upward-rounded operator 做检查和下降，不放松 certificate，不修改 obstacle `ell`。Lower bound `L` 固定为 `-max(1, 2*(map_resolution+footprint_radius)/length_unit)`，每帧检查所有值不低于它；不是 obstacle padding。

### 验收结果与耗时

**全部 28 events 的 method/reference 符号差异为零**；最大 value discrepancy 为 `5.660e-10`，最大原 operator residual 为 `9.734e-12`。新 certificate 的 positive residual 每帧严格为零。

Burger A09 另跑 full 执行作对照，8 个 events 的最终 field 与 sparse **逐值相同**。所有 cases 都从保存的 arrays 重读验收；逐帧完整检查新 certificate、原 operator residual、reference bracket、value、符号和 robot query。另外每个 event 用 80-digit Decimal 独立检查 64 个 sampled states 的原 stored-coefficient supersolution inequality；这是额外抽样检查，不替代完整 certificate。`legacy_outward_check` 另存为诊断，不把两种 rounding enclosure 当成同一个检查。

| Case | 新增更新次数 | 原 sparse max/min (s) | 保留 certificate (s) | 一次性转换 (s) | 删除控制 (s) |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 3 | 1.006 | 1.551 | 0.520 | 0.861 |
| Burger A15 | 4 | 4.324 | 9.027 | 2.210 | 9.117 |
| forward-only QBot A04 | 2 | 35.778 | 56.403 | 18.547 | 54.342 |
| forward-only QBot A15 | 2 | 46.395 | 117.366 | 19.423 | 97.351 |


前两列 solver time 是新增 geometry 帧的中位数，不包含首帧、exact reuse 或删除控制。包含继承检查、max/min 和各自最终检查；不包含 JIT、reference I/O、独立验收和 checkpoint 保存。一次性转换列也不包含此前实际 `V₀` 的初始化成本。Sparse 两轮均为 two workers 并行 cases，但这是单轮 wall-time 对照，不是多次重复的统计 speedup。

| Case | 新 / 原 update-node evaluations | 新 min 平均更新比例 |
|---|---:|---:|
| Burger A09 | 73.5% | 69.2% |
| Burger A15 | 82.7% | 74.1% |
| forward-only QBot A04 | 69.4% | 31.1% |
| forward-only QBot A15 | 90.1% | 66.0% |


Update-node evaluations 只计实际更新的 nodes，不含 certificate checks、queue 或 audit。虽然跳过了 max，且部分 min sweeps 已经 sparse，逐节点向上舍入的成本仍抵消了这些节省。**所以这轮证明了“可以安全地省掉重复 max 的条件”，没有证明“这份实现更快”。**

![Certificate inheritance: blocking replay cost comparison](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/cost_comparison.png)

[逐帧验收](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/acceptance.json) · [时间与 node counts](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/comparison.json)

### 复现

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
# Full/sparse bitwise control on Burger A09, then all four sparse cases.
$PY -m benchmarks.a12_certificate_reuse --stage full --cases burger_A09 --workers 1
$PY -m benchmarks.a12_certificate_reuse --stage sparse --workers 2
$PY -m benchmarks.a12_certificate_report
```


需要第一步本地 `a12_observation/*.npz`，report 还读取第二步的 sparse timing records；只下载 JSON 不足以重新验收完整 field。输出独立保存在 `a12_certificate_reuse/`，source/input hashes 改变时拒绝复用既有记录。首帧转换和删除 controls 都保留，不只选择便宜的新增帧。

### 舍入成本的小型对照：直接改 bit 操作也没有更快

另外测试了 IEEE-754 binary64 的相邻数 bit 操作，作为 `nextafter(x,+inf)` 的替代。随机 1,000,000 个 bit patterns 加 signed zero、subnormal、infinity 等边界检查通过；两种 dynamics 的单次完整 sweep 也逐值相同。但随机 field 的 10 次交替计时中位数为 **Burger: 10.18 → 12.13 ms；forward-only QBot: 132.61 → 234.14 ms**，替代实现更慢。因此没有把它接进 solver，也没有改默认实现。

这是 isolated sweep microbenchmark，不是完整收敛或真实场景的加速结果。记录位于 [rounding_cost.json](../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/rounding_cost.json)。这个否定结果意味着，下一步应检查整体 arithmetic 的实现和可证明的 rounding enclosure，而不只是手工替换 `nextafter`；任何新 enclosure 仍需独立验证 bound 与 monotonicity。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q tests/test_rounding.py
PYTHONPATH=. NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 /opt/miniconda3/envs/hj_nav/bin/python benchmarks/rounding_cost.py \
  --out ../nav_core/benchmarks/results/experiment_a/a12_certificate_reuse/rounding_cost.json
```


### 下一步按什么顺序？

1. 保留证书继承结论和当前对照，先优化 **min kernel 的舍入开销**，要求新旧 rounding 结果逐值一致；不能靠忽略小正 residual 获得速度。
2. 再减少 min propagation 的工作：先分析每帧实际改变的节点和 reverse dependencies，检验更合适的 sparse/dense 调度。保留完整 residual audit，不先引入 window truncation 或 Local CFL。
3. 完成上述成本对照后再接 bounded asynchronous worker，验收 snapshot version、field age、backlog 和 publication latency。Asynchronous execution 本身不会减少 PDE 工作量。

### 已有 scan pilot：查看记录与重跑

先检查已保存记录；这条命令只需 Git 内的 JSON，不依赖本地 `.npz`：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY - <<'CHECK'
import json
from pathlib import Path
base = Path('benchmarks/results/experiment_a')
a = json.loads((base/'a11_observed_cells_full/acceptance.json').read_text())
print('A1.1 completed / passed:', a['completed'], a['passed'])
print(a['groups'])
r = json.loads((base/'a11_observed_sequence/summary.json').read_text())
print('Scan replay:', [(c['case']['id'], len(c['events']), c['all_passed']) for c in r['cases']])
CHECK
```

已有 scan replay 的独立重跑（不是尚未实现的完整 A1.2）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
mkdir -p outputs/a12_scan_replay
cp benchmarks/results/experiment_a/a11_observed_sequence/protocol.json outputs/a12_scan_replay/protocol.json
$PY -m benchmarks.a_observed_sequence --out outputs/a12_scan_replay
```

需要本机 `/opt` 环境和实际 `V₀` assets，见 [07 环境与复现](07_reproduction_and_deployment.md#a12-reproduction)。本轮不用重算 mars-14 primitive。结果写入独立 `outputs/`，不覆盖冻结记录。`observation_time_s` 是 replay 时间，不能当作 wall-clock 实时运行时间。


<a id="a12-mars13"></a>
## 2.7 mars-13 native baseline、GPU 调度与异步回放

**P0。** 保留 Mac 历史原件和验收状态。Linux 重建 Burger A09 第二条 ideal face 的 length 差 1 ULP，影响 half-width 和 center。Native runner 用存档 rectangles 验证原 ideal `ell` 哈希，另记本机 placement，原 runner 的 assertion 全部保留。24 帧 map 和 occupied-cell `ell` 哈希都一致，24 帧 placed faces 和 raw initializer 哈希均不同。用 Linux coefficients 复查 28 个 Mac certificate fields 时均有正 residual，最大 `3.553e-15`。缺少 Mac 原 coefficient arrays，根因未完全确定。上述检查独立于 native 验收。

新 runner 保存实际 binary64 coefficients 和哈希，包括 `cx`、`cy`、`bt`、`bv`、`center_upper` 和 `L`。Native CPU 从实际 cached V₀ 起步，15 次独立完整求解及其上下 reference、9 次复用全部通过。新的 problem key 包含实际 coefficient 哈希。观测时间、occupied-cell target、dynamics、固定 domain、boundary、global CFL 和 strict tolerances 均沿用 §2。GPU 各路径均从相应的 native method field 起步。

**P1 与 P2。** 可选 CUDA 实现保留 binary64 运算顺序，禁止 FMA contraction，沿用原 `nextafter` 运算。每个 Jacobi step 从固定输入 buffer 读取。首次 dense sweep 覆盖完整初始 residual。若实际改变节点少于 10%，下一次 sweep 会逐节点检查其 stencil inputs 的上一轮 change flags，以此得到 reverse frontier，覆盖自身、periodic heading 和 constrained speed。该实现仍访问全网格读取 flags，evaluations 只统计真正计算的 stencil proposals。下降前后均保留 CPU 的全域检查。

配对实验通过 24 个 replay events 和 4 个人工 deletion controls。11 次新增均继承 certificate。按下表顺序，删除 max sweeps 分别为 289、402、1577、1510。同一 arithmetic 路径下各次求解的 dense 与 frontier 的 B 和 W 逐位一致。独立 CPU audit 得到 certificate positive residual 为零、符号差异为零，最大 value discrepancy 为 `5.660e-10`，原 operator 最大 residual 为 `9.734e-12`。

Ryzen 9 5950X 与 RTX 3080 的单轮 replay。时间为新增帧 solver 中位数，单位秒，含传输与内部检查，排除初始化、sensing、独立 evaluator 和存储。最后两列分别为 frontier evaluations 和实际改变节点数除以相同 min sweeps 全部 interior nodes 总数。

| Case | Cold GPU | Warm GPU frontier | Inherit GPU dense | Inherit GPU frontier | Evaluated | Changed |
|---|---:|---:|---:|---:|---:|---:|
| Burger A09 | 0.044 | 0.083 | 0.082 | 0.075 | 57.2% | 10.4% |
| Burger A15 | 0.174 | 0.314 | 0.317 | 0.299 | 58.7% | 15.2% |
| Forward-only QBot A04 | 1.004 | 1.387 | 2.284 | 1.623 | 30.4% | 8.1% |
| Forward-only QBot A15 | 1.096 | 1.521 | 2.464 | 2.031 | 57.4% | 17.3% |

从 `ell` 开始普通下降的 cold 路径在此最快，其最终 field 没有自动可继承的 certificate。保留 §2.6 bit 操作的否定结果。CPU probe 同时采用预计算 `up(W-L)` 和嵌套 speed/heading 索引，利用单调性先变换再取邻居 max。每例首次新增各交替计时 10 次，单次 dense sweep 包含 shifted array 构造，结果和 changed indices 逐位一致，中位耗时下降约 27–36%。该 probe 未接入 production。

**配对 min 计时。** 每例的首次新增从同一个已认证 B 开始，CPU sparse 与 CUDA frontier 收敛结果逐位一致。单 CPU core 对照带 CPU 检查的 GPU 路径，包含传输和 solver 内部检查，排除之前的 inheritance。预热后轮换方法顺序。前三例为三轮中位数，QBot A15 是单次配对。数据限于 mars-13 本机和指定事件。

| Case | Event | CPU sparse (s) | CUDA dense (s) | CUDA frontier (s) | CPU / frontier |
|---|---|---:|---:|---:|---:|
| Burger A09 | e03 | 1.758 | 0.056 | 0.051 | 34.7× |
| Burger A15 | e02 | 10.034 | 0.221 | 0.204 | 49.3× |
| Forward-only QBot A04 | e02 | 12.816 | 1.743 | 0.929 | 13.8× |
| Forward-only QBot A15 | e02 | 168.653 | 2.139 | 1.676 | 100.6× |

**P3。** 单 worker 消费 immutable observations，最多一个运行中任务和一个可替换的待处理任务。每次求解对照实际前驱。查询要求当前 problem key 匹配且最近验证的 observation age 不超过 100 ms。相同 geometry 复用时另记 field 最初的来源时间。首轮暴露 A09 一次发布耗时 6.02 s，QBot 查询 jitter 超过 100 ms。保留这一轮，后续显式预热只读签名，并在同一完整 certificate scan 期间释放 GIL。

预热后的单轮实验使用 100 ms 冻结 scan、50 ms query period、最后追加 200 ms 查询，初始化在计时前完成，计时后等待队列排空。初始帧之后有 10 次发布，其中 8 次超时，2 个待处理任务被替换。最大实测 query jitter 仅 0.161 ms，但只有 9/44 次查询可用。其余 31 次 problem 不匹配，4 次过期，均未返回旧值。9 次可用查询全部发生在相应 case 首次离散问题改变之前。回放使用最近采样的 state，不包括 live sensing、控制决策和启动耗时。**尚未通过实时性验收。**

复现见 [07 §1.1a](07_reproduction_and_deployment.md#a12-native)。个人目录 `nav_core/outputs/a12-mars13-mHxQmlVe/` 保留本轮记录，`async/` 与 `async_warm/` 分开。下一步分析重复的 CPU 全域检查，用原 CPU audit 对照 GPU 等价检查，并在接入 controller 前测量含 sensing pipeline 的更长序列。

<a id="a12-resident"></a>
## 2.8 GPU 常驻 local update、reverse dependencies 与 certificate 修复

**实验范围。** [复现命令](07_reproduction_and_deployment.md#a12-resident) 沿用 §2.7 的数值约定与 native method seed。四条实验路径分别通过 24 个 replay events 和 4 个 synthetic deletion controls。所有最终 field 均通过原 CPU 全域及 query 检查，certificate positive residual 和全状态符号差异均为零。相对 full reference 的最大绝对差异小于 `5.661e-10`，原 operator residual 小于 `9.734e-12`。对 clipped seed、B 和最终 W，GPU residual 最大值和违规节点计数均与 CPU 一致。三条全程保持 certificate 的路径逐位复现上一轮 B 和 W。Split 使用自身已认证的前驱，允许出现逐位差异。

**设备状态。** 每个 CUDA session 独占 W、临时数组、coefficients、flags 和当前 terminal field。每次新观测只上传一个 XY plane。新增时上一次成功的全域审计已确立前驱 certificate。准备阶段检查逐点偏序，裁剪并审计新 field。任何位置的 `ell` 增大都会禁用继承。常驻 gather 对照沿用原 GPU sweep kernel 和 10% 切换阈值。最终 GPU reduction 检查有限性、anchor、terminal cap、XY 边界、shifted 正负 residual 和原 operator residual。计时只下载验收后的 W，独立验证时额外下载 B。更新失败即关闭 session。

**调度。** 每个 (x, y, v) tile 用一个 mask 表示 30 个 heading。首轮 dense，compact 轮次按系数符号选择 XY 邻居，再合并两个周期 heading 邻居、有效的相邻速度及自身的变化标记。仅将 reverse frontier 非空的 tile 加入队列。每个 active lane 读取旧 Jacobi buffer。未入选的节点在上一轮没有变化，两个 buffer 该处已一致。它的 stencil 输入也未变，重复同一更新仍会保持原值。这一归纳依赖每个阶段内固定的 operator 和 terminal。在 10% 阈值下，compact 与 gather 每轮的 evaluation 和 changed 数目一致。把切换条件改成上一轮改变节点少于 50%，11 次新增的 shifted min evaluations 总和相对 10% 减少 63.4%。阈值仅用于选择调度方式，构建 mask 仍需访问全部 tile。

**分离下降和修复。** 继承得到的 B 满足 `T_L(B) ≤ B`。普通 capped min 生成未发布的 X，满足 `X ≤ B`。要求 X 有限、在 anchor 区间内且边界固定。由单调性有 `max(X, T_L(X)) ≤ B`。重复该投影产生以 B 为上界的单调不减序列。在固定单调 operator、有效中间量和有限 binary64 状态下，序列最终稳定在 supersolution。该推导不保证 30,000 轮内结束，超预算即中止。最终 shifted min 开始前和完成后均须通过全域严格检查。11 个普通下降候选全部未通过初检，positive residual 最大值向上取至 `1.954e-14`。修复需 107–681 轮 max，之后均为 1 轮 shifted min。继承阶段零轮 max，后续修复成本单独计入。人工删除仍走原严格投影。

**配对计时，单位 ms。** 同机重跑带 CPU 检查的上一轮 GPU 路径及各变体。轮换顺序，每次新增测三轮取中位数，再按 case 取中位数。计入传输和内部检查，排除初始化、sensing、独立 CPU 验收和磁盘 I/O。Split 包含全部修复。每个 QBot case 仅两次新增。

| Case | Previous | Gather 10% | Compact 10% | Compact 50% | Split 50% |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 71.9 | 19.4 | 19.2 | **16.2** | 19.2 |
| Burger A15 | 293.6 | 91.9 | 96.1 | 79.3 | **67.3** |
| Forward-only QBot A04 | 1623.1 | 687.5 | 616.1 | 541.1 | **452.0** |
| Forward-only QBot A15 | 2002.1 | 1106.8 | 1079.3 | 954.7 | **557.7** |

保持 10% 时，单独使用 compact 并非每例都更快。Burger 上大部分收益来自常驻和 GPU 检查。Split 在三个 case 的中位数上更快，在 A09 上更慢。50% 属探索性设置，有限样本无法确立通用阈值或实时保证。

**异步计时。** Compact 50% 和 Split 50% 各三轮，沿用 §2.7 的 bounded worker、100 ms scan、与 scan 对齐的 50 ms query 及 100 ms 时效上限。初始化在计时前完成，末帧后继续查询 200 ms，再排空队列。两种方法各有 36/132 次查询可用。其中 9 次在对应 case 首次变更之后，全部来自 Burger A09。版本不符和过期时均未返回旧值。Burger A15 每种方法的 12 次变更发布均满足 100 ms，却都错过了 50 ms 查询。100 ms 时优先处理下一帧，末帧则已过期。从日志回看，80 ms 内发布的次数分别为 compact 6/12、split 12/12。该统计未改动实际查询时刻。QBot 更新全部超过 100 ms。

每个 QBot case 的六次新增计时中，普通下降和修复阶段各自的中位耗时在 A04 为 221 和 230 ms，在 A15 为 316 和 234 ms。本轮记录位于 `nav_core/outputs/a12-resident-GC7qx4nj/`。下一步在更长序列中分别测量 QBot 的修复和普通下降阶段，并在保持有效性检查的条件下研究 scan/query 相位影响。实验排除实时 sensing、控制与启动耗时。Production 默认路径未改动。

<a id="a12-open"></a>
## 2.9 Split 诊断与在线 open-loop simulation

**论文候选。** 以普通下降加严格修复为主实验方法，直接 strict descent 为对照，[单侧误差界](03_local_update.md#a12-candidate) 仅作诊断。原始 primitive union 是放置后的 cached value tables 的逐点最小值。四个 case 首帧均有 raw 超过 terminal cap 的节点。即使裁剪并固定 XY 边界，四例仍未通过原 outward 检查。Forward-only QBot A15 的裁剪最小值 −1.158 还低于 shifted anchor −1。原 legacy max 使用未平移 stencil。先执行 legacy max 和普通 min，再对 method field 做 shifted max 和严格下降，才得到第一张可继承的前驱场。启动时重新生成的 raw union 和 legacy method field 均与 native 数据逐位一致。后续新增可继承 B 并免去 initializer max，保留显式 GPU 检查 B 作为实现校验。

**普通下降候选。** 11 次新增与同问题 numerical reference 相比，全网格符号差异为零，最大差异小于 `5.655e-10`，但 11 次均未通过 shifted certificate。由下降历史给出的低估界最大小于 `1.253e-11`，由修复结果事后得到的界最大小于 `7.479e-13`。单靠 residual 的最坏情形系数按表中顺序取常用对数约为 57、111、157、157。所有候选在修复前已满足下降容差，修复后最终 strict min 均一轮退出且通过全域审计。算法仍保留收敛循环。

**在线输入。** 从指定初态施加恒定零控制，在预定时刻计算精确 dynamics、模拟 ray casting、增量 occupancy 与 occupied-cell level，发布 immutable snapshots。使用一个串行 mapping worker 和一个有界 GPU worker，查询用当时的机器人位姿。每例一次确定性序列，query 相位 0 和 30 ms 各三轮 wall-clock 序列。每 100 ms 一帧，每 50 ms 一次查询。每个 Burger case 五帧，QBot 三帧，每帧两次查询，无额外尾段。scan 与 query 同时触发时先提交 scan。地图尚未完成、版本不符或观测超过 100 ms 时拒绝查询。所有运行的 scan 位姿、地图哈希、版本和 terminal plane 均匹配 native。全部 field 均发布，与确定性结果逐位一致，并通过事后验收，包括最后一次查询后才发布的结果。

前两列数值分别为首帧裁剪后原检查的违规节点数和 shifted conversion 的 max 轮数。后三列仅统计发生变化的 scan，排除初始化和完全复用，分别为从预定 scan 时刻到发布的延迟中位数（含排队）、查询可用比例及发布超过 100 ms 的比例。每对数据分别对应 0 和 30 ms 相位。

| Case | Legacy violations | Conversion max | Published ms (0 / 30) | Available (0 / 30) | Late (0 / 30) |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 25,077 | 107 | 31.1 / 30.5 | 9/18 · 14/18 | 0/9 · 0/9 |
| Burger A15 | 314,550 | 150 | 89.7 / 89.1 | 0/24 · 3/24 | 0/12 · 2/12 |
| Forward-only QBot A04 | 589,267 | 387 | 648.6 / 645.1 | 0/12 · 0/12 | 6/6 · 6/6 |
| Forward-only QBot A15 | 719,151 | 500 | 884.4 / 892.3 | 0/12 · 0/12 | 6/6 · 6/6 |

Burger A15 有两次发布超时，此前 §2.8 的冻结 Split 试验每次都在 80 ms 内发布。首帧从生成观测到初始化完成单独计时，期间模拟时钟暂停。预热试验的启动时间中位数按表中顺序约为 0.12、0.56、2.49 和 2.80 s，不含环境准备和资产加载。短时无噪声预设轨迹无法证明持续吞吐、闭环可行性或安全性。未施加 controller 或 fallback。[复现命令](07_reproduction_and_deployment.md#a12-open) 使用新目录。本轮位于 `nav_core/outputs/a12-open-vClirxWQ/`。

<a id="a12-motion"></a>
## 2.10 分辨 primitive、历史场和 kernel 各自的贡献

**面向 IROS 的实验设计。** 将放置后的 primitive union、严格认证的 local update 与闭环可用决策分开评价。首帧前两列采用相同的 legacy outward max、普通下降和 shifted conversion，仅初值分别取 union 或 ell。原 max 从固定边界的裁剪初值开始，只有全域 outward 检查违规为零才接受。Direct ell 利用 terminal field 本身是 supersolution 直接严格下降。三条路径都使用原 GPU 库，从准备好的数组开始计入初始化。排除 sensing 和 placement，相当于免费提供 union。

后续两列在新 GPU 变体上比较 11 次新增，双方预先准备 device buffers。Restart 从 ell 严格下降，Split 使用实际前驱并计入修复、检查和下载。预热后轮换顺序测三次，先按事件取中位数，再按 case 取中位数。时间单位为 ms。末两列为 20 帧试验中使用当前有效场得到可行决策的次数 / 尝试查询次数。

| Case | Union | Matched ell | Direct ell | Restart | Split | CPU original → JIT | Shadow | Feedback |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Burger A09 | 102.3 | 78.9 | 30.2 | 24.6 | 18.2 | 3.17 → 0.62 | 40/40 | 40/40 |
| Burger A15 | 405.9 | 311.8 | 116.3 | 97.6 | 63.0 | 7.91 → 1.05 | 20/40 | 2/3 |
| Forward-only QBot A04 | 2196.7 | 1512.5 | 1199.2 | 1016.7 | 434.6 | 4.38 → 0.87 | 2/40 | 2/3 |
| Forward-only QBot A15 | 2336.4 | 1622.7 | 1414.3 | 1215.7 | 558.6 | 7.35 → 1.03 | 2/40 | 2/3 |

相比同流程的 ell，union 分别节省 1、91、8、0 轮普通 min，却额外需要 273、366、919、966 轮原 max，四例首帧均更慢。后续 11 次新增中，使用历史场的 Split 均快于严格重启，各 case 中位数之比为 1.35–2.34 倍。这项比较同时改变前驱复用和下降算法，无法将提速归因于 primitive。声称有延迟优势之前还需确定 primitive placement 何时值得。

**Kernel 与数值检查。** 在渐进下溢的 binary64 下，相邻数间距不小于最小正次正规数，因此对有限浮点数加上该最小数并向正无穷舍入可得到后继。对负最小次正规数单独保留负零，对负无穷单独处理。[CUDA intrinsic](https://docs.nvidia.com/cuda/cuda-math-api/cuda_math_api/group__CUDA__MATH__INTRINSIC__DOUBLE.html) 作用于原先已经舍入的值。实验库在 1,012,076 个非 NaN 输入上与 nextafter 逐位一致。转换、新增与人工删除的 B、W 和逐轮工作量记录均与原库相同。修复耗时中位数下降 11.5–15.1%，整体 Split 下降 5.6–6.7%。此前 bit 操作的负结果保留。新 scan 使用单独的 dense CUDA full-F evaluator，从 ell 与下界场分别求解，首帧两路结果与 CPU reference 逐位一致。该 evaluator 共享 stencil 代码。每次发布均在 CPU 上对照上下 reference，并复核 residual。被替换的任务没有求解结果。

**运动试验。** 可选 Numba CPU 路径保留 NumPy 三角函数，编译 ray intersection、counts 积分和 occupied-cell level。预热一次，交替执行三轮，排除首帧。CPU 列为完整输入准备时间，含状态、哈希与快照。逐帧 hit/pass 数组和 terminal 哈希均一致。每例一次 20 帧 shadow，转向为零，Forward-only QBot 先以 −0.5 m/s² 减速 0.8 s 再匀速。首轮持续制动时 A04 速度为 0.09999999999999998 m/s，触发速度越界检查。保留失败记录及原检查，验收试验改用单独的轨迹。

每 100 ms 扫描，40 和 90 ms 时查询，有效期 100 ms。启动阶段暂停仿真时钟。这些是研究用时序。离散 HJ-CBF 预测一步 50 ms，gamma 0.2，margin 零，9 个转向值，4D 加上 5 个加速度值，同时包含 nominal。Shadow 不影响运动。反馈试验在模拟 tick 上施加可行控制，采用理想采样保持。缺少有效场、过期或不可行时停止仿真。未实现 fallback，未模拟执行延迟，未连接硬件。四例 20 帧 shadow 都发生过删除。QBot 分别替换了 15 和 16 个待处理任务。短时反馈中 A09 没有主动干预，另三例均在 140 ms 因版本不匹配停止。尚未通过实时性验收。

**A09 延长接近试验。** 另一次 40 帧 shadow 中 51 次可行、29 次不可行。反馈中 2.39–2.54 s 连续四次将控制改为 −0.25、−0.5、−0.5、−0.75 rad/s。2.59 s 在第 52 次决策停止。相同状态的 reference 每次均给出一致的控制或失败判定。此时模型单位下 h 为 0.095349。均匀采样 4,097 个转向值，最佳下一步 0.073738，要求至少 0.076279。下一步仍为正，未达到离散下降率要求。该样本无法证明碰撞或连续控制集无解。下一步在相同状态、预测时长和 reference 下区分下降率可行性与 field 过期问题。

[复现命令](07_reproduction_and_deployment.md#a12-motion) 使用独立目录。本轮个人结果位于 `nav_core/outputs/a12-motion-Qu4rla4g/`，失败试验在 `motion/`，源码快照为 `brake_snapshot.py`，验收试验在 `coast/` 和 `approach/`。

<a id="a12-pause"></a>
## 2.11 A1.2 阶段归档与下一个研究问题

**2026-12-26 的决定。** 暂停求解器优化和导航集成，保留固定网格 max/min solver 和独立全域检查作为后续对照。24 个 replay events 和 4 个删除对照通过数值验收。原先用 bit operations 替换 nextafter 没有加速。复用历史场的 Split 在 11 次新增中均快于严格重启，但四例首帧从已放置的 primitive union 开始均慢于从 $\ell$ 开始。两组实验测量的收益不同。

实时性仍未通过验收。三例短反馈试验因 geometry version 不匹配停止。延长的 A09 试验使用了当前版本的场，但采样控制均不满足离散 CBF 约束。恢复研究时需分别处理两种失败。这些仿真没有建立在线安全保证。A2、moving windows、Gazebo 和实机实验留待后续。

**结果归档。** [Native CPU 与 CUDA](../nav_core/benchmarks/results/experiment_a/a12_mars13/mars/summary.json) · [常驻 GPU](../nav_core/benchmarks/results/experiment_a/a12_mars13/resident/summary.json) · [Open loop](../nav_core/benchmarks/results/experiment_a/a12_mars13/open/summary.json) · [消融与反馈](../nav_core/benchmarks/results/experiment_a/a12_mars13/motion/summary.json) · [消融图](../nav_core/benchmarks/results/experiment_a/a12_mars13/motion/ablation.png)。这些精简报告来自 §2.7–2.10 的四个个人实验目录。用原始输出重新生成后，四份 JSON 和三张图均与存档逐字节一致。原始数组、动态库和失败试验留在本机原目录。重新运行请使用父仓库固定的 fast-brt 版本，见 [07 §1.1a–d](07_reproduction_and_deployment.md#a12-native)。

**从一个直线 face 重新开始。** [SceneFilter](../nav_core/nav_core/safety/scene.py) 在少于两个 faces 时跳过 corner windows。[A13 验证程序](../nav_core/benchmarks/a_initializer_certificate.py) 则专门把放置后的场放到另一张 world grid 上做 stationary 验证。查询有限时域 primitive 和认证目标网格上的 supersolution 是两个问题。先复核[分轴细化](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/summary.json)与[网格兼容性](../nav_core/benchmarks/results/experiment_a/grid_compatibility/)对照，再分析多面 interaction。固定目标网格，单独改变源表分辨率。分别报告零附近的 value 和符号误差，以及单侧 ordering deficit。比较 transfer accuracy 时保持相同 dynamics、horizon 和 boundary。

<a id="m0m4"></a>
## 2.12 mars-13 上的 M0–M4 固定网格 local update 消融

这些编号仅用于这组 solver 消融，与 navigation study 的方法编号分开。每份独立几何重新求解。A1.0 有 32 份理想场景，A1.1 有 32 份冻结观测，A1.2 有 24 个事件（16 个 scan），其中 15 份场需求解。各方法在同一阶段同一场景内配对，部分初始快照跨阶段重叠。

**设置。** 每份快照保持相同 binary64 网格、global CFL、dynamics、固定 XY boundary 和 terminal。M0 从 $\ell$ 做 dense $F$，步间变化阈值 $10^{-12}$，另从下界启动一份对照。M1 在 world grid 上采样未经裁剪的 primitive union，不传播。M2–M4 共用 $B^0=\min(U_{\rm raw},\ell)$，边界重设为 $\ell$。M2 先做原始 outward max 至无增加，再普通 min。M3 只做 min。M4 直接做 $W^{k+1}=F(W^k)$，允许双向变化。E 从 $\ell$ 启动与 M4 相同的 full $F$。M2 的下降阶段、M3、M4、E 都用 $10^{-11}$ 步间变化阈值，按相同 reverse dependencies 调度，上一轮变化比例低于 50% 时切到 sparse。M2 的 max 也用此调度。没有读入上一帧场或其他方法的输出作为初值。

**数值结果。** M2、M4、E 均在 79 份问题上与 M0 一致，最大绝对误差不超过 $1.54\times10^{-9}$，full residual 小于 $10^{-11}$，内部节点零错号。上下参考场的最大差为 $3.40\times10^{-10}$。M2 的 max 后初值全部通过原 CPU strict check。M4 没有对应的 initializer certificate。A1.2 的 15 组 M0、下界解和 M2 均逐位复现 native CPU 归档。冻结场景按 Linux native 重建。A1.1 的 32 个 occupancy 和 terminal 哈希均与历史一致，A1.0 的 terminal 哈希有 18/32 一致。两阶段矩形参数最大差为 $1.78\times10^{-15}$。[历史核验](../nav_core/benchmarks/results/experiment_a/a12_m0m4/history.json) 也列出可对照的 raw 或裁剪后哈希。

累计 131,846,730 个内部状态样本，按 $V\le0$ 为危险，M1 漏掉 2,638,201 个 M0 危险节点，额外标记 986,409 个。M3 漏掉 0 个，额外标记 1,426,599 个。另保留历史 $V<0$ 口径（M3 多标 1,426,605 个）。M3 仅有两份场满足联合数值标准，其向下残差均低于 $10^{-11}$，但 full residual 最大为 4.2233。精确算术下 $G(W)=\min(W,F(W))$，归纳得 $G^k(B^0)\le F^k(\ell)$，取极限才得 $W^\infty\le J_h$。CBF 比较两个状态的值，两处值都下降也未必保持原控制不等式。

**计时。** 每份几何各跑三次取中位数，再按 case 对各几何取中位数，单位 ms。GPU 调用含分配及传输。末列先按几何加上单独实测的单线程 CPU 网格采样与裁剪中位数，是估算值。未计入 sensing、face detection、生成 terminal、独立审计、发布及控制。M1 无 PDE 求解，另有直接查 primitive 的对照，无需先铺 world grid。

| A1.2 | M0 | M2 | M3 | M4 | E | M4 + CPU |
|---|---:|---:|---:|---:|---:|---:|
| Burger A09 | 12.4 | 27.6 | 17.0 | 13.4 | 11.9 | 16.0 |
| Burger A15 | 54.3 | 132.3 | 70.7 | 60.4 | 53.0 | 73.5 |
| Forward-only QBot A04 | 586.3 | 877.9 | 543.1 | 490.0 | 547.3 | 722.4 |
| Forward-only QBot A15 | 654.5 | 985.2 | 610.2 | 621.3 | 610.8 | 875.5 |

M4 纯求解在 76/79 份场上快于 M2，配对加速比中位数为 2.12 倍。M4 共计算 1081.3 亿个节点，M2 为 679.4 亿。E 在相同精度和调度下隔离初值的贡献。只计求解，M4 在 35/79 份场上快于 E，计入 CPU 准备成本的估算后为 0/79。该结果限于当前实现。

**单步控制。** 沿用离散 HJ-CBF 的 50 ms 预测、$\gamma=0.2$、零 margin、9 个转向值，4D 加上 5 个加速度值，包含 nominal。不可行时记为失败，无 fallback。事件和压力测试用零 nominal，冻结 reference path 使用存档动作。状态或候选集越界时排除该查询（冻结起点 20/64，路径 544/1,482）。A1.2 的 24 个事件均覆盖。每份场选择至多 64 个满足 $\ell>0$ 且 $|M0|\le0.1$ 的内部节点，各坐标随机偏移至多 0.45 格。两份场没有符合条件的压力样本。

M2、M4 和 E 完整复现 M0 决策，包括不可行判定。M3 在 A1.2 的 4/24 个事件（3/16 个 scan）、66/938 个有效路径查询、1,139/4,928 个压力测试点上与 M0 不同。压力测试中 733 个失去可行性，13 个获得可行性，393 个改变了可行动作。在双方当前余量均非负且 M3 可行的 2,098 个压力点中，有 13 个 M3 动作不满足 M0 下降率，但下一步 M0 余量仍非负。以上仅在相同状态做单步对照，未执行反馈或碰撞试验，不提供安全保证。

[统计](../nav_core/benchmarks/results/experiment_a/a12_m0m4/summary.json) · [逐场数值与工作量](../nav_core/benchmarks/results/experiment_a/a12_m0m4/metrics.csv) · [计时图](../nav_core/benchmarks/results/experiment_a/a12_m0m4/timing.png) · [事件决策](../nav_core/benchmarks/results/experiment_a/a12_m0m4/events.json) · [原始计时](../nav_core/benchmarks/results/experiment_a/a12_m0m4/details.json) · [协议](../nav_core/benchmarks/results/experiment_a/a12_m0m4/protocol.json) · [复现](07_reproduction_and_deployment.md#m0m4-run)

## 3. A1.2 的验收分层

- **集合判断：** 相对于可信的同问题 reference，统计 full-state `miss/extra` 和 robot query 处的符号。零符号差异可作为 practical set-agreement 指标；采样节点之外、不同 geometry 或未知区域没有自动保证。
- **求解正确性：** 保留 strict certificate、residual、reference bracket 和 value discrepancy，不把“符号相同”改写成“已经收敛”。当前 A1.1 的 A11 已 strict 通过，无需放宽已有标准。Rectangle 配置的 A11 只有 practical agreement，原记录保留。
- **HJ-CBF：** 使用 value 和 gradients，不只看 sign；需另查 filter decision、CBF feasibility、控制变化及逐步 collision/clearance。
- **计算与发布：** 报告 raw query、max、min、queue、audit 的总成本，以及 observation 到 publication 的延迟。Asynchronous 防止控制循环阻塞，本身不减少 PDE 工作量。

## 4. 固定的研究设置与尚未完成事项

| 项目 | 当前约定 |
|---|---|
| Primitive | 实际 cached canonical `V₀`；length reuse = value shift + placement transform |
| Geometry | Inward placement；unknown=free；当前 A1.1 用 occupied cells + 一次 footprint 定义 `ell` |
| Dynamics | Burger / forward-only QBot；normal-QBot 的 zero-speed nodes 不属于当前 certificate 证明范围 |
| Navigation comparison | 相同 shifted MPPI/settings 下的 M0/M4/M5；外置 HJ-CBF |
| Production defaults | `run_sim.py` 仍默认 `hj_backup`，speed boundary 仍为 `legacy`；研究比较需显式配置 |
| 当前主线 | [P2.5–P2.6](04.3_experiment_a1.3.md#p25) 完成锁定输入和 blocking 闭环对照。保留 AdaptiveOrdered 作为同动作参考，Cap50 作为偏差受限对照。P3 仍须验证固定时钟下的版本和端到端延迟。 |
| TODO | [独立测试 detection 算法](04.3_experiment_a1.3.md#detection-todo)，用相同观测比较候选方案。该项不阻塞当前主线。 |

Physical conservatism 与 primitive 加速收益仍需独立评估；保留 `epsilon=adaptive`、Local CFL、deadline-aware scheduling 的想法，不替代正确性条件。Triangle/joint、reference accuracy 和此前 navigation 成绩都保留在 [A1.1 调查记录](04.1_experiment_a1.1.md) 与 [06 navigation](06_navigation_experiments.md)，不与当前配置混算。
