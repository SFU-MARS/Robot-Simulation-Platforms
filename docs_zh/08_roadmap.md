# 08 Roadmap：A1.2 的结论、复现与实施顺序

更新：2026-12-25。

> **执行模式：当前 A1.2 是 blocking replay，尚未实现 online real-time。** `0.1 s` 只是 scan 的模拟时间间隔；程序会等待求解结束才处理下一帧。两个 workers 并行跑不同 cases，不是 controller 与 PDE 的 asynchronous execution。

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
| 下一阶段 | A1.2 走通后再做 A2：每 dynamics 120 feasible pairs、3 maps；之后 ROS2/Gazebo |

Physical conservatism 与 primitive 加速收益仍需独立评估；保留 `epsilon=adaptive`、Local CFL、deadline-aware scheduling 的想法，不替代正确性条件。Triangle/joint、reference accuracy 和此前 navigation 成绩都保留在 [A1.1 调查记录](04.1_experiment_a1.1.md) 与 [06 navigation](06_navigation_experiments.md)，不与当前配置混算。
