# 08 Roadmap：A1.2 的结论、复现与实施顺序

更新：2026-12-24。

**结论：A1 和当前 A1.1 均为 32/32 strict PASS；下一步先放开“一次 scan 后地图冻结”的条件。** 实际 cached `V₀` 保留，先验证连续 observations 下每帧 `ell`、initializer 与对应 `J_h` 的一致性，再恢复 sparse/warm start、asynchronous publication、moving windows 和 controller integration。当前 production navigation 仍未接入 certified max/min。

**已有 A1.2 证据分开看：** rectangle `ell` 的 sparse scheduling 为 32/32 execution-equivalent；occupied-cell `ell` 的 Burger A09/A15 累计 scan replay 为 14/14 events 通过。两者都不是新配置的完整 online 验收。A15 replay 的 robot query 在原 detail grid 外，这一限制必须在下一步消除。

## 1. 复现 commands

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

## 2. 阅读与验收顺序

按 [02 detection](02_online_detection.md) → [03 operator / certificate / scheduling](03_local_update.md) → [A1.1 完整结果](experiment_a1_1_detection.md#observed-full32) → [07 commands](07_reproduction_and_deployment.md#a12-reproduction) 阅读，然后执行下方 A1.2 顺序。总览在 [Project Progress Report](project_progress_report.md)。

<a id="experiment-stages"></a>
## 实验路线：A1 → A1.1 → A1.2 → A2

| 阶段 | 改变什么 | 验证目标与当前状态 |
|---|---|---|
| A1 | Ideal represented geometry；actual cached V₀ → max certificate → complete min | 核心理论流程的严格数值验证；32/32 strict passes |
| A1.1 | 实际 LiDAR detection；occupied cells + footprint 定义 ell，cached V₀ 提供初值；冻结后完整 max/min | 32/32 strict PASS，收束 frozen observed-geometry solver correctness；完整 physical coverage 和保守性另验收 |
| A1.2 | 先连续 scan/map revisions，再 sparse/warm start、asynchronous publication、moving windows 与实时预算 | 逐帧对照 complete baseline；旧 rectangle sparse 结果不能代替当前 ell 的验收 |
| A2 | 上述流程走通后，general online navigation tests | 每 dynamics 120 feasible pairs、3 maps，配对 M0/M4/M5；新 baseline 尚未运行 |

`length reuse` 统一指 **对应长度的 value shift + placement 坐标转换**，不是空间或 dynamics 的等比例缩放。A1.1 已收束冻结观测 geometry 的求解正确性；A1.2 单独验收动态观测与 online execution，仍不宣称完整 physical coverage。旧文档/records 中的 A2（targeted closed-loop）和 B（general navigation）保留为 **legacy A2 / legacy B**；不重命名 artifact paths、旧配置或历史成绩，也不计入新 A2。


<a id="a12-online-order"></a>
## A1.2 建议顺序：先让 observation 随机器人运动变化

A1.1 固定的是一次 scan 后的 `ell`；下一步先放开这个条件。以下是待讨论的实施顺序，不表示已完成 online integration。所有步骤继续使用实际 cached `V₀`，新 occupied-cell `ell`，相同 dynamics/operator/CFL；逐步保留可比较的完整求解基线。

| 顺序 | 唯一新增的 online 条件 | 暂时保留 | 验收 |
|---|---|---|---|
| 1 | Robot 沿固定可复现短轨迹运动，连续 scan，累计 occupancy，并产生逐帧 `ell` | 固定 PDE grid、完整 max/min、无 deadline、blocking replay；不接 MPPI/CBF | 每个 snapshot 与同一 `ell` 的完整 reference 一致；不变问题正确复用，变化问题不冒充旧解 |
| 2 | 在相同 snapshots 上减少更新 nodes，评估 previous-field warm start | 相同 grid/boundary 和完整验收；完整求解仍作为 evaluator | 覆盖所有初始 residual 与 reverse dependencies；新增和删除 obstacles 都重新建立 certificate；全部耗时与 `ell`-start cold solve 配对 |
| 3 | Asynchronous worker 与固定 scan/control period | 先保留固定 grid；job 输入是 immutable snapshot | 记录 observation/submission/completion/publication/query 的版本与时间；旧版本结果不能冒充新地图结果；测 backlog、field age、publish latency 与超时行为 |
| 4 | Moving/local spatial windows 与 controller integration | 相同 observations 的完整-domain reference | 检查窗口 boundary、缺失 dependencies、切换和 query coverage；然后进入 A2 的闭环导航比较 |

第 1 步的固定 grid 要覆盖约定的 robot replay path、查询点与待验证区域。已有 Burger A15 replay 的 robot 在原 detail window 外，因此它只验证 field revisions，不能当作机器人当前位置 query 已通过；新 replay 必须显式检查 `inside_grid`，不得静默 extrapolate。必要时预先固定更大的 domain，并在该 domain 上重新生成相同配置的 baseline，这与 online 移动窗口是不同条件。

每个 snapshot 记录 `map_version`、`ell_hash`、faces/raw-initializer hash、grid/operator/boundary contract、strict certificate、full residual 和 matched sign counts。是否复用依据整个离散问题，不只看 faces 或 physical obstacles 是否移动。已有 A09/A15 的 14-event replay 是先导结果：faces 不变仍可新增 occupied cell；occupied classifications 也可能删除。

**已观测障碍物删除时尤其不能只做 min update。** 旧 field 可能低于新问题的 `J_h`，需要重新构造/认证 initializer。新增障碍物也必须执行新的 terminal cap 和 certificate；不假设任意旧 field 自动有效。

**Primitive reuse 的收益另立同精度 ablation。** 对同一 snapshots 比较实际 cached `V₀` 路径与 `ell`-start cold solve，记录 raw query、max、min、queue 和 final audit 的总耗时及 node evaluations。已有 sparse scheduling 的 32-case equivalence 是 rectangle `ell` 下的结果，不能直接当作新 occupied-cell 配置已验收。先把效率问题量化，再决定 sparse/window/asynchronous 的组合；不会为追求速度放松本轮 correctness thresholds。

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

Physical conservatism 与 primitive 加速收益仍需独立评估；保留 `epsilon=adaptive`、Local CFL、deadline-aware scheduling 的想法，不替代正确性条件。Triangle/joint、reference accuracy 和此前 navigation 成绩都保留在 [A1.1 调查记录](experiment_a1_1_detection.md) 与 [06 navigation](06_navigation_experiments.md)，不与当前配置混算。
