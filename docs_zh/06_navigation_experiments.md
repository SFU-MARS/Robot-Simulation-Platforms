# 06 A2：General online navigation 与历史实验

更新：2026-12-24。

**当前 A2 是 general online navigation tests。** 先完成 [A1 核心验证 → A1.1 detection → A1.2 online 部署](08_roadmap.md#experiment-stages)，再冻结新 A2。下面的旧 targeted A2 和 B 结果作为 legacy evidence 保留；现有 runners 尚未接入完整 certified max/min online baseline，不能把旧成绩重新标成新 A2。

## 1. Methods 与 paired settings

| Method | Field/filter | 目的 |
|---|---|---|
| M0 | Nominal controller only | 无过滤 baseline |
| M4 | Cached primitive union + HJ-CBF | Primitive filtering |
| M5 | Cached union + available local-window updates + HJ-CBF | Local-update ablation |

配对必须使用相同 scenarios、seeds、controller parameters、feedback policy 和 sensing。M5 的目标差别是 local update；不能只给 M5 开 `D_mean` 后把 controller 效果归给 local update。保留 shifted MPPI baseline；executed-action feedback 是独立 controller ablation。

Option A 在 nominal proposal 后应用 HJ。MPPI 从当前真实 robot state 出发，使用 observed map 和 shifted nominal plan sampling，不预知 hidden obstacles。Pursuit、Euclidean-guided `local_mppi`、geodesic-guided `mppi` 用来改变 planning strength。DualGuard-style sampling 留作独立比较，不是 HJ-value cost term，也不属于已报告 baseline。

早期宽泛比较还包含 `backup`、switching `hj`、`hj_backup`，其 witness/control search 不同，应与主 M0/M4/M5 mechanism test 分开。

## 2. Scenario contract

A manifest 使用 seed 46，每 dynamics 16 cases：12 个 L-shaped scenes，加 wall、convex、corridor、separated endpoints。Opening angle 分层覆盖 60–120°；approach distance、speed、heading、global orientation、goal 均变化。Initial state 包含所有 dynamics coordinates，goal 只有 XY。Generator 用 ground truth 做 offline feasibility，并独立 replay reference controls；navigation 不接收该 map 或 controls。

![Burger scenarios](figures/experiment_a_burger.png)

![Forward-only QBot scenarios](figures/experiment_a_qbot_forward.png)

原 A2 为 2 dynamics × 16 cases × 3 controllers × 3 methods = **288 episodes**。MPPI 256 samples、30 × 0.1-s horizon、noise scale 0.6、temperature 0.05、shifted plans；sensor range 0.8 / 2 m，control period 0.2 / 0.1 s，goal radius 0.1 / 0.2 m，zero range noise，timeout 100 s。HJ-CBF 使用 gamma 0.2、zero extra margin 和有限 candidate controls。以 manifest / archived report 为准，不从当前 CLI default 推断。

历史 A2 显式使用 unknown occupied、inward placement、1.5-cell fitting、short-face support、primitive extension，以及 M5 window extension。新的 runtime defaults 和 detection follow-up 使用 free；旧 A2 没有按此 policy change 重跑或重新标注。

## 3. 历史 A2 outcomes

每行 12 个 L cases 的 collision counts；其余均到达：

| Dynamics | Nominal | M0 | M4 | M5 | Target window queried | 相对 M4 command changed |
|---|---|---:|---:|---:|---:|---:|
| Burger | pursuit | 12 | 12 | 7 | 12 | 12 |
| Burger | local MPPI | 12 | 12 | 3 | 12 | 12 |
| Burger | geodesic MPPI | 1 | 1 | 1 | 6 | 6 |
| forward-only QBot | pursuit | 12 | 12 | 12 | 0 | 0 |
| forward-only QBot | local MPPI | 10 | 10 | 10 | 8 | 6 |
| forward-only QBot | geodesic MPPI | 1 | 0 | 0 | 9 | 1 |

四个 non-L controls 中，每 dynamics 的 12 个 controller/case pairs 有两次 M0 collision，M4/M5 均零 collision；完整 288-run archive 没有 timeout。Non-L controls 不能默认解释成 no-trigger，因为 detector 也可生成 close parallel/convex candidates。

![历史 A2 outcomes](figures/experiment_a_outcomes.png)

![历史 M4/M5 paths](figures/experiment_a_paths.png)

L cases 中 821 次 Burger solves 的 modeled median / p95 service 为 0.388 / 0.630 s，57 次 QBot 为 6.977 / 17.628 s。这是同步算完 field 后，按 deterministic FIFO model 延迟发布，不是实际 realtime background worker。QBot 的 22 次 M5 collisions 有 16 次发生在使用任何 window 前；另六次 local-MPPI cases 虽改变 command 仍碰撞，所以仅及时发布还不足以解释全部结果。

[Timing investigation](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/43_experiment_a_timing.md) 保留 sync controls 与实际 paced background-worker pilots；[原 A2 chapter](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/42_experiment_a.md) 保留完整 substep infeasibility counts 和旧命令；[旧总报告](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/project_progress_report.md) 保留 Burger sustained-turn counterfactuals。Ground-truth hindsight controls 是诊断，不是可部署 controller。

## 4. 新 A2 的设计与 legacy B 证据

计划中的新 A2 为 **每 dynamics 120 feasible initial-goal pairs、3 maps**。固定 manifest、完整 states、XY goals、独立 seeds、configuration、primitive hashes、code version、publication mode。覆盖简单/困难 geometry、velocity/heading strata、occlusion、gaps；不按某个 method 成功与否筛选 evaluation pairs。

已有 seed-43 pilot 的 success / collision / timeout：

| Dynamics / publication | M0 | M4 | M5 |
|---|---:|---:|---:|
| Burger / delayed | 103 / 17 / 0 | 111 / 9 / 0 | 111 / 4 / 5 |
| forward-only QBot / delayed | 105 / 15 / 0 | 108 / 12 / 0 | 108 / 12 / 0 |
| forward-only QBot / sync diagnostic | 同 M0 | 同 M4 | 110 / 10 / 0 |

总数相同也可能对应不同 recoveries/regressions。这些是旧 solver/controller settings，不是新 certified pipeline 的结果。历史 seed-42 宽泛比较有 2,160 runs，见 [26](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/26_heldout_benchmark.md)、[27](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/27_filter_benchmark.md)、[37](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/37_replication.md)、[39](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/39_burger_feedback.md)、[40](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/40_forward_benchmark.md)。

## 5. 指标与 failure diagnosis

报告 success、collision、timeout、minimum clearance、travel time、joint successes 的 path length、intervention、`cbf_infeasible`，以及 paired recoveries/regressions。同时记录 computation/publication：

| Event | 含义 |
|---|---|
| Observed | Relevant geometry 进入 sensor evidence |
| Submitted | Geometry/window job 入队 |
| Computed | Solver 返回 field 和 residual status |
| Published | 结果对 navigation 可用 |
| Queried | Current/candidate state 得到 finite usable-window value |
| Control changed | Executed control 与 paired nominal/filter alternative 不同 |

Submitted/computed window 不等于已影响 navigation。要区分未发布、没查到 usable window、value 改了但 control 没改、sampled CBF infeasible、真实 controller-filter conflict。低 progress +持续 filtering 可预警 conflict，但还需 paired fixed-state replay 确认；单个 timeout 不够。

`sync` 会等待计算，`thread` 是实际 background worker，`delayed` 可能只是 modeled publication。Simulation time 与 wall time 分开。Successful trajectory 也可能有 infeasible CBF substeps，因此只看 arrival rate 不够。

## 6. Commands 与 reproducibility

```bash
# From the repository root; use fresh output folders for the current code.
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/forward_v0.py --verify

# Check scenario generation without replacing the frozen manifest.
mkdir -p outputs/navigation_review
$PY -m benchmarks.a_scenarios --out outputs/navigation_review/regenerated.json
cmp benchmarks/scenarios/experiment_a.json outputs/navigation_review/regenerated.json

# Existing A2 runner: smoke, full paired matrix, then audit and plots.
$PY -m benchmarks.a_run outputs/navigation_review/a2 --workers 2 --smoke
$PY -m benchmarks.a_run outputs/navigation_review/a2 --workers 2
$PY -m benchmarks.a_report outputs/navigation_review/a2 --workers 2
# Render A2 figures without requesting legacy A1 value files.
$PY -m benchmarks.a_plots outputs/navigation_review/a2/figures
$PY - <<'PYCODE'
from pathlib import Path
from benchmarks.a_plots import load, outcomes, paths
out = Path('outputs/navigation_review/a2')
data = load()
outcomes(data, out, out / 'figures')
paths(data, out, out / 'figures')
PYCODE

# Existing navigation protocol, limited development comparison.
$PY -m benchmarks.run --robot burger --config benchmarks/study.yaml \
  --split dev --limit 3 --methods M0 M4 M5 --workers 1 \
  --out outputs/navigation_review/burger_dev

# Seed-43 replication under its common-study protocol, not the new A1 solver.
$PY -m benchmarks.run --robot qbot_forward --common-study \
  --common-feedback shifted --replication --split test --methods M0 M4 M5 \
  --workers 2 --out outputs/navigation_review/forward_replication
```

这些命令运行 **当前实现下的既有 protocol**；solver 改过后，不保证与旧结果 bit-identical。检查 source/configuration hashes，使用 fresh folders。历史 studies 显式 `unknown=occupied`，另一条 single-run CLI 的 free default 不会改变其 manifest。新 A2 发布前应冻结并记录新的 online solver/policy configuration，不覆盖历史 YAML / JSON。

A1 用 [04](04.0_experiment_a1.0.md#reproduction)，detection demos 用 [02](02_online_detection.md)，单次 simulation / ROS2 用 [deployment](07_reproduction_and_deployment.md)。Primary records 位于 [experiment_a](../nav_core/benchmarks/results/experiment_a)。只 resume compatible checkpoints，failures 与 pending 分开。

## 7. 剩余 deployment 顺序

先定位 detection / rectangle coverage，再验证 sparse execution、window/boundary compatibility 对 complete A1 的一致性，再验证 geometry revision/cache 和 publication timing。在 A1.2 中重跑典型 legacy A2 pairs 作为部署诊断，走通后冻结新 A2 general-navigation matrix。历史 100-s timeout 保持显式；相对 feasible reference path 讨论完成时间，不能只给失败的 M5 延时。Gazebo 遵循冻结后的 protocol；simulator records 不代表 hardware readiness。
