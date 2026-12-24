# 48 Local update：stopping / residual reactivation

更新：2026-12-22。

本篇接续 [47 Deployment correctness](47_deployment_correctness.md) 的 P1。P0 的 `W0=min(U_raw,ell)` 保持不变；本次修复 **queue exhaustion 被误认为 convergence**，不改变 detection、window、frozen boundary、grid、global CFL、MPPI 或 unknown policy。原 A1/A2/gallery 不覆盖，新数据独立保存在 [reactivation](../nav_core/benchmarks/results/experiment_a/reactivation/)。

## 1. 旧 stopping 为什么不够？

旧 active queue 在 node 的单次下降超过 `tol=1e-4` 时激活自身和 stencil neighbors；否则不再激活。但存在两种遗漏：

1. Candidate/seed heuristics 没有覆盖某个 residual component，该区域从来没有进入 queue。
2. **小于 tol 的下降仍写回了 V，却不激活 neighbors。** 多次小变化会累积改变邻居的 stencil，queue 清空时那些邻居仍可能需要更新。

因此 `queue empty` 只描述调度队列。即使把原 sweep cap 提高，已经清空的 queue 也不会自行重启。

这里检查的是 descending operator 的 residual：

```text
G_h(W) = min(W, ell, S_h(W))
r(q)   = W(q) - G_h(W)(q)
```

在所有 **unfrozen state nodes** 上计算。它包含一个 global pseudo-time step，单位是 raw value，不是米、`residual/dt` 或到正确 BRT 的 value error。Theta periodic、speed boundary、4D fixed derivative bounds 必须与该次 solve 相同。

## 2. 当前默认实现

[`stationary_update`](../fast-brt/fast_brt/corner.py) 采用以下过程：

1. **保留原始 seed pass 的全部数值行为**，包括原有 sub-tolerance writes。
2. 初始 queue 清空或 total sweep cap 用尽后，扫描全部 unfrozen nodes，使用同一个 scalar PDE stencil 计算 residual。
3. 仅当 `max(r)<=tol` 时返回 `converged=True`。
4. 若仍有 `r>tol` 且 budget 未用尽，把这些 nodes 全部重新激活。
5. 在 **reactivation / closure 阶段**，只提交下降超过 activation tolerance 的 proposal；每次实际写入都激活自身和 stencil neighbors。小 proposal 保持原值，避免产生未跟踪的 dependency changes。
6. Closure queue 清空后再做全窗检查；未通过则继续，所有 passes 共用同一 `max_sweeps`，不会每次 restart 重置 budget。

第 1 步的目的不是保留一个错误的 convergence 判断，而是保留此前已经算出的 value field。第 4–5 步只继续下降，所以在相同输入/settings 下，**新结果不会高于原 queue-only 结果**；实际四例对此逐点做了 assertion。这个 ordering 不等于相对于真实 BRT 的 guarantee。

Closure 的 proposal 仍是原来的 `min(W,ell,S_h(W))`。改变的是是否提交 tolerance 内的小 proposal，而不是 Hamiltonian、CFL 或 geometry。`tol=0` 时这一 threshold rule 与原 descending update 的有效写入相同；有限 tol 下，不同 schedule 仍可能得到不同数值场。

默认参数为 `residual_reactivation=True, commit_small_changes=None`，后者表示 **initial pass 写入小变化、closure pass 不写入**。两个显式 bool 仅用于诊断：`True` 始终写入，`False` 从第一轮就不写入。`residual_reactivation=False` 只关闭 restart，仍做最终 residual 检查，不能用来强制把 queue-empty 标成 converged。

NumPy、Numba、packed 三个 backends 均支持。Numba 的 full scan 复用 `_new_3d/_new_4d`，只在 queue boundary / budget exit 检查，避免每轮全窗扫描。4D bounds 在一次 solve 内固定；generic caller 未提供 bounds 时从 initial field 计算一次，不在 restart 时重算，也不修改 caller 的 stepper。Local CFL 仍是 experimental；它的停止检查统一用 global-step residual，不作为本次默认方法。

## 3. 为什么没有采用两个更直接的方案？

| 对照 | 实测现象 | 决定 |
|---|---|---|
| 保留所有小写入，只不断 full-scan/restart | A05 需要 289 次扫描，约 25.12 s；A06 达 8,000 sweep cap 后仍有 4,200 个 nodes 超 tol | 保留为 `--scan-only` 诊断，不采用为默认 |
| 从 initial pass 就跳过所有小写入 | 四例仅需 2 次检查，但 physical-reference miss 在 A04 为 `371→395`，A05 为 `319→338` | 保留为 `--threshold-initial` 对照，不采用为默认 |
| 保留 initial pass，仅 closure 跟踪所有实际写入 | 保留原场并继续下降；每个案例独立检查 residual 和预算 | 当前默认 |

两组对照分别保存在 [reactivation_scan_only](../nav_core/benchmarks/results/experiment_a/reactivation_scan_only/) 与 [reactivation_threshold_initial](../nav_core/benchmarks/results/experiment_a/reactivation_threshold_initial/)。它们不是主结果，不能混合统计。这样选择既避免反复全窗扫描，也不通过抬高原 M5 数值来换取更快停止。

## 4. 主结果与解释

结果从各 case JSON 汇总；四例使用相同 detection snapshot、terminal、grid、seeds、frozen values、initial state slice 和 tolerance。Burger 的 total sweep cap 为 2,000，forward-only QBot 为 8,000。`queue_only` 对照逐点复现 P0 保存的 window 和 scene field；它也加了一次只读 residual 检查，因此 wall time 包含该检查。

| Case | `count(r>tol)`，前 → 后 | 新 `max(r)` | Sweeps，前 → 后 | Wall time (s)，前 → 后 | Physical-reference miss，前 → 后 |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 1,118 → **0** | 9.99421e-05 | 228 → 253 | 0.18 → 0.17 | 193 → 193 |
| forward-only QBot A04 | 41,962 → **0** | 9.99942e-05 | 1457 → 1507 | 6.01 → 5.77 | 371 → 371 |
| forward-only QBot A05 | 44,445 → **0** | 9.99998e-05 | 3014 → 3071 | 10.15 → 10.11 | 319 → 319 |
| forward-only QBot A06 | 47,005 → **0** | 9.99942e-05 | 4734 → 4801 | 10.06 → 10.08 | 102 → 102 |

四例均为 `converged=True`，每窗 **2 次 residual checks、1 次 reactivation**，未增加 sweep cap。Extra 仅 A04 从 7,544 变为 7,545；其余三例分别保持 2,583、3,159、5,265。

`miss=count(mask AND V_method>=0 AND V_reference<0)`；`extra=count(mask AND V_method<0 AND V_reference>=0)`。Mask、physical reference 和 samples 与 [47](47_deployment_correctness.md) 相同。这是 **离散 state samples 的符号不一致数量**，不是 collision 数量或 correctness certificate。修复 stopping 不保证 physical-reference miss 归零。

耗时为本机单 Numba thread 的一次配对测量，不是 real-time deadline guarantee；小于一秒的差别和数个百分点的波动不应解读为可靠 speedup。Scan-only pilot 用于说明算法工作量，不能仅按不同运行批次的 wall time 判断加速比。

### 完整同窗 Jacobi 对照

新增 full-Jacobi control 从 **同一个 W0、同一 frozen values 和 4D bounds** 出发，每个 sweep 更新所有 unfrozen nodes；全窗 residual 达标或耗尽同一 cap 后停止。它用于检查 active scheduling，不是从 physical-obstacle terminal 重新求解的 ground truth，也不证明当前 W0 满足 `J<=W0`。

| Case | Full-Jacobi sweeps | Full `max(r)` | Full wall time (s) | 与 active closure 的最大 value 差（raw） | Native-grid sign disagreements |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 212 | 9.30429e-05 | 0.69 | 0.003793 | 8 |
| forward-only QBot A04 | 1527 | 9.94205e-05 | 68.42 | 0.032724 | 356 |

两例 full-Jacobi 均 residual-converged。最后一列是完整 native state grid 上两种 schedule 的负值分类差异，不是 gallery mask 的 physical-reference miss。

即使两个 schedule 的 residual 都达标，也不保证 value arrays 或 zero-level signs 完全一致。后续要分别做 tolerance refinement、window/boundary 与 grid convergence，不能把 `residual<=1e-4` 改写成 `|W-J|<=1e-4`。

### A15 feasible-passage negative control

使用追加 `+0.2 m` scan、obstacle-only query 和 default grid；保留原 admissible straight-then-loiter witness，其 continuous clearance lower bound 约 0.03259 m。

四个 local windows 修复后均 `converged=True`、各两次 checks。中线 `s=-0.45 m` 的 margin 前后均为 **−0.001425 m**，344 个采样横截面仍全非正，区间保持 `[-0.644,-0.301] m`；该 scene 的配对 wall time 为约 `0.83→0.89 s`。

因此 stopping 修复不等于解决 A15 的 numerical closure。这个 false-positive case 会继续用于后续 grid / boundary 检查，不能只评价 negative set 是否扩大。

## 5. Status、日志与 asynchronous timing

`UpdateStats` 新增 `queue_empty`、`residual_max`、`residual_above_tol`、`residual_checks`、`residual_evaluations`、`residual_seconds`、`reactivations`、`small_change_policy` 和 `stop_reason`。`point_updates` 仍统计 queue 中求值的 nodes，包括 proposal 最后未写入的情况；full-scan evaluations 单列。

`stop_reason` 区分 `residual_tolerance`、`max_sweeps`、`queue_empty_with_residual` 和 `nonfinite_residual`。`converged` 与 `queue_empty` 分开：例如最后一轮刚好达到 cap，但 residual 已达标，仍可判定 converged；反之绝不把 cap-hit 或空 queue 当成通过。非有限 initial/terminal 输入直接报错。旧 JSON 中缺失这些 fields 时保留 defaults，历史 `converged=True` 不会自动变成新 certificate。

导航 trace 记录上述状态，并累计 residual evaluations / reactivations。`corner_delay=model` 的 deterministic work proxy 加入 residual evaluations，避免把 full scan 当作零成本；原系数仍需重新 calibration。`corner_delay=measured` / thread 使用实际 wall time。本次不重跑 A2，也不据此宣称 asynchronous deadline 已满足。

当前发布/缓存策略仍可使用未达标的 capped window，只会明确记录 `converged=False`；本次没有把它改成拒绝发布或继续增量求解。该策略需与 geometry revision / stale-window 问题一起处理。

## 6. 验证与复现

Regression 覆盖：遗漏或空 seeds、budget=0 和跨 restart 的 total cap、NumPy/Numba/packed、read-only scan parity、frozen values 不变、完整小网格 Jacobi、sub-tolerance dependency tracking、默认 closure 不抬高旧场，以及非有限输入不能被认证。

验证结果：**82 个 fast-brt tests passed、4 个 ODP reference tests skipped；54 个 navigation tests passed**。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache

# 四个真实 snapshots + A15；额外做 Burger / 4D 完整同窗 Jacobi
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reactivation \
  --full-reference burger_A09 qbot_forward_A04

# 两组诊断，分别输出到独立目录
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reactivation --scan-only
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reactivation --threshold-initial

# Solver regression
NAV_CORE_REQUIRE_V0=1 /opt/miniconda3/envs/hj_nav/bin/python -m pytest -q \
  tests/test_safety.py tests/test_warm_start.py tests/test_forward_study.py \
  tests/test_window_boundary.py tests/test_primitive_extension.py tests/test_a_timing.py

cd ../fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  tests/test_corner.py tests/test_corner_packed.py tests/test_query.py tests/test_reactivation.py
```

脚本需要已安装的 primitives 和本地 A1/P0 arrays；每个完成 case 单独保存 JSON checkpoint。新 arrays 位于 `nav_core/outputs/experiment_a1_reactivation/`，结果包含输入/源码 hashes；原 arrays 不变。P0 脚本已显式固定 queue-only 行为，避免复现时意外混入 P1。

下一步已调整为 **[theory-first 静态 A1](49_theory_first_a1.md)**：先建立 operator 前提，再验证完整 grid 上的初始化与局部执行等价性。保留 tolerance / initializer / boundary / unified active-set 的检查顺序，但将 theory reference 必须满足的条件与后续部署选参、加速分开。Stopping 修复不代表这层验证已经完成。
