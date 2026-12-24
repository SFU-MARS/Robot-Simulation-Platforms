# Local update：算子、停止条件与计算预算

更新：2026-12-20

**后续进展：** [48](48_stopping_reactivation.md) 已用 residual-checked closure 替换下方旧 queue-only stopping rule。[49](49_theory_first_a1.md) 记录当前 theory-first 验证优先级与 production 4D boundary 的 continuity 反例。本篇数值结果仍保留为历史记录。

本文区分 discrete convergence theorem、active-set 实现和 A1 停止条件诊断。本次不改变 solver defaults，也不覆盖已冻结的 A1/A2 结果。

## `S_h(W)` 具体计算什么

`W` 是状态网格上的 value array。在节点 `j`，沿每个状态维度计算单侧差分：

\[
D_d^-W_j=(W_j-W_{j-e_d})/h_d,\qquad
D_d^+W_j=(W_{j+e_d}-W_j)/h_d,\qquad
p_d=(D_d^-W_j+D_d^+W_j)/2.
\]

一阶 Lax–Friedrichs step 为

\[
S_h(W)_j=W_j+\Delta\tau\left[H(x_j,p)
+\tfrac12\sum_d a_{d,j}(D_d^+W_j-D_d^-W_j)\right].
\]

我们的 avoidance control convention 使用 `H(x,p)=max_u p·f(x,u)`。对 Burger，
`H=v cos(theta) p_x + v sin(theta) p_y + wMax |p_theta|`。
`a_d` 是 numerical dissipation 使用的 characteristic-speed bounds，不是 geometry parameter `alpha`。Monotonicity 需要有效的 CFL step 和兼容的 boundary rules。`Delta tau` 是数值 pseudo-time，不是 wall time，也不是 control period。

实际更新还有两层 cap：

\[
F_\ell(W)=\min(\ell,S_h(W)),\qquad
G_\ell(W)=\min(W,F_\ell(W)).
\]

`ell` 编码联合障碍物集合。第一层 cap 构成 BRT update，第二层禁止 value 增大。一次 active Jacobi sweep 中的节点都读取同一个旧数组。这是在相邻状态之间传播 value field，并不是 rollout 一条 nominal trajectory。

## 定理覆盖什么

对于指定的完整 discrete problem，令 `J` 为从 `ell` 开始迭代得到的 stationary limit。在 continuity、order preservation、boundedness 和 `J <= U <= ell` 条件下，从 `U=min_i V_i` 开始的完整迭代收敛到 `J`。使用同一 grid、operator 和兼容 boundaries 计算的 single-face iterates，可以构造满足条件的 `U`。

这不是对 exported/interpolated primitive tables 的无条件结论。Rectangle fitting 改变了障碍物表示；table interpolation 和坐标变换未必保持 initializer inequalities。冻结 spatial-window boundary 和 obstacle interiors 又定义了不同的 discrete boundary problem。Active-set seeds、threshold 和有限停止进一步引入近似。仅靠 padding 不能证明和不截断区域的问题等价。

对于同一个下降迭代，`W_early >= W_late`，因此继续迭代只能扩大预测的 unsafe set。过早停止不能解释 stationary calculation 为何可能比 primitive export 时刻的 finite-horizon reference 得到更大的 BRT；两者的目标本身不同。较小的 downward residual 也无法纠正已经偏低的 initializer。

## Residual closure 之前的历史停止条件

Queue 为空，或者达到 `max_sweeps`，就停止。节点即使只有很小的变化也会被写入；只有变化超过 `tol=1e-4`，才会重新激活它自身和 stencil neighbors。本研究通常使用 Burger 2,000 sweeps、forward-only QBot 8,000 sweeps 的上限。

当前 `stats.converged=True` 表示 queue 清空，不代表 full-window residual 已达标。Queue 已经提前清空时，增加 cap 不会产生更多迭代。这个 kernel 内部没有 wall-clock deadline。

本次诊断用相同 operator 扫描所有 unfrozen nodes：

\[
r_j^\downarrow=W_j-G_\ell(W)_j
=\max(W_j-F_\ell(W)_j,0).
\]

重新激活所有 `r_down > tol` 的节点，再运行 active solver，然后重新扫描。这只能确认当前固定窗口在指定 tolerance 下的 downward residual；不是 `F` 的双侧 residual，不是相对于 `J` 的 error bound，更不是 physical safety certificate。

## A06 pilot 结果

[脚本](../nav_core/benchmarks/a_convergence.py) 保持 geometry、grid、frozen values、global CFL 和原始 4D derivative bounds。它逐位核对 residual 与 NumPy operator，复现原始 A1 queries，并检查 value 单调不增和 frozen nodes 不变。[结果记录](../nav_core/benchmarks/results/experiment_a/convergence_a06.json) 包含逐轮 residual 和输入 hashes。

| 指标 | Burger A06 | forward-only QBot A06 |
|---|---:|---:|
| 原始 queue 清空时的 sweeps | 261 | 348 |
| cap 增加到 20,000 后的 sweeps | 261 | 348 |
| 增大 cap 后的 field 是否逐位相同 | 是 | 是 |
| 原始所有 unfrozen nodes 的最大 downward residual | 0.00809276 | 0.00180972 |
| Full residual reactivation 轮数 | 16 | 34 |
| 这些轮次合计增加的 active sweeps | 116 | 260 |
| 增加的 point updates | 21,990 | 670,015 |
| 最终最大 downward residual | 0.0000998974 | 0.0000999868 |
| Usable free region 内最大 value 下降 | 0.00382143 | 0.00392610 |
| Usable grid nodes 从非负变为负的数量 | 0 | 1 |
| 包含 residual scans 的额外 warm computation | 0.061 s | 1.650 s |

Residual 和 value 数字使用 raw solver value units，不是米。时间是 residual kernel warm-up 后的单线程 laptop 测量，不是 service-time guarantee，也不是完整窗口总求解时间。Active sweep 次数不是完整网格的 time steps，不能乘以 `Delta tau` 得到恢复出来的 physical horizon。

在原始 A1 query samples 上，相对于归档 finite-horizon reference 的 `miss/extra` 仍然是 Burger **5/10**、forward-only QBot **3/213**。`miss` 指 local 非负而 direct 为负；`extra` 指 local 为负而 direct 非负。二者都不是 physical ground-truth label。QBot 的一个 grid sign change 没有改变这些采样点的分类。两个窗口的结果不能证明所有 A1 cases 已收敛，也不能证明与匹配的 stationary reference 等价。

生成原始 A1 `values/*.npz` 后复现：

```bash
cd nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_convergence \
  --max-sweeps 20000 --max-passes 200 --tol 1e-4 \
  --out outputs/experiment_a/convergence_a06.json
```

下一步 A1 convergence comparison 应使用匹配的 stationary reference，并分别改变 residual tolerance 和 spatial-window extent。单纯增大 cap 做不到这个检查。

## Online computation window

区分三个量：spatial-window 大小、PDE pseudo-time、可用 wall-clock time。一次 asynchronous solve 可以跨越多个 control periods。它真正有用的 deadline，是机器人可能首次需要该 correction 的时刻，还要考虑 queueing 和 publication latency。

当前 `latest_start` scheduling heuristic 使用 `max(0,distance_m)/max_speed - service_s`；对于覆盖机器人当前位置的窗口，上一帧 feasibility warning 可以缩短这个估计。它是几何优先级指标，不能证明到达前一直安全。

可以考虑的下一步实现是 resumable worker：在 bounded chunks 之间保留 field 和 active queue，定期核对 residual，只发布与当前 geometry version 对应的一致快照。分别记录 `queue_empty`、`residual_converged`、`sweep_cap`、`budget_exhausted`。当前 kernel 尚不提供这种可续算的 wall-clock budget。估计 deadline 前多算一些可以改善 numerical solve，但本身不能保证中间 field 的安全，也不能消除 boundary 和 perception errors。
