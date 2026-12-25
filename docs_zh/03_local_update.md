# 03 Local HJ update：理论与实现条件

更新：2026-12-24。

**当前结论：保留实际 cached primitive $V_0$。** 对下文明确的 positive-speed finite-grid operator，reference-free upward certificate 可以建立完整 descending update 所需的 initializer bound。这条 complete-grid correctness baseline 已实现并完成 A1 验证；它尚未替换 navigation window solver。

实验 setting/counts 集中在 [A1](04_experiment_a1.md)，online 逐例 walkthrough 见 [candidate corners/windows](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md)，早期 timing 和决策见[历史快照](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/13_online_local_update.md)。本文集中维护定义、证明和实现条件。

**A1.2 结论与边界：** 新 occupied-cell `ell` 的完整 A1.1 为 32/32 strict PASS。本文后面的 sparse 32/32 是 rectangle `ell` 下的 execution equivalence，不是新配置的 online 验收。先连续 scan 的逐帧 correctness，再 sparse/warm start 与 asynchronous；计划见 [08](08_roadmap.md#a12-online-order)。

## 复现 commands

以下验证 kernel 和 observed-cell geometry；不重跑耗时的完整 batch：

`--noconftest` 让这些 self-contained tests 不加载旧的 ODP-dependent fixtures。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -m pytest --noconftest -q ../fast-brt/tests/test_initializer_certificate.py \
  ../fast-brt/tests/test_upper_envelope.py ../fast-brt/tests/test_sparse_update.py \
  tests/test_observed_collision.py tests/test_a1_gap_certificates.py
```

完整 solver/replay commands 在 [07](07_reproduction_and_deployment.md#a12-reproduction)；rectangle sparse 对照的命令见 [本文第 10 节](#sparse-validation)。

## 内容顺序

- [对象与两类误差](#objects)
- [Discrete operator](#operator)
- [Max certificate](#certificate)
- [Complete min convergence](#convergence)
- [Local execution 与现有部署](#local-execution)
- [与 time-indexed 方法的区别](#time-indexed)
- [CFL、时间与加速](#cfl)
- [代码与验证](#implementation)

<a id="objects"></a>
## 1. 对象与两类误差

| Symbol | 定义 |
|---|---|
| $V_0$ | 实际 offline canonical primitive；有限 horizon 的 cached table |
| $V_i$ | 从该 table 查询的 placement / length-adapted instance |
| $U_{\rm raw}=\min_iV_i$ | Raw cached union |
| $\ell$ | 表示冻结障碍物区域的 level-set function；主 A1 为 rectangle encodings 的 minimum |
| $U_c$ | Terminal-capped union，并设置共同 XY boundary |
| $B$ | 通过完整 supersolution certificate 的 initializer |
| $W^k$ | 从 $B$ 开始的 joint descending iterate |
| $J_h$ | 同一离散问题从 $\ell$ 开始的 stationary limit |

$J_h$ 总是对应明确的 grid、operator、terminal 和 boundary，不是 physical obstacle 的解析 BRT。主 A1 固定 ideal-face placed rectangles；独立 detection follow-up 才使用一次 frozen scan 得到的 rectangles。geometry 或 boundary 改变后，就是另一个问题和另一个 $J_h$。 A1.1 的 occupied-cell 对照将 `ell` 改为当前 occupied 方格加 footprint 的 level set，同时保留实际 cached `V₀` initializer；见 [两条计算路径](experiment_a1_1_detection.md#observed-collision-target)。`ell` 不必是精确 Euclidean signed distance，且使用新的 `ell` 后仍须重新通过 initializer certificate。

两类误差可以同时存在。不同 face 单独避让所需的 controls 可能不相容，因此 minimum 在 leaking corner 处过于乐观。另一方面，discretization / transfer / boundary mismatch 也可能让 cached value 低于 $J_h$；只做 downward updates 无法把它抬高。$U_{\rm raw}$ 为正本身不是错误，需要的是 $J_h\leq U_c\leq\ell$，而不是 $U_c\leq0$。

Length shift、pose change 对相容的连续 values 是精确关系；在另一 grid 上查询离散 table 并不自动保留 discrete ordering。仅 spacing 相同不够，origin、orientation、theta/speed nodes、operator、horizon 和 boundary 都有关。下面的方法保留实际 cache，不依赖 $J_h$ 来建立校正后的 bound。

<a id="operator"></a>
## 2. Discrete propagation operator

数组顺序为 $(x,y,v,\theta)$，Burger 用 singleton speed axis。有限矩形 XY grid 上固定 $b=\ell|_{\partial\Omega}$；heading periodic；speed endpoint 缺少的 neighbor 用当前节点代替，表示受约束的控制选择，不使用 sign-dependent ghost extrapolation。

经过验证的 first-order stencil 为：

$$
\begin{aligned}
S_h(W)_j={}&q_0W_j+q_xW_{j_x}+q_yW_{j_y}\\
&+q_\theta\max(W_{j_{\theta-}},W_{j_{\theta+}})
+q_v\max(W_{j_{v-}},W_{j_{v+}}),\\
q_x={}&\Delta\tau|v\cos\theta|/h_x,\quad
q_y=\Delta\tau|v\sin\theta|/h_y,\\
q_\theta={}&\Delta\tau\omega_{\max}/h_\theta,\quad
q_v=\Delta\tau a_{\max}/h_v,\\
q_0={}&1-q_x-q_y-q_\theta-q_v\geq0.
\end{aligned}
$$

Spatial neighbor 按 $v\cos\theta$、$v\sin\theta$ 的符号选择；Burger 的 $q_v=0$。合法 CFL weights 使其成为 continuous、order-preserving 的 convex combinations 的 max。Boundary nodes 保持不变。定义：

$$
F_\ell(W)=\min\{\ell,S_h(W)\},\qquad
G_\ell(W)=\min\{W,F_\ell(W)\}.
$$

$F_\ell$ 是 terminal-capped BRT step；$G_\ell$ 额外禁止 increases。$G_\ell$ 的 fixed point 只说明 $W\leq F_\ell(W)$，不一定是 $F_\ell$ 的 fixed point。

Terminal-start $Z^0=\ell$、$Z^{k+1}=F_\ell(Z^k)$ 单调下降。在这个 convex stencil 和共同 terminal boundary 下，例如 terminal 的全局最小值就是下界。由 continuity 得到极限 $J_h$，满足 $F_\ell(J_h)=J_h$。

<a id="certificate"></a>
## 3. Reference-free max initializer certificate

### 3.1 Comparison result 与假设

假设使用上述 finite domain、stencil、nonnegative weights 和共同 fixed boundary，且 **所有节点的 speed 严格为正**。若

$$
B\leq\ell,\qquad B|_{\partial\Omega}=b,\qquad F_\ell(B)\leq B,
$$

则 $J_h\leq B\leq\ell$。

**证明。** 假设 $d=\max_j(J_{h,j}-B_j)>0$，maximizer 必在 interior。该点 $B_j<J_{h,j}\leq\ell_j$，所以 $F_\ell(B)_j\leq B_j$ 必须意味着 $S_h(B)_j\leq B_j$；同时 $J_{h,j}\leq S_h(J_h)_j$。利用 convex weights 和 max inequality：

$$
d\leq S_h(J_h)_j-S_h(B)_j\leq d.
$$

等号要求每个 positive-weight spatial neighbor 都有同样的最大差 $d$。Positive speed 保证至少一条 spatial branch 的 weight 非零；保持 heading/speed 沿该方向走，weight 和方向不变，有限 grid 最终到达 XY boundary。但 boundary 上差为零，矛盾。

这是指定 stencil 的 discrete maximum principle，不是假设所有 continuous controlled trajectories 都会离开 domain。含 zero-speed node 的 normal-QBot 不在证明范围内，certificate implementation 会拒绝它。其他 stencil / boundary rules 需要另外证明 comparison。

### 3.2 如何构造并验收 bound

Interior 初始化 $U_c=\min(U_{\rm raw},\ell)$，boundary 设置为共同值，然后：

$$
B^0=U_c,\qquad
B^{k+1}=\min\{\ell,\max(B^k,F_\uparrow(B^k))\}.
$$

$F_\uparrow$ 是 stored-coefficient $F_\ell$ 的 outward-rounded upper enclosure。实现对每次 stencil subtraction、nonnegative multiplication 和 addition 向上舍入，禁用 fast-math，要求严格的 monotone CFL margin；min/max 保留 bound。迭代保持 $U_c\leq B^k\leq\ell$。

**中间 iterates 尚未 certified。** 只有完整 interior scan 确认

$$
\max_j[F_\uparrow(B)_j-B_j]_+=0
\quad\text{且}\quad \mathrm{violating\_nodes}=0
$$

才接受。这给出 $F_\ell(B)\leq B$，于是无需 reference field 就可以应用 comparison proof。即使 positive residual 只有 $10^{-10}$，也不通过这个严格 inequality check。没有有限步终止或 online time budget 的保证。

Arithmetic enclosure 针对 stored floating-point coefficients / sampled terminals 定义的实数算术 operator；不认证 trigonometric sampling、cache accuracy、detection coverage 或 continuous physical BRT。另外 $B\geq J_h$ 仍可能让 unsafe nodes 为正，所以 initializer certificate 不是最终 safety certificate。

<a id="convergence"></a>
## 4. Certificate 之后的 complete min convergence

更一般地，假设共同 finite grid/boundary 上的 $F_\ell$ continuous、order preserving，terminal-start iterates 有下界。只要 $J_h\leq B\leq\ell$，则

$$
W^0=B,\qquad W^{k+1}=G_\ell(W^k)
\quad\Longrightarrow\quad W^k\to J_h.
$$

**证明。** 归纳得到

$$
J_h\leq W^{k+1}\leq W^k,\qquad W^k\leq Z^k.
$$

Lower bound 来自 $F_\ell(J_h)=J_h$ 与 monotonicity。Upper bound 为

$$
W^{k+1}\leq F_\ell(W^k)\leq F_\ell(Z^k)=Z^{k+1}.
$$

因此 $J_h\leq W^k\leq Z^k\to J_h$。Max certificate 建立这个前提，并不替代 descending joint propagation。

一个有用的 diagnostic construction 是同一 propagation、共同 boundary 下的 $V_i=F_i^{N_i}(\ell_i)$，其中 $F_i(W)=\min(\ell_i,S_h(W))$。归纳可得 $J_h\leq V_i\leq\ell_i$，进而 $J_h\leq\min_iV_i\leq\ell$。这解释了早期直接求解 single-face controls 的作用；**当前方法的 initializer 仍是 cached $V_0$**，任意 resampling 并不自动继承这个构造的证明。

<a id="local-execution"></a>
## 5. Local execution 与现有部署

### 5.1 用 sparse execution 替代完整 sweep 的条件

Active-set 必须覆盖所有初始待更新节点，并在每次 committed change 后重新检查受影响的 stencil dependencies。收敛需要公平的重复访问和正确的极限 residual；如果要求逐步等同同步迭代，还要保持 Jacobi read/commit semantics。Positive activation tolerance 或 hard iteration cap 会改变有限步结果。

Spatial truncation 是另一个近似。有限 window 必须覆盖相关 dependencies，并使用与目标问题相容的 boundary。增大 padding 可能改善一致性，但本身不是 full-domain equivalence 的证明。Geometry 改变后，需要重新建立 bound/certificate，或证明旧 bound 的 transfer 有效。

### 5.2 Navigation code 当前到底做了什么

| Component | 当前行为 | 尚不能推出 |
|---|---|---|
| Initializer | Fresh cached union，先 terminal cap，再构造 frozen masks/bounds | 相对目标 $J_h$ 的 lower ordering |
| Candidates/windows | Face pairs、grouping、padding、usable inset | 穷尽所有 joint interactions |
| Seeds | Geometric interaction band；旧 activity 仅作 priority | 完整的 initial dependency coverage |
| Frozen nodes | Obstacle interiors 和外侧 XY layers | 等价于完整 interior updates |
| Stopping | Full unfrozen-grid downward residual + reactivation | Full fixed point 或 max certificate |
| Publication | `sync`、modeled `delayed`、实际 `thread` | Geometry/latency 改变时 field 仍有效 |

Certified max stage 目前是独立 offline baseline，**没有在 `SceneFilter` 中启用**。Production 4D 默认仍为 `corner_speed_boundary="legacy"`；opt-in `"constrained"` 修改 speed stencil，但不同时替换 XY boundary、initializer certification 或 window selection。

```python
from nav_core.safety import make_filter

gate = make_filter(profile, "hj_cbf", v0, corners=True,
                   corner_speed_boundary="constrained")
```

Constrained option 要求 maximizing controls，speed-grid endpoints 必须与 dynamics limits 相同。Unknown 默认 free；历史 study configurations 另外保留。

### 5.3 Residuals 与 stopping

在 unfrozen nodes 上区分：

$$
r_-(W)=\max_j[W_j-F_\ell(W)_j]_+,\qquad
r_+(W)=\max_j[F_\ell(W)_j-W_j]_+.
$$

现有 online closure 用本次 solve 固定的 operator/bounds 检查 downward residual $r_-$。Queue 耗尽触发 full scan，在同一个 total sweep budget 内重新激活 violations。保留 historical first pass；默认 closure 只提交超过 threshold 的变化，使每次 closure write 都触发依赖检查。`converged=True` 指 unfrozen nodes 上这个 downward tolerance，不是 $r_+=0$，也不是 max certificate。

没有额外 comparison/rate bound 时，小 residual 不等于小 value error。A1 分别记录 full $F$ residual、upper/lower reference bracket、value difference 与 sign counts。Detection follow-up 的 practical $10^{-3}$ criterion 不会放松严格 max certificate。

<a id="time-indexed"></a>
## 6. 为何与 Chong 的 time-indexed 方法不同

原 time-indexed 方法需要逐个 look-back time 的 reconstructed $U^n$。在我们的 BRT adaptation 中，active region 读取上一 corrected slice，区域外取对应时间的 reconstructed slice：

$$
Y_j^{n+1}=\begin{cases}
F_\ell(Y^n)_j,&j\in\mathcal R_n,\\
U_j^{n+1},&j\notin\mathcal R_n.
\end{cases}
$$

Terminal cap 是我们的 avoidance-BRT adaptation。恢复指定 finite horizon 需要 time history 和相容的 active-region rules，详见 [12](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/12_local_update_brt.md)。

我们的 cache 只保存一个 exported slice，因此通过 numerical sweeps 求 stationary discrete solution，并在 correctness baseline 中先认证 initializer。Sweep index 不是原 offline time index。Stationary unsafe set 比 primitive export-horizon set 大，并不违反 length identity。过去“所有 placed tables 已是精确 single-face fixed point”的无条件假设，现在由明确的 operator/boundary/ordering 条件替代。

<a id="cfl"></a>
## 7. CFL、model time 与加速

CFL 全称是 **Courant–Friedrichs–Lewy condition**。当前 global step 为：

$$
\Delta\tau=\frac{0.8}{v_{\max}/h_x+v_{\max}/h_y+
\omega_{\max}/h_\theta+a_{\max}/h_v}.
$$

3D 去掉 acceleration 项。这是 PDE pseudo-time，不是 solver wall time 或 control period。Physical time 除以 profile 的 time unit 是 model time；`sync` / `thread` 决定执行/发布方式，不决定 CFL。

Local CFL 将 global XY motion bound 换成 state-dependent rate。它保留为 opt-in 研究方法：相同的 stationary algebraic inequalities 不代表有限 tolerance 的 fields、active sets 或 interpolated control decisions 相同。要声称 lossless acceleration，需要共同 operator/boundary，以及 full field、zero set、residual 和配对 controls 检查。保留 global CFL 为 baseline；已有 [Local CFL evidence](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/25_solver_decision.md) 不丢弃，默认切换之前先讨论可证明的 sparse implementation。

<a id="implementation"></a>
## 8. 代码、证据与下一步

| Responsibility | Code / evidence |
|---|---|
| 共同 discrete operator | [theory_reference.py](../fast-brt/fast_brt/theory_reference.py) |
| Upward certificate | [initializer_certificate.py](../fast-brt/fast_brt/initializer_certificate.py)、[upper_envelope.py](../fast-brt/fast_brt/upper_envelope.py) |
| Frozen detection runner | [a_detection_certificate.py](../nav_core/benchmarks/a_detection_certificate.py) |
| Online window solver | [corner.py](../fast-brt/fast_brt/corner.py)、[corner_numba.py](../fast-brt/fast_brt/corner_numba.py) |
| Online orchestration | [scene.py](../nav_core/nav_core/safety/scene.py) |
| Candidate / seed 例子 | [46](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md) |
| Terminal-cap / stopping fixes | [47](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/47_deployment_correctness.md)、[48](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/48_stopping_reactivation.md) |

从 repo root 运行 focused kernel checks：

```bash
PYTHONPATH=fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  fast-brt/tests/test_theory_reference.py \
  fast-brt/tests/test_initializer_certificate.py \
  fast-brt/tests/test_upper_envelope.py \
  fast-brt/tests/test_reactivation.py fast-brt/tests/test_speed_boundary.py
```

当前 occupied-cell A1.1 已完成 32/32；下一步按 [08](08_roadmap.md#a12-online-order) 先验证连续 scan/map revisions，再逐项恢复 sparse execution、asynchronous publication 和 moving windows。保留 `epsilon=adaptive` 的想法，但不能用它代替这些条件。Primitive/grid controls 和 cold-envelope alternative 仍保留在 [A1 调查归档](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md)。

<a id="sparse-execution"></a>
## 9. A1.2：恢复 online computation，sparse 与 batched execution

新增 opt-in [sparse backend](../fast-brt/fast_brt/sparse_update.py) 执行同一 frozen-domain A1 operator。它尚未接入 `SceneFilter`，不引入 spatial window、geometry revision、publication deadline 或 controller 改动。Actual cached $V_0$、terminal cap、共同 XY boundary、constrained speed stencil、global CFL 均不变。

对照分别检查 full max + sparse min、sparse max + sparse min。若两种 max 得到完全相同的 certified $B$，一次 sparse descending run 即可验证两种组合。Full sweeps 保留为 baseline。`batch_sweeps` 表示一次调度批次中的普通 Jacobi microsteps；total budget 仍按 microsteps 计数，不按 batches 计数。

- Compact index list 替代每轮扫描整个 grid 寻找 active nodes。
- 每次 committed change 都激活 reverse stencil dependencies，包括小于 stopping tolerance 的变化；没有正的 activation threshold。XY 使用 reverse advection，theta periodic wrap，speed endpoints 保持 constrained neighbors。
- Generation-stamped membership array 去重，避免每轮清空整个 mask。
- Active region 大时使用 dense fallback，避免维护庞大列表。当前探索性 max/min thresholds 是 interior states 的 0.5/0.1；降低 min threshold 是因为 Burger pilot 显示 queue 开销会超过节省的 stencil work。这是 scheduling 参数，不是新 PDE coefficients 或 navigation defaults。
- 每个 microstep 先读取上一轮 field，再统一 commit。Max 保持 outward rounding 和严格 full-domain certificate；min 停止前检查 full-domain residual，audit 未通过时在原 total budget 内重新激活。

### 同一个 batch 多更新几步

一个 batch 做 $K$ 个 microsteps 时，先将 next-step active set 沿 reverse dependencies 再扩展 $K-1$ 层，然后在这个固定的 enlarged set 上逐轮 Jacobi 更新。Batch 结束前，外部节点不会收到新的 dependency change；最后一轮的 changed nodes 形成下一 batch 的 seeds。这保留原 numerical sequence；与冻结邻居后单独反复更新节点不同。

Halo 包括 heading 和 speed，不仅是 XY。Batching 减少 queue 重建，但会增加 PDE evaluations，也可能触发 dense fallback；$K$ 越大并不一定越快。它不增加 CFL timestep，也不会凭空增加 control period 内可用的 wall time。Kernel tests 对照 $K=1,2,4,8$ 的迭代前缀、periodic/state boundaries、budget failure 和完整 max/min 结果。

最初优化版 Burger A09/A15 pilot 与 full max/min 逐元素相等。两个 stage 都用 0.5 dense threshold 时，整体约快 1.26–1.37×，但 sparse min 单独反而更慢；单独把 min threshold 改为 0.1 后，其耗时接近 full sweep。以上是机器同时有其他计算时的探索性测量，不是 real-time latency guarantee。完整 32-case run 使用 max/min thresholds 0.5/0.1、`batch_sweeps=1`；未完成 cases 不算通过。

当前结果、命令及 scheduling equivalence 与 fixed-point convergence 的区别见 [A1 execution validation](03_local_update.md#sparse-validation)。

Pilot 原始记录：[Burger A09](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/pilot/burger_A09.json) · [Burger A15](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/pilot/burger_A15.json) · [min-stage density control](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/pilot/density_pilot.json)。

<a id="sparse-validation"></a>
## 10. A1.2 对照：Rectangle ell 的 sparse-execution validation

这一轮重新生成 detection 与 actual cached V₀，并要求 raw/terminal-capped union、terminal、observed map 的 hashes 与原记录相同。在**全部 interior states** 上比较 full/sparse max/min fields，不重新求解 physical/reference PDE。原 detection baseline artifacts 和 strict/practical acceptance flags 不改。

Scheduling 验收要求 max/min fields 逐元素相等（`max_abs=0`、零符号差异）、严格 max certificate、相同 descending sweep count，以及同一 budget 下相同 convergence flags。A11 可以与 30,000-sweep baseline 完全一致，但两者仍未收敛：这通过的是 execution 对照，不是新增的 fixed-point 理论验收。

Runner 分别记录 setup、kernel、queue、final audit 的 wall time，以及 stencil evaluations、dense sweeps、batching。计时前预热 Numba，保存 source/asset/input signatures 和 baseline arrays，只有匹配时才 resume。Full-budget cases 保留原 1e-11 descending tolerance 与 30,000-sweep cap；timings 是记录的 worker concurrency 下的探索性成对测量。

<!-- SPARSE_EXECUTION_STATUS_START -->
**Sparse scheduling：32/32 完成，32/32 通过 execution-equivalence 对照。** Pending 不计入通过数；这一项不改变detection baseline 的 fixed-point convergence flags。

| Dynamics | Completed / 16 | Median max speedup | Median min speedup | Median total speedup | Median max / min work ratio |
|---|---:|---:|---:|---:|---:|
| Burger | 16 | 1.72× | 0.98× | 1.47× | 0.335 / 0.924 |
| forward-only QBot | 16 | 1.71× | 1.03× | 1.29× | 0.202 / 0.716 |

Speedup > 1 表示更快；work ratio < 1 表示更少 stencil evaluations。计时排除 JIT，包含 setup/queue/final audit；是记录的 concurrency 下的探索性结果，不是 isolated-core latency guarantee。

[Execution summary](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/summary.json)

![Sparse execution comparison](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/scheduling.png)
<!-- SPARSE_EXECUTION_STATUS_END -->

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python

# All 32 frozen cases; a separate output directory, no original A1 overwrite.
$PY -m benchmarks.a_sparse_update --workers 4 --batches 1 \
  --dense-fraction 0.5 --min-dense-fraction 0.1 \
  --out outputs/a1_sparse_full32
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32
# In a separate terminal while the run is active: publish completed cases and update EN/ZH status.
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32 --watch

# Separate batching comparison; settings/source signatures prevent mixed resumes.
$PY -m benchmarks.a_sparse_update --cases burger_A09 burger_A15 qbot_forward_A04 \
  --workers 1 --batches 1 2 4 --dense-fraction 0.5 --min-dense-fraction 0.5 \
  --out outputs/a1_sparse_batching
```
