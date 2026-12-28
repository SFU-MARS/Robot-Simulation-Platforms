# 03 Local update：从 primitive union 到联合障碍物的 BRT

更新：2026-12-26。

**我们想保留 offline primitive `V₀`，再通过 HJ PDE update 处理多个障碍面共同作用时的 leaking corner。** 计算顺序是：先查询并组合 primitives；用 max iteration 得到符合条件的初值；再用 min iteration 更新，收敛到所定义离散问题的 $J_h$。

![Method flow](../docs/figures/local_update_flow.png)

<details>
<summary>流程图源码（Mermaid）</summary>

```mermaid
flowchart TD
  A["Actual cached V0：length reuse + placement"] --> U["Primitive union: U_raw = min_i V_i"]
  E["固定 ell、update grid、operator 和 boundary"] --> C
  U --> C["先取 min(U_raw, ell)，并设置共同 boundary → U_c"]
  C --> B["Max iteration：只提高需要提高的值，且始终不超过 ell"]
  B --> Q{"全域初值检查通过？F_up(B) ≤ B"}
  Q -->|否| B
  Q -->|是| I["得到 J_h ≤ B ≤ ell；设 W = B"]
  I --> M["Min iteration：HJ PDE step，再取 min(W, ell, PDE step)"]
  M --> R{"完整 residual / convergence 检查"}
  R -->|继续| M
  R -->|通过| O["输出当前离散问题的更新结果"]
```

重画上面的 PNG（不需要 Mermaid 插件，也不运行 PDE）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python nav_core/scripts/plot_primitive_geometry.py
```

</details>

图中是完整求解的正确性流程；max 检查并不保证在有限时间内通过。Online 少更新哪些 nodes、窗口多大、何时发布，是后面的实现问题，不能省略初值与 boundary 条件。实验设置和通过数量见 [A1.0](04.0_experiment_a1.0.md) / [A1.1](04.1_experiment_a1.1.md)。

<a id="objects"></a>
## 1. 从 union 开始：我们究竟需要什么初值？

### 1.1 Union 为什么还不是联合 BRT？

对每个 face 查询实际 cached primitive，得到 $V_i$，再取：

$$
U_{\rm raw}(z)=\min_i V_i(z).
$$

每个 $V_i$ 只描述单独面对这个 face 时的可避让性。面对两个 faces 时，“避开左边需要向右转”和“避开右边需要向左转”可能冲突；分别安全，不等于存在同一个 control 同时安全。这是 leaking corner 的来源，联合 PDE update 要处理这种共同 control 的约束。

还有另一类问题：cached table 的有限精度、grid transfer、rotation/interpolation 和 boundary 差异，可能使某些 $U_{\rm raw}$ 低于目标 $J_h$。此时只做下降的 min update 无法抬高它，所以先要检查初值，而不是假设任何 cached union 都天然满足理论条件。

### 1.2 ell 和 J_h 是什么？

`ell` 描述本次求解的障碍物区域：`ell<=0` 为 obstacle region，外部为正。它可以由 represented rectangles 定义，也可以由 occupied cells + footprint 定义，不必是精确 Euclidean signed distance。

$J_h$ 是 **固定 `ell`、grid、PDE operator 和 boundary 后**，从 `ell` 开始完整迭代得到的 stationary discrete value。改变这些输入，就改变了问题；它不是任意 physical scene 的解析真值。

### 1.3 夹逼需要 J_h ≤ B ≤ ell

后面 min iteration 的收敛论证需要：

$$
J_h\leq B\leq\ell.
$$

右边比较容易：先对每个 interior node 取

$$
U_c=\min(U_{\rm raw},\ell),
$$

再把 XY boundary 设置为共同规定的值 $b=\ell|_{\partial\Omega}$。这一步过去写作 **cap**，含义只是“限制初值不高于 `ell`”。**它是 min 操作，不是 max iteration，也还没有保证 $J_h\leq U_c$。**

左边不能直接拿未知的 $J_h$ 来检查，否则 online 方法就依赖 reference。下一节用 max iteration 和一个可计算的不等式来建立它。

<a id="certificate"></a>
## 2. Max iteration：怎样得到符合条件的初值？

### 2.1 先定义一小步更新 F

令 $S_h(W)$ 表示对整张 value array 做一次离散 HJ propagation；具体 stencil 在第 3 节。考虑障碍物区域后，一步 BRT 更新写成：

$$
F_\ell(W)=\min\{\ell,S_h(W)\}.
$$

实际初值检查使用它的向上舍入版本 $F_\uparrow$，保证对同一个 stored-coefficient operator 有 $F_\ell(W)\leq F_\uparrow(W)$。这是为了避免 floating-point roundoff 让本来不成立的不等式被误判为成立。

### 2.2 哪些地方要提高？

从 $B^0=U_c$ 开始，对完整 interior 做：

$$
B^{k+1}=\min\{\ell,\max(B^k,F_\uparrow(B^k))\}.
$$

如果某个节点的 `F_up(B)` 比当前 `B` 大，max 就把它提高；否则保持不变。最外面的 `min(...,ell)` 保证不会超过 `ell`。因此不需要提前知道哪里有 $U<J_h$，也不需要读 reference。

**重要的是最后的检查，而不是“做过 max 就算正确”。** 只有当所有 interior nodes 都满足：

$$
F_\uparrow(B)\leq B
$$

才接受这个 $B$。代码记录为 `positive_residual=0` 且 `violating_nodes=0`。没有通过就还不是合格初值；一个很小的正数也不会被当作零。这里不声称一定能在某个 online budget 内完成。

若初始检查已通过，原 max 可以执行零轮。否则每轮都从同一份旧场计算新场，整轮无节点上升即可停止迭代。达到计算预算时仍以全域检查为准，未通过的场不可作为已认证初值。这里的 max 从裁剪后的 primitive union 开始。§4 中的 Split repair 则从普通下降的结果开始，使用 shifted operator。

### 2.3 为什么这个检查足够？

对第 3 节的有限 grid、nonnegative stencil weights、共同固定 boundary，并且 **每个 speed node 严格大于零**，可证明：

$$
B\leq\ell,\quad B|_{\partial\Omega}=b,\quad F_\ell(B)\leq B
\quad\Longrightarrow\quad J_h\leq B\leq\ell.
$$

由于 $F_\ell(B)\leq F_\uparrow(B)\leq B$，上面的可计算检查满足这个定理的前提。这就是 **initializer certificate：初值条件的验证**。它不保证检测覆盖全部真实障碍物，也不表示 $B$ 已经是最终 BRT。特别是 $B\geq J_h$ 时，仍可能有 unsafe state 的 $B$ 为正，还需要下面的 min update。

当前证明不包括含 zero-speed node 的 normal-QBot；实现会拒绝给它颁发这条 certificate。完整论证见第 4 节。

**只验证 max certificate 的 numerical kernel：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  ../fast-brt/tests/test_initializer_certificate.py ../fast-brt/tests/test_upper_envelope.py
```

这些测试不需要旧 ODP fixtures，所以显式使用 `--noconftest`。

<a id="operator"></a>
## 3. HJ PDE 怎么更新，然后如何做 min iteration？

### 3.1 S_h(W) 实际做什么？

它不是移动 obstacle 或重新 placement，而是根据当前 value array、robot dynamics 和相邻节点的值，更新每个节点。数组顺序为 `(x,y,v,theta)`；Burger 使用 singleton speed axis。当前 first-order stencil 是：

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

Spatial neighbors 按 `v*cos(theta)`、`v*sin(theta)` 的符号选取；heading/speed 的 max 对应允许的避障 control 选择。Burger 的 $q_v=0$。Heading periodic；speed 到上下限时，缺少的 neighbor 使用当前节点，表示不能继续越过 speed limit。这里不使用 sign-dependent speed ghost。

XY boundary 始终固定为 $b=\ell|_{\partial\Omega}$。非负 weights 使这个 operator continuous、order preserving：如果整张 array $A\leq B$，则 $S_h(A)\leq S_h(B)$。这不是对任意 numerical scheme 都成立的结论。

### 3.2 从合格的 B 开始下降

令 $W^0=B$，之后完整更新：

$$
W^{k+1}=\min\{W^k,F_\ell(W^k)\}
       =\min\{W^k,\ell,S_h(W^k)\}.
$$

这一步把 joint interaction 传播到相关 states。由于 $B$ 已满足条件，更新过程中保持 $J_h\leq W^{k+1}\leq W^k$，最终收敛到同一离散问题的 $J_h$。所以 **max 用来建立初值条件，min 用来完成联合 BRT 更新**，二者作用不同。

### 3.3 什么时候停止？

理论讨论迭代极限；实现只能在有限时间停止。要分别记录完整 $F_\ell$ residual、reference bracket、value discrepancy 与 sign differences。小 residual 不自动等于小 value error；只检查“没有还能下降的节点”也不等于完整 fixed point。

定义 $[x]_+=\max(x,0)$：

$$
r_-(W)=\max_j[W_j-F_\ell(W)_j]_+,\qquad
r_+(W)=\max_j[F_\ell(W)_j-W_j]_+.
$$

只做 min 的 stopping 容易仅检查 $r_-$；完整 $F$ residual 还必须看到 $r_+$。具体容差和重算 commands 放在 [A1.0 验收](04.0_experiment_a1.0.md#acceptance)，不在这里混入某一轮实验结果。

<a id="convergence"></a>
<a id="134-the-stationary-local-update"></a>
## 4. 数学论证：先建立初值，再用夹逼得到收敛

### 4.1 初值检查为什么推出 J_h ≤ B？

下面保留上述 positive-speed finite-domain stencil 的证明。

**证明。** 假设 $d=\max_j(J_{h,j}-B_j)>0$，maximizer 必在 interior。该点 $B_j<J_{h,j}\leq\ell_j$，所以 $F_\ell(B)_j\leq B_j$ 必须意味着 $S_h(B)_j\leq B_j$；同时 $J_{h,j}\leq S_h(J_h)_j$。利用 convex weights 和 max inequality：

$$
d\leq S_h(J_h)_j-S_h(B)_j\leq d.
$$

等号要求每个 positive-weight spatial neighbor 都有同样的最大差 $d$。Positive speed 保证至少一条 spatial branch 的 weight 非零；保持 heading/speed 沿该方向走，weight 和方向不变，有限 grid 最终到达 XY boundary。但 boundary 上差为零，矛盾。

这是指定 stencil 的 discrete maximum principle，不是假设所有 continuous controlled trajectories 都会离开 domain。含 zero-speed node 的 normal-QBot 不在证明范围内，certificate implementation 会拒绝它。其他 stencil / boundary rules 需要另外证明 comparison。

### 4.2 合格初值为什么收敛到同一 J_h？

令 $Z^0=\ell$、$Z^{k+1}=F_\ell(Z^k)$。在共同固定 boundary 下，这列值单调下降，且有下界（例如 terminal 的全局最小值）。由 continuity，它收敛到 $J_h$，满足 $F_\ell(J_h)=J_h$。

更一般地，只要共同 finite-grid operator continuous、order preserving、这列 terminal-start iterates 有下界，并且 $J_h\leq B\leq\ell$，就有 $W^k\to J_h$：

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

<a id="primitive-union-order"></a>
### 4.2a 什么条件下 primitive union 能继承 ordering？

**命题（精确算术）。** 所有单面问题和联合问题使用同一张有限网格、相同的 dynamics、时间步、CFL 和保序传播算子 $S_h$。把固定边界值写入数组。内部节点使用 $F_i(W)=\min\{\ell_i,S_h(W)\}$ 和 $F(W)=\min\{\ell,S_h(W)\}$，边界节点分别固定为 $b_i$ 和 $b$。要求逐点满足 $\ell=\min_i\ell_i$ 和 $b=\min_i b_i$。共同指定同一边界也满足该关系。假设从各自 terminal 出发的序列有有限极限。

令 $V_i^0=\ell_i$，$V_i^{n+1}=F_i(V_i^n)$，$Z^0=\ell$，$Z^{n+1}=F(Z^n)$，$J_h=\lim_n Z^n$。各面可用不同的迭代次数 $N_i\in\{0,1,\ldots,\infty\}$。记 $V_i=V_i^{N_i}$，无穷表示从 terminal 出发的极限。则

$$
\boxed{J_h\le U:=\min_i V_i\le\ell,\qquad F(U)\le U.}
$$

**证明。** 由 terminal cap 和保序性，两类序列均从各自的 terminal 单调下降。对任意 $i$，初始有 $Z^0\le V_i^0$。若 $Z^n\le V_i^n$，则
$$
Z^{n+1}=F(Z^n)\le F(V_i^n)\le F_i(V_i^n)=V_i^{n+1}.
$$
第二个不等式用到了 $\ell\le\ell_i$ 和 $b\le b_i$。故每个有限的 $N_i$ 都满足 $J_h\le Z^{N_i}\le V_i^{N_i}\le\ell_i$，取极限即可覆盖无穷步。对各面逐点取最小值得到 ordering。又由下降性有 $F_i(V_i)\le V_i$（极限情形用连续性）。因为 $U\le V_i$，
$$
F(U)\le F(V_i)\le F_i(V_i)\le V_i\quad\text{对每个 } i\text{ 成立。}
$$
再次取最小值得 $F(U)\le U$。最后这段推导也适用于满足 terminal cap 的任意单面 supersolution。此时可用 §4.1 的 comparison principle 推出 $J_h\le U$。

**解释。** 单面达到 stationary 极限时 $U=J_h$。多面需要同一个控制同时避开所有面，因此可能有 $J_h<U$。即使各 primitive 完全准确，也可能出现 $J_h\le0<U$。这种差距需要联合下降传播。上述精确算术构造无需先向上修复初值，浮点实现仍需适用于对应算子的包络或检查。

连续单面解、跨网格迁移的查表结果或更高阶的 ODP 解，都不会自动对目标 $F$ 满足该性质。若 $\ell$ 由 occupied cells 加 footprint 定义，需先检查 terminal 关系。若只有 $\ell\le\min_i\ell_i$ 且 $b\le\min_i b_i$，下界推导仍成立，再用 $\ell$ 裁剪并设置 $b$ 即可恢复上界及边界。若两套目标没有偏序，不能直接套用。[单面 ODP 对照](01_primitive.md#odp13-native) 用于区分这两个问题。

**精确连续值也可能不通过离散检查。** 在 $241^2\times60$ Burger 网格取 $(0,0.9,-\pi/2)$。用[圆弧公式](01_primitive.md#burger-arcs)，令 $M=B+0.5$，中心 $M_0<0.411$，前向邻点 $M_y>0.361$，角度邻点 $M_{\theta+}>0.530$。故 $(S_h(B)-B)/\Delta\tau>-1+0.119(30/\pi)>0$，且该点 $\ell>B$。[第 9 页](../nav_core/benchmarks/results/experiment_a/primitive_encoding/primitive_theory.pdf) 给出实数推导。单凭正残差不能推出 $J_h>B$。[独立固定边界 full solve](../nav_core/benchmarks/results/experiment_a/primitive_encoding/stencil.json) 在该点给出 $+0.084486$，连续值为 $-0.089037$。[原生 ODP 单步测试](../nav_core/benchmarks/results/experiment_a/primitive_encoding/probe.json) 还说明 medium 可以反转输入排序。比较证明只适用于满足相应条件的 stencil。

### 4.3 Floating-point 检查覆盖什么？

`F_up` 对每次 stencil subtraction、非负 multiplication 和 addition 向上舍入，关闭 fast-math，并要求严格 CFL margin；min/max 保持这个上界。这个 enclosure 针对 **stored coefficients 和 sampled ell 所定义的 operator**，不同时认证 trig sampling、primitive accuracy 或 physical geometry。更换 stencil 或 boundary 需要重新建立 comparison 论证。

<a id="certificate-reuse"></a>
### 4.4 只新增障碍物时，能否省去下一帧的 max iteration？

**可以，但前提是上一帧的最终 field 仍然通过 certificate。** 不能只因为它“已经很接近 reference”，就直接复用这个结论。这里讨论固定 grid、同一个 $S_h$、同样的 boundary 规则；只有 occupied cells 增加，使整个 array 满足 $\ell_{\rm new}\leq\ell_{\rm old}$。程序检查这个逐点关系，不靠“障碍物应该只增长”的假设。

设上一帧结果为 $C$，满足 $C\leq\ell_{\rm old}$ 和 $F_{\rm old}(C)\leq C$。下一帧先取

$$
U=\min(C,\ell_{\rm new}).
$$

这也把 XY boundary 改成新的 $\ell$。因为 $U\leq C$、$S_h$ order preserving，

$$
F_{\rm new}(U)\leq F_{\rm new}(C)
\leq F_{\rm old}(C)\leq C,
\qquad F_{\rm new}(U)\leq\ell_{\rm new}.
$$

所以 $F_{\rm new}(U)\leq\min(C,\ell_{\rm new})=U$：**新的 initializer 直接继承 certificate，不必重新做 max iteration，但仍要做 min iteration，把新增障碍物的影响传播出去。** 删除 occupied cells 时，这个不等式方向不成立，必须重新认证。

我们还需要在下降过程中保留 certificate。精确算术下，若 $F(W)\leq W$，令 $W^+=F(W)$，则由 monotonicity 得到 $F(W^+)\leq F(W)=W^+$。因此每个中间结果都保留条件，不要求上一帧先收敛到数学上的极限。

**实现的困难是 floating-point arithmetic。** 之前的 max stage 使用向上舍入检查，而 min stage 使用普通舍入；下降后的 field 可能只出现很小的正 residual，却已经不能通过严格检查。我们没有把这个 residual 忽略，而是增加了 opt-in `CertificateOperator`，让下降更新也保留严格条件。原有 A1 和 production navigation 的 kernel 没有替换。

具体做法是固定一个 lower bound $L$，要求本次复用期间所有 $W$ 和 $\ell$ 都不低于它。由于 weights 之和为 1，可以把 §3.1 的同一个 stencil 写成

$$
S_h(W)_j=L+q_0(W_j-L)+q_x(W_{j_x}-L)+q_y(W_{j_y}-L)
+q_\theta(\max W_\theta-L)+q_v(\max W_v-L).
$$

所有括号都非负。对 $q_0=1-q_x-q_y-q_\theta-q_v$ 计算向上舍入上界，并逐次向上舍入 subtraction、product 和 addition，得到 $\widehat S_L$。它既上界同一个 stored-coefficient $S_h$，又在实际 floating-point 运算中保持 monotonicity。定义 $T_{\ell,L}(W)=\min(\ell,\widehat S_L(W))$，用同一个 $T$ 做 certificate 检查和下降更新：

$$
T_{\ell,L}(W)\leq W,\qquad
W^+=\min(W,T_{\ell,L}(W)).
$$

上述继承证明和下降证明也适用于这个 $T$，因此无需忽略任何正 residual。这里的 $L$ 只是数值计算用的固定 lower bound，不是 obstacle padding，也不是改变 $\ell$ 的安全余量。更换 $L$、grid、operator 或 boundary 规则时，旧 certificate 不自动有效。原型复制 operator 并检查 coefficient contract；复用前后仍执行完整 certificate audit，计入耗时。

这条路径得到的是向上包围原 stencil 的 floating-point 结果，**不声称与原来普通舍入的 iterates 逐值相同，也不把 rounded fixed point 当成精确 $J_h$**。仍需独立检查原 $F$ 的 residual、同问题 reference 的 value error 和符号差异。只有新的 full/sparse 两种执行路径才要求逐值一致。实验设置、一次性转换成本和耗时见 [08 §2.6](08_roadmap.md#a12-certificate-reuse)。

```bash
cd fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q tests/test_certificate_reuse.py
```

<a id="a12-candidate"></a>
### 4.5 修复的作用与普通下降候选的单侧误差界

新增时，修复阶段固定 $T=T_{\ell,L}$。从普通候选 $X$ 出发，令 $Y\gets\max(Y,T(Y))$ 直至稳定得到 $R$。若 $R_i>X_i$，最后一次升高时有 $R_i=T_i(Y)$ 且 $Y\le R$。由单调性和最终认证必有 $R_i=T_i(R)$。未升高的节点满足 $R_i=X_i$ 且 $T_i(R)\ge T_i(X)$。因此

$$
r_-^T(R)=\max_i[R_i-T_i(R)]_+\le r_-^T(X).
$$

从 $R$ 开始的首轮 strict min 最大下降量正是 $r_-^T(R)$。若已满足步长容差，就能在一轮后退出迭代，仍需通过最终全域审计。仅有 certificate 不能推出这一点。回归测试用单个低值 cell 的已认证 terminal field，第二轮仍有节点下降。另由已认证的 $R$ 可得事后界 $J_h-X\le R-X$。取得这个上界仍需完成修复。

**由普通下降历史推导的界。** 从已认证的 $B$ 出发。假设有限 binary64、round-to-nearest、渐进下溢、无 FMA contraction 或重排、固定有效边界。实数 operator 中各权重非负且和为一，中心权重由存储系数的补数确定。取二的整数次幂 $M\ge\max(1,|L|,\|\ell\|_\infty)$，且 $M\le 2^{1020}$。由于 $\ell\ge L$，可用 $\max(|L|,\max\ell)$ 代替 terminal 范数。检查最终候选 $X\ge L$。普通 min 只减不增，因此所有中间迭代的绝对值均不超过 $M$。

令 $u=2^{-53}$。固定一轮输入，普通 stencil 的邻居差值和加权差值的绝对值至多为 $2M$，舍入后仍然如此。以中心值为起点，每加入一个加权差值后的精确部分和都是凸组合，绝对值不超过 $M$。至多四次减法、四次乘法、四次加法，每次舍入绝对误差不超过 $2uM$。归纳时，先前误差对部分和的贡献至多 $24uM<M$，因此加法舍入前的绝对值仍小于 $2M$。后续乘数至多为一。max 选取和 min 裁剪不引入算术误差。因此每轮相对精确下降映射 $D(W)=\min(W,F_\ell(W))$ 的局部偏差至多 $24uM$。

$D$ 单调、在无穷范数下非扩张且保持 $J_h$ 不变，从 $B\ge J_h$ 归纳得 $n$ 轮普通 Jacobi 下降后

$$
J_h-X\le 24nuM\,\mathbf 1.
$$

跳过的节点保留此前的误差界。若起点已有单侧亏量 $\varepsilon_0$，右侧需加上该项。在同一 grid 和 operator 下，纯新增与裁剪保持输入的单侧界，因为 $J_{\rm new}\le J_{\rm old}$。该估计仅限制低估幅度，无法控制高估或保证所有符号，尤其不能据此把正值候选判为安全。roadmap §2.9 仅作诊断，保留严格修复与原发布条件。

**单靠 residual 的局限。** 对同一正速度 stencil 取 $m=\max(n_x,n_y)-2$，$\alpha=\min_{v,\theta}\max(q_x,q_y)>0$。设 $e=(J_h-X)_+$，边界为零，$\delta=\|(F_\ell(X)-X)_+\|_\infty$。由 cap 单调性和 max 不等式得 interior 上 $e\le\delta\mathbf 1+Pe$。其中 $P$ 对每个 control max 选择误差最大的邻居，保留非负 stencil 权重，丢弃进入边界的质量。从任一 interior 节点出发，保持速度和 heading，反复沿较大的 spatial weight 走，至多 $m$ 步至少有 $\alpha^m$ 的质量到达边界。因此 $\|P^m\|_\infty\le1-\alpha^m$，推出 $\|e\|_\infty\le m\delta/\alpha^m$。在实测 grid 上该系数极大，这个最坏情形界缺少替代严格修复的实用价值。

<a id="local-execution"></a>
## 5. 从完整更新到 local / online 更新，还要满足什么？

### 5.1 少更新 nodes，不等于改变数学问题

完整 sweep 更新所有 interior nodes。Sparse/active-set 执行可以跳过不需要改变的 nodes，但必须找到所有最初待更新的节点，并在一个节点改变后重新检查所有依赖它的节点。若要逐步等同 Jacobi，还要保持“读旧 array，统一提交新 array”的语义。正的 activation tolerance 或 hard iteration cap 都会改变有限步结果。

Spatial window 则进一步截断了 domain。窗口必须覆盖所需 dependencies，并提供与目标问题相容的 boundary。多加 padding 可能改善结果，但本身不是 full-domain equivalence 的证明。Geometry 改变后也必须重新建立初值条件。

### 5.2 现有 navigation 代码与上面的完整流程有什么区别？

| 部分 | 当前 navigation 行为 | 仍需接回的条件 |
|---|---|---|
| 初值 | Fresh cached union，先 `min(U,ell)` | 还没有 certified max stage |
| Windows | Face pairing、grouping、padding、usable inset | 不保证覆盖所有 joint interactions |
| Seeds | Geometric interaction bands；旧 activity 用于 priority | 不等于完整 initial residual coverage |
| Frozen nodes | Obstacle interiors、外侧 XY layers | 不等于完整 interior 更新 |
| Stopping | 全 unfrozen-grid downward residual + reactivation | 不是完整 fixed-point / max 检查 |
| Publication | `sync`、模拟 `delayed`、实际 `thread` | 需验证 geometry version 与 field age |

Certified max/min 目前是独立完整求解 baseline，**没有在 `SceneFilter` 中启用**。Production 4D 默认仍为 `corner_speed_boundary="legacy"`；选择 `"constrained"` 只改变 speed stencil，不自动替换初值、XY boundary 或 windows。

```python
from nav_core.safety import make_filter

gate = make_filter(profile, "hj_cbf", v0, corners=True,
                   corner_speed_boundary="constrained")
```

`constrained` 要求 maximizing controls 和与 dynamics limits 匹配的 speed endpoints。Queue 为空后，现有 solver 会扫描完整 unfrozen window，找到仍超出 downward tolerance 的 nodes 并重新激活；`converged=True` 只描述这个检查，不表示上面的所有理论条件已经成立。

<a id="sparse-execution"></a>
### 5.3 一次调度多个 PDE steps 可以吗？

可以，但不能让每个孤立 node 自己多更新几次而不传播依赖。当前 sparse 方法先从 pending nodes 扩展 reverse-dependency layers；一个 batch 包含 $K$ 个 microsteps 时，额外扩展 $K-1$ 层，batch 内每一步仍按 Jacobi 读写。这样是在减少调度成本，保持原来的数值传播顺序。

**验证 sparse/batched kernel：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  ../fast-brt/tests/test_sparse_update.py
```

<a id="sparse-validation"></a>
具体 sparse 对照的配置、计时、图和 commands 已放到 [A1.1 的 execution 对照](04.1_experiment_a1.1.md#sparse-validation)。它检验执行是否等价，不自动证明新 occupied-cell 配置或 online navigation 已通过。

<a id="time-indexed"></a>
## 6. 与 Chong 最初的 time-indexed 方法有什么区别？

Time-indexed 做法需要每个 look-back time 的 reconstructed union $U^n$。在我们的 avoidance-BRT 写法中，active region 读取上一张 corrected slice，区域外使用对应时刻的 reconstructed slice：

$$
Y_j^{n+1}=\begin{cases}
F_\ell(Y^n)_j,&j\in\mathcal R_n,\\
U_j^{n+1},&j\notin\mathcal R_n.
\end{cases}
$$

这里 $F_\ell=\min(\ell,S_h)$ 是 avoidance-BRT 处理。要恢复某个指定 finite horizon，需要对应 time history 和正确的 active-region / boundary 规则。

我们的实际 cache 只导出了一个 time slice，所以当前完整更新求的是 **stationary discrete solution**。Sweep index 不是原 offline time index；最终 unsafe set 比 primitive export horizon 的集合大，并不违背 length-shift identity。我们用明确的初值检查替代“所有 placed tables 都已经是精确 single-face fixed point”的假设。

<a id="cfl"></a>
## 7. CFL、model time、wall time 不要混淆

CFL 是 **Courant–Friedrichs–Lewy condition**，这里用来保证 stencil weights 非负。当前 global step 为：

$$
\Delta\tau=\frac{0.8}{v_{\max}/h_x+v_{\max}/h_y+\omega_{\max}/h_\theta+a_{\max}/h_v}.
$$

3D 不含 acceleration 项。`Delta tau` 是 PDE pseudo-time step；model time 是 physical time 除以 profile time unit；wall time 是电脑实际算了多久。`sync` 表示等求解结束再用结果，`thread` 表示后台计算，它们不是不同的 CFL。

Local CFL 根据不同 states 的 motion rates 选择 step，仍作为研究选项保留。即便 stationary algebraic inequalities 相同，也不能跳过有限精度 field、residual 和 control decision 的对照。当前 baseline 仍用 global CFL。

<a id="implementation"></a>
## 8. 代码位置

| 功能 | 当前代码 |
|---|---|
| 本章的完整离散 operator | [theory_reference.py](../fast-brt/fast_brt/theory_reference.py) |
| Max iteration / arithmetic enclosure | [initializer_certificate.py](../fast-brt/fast_brt/initializer_certificate.py)、[upper_envelope.py](../fast-brt/fast_brt/upper_envelope.py) |
| Sparse 调度 | [sparse_update.py](../fast-brt/fast_brt/sparse_update.py) |
| 现有 online window solver | [corner.py](../fast-brt/fast_brt/corner.py)、[corner_numba.py](../fast-brt/fast_brt/corner_numba.py) |
| Online orchestration | [scene.py](../nav_core/nav_core/safety/scene.py) |

下一步如何逐项恢复 online 条件，见 [08](08_roadmap.md#a12-online-order)。本章的 theorem 与现有 navigation 实现分开描述；不能把一个实验的 pass 直接写成任意部署的 safety guarantee。
