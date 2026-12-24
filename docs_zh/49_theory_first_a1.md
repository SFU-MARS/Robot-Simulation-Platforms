# 49 Theory-first A1：先验证离散理论，再恢复部署与加速

**当前阶段结论（2026-12-24）：** 实际 detection → cached $V_0$ → 严格 max certificate → complete min update，在相同 detected geometry / grid / operator / boundary 下，**32/32 practical agreement，31/32 strict acceptance**。Practical 标准为本轮观察结果后确定的 max discrepancy ≤ $10^{-3}$ 且 miss=extra=0，所有 cases 的 max certificate 均通过。QBot A11 的 $4.51\times10^{-4}$ 是与尚未收敛 upper-reference iterate 的差异，reference bracket 仍约 0.755；不能声称它已严格到达 fixed $J_h$。理论结论是满足 certificate / comparison 条件后，完整迭代收敛到同一个 $J_h$；实验有限容差结果与该定理分开表述。详细结果见 §9.11。下面保留问题发现与修正的历史顺序；早期“initializer 尚未解决”等措辞仅描述对应阶段。

更新：2026-12-23。

**Production correction 与独立 refinement（2026-12-23，§9.4）：** 已接入 constrained-speed opt-in，完成 32 个 frozen A1 cases。Forward-only QBot 的 terminal-start 在 16/16 cases 达到 full-F residual 容差；actual V₀ reuse 的 initializer compatibility 仍未解决。独立 XY / theta refinement、对照图和复现命令已补齐，暂不需要 mars-14 重算。

**Primitive 专项验证（§9.3）：** 同-grid长度平移通过；0°/90° rotation 通过、37° 数值 reuse 存在随 refinement 减小的偏差与 ordering violation；QBot speed sign-ghost 的平移不兼容已通过 boundary controls 隔离。原 ODP 文件已完成 native-grid local replay 对照。

**实际 V₀ reuse（2026-12-23）：** 全部 32 cases 已完成 initializer-only 对照，未通过共同 reference 的 fixed-point equivalence；发现实际 `U<J_h` 反例，详见 §9.2。先解决 initializer compatibility，再接回 detection。

**T0/T1/T2 reference 验证已完成：** 已补齐 operator 与 active-set 证明，完成全部 32 个静态 A1 cases 的三档 tolerance 对照，以及 7 个 cases 的更紧检查，见 §§6–9。验证对象是明确的有限离散 reference problem；production kernel 和部署近似仍需分开处理。

## 1. 本轮实际使用了什么 geometry 和 fields？

**“Ideal placed rectangles” 是交给 PDE 的障碍物表示，不是完整的 physical obstacles。** 原 A1 场景提供 physical boxes；scenario generator 根据已知 geometry，解析构造部分朝向接近侧、经过 robot footprint radius offset 的 faces，并按场景规则处理 corner/endpoints。这些称为 **ideal C-space faces**。它们不是 LiDAR 检测结果，也不包含 physical C-space boundary 的全部侧面与圆角端部。

随后沿用 inward placement：在每个选定 face 背后放置一个薄矩形。常规未触发长度保护时，face 长度 L 对应矩形长度 L、厚度 `L/sqrt(alpha)`；短面最小长度、长面厚度 cap 仍按 placement metadata 处理。**Represented geometry 就是这些矩形的 union。**

T0–T2 实际计算的是：

```text
已知 physical boxes
  -> 解析构造部分 ideal C-space faces（没有 detection）
  -> inward placement 得到 rectangles R_i
  -> 在共同 grid 上构造各 R_i 的 terminal ell_i
       -> 直接单独求解 V_i = F_i^Ni(ell_i)
       -> U = min_i V_i -> full update / active-set update
  -> joint terminal ell = min_i ell_i -> 独立完整迭代
                                         -> numerical joint reference
```

两条路径的 rectangle geometry、operator、grid、boundary 相同。单面和联合求解都使用 §6 的共同 joint-terminal XY boundary data。**原 T0–T2 不是“读取 exported primitive V₀，做 transformation/interpolation，再 update”（实际 reuse 已另测，见 §9.2）。** 复用的是 placement metadata，没有使用导出的 V₀ 数值。术语仍保持 **primitive = offline V₀**；这里的 V_i 是直接重新计算的 single-face field，用来构造满足理论前提的 ideal initializer。

因此，结果验证的是 represented rectangles 上的 joint-geometry update 机制，并没有证明这些矩形已经 cover 完整 physical C-space obstacle。图中的灰色 physical obstacles、蓝色 physical C-space outline 只用于展示 geometry 差异；PDE 真正接收的是紫色 rectangles。**Terminal field 没有表达的 geometry，不能仅靠增加 PDE 迭代恢复出来。**

**T0 现在的状态：** 已有 continuous、order-preserving、bounded 的 offline reference operator，而且 T0–T2 全部计算已经在用它。原 production speed ghost 仍是默认；§9.4 已加入 constrained-speed opt-in 并进行配对检查。Initializer compatibility 与有限窗口的条件仍需单独验证。

**T1 现在的状态：** 对兼容构造 `V_i=F_i^Ni(ell_i)` 以及由此得到的 `J<=U<=ell`，initialization equivalence 已有证明。实际 transformed/interpolated V₀ initializer 还没有自动继承这份证明。

**T2 现在的状态：** 精确收敛来自 ordering、共同 operator/boundary 和充分、公平的 dependency reactivation。正 tolerance 带来有限 stopping/activation error；更小 tolerance 降低了已观察的差异，但没有证明某个通用阈值以下就能保证 exact values 或所有零水平集符号正确。Wrong boundary、遗漏更新区域、低于 J 的 initializer，都不能靠缩小 tolerance 修好。

## 2. 要验证哪一个结论？

先把两个理论层次分开：

1. **完整离散迭代的初始化等价性：** 对同一个 numerical problem，在所述假设下，从 primitive minimum U 出发的 complete descending iteration，与从 joint terminal ell 出发的 complete iteration，趋向同一个 stationary limit J。
2. **局部执行的等价性：** 改为 active-set execution 时，必须保证所需 nodes 最终被处理、依赖变化被重新激活，且边界处理相容。Fixed spatial window 截断又需要单独的 coverage / boundary 条件。

第一层不能自动证明第二层，active-set 的等价性也不能自动证明任意有限 window 等价于完整 domain。

令 `F_ell(W)=min(ell,S_h(W))`，`G_ell(W)=min(W,F_ell(W))`。在共同有限 grid、兼容 boundary、F 连续且 order-preserving、terminal-start iteration 有下界以及 `J<=U<=ell` 的前提下，[13 §13.4](13_online_local_update.md) 的夹逼论证成立：

```text
J <= G_ell^k(U) <= F_ell^k(ell)  ->  J
```

**数学证明负责一般性；静态实验负责检查具体 numerical operator / implementation 与这些条件及结论是否相容。** 32 个 cases 全部一致仍不是任意 geometry、continuous BRT 或 closed-loop safety 的证明。

Operator、boundary 和 initialization ordering 是验证前提，不能都当成“理论验证后再处理的工程细节”。部署时选择多大 window、多粗 grid、多少算力可以后置，但理论 reference 本身必须有明确的 operator、boundary 和 convergence criteria。

## 3. 静态验证协议

### T0：先建立 theory-compatible reference operator

固定完整 state grid、dynamics/control convention、state constraints、CFL、LF coefficients 和 boundary operator。检查其 continuity / order preservation / boundedness；finite perturbation tests 用作找反例，不代替数学条件检查。

4D 的 numerical dissipation bounds 必须在 single-face、joint-terminal 和 primitive-minimum runs 之间相同，不能各自从不同 initializer 推导后还称为同一个 S_h。Boundary 必须支持 `F_ell<=F_ell_i` 的比较；不能把不同初值各自冻结为边界后当成同一问题。

**当前 production kernel 尚不能当作 T0-validated reference：** §5 给出 speed-ghost continuity 反例；§6 已建立独立、满足理论条件的 reference boundary/operator。本轮没有更改 runtime defaults。

### T1：在同一完整 domain 上比较两个 initialization

使用现有 A1 的 **16 cases × Burger / forward-only QBot = 32 cases**，保留 A13–A16 negative controls。先用 frozen ideal placed rectangles，明确联合 terminal 为 `ell=min_i ell_i`；此时检验对象是 represented rectangle union，不是 physical-obstacle ground truth。

- 每张 single-face field 直接在 **同一 grid、S_h 和兼容 boundary** 上从自己的 `ell_i` 求得：`V_i=F_i^(N_i)(ell_i)`，再取 `U=min_i V_i`。不使用 exported V₀ 的 rotation/interpolation 来构造这一层 initializer。
- Reference：从 joint `ell` 出发，完整迭代 `F_ell`，直到收敛证据充分。
- Proposed initialization：从 U 出发，完整迭代 `G_ell`，使用相同数值设置。
- 所有非固定-boundary nodes 每轮都处理，包括 obstacle interiors；不沿用 online 中按 initializer 冻结 obstacle interiors 的做法。已指定的 boundary operator 是问题定义的一部分。
- 不使用 candidate selection、small spatial windows、cache、stale values、异步延迟、controller 或 deadline。记录时间，但不以更快为成功标准。

理想 U 的 ordering 应通过共同算子和 terminal-start construction 来建立，并在数值上检查；不能只做 `U=min(U,ell)` 就认为已经证明下界。有限 `N_i` 可以满足充分构造，不必把“每张 single-face table 完全收敛”作为唯一选择。

Reference 目标是 stationary discrete limit，不再把 primitive export horizon 的 finite-horizon BRT 当成同一目标。原 A1 的 finite-horizon / stationary 对照和新 gallery 都保留，不能直接重新标成此验证已经完成。

### T2：再验证 active-set execution

保持 T1 的 geometry、initializer、operator、完整 domain 与 boundary，比较 full Jacobi 和 active-set execution。初始完整 residual scan 负责 coverage，后续依赖变化必须充分 reactivation；暂不以稀疏程度或 latency 筛选方案。

这一步验证的是 **在完整 domain 上只访问必要 nodes 是否等价**。尚未加入固定 small-window 截断。若要声称 windowed equivalence，还必须建立 frozen exterior / boundary 与全域问题的相容条件，不能通过换一个小 domain 来绕过它。

### 统一记录与验收

对每个 case 保存 geometry、grid、operator、boundary、precision、initialization、tolerance、预算与 source/input hashes。至少记录：

- full-state-grid 的 `U-ell`、相对于收敛 reference 的 ordering diagnostics；注意 numerical reference 不自动认证精确 J 的下界。
- 两条完整迭代轨迹的变化量、downward residual，以及 `|F(W)-W|`；仅 `G(W)=W` 不能排除 initializer 已过低。
- 全域及固定 ROI 的 value difference、negative-set disagreements、近零区间分布；不只画 initial heading / speed slice。
- tolerance refinement（例如 `1e-4 / 1e-5 / 1e-6`）与更长迭代的稳定性。跨 grid / dt 同时记录 `r/dt`，不把单步 residual 变小直接视为 accuracy 提升。
- 保留 feasible-witness controls，并明确 witness 针对 physical geometry 还是当前 represented geometry，不能跨两种 geometry 强行要求一致。

通过标准是：明确满足的理论前提，展示随 tolerance 收紧趋于一致的数值证据，并解释所有异常。不是人为调 epsilon 让零轮廓重合，也不是要求任意 finite tolerance 下 bitwise 相同。Numerical budget 是资源保护；cap-hit 记为未完成，不能当作收敛或删除失败 case。

## 4. 当前限制：哪些已确认，哪些只是尚未证明？

| 项目 | 证据状态 | 本轮位置 |
|---|---|---|
| `U_raw>ell`，positive obstacle nodes 被 frozen | 已确认，P0 terminal cap 已修 | 理想 T1 不依赖插值；实际 table reuse 后续重新接入 |
| Queue empty 但 residual 未达标 | 已确认，P1 已修 stopping；这不是 value-error bound | T2 独立验证局部执行，不以当前 heuristic 自证 |
| Production 4D boundary operator continuity | Synthetic counterexample 已确认，见 §5 | T0 必须先处理 |
| 当前 exported/interpolated U 是否满足 `J<=U` | 未建立，不能说处处成立，也不能说已证明全部违反 | 理想 T1 用充分构造；实际 reuse 随后验证 |
| Window 是否覆盖全部必要 corrections | 无完整保证；已检查 4D misses 在 usable window 内，扩大 window 未消除它们 | Fixed-window 实际选择后置；equivalence 条件必须明确 |
| Grid / tolerance sensitivity | 已观察到；A15 refinement 改善，full Jacobi 与 active field 仍有差异 | T1/T2 的收敛证据先做；部署选参后做 |
| Frontier / fitting 导致部分 blockage | 已确认部分贡献；A15 移除 frontier 后仍有 numerical closure | Core test 固定 geometry，之后分层加入 |
| Geometry updates、cache、stale publication | 机制和保证缺口已确认；不能把每个 miss 都归因于它们 | 静态核心验证后处理 |

## 5. 首项 operator preflight：当前 speed boundary 不连续

这是 synthetic operator test，**不是 A1 case，也不是满足 primitive initialization ordering 的构造**。它用于检验目前 S_h 是否能未经限定地满足 theorem 的 continuity 假设。

在 `v=v_min` 的 interior-XY node，构造整张最小速度 slice 的值为 `epsilon`，相邻 speed slice 为 `-1`；XY/theta 方向常值，terminal 为 1，固定 derivative bounds `(-1,1)`，`aMax=1`。当前 ghost rule 为：

```text
ghost = W_here + abs(W_neighbor - W_here) * sign(W_here)
```

对足够小的 `epsilon>0`，speed contribution 为零，`F(W_epsilon)(q)=epsilon`。但在 `epsilon=0` 时，`sign(0)=0` 使该项变成：

```text
F(W_0)(q) = -dt / (2*dv)
```

本次小 grid 的 `dv=0.4375`、`dt≈0.0590016`，得到：

| `epsilon` | 当前 `F(W)(q)` |
|---:|---:|
| `1e-3` | 约 `1e-3` |
| `1e-5` | 约 `1e-5` |
| `1e-7` | 约 `1e-7` |
| `0` | **−0.0674304** |

`W_epsilon→W_0`，但输出没有趋向 `F(W_0)`。NumPy / Numba 对这一检查一致；脚本也检查 v_max 与 interior-speed 对照。这不是通过减小 epsilon 可以消除的普通 interpolation deviation。

该反例不推翻“满足假设则成立”的定理，也没有证明真实 A1 trajectory 经过这个 field，或说明所有 misses 都由此产生。若希望仅在某个 invariant set 上使用较弱条件，需要另外给出证明，不能默认当前 theorem 已涵盖。

[完整数据](../nav_core/benchmarks/results/experiment_a/theory_operator_preflight.json) · [脚本](../nav_core/benchmarks/a_theory_operator_audit.py)

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_theory_operator_audit
```

## 6. T0 reference operator 与证明

代码：[theory_reference.py](../fast-brt/fast_brt/theory_reference.py)。这是独立的 **offline reference**，没有替换 navigation production kernel。前面的 speed-ghost 反例对 production 仍然有效。

使用 `(x,y,v,theta)` 顺序，Burger 的 speed axis 只有一个值。令 `r_x=v cos(theta)`、`r_y=v sin(theta)`：

```text
dt = 0.8 / (v_abs_max/dx + v_abs_max/dy + w_max/dtheta + a_max/dv)
b_x = dt*abs(r_x)/dx       b_y = dt*abs(r_y)/dy
b_theta = dt*w_max/dtheta  b_v = dt*a_max/dv
b_0 = 1 - b_x - b_y - b_theta - b_v >= 0
S_h(W)_q = b_0 W_q + b_x W_qx + b_y W_qy
           + b_theta max(W_theta-, W_theta+)
           + b_v max(W_v-, W_v+)
F_ell(W) = min(ell, S_h(W))
G_ell(W) = min(W, F_ell(W))
```

Burger 去掉 acceleration 项。`r_x>=0` 时 `q_x` 为 +x 邻居，否则为 −x；y 同理。这是 maximizing safety Hamiltonian `v cos(theta)V_x + v sin(theta)V_y + w_max|V_theta| + a_max|V_v|` 对应的一阶 LF/upwind interior step，dissipation bounds 不依赖 initializer。代码用 float64 的 difference form 保持常值场。它不是解析 BRT，也没有调用 ODP。

Boundary 是离散问题定义的一部分：

- Theta periodic。
- 在 `v_min`，不存在的下方 speed neighbor 用 `W_q` 代替，贡献为 `b_v(max(W_q,W_v+)-W_q)`；在 `v_max`，使用 `b_v(max(W_v-,W_q)-W_q)`。这对应朝 speed 区间内部运动或保持速度的单侧控制，去掉了 `sign(W_q)` ghost。**它不同于 production speed boundary**；这里没有证明 continuum convergence。
- XY 最外层全部固定为**同一份 joint-terminal boundary data** `b=ell_joint|boundary`，所有 single-face solves 也相同；每个单面的 terminal 在外层覆写为 b。因此验证的是有限 Dirichlet problem，不是 full-space BRT。所有内部节点，包括 obstacle interior，都允许更新。

**精确算术下的证明：** 每个 affine branch 的权重非负、总和为 1，因此 S 连续、order-preserving，且在 sup norm 下 nonexpansive。Terminal clipping 保留连续性与单调性；所有迭代都有 initial/terminal/boundary 的全局极值作为上下界；共同边界在固定 boundary 数据的空间上是 identity。因此 terminal-start 完整迭代下降并收敛到 fixed point J。Nonexpansive 不等于严格 contraction，不能据此推出 `value error <= residual`。

单面在完全相同 grid/boundary 上计算 `V_i=F_i^(N_i)(ell_i)`，可保证 `J<=V_i<=ell_i`，故 `J<=U=min_i V_i<=ell`。还可加强一点：单面 terminal-start 序列本来就是下降的，因此有限 N_i 也有 `F_i(V_i)<=V_i`，不必等到单面完全收敛。由此

```text
F(U) <= F_i(U) <= F_i(V_i) <= V_i  对每个 i 成立，
所以 F(U) <= U。
```

因此这种 ideal U 的完整 F 迭代本身就下降，精确算术下 G 的额外 cap 是冗余的。实际 exported primitive 的插值查询并不自动保留这些条件。

**Implementation tests：** 检查 order preservation、nonexpansiveness、boundedness、constant field、NumPy/Numba 一致性、affine drift、speed endpoint 单侧控制及跨过 `W=0` 的连续性；另有小网格 3D/4D initialization/active-set 对照与 cap-hit 检查。见 [test_theory_reference.py](../fast-brt/tests/test_theory_reference.py)。数学性质来自非负权重证明，tests 用来检查实现。

## 7. T2 局部执行定理与 finite tolerance

保持 T1 的完整有限 grid 和共同 boundary。每次只对部分节点执行 G，其余保持不动。从 `J<=U<=ell` 出发，每次更新都保持下界 J，整个序列下降，故存在极限 W*。要求：任何持续具有正 downward residual 的节点最终都会被更新。一个充分执行方式是初始检查所有节点，每次改变后重新激活该节点及所有 stencil-dependent neighbors，并公平处理 pending queue，不使用正 cutoff 或提前 budget stop。

若 `W*_q>F(W*)_q`，连续性意味着极限附近仍有严格正下降量；fair activation 会执行这个下降，与已经趋向 W* 矛盾。所以 `W*<=F(W*)`。又由 `W*<=ell` 和单调性得到 `W*<=F^k(ell)->J`。结合 `W*>=J`，推出 **W*=J**。

这不要求已经满足条件的节点永远反复访问，但要求任何必要节点不能被永久遗漏。它没有证明小窗口与不兼容 frozen exterior 的结果等同于完整 domain。

实际 T2 使用 active nodes 的 Jacobi proposals，之后只提交下降超过 tol 的更新。每次实际写入都安排 center 以及相邻 XY/speed/periodic-theta dependencies；小 proposal 保持原值，不偷偷写入。每个更紧 tolerance level 都从全域检查开始，结束后再由独立的 NumPy 全域 scan 验证 residual。正 tolerance 只是上述 exact theorem 的数值近似；这个 policy 不等于 production initial pass，也不是加速效果声明。

## 8. T1/T2 可复现实验设置

脚本：[a_theory_validation.py](../nav_core/benchmarks/a_theory_validation.py)。保留原 manifest 的全部 32 cases，包括 A13–A16 controls。Geometry 固定为 ideal placed rectangles；使用 placement metadata，但**没有查询或插值 exported V₀ 数值**。

- Burger：`dx=dy=0.1`、30 headings、model speed=1；half-domain 至少 4.2。
- Forward-only QBot：`dx=dy=0.05`、30 headings、11 speeds 覆盖 `[0.125,1]`，`a_max=1.25`、`w_max=1`；half-domain 至少 2.45。
- 如有必要，扩大 XY domain 到包含所有 rectangle vertices，并留 1 model unit 的 margin；保持原 resolution。这是给定有限 domain 上的完整迭代，尚不是 domain-truncation study。
- 单面 propagation budget 为 `ceil(export_horizon/dt)`，Burger horizon=2，forward-only QBot=1.6。这些有限 terminal-start iterates 用于构造 admissible U，不是导出 primitive 的查询结果。
- 对比 joint-terminal full F、U-start full G、U-start active G。依次使用 `tol=1e-4,1e-5,1e-6`，各条轨迹从上一档结果继续；每档最多追加 30,000 sweeps，cap-hit 如实记为未完成。在最紧 joint solve 后再执行 200 full sweeps，观察继续迭代的变化。
- Float64 指标覆盖**完整 state grid**，另在固定 spatial ROI 上统计全部 heading/speed。`miss=count(mask AND V_method>=0 AND V_reference<0)` 是离散 state samples 的符号不一致数量；这里 reference 是数值 joint-terminal iterate，不是 exact J，也不是 physical ground truth。

每个 case 的 JSON 保存 geometry、grid、units、boundary、dt/CFL、precision、settings、source/manifest hashes、initializer array hashes、单面求解统计、各档 residual、value/sign differences 和 refinement。不会覆盖旧 A1/gallery 结果。`--save-arrays` 可以另外在本地保存较大的 field arrays。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/fast-brt
PYTHONPATH=. /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q tests/test_theory_reference.py

cd ../nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_theory_validation --workers 2
```

第二条命令会复用配置与 source hashes 匹配的 JSON checkpoints。改变 source/settings 后需换 `--out`。加 `--cases burger_A01 qbot_forward_A01` 可只跑 pilot；不加则跑全部 32。更紧 tolerance 用新的输出目录和 `--tolerances` 指定。

## 9. 已完成结果：2026-12-22

**T0：** §6 的非负权重证明建立了 offline operator 在精确算术下所需的性质。7 个 reference unit tests 通过；连同现有 stopping/reactivation regression，合计 **30 tests passed**。Production sign-ghost operator 仍不在这个结论内。

**T1/T2：** 全部 **32 cases × 3 tolerances × 3 solve paths** 的 residual checks 都通过，没有触及 30,000-sweep cap。每次对照覆盖 Burger 的 4,335,360 个 state samples，以及 forward-only QBot 的 51,749,280 个。每个 case 都有 `max(U-ell)=0`；最小 `U-J_reference` 在 Burger 为 `−3.55e-15`，在 forward-only QBot 为 0。这是数值诊断，精确下界来自 construction/proof，不能靠假定 numerical reference 就是 exact J 来证明。完整迭代的最大 upward proposal 为 `1.42e-14`，处于 float64 roundoff 量级。

T1 比较 full U-start 与 joint-terminal full iteration；T2 比较 active 与 full U-start。差值为原始 model value 单位，**不是米**。最后一列则用 §8 的精确符号规则比较 active 与 joint reference。

| Dynamics | tol | T1 max difference | T2 max difference | Active vs joint: miss / extra |
|---|---:|---:|---:|---:|
| Burger | 1e-04 | 7.397e-04 | 1.340e-02 | 141 / 0 |
| Burger | 1e-05 | 6.842e-05 | 1.513e-03 | 12 / 0 |
| Burger | 1e-06 | 7.274e-06 | 1.541e-04 | 0 / 0 |
| Forward-only QBot | 1e-04 | 3.257e-03 | 2.872e-02 | 3169 / 0 |
| Forward-only QBot | 1e-05 | 2.080e-04 | 3.263e-03 | 408 / 0 |
| Forward-only QBot | 1e-06 | 6.701e-06 | 3.306e-04 | 60 / 0 |

![全部 32 cases 的 tolerance refinement](../nav_core/benchmarks/results/experiment_a/theory_validation/tolerance_refinement.png)

每条曲线取对应 dynamics 全部 16 cases、全部 grid states 的最大差值。这是 refinement evidence，不是已经证明的 error bound。`tol=1e-6` 时，T1 两种 dynamics 的符号不一致数都是 0；T2 的 Burger 为 0，但 forward-only QBot 仍有 **60 miss / 0 extra**，这些 samples 的 `abs(V_reference)<=1.65e-4`。不能把这个 tolerance 下的 active/full 结果写成完全一致。两种 dynamics 的 T2 最大 value 差都来自 corridor control A15。

最紧 joint solve 后再做 200 full sweeps，最大变化为 Burger `7.48e-6`、forward-only QBot `5.27e-5`。这直接说明 `residual<=1e-6` 不代表 `value error<=1e-6`。

**追加 `tol=1e-8` 检查：** 对此前重点案例及 controls，另用 `1e-6,1e-8` 两档重新计算；包含本轮发现 sensitivity 最大的 controls。这不是全部 32 cases 都跑到了 `1e-8`。

| Case | T1 max difference | T2 max difference | Active vs joint: miss / extra |
|---|---:|---:|---:|
| burger_A15 | 7.204e-10 | 1.360e-06 | 0 / 0 |
| qbot_forward_A01 | 1.184e-08 | 1.981e-06 | 0 / 0 |
| qbot_forward_A04 | 1.561e-08 | 1.873e-06 | 0 / 0 |
| qbot_forward_A05 | 1.671e-08 | 1.883e-06 | 0 / 0 |
| qbot_forward_A06 | 1.930e-08 | 1.785e-06 | 0 / 0 |
| qbot_forward_A15 | 2.459e-09 | 3.407e-06 | 0 / 0 |
| qbot_forward_A16 | 1.661e-08 | 1.201e-06 | 0 / 0 |

这些检查针对的是共同离散极限的 numerical convergence，没有执行 continuous-trajectory feasibility witness 检验，也不证明 physical geometry 的通道一定可通行。A13–A16 保留为 geometry controls；边界条件/represented geometry 的正确性与 solver 之间是否一致，是不同层的问题。

[全部 cases 汇总](../nav_core/benchmarks/results/experiment_a/theory_validation/summary.json) · [加严检查汇总](../nav_core/benchmarks/results/experiment_a/theory_validation_tight/summary.json)。每个 summary 旁有单 case JSON。旧 gallery/finite-horizon miss 计数保持原样，两者的 reference、geometry 和 sampling 定义不同，不能直接替换。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_theory_validation \
  --cases burger_A15 qbot_forward_A01 qbot_forward_A04 qbot_forward_A05 qbot_forward_A06 qbot_forward_A15 qbot_forward_A16 \
  --tolerances 1e-6 1e-8 --workers 2 --out benchmarks/results/experiment_a/theory_validation_tight
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.summarize_theory_validation
```

**结论：** 共同 grid 下的 initialization equivalence 与 fair active-set convergence 已有明确证明，这批有限案例支持 tolerance 收紧后的数值一致性。但这**不等于**已经验证 production ghost boundary、插值 V₀ 的 ordering、finite-window coverage、physical-obstacle BRT 或 navigation safety。迁移到部署前，应先让 production operator 与 reference assumptions 对齐，再逐层加入下面的近似。

### 9.1 Case 清单与图解

2026-12-23 补充。下表每个 ID 都有 Burger、forward-only QBot 两个实例，共 **16 × 2 = 32**。Geometry、states 和 seeds 仍来自[原始 frozen A1 manifest](../nav_core/benchmarks/scenarios/experiment_a.json)，没有另选更简单的 cases。Burger 恒速为 0.1 m/s；rotation、完整 states 和 seeds 可在 manifest 查到。

| ID | Geometry | Burger angle (deg) | Forward-only QBot angle (deg) | QBot initial speed (m/s) |
|---|---|---:|---:|---:|
| A01 | L | 74.1 | 74.7 | 0.116 |
| A02 | L | 70.0 | 69.1 | 0.402 |
| A03 | L | 64.7 | 64.2 | 0.539 |
| A04 | L | 79.5 | 77.9 | 0.669 |
| A05 | L | 91.5 | 94.4 | 0.111 |
| A06 | L | 81.3 | 84.8 | 0.392 |
| A07 | L | 89.0 | 85.7 | 0.532 |
| A08 | L | 96.5 | 95.1 | 0.657 |
| A09 | L | 119.6 | 116.8 | 0.235 |
| A10 | L | 102.7 | 103.6 | 0.438 |
| A11 | L | 106.0 | 109.9 | 0.463 |
| A12 | L | 111.5 | 112.9 | 0.725 |
| A13 | wall | — | — | 0.112 |
| A14 | convex | — | — | 0.427 |
| A15 | corridor | — | — | 0.546 |
| A16 | separated | — | — | 0.759 |

选择四个例子：Burger A09、forward-only QBot A04 展示 L-shaped geometry；Burger A15、forward-only QBot A15 是 corridor controls，也是各自 dynamics 的 T2 最大 value 差案例。重算保留原三档 tolerance，最后为 1e-6，只额外保存 arrays。已核对 initializer hashes 和最终 whole-grid 对照指标与历史结果一致。

- **A — Geometry：** 灰色是真实 physical obstacles；蓝色是按 robot radius 膨胀后的 physical C-space boundary；橙色是选定的 **ideal C-space faces，没有 detection**；半透明紫色是交给 PDE 的 placed rectangles。房间外围墙不在本轮 terminal geometry 中。红色表示初始位置、footprint 和 heading。
- **B — Initial U：** 直接计算的 single-face fields 取 min。紫色实线是方法的 value=0，蓝绿色虚线是 **joint-rectangle numerical reference** 的 value=0。
- **C — Full update：** 从 U 出发，在完整离散 domain 上更新。
- **D — Active-set update：** domain/operator/initializer 不变，改为 dependency reactivation；这里不是 production finite-window solve。

B–D 的浅蓝表示只有 reference 为负（miss），浅粉表示只有方法为负（extra），淡紫表示两者都为负。每个 case 的四张图使用相同 world-coordinate limits，包含所显示的 negative sets。图的显示边缘不是 PDE domain boundary，实际计算仍使用 §8 的完整 domain。

图中选取最接近初始 state 的 native-grid heading/speed，没有对 fields 做插值。图头同时给出实际 initial state 和 plotted slice。计数覆盖固定 heading/speed 下的全部 XY nodes，不是对其余 states 取 projection 或 union。某个 slice 的 miss=0 不等于完整 state grid 的 miss=0：

| Case | U: slice miss | Full update: slice miss | Active: slice miss | Active: whole-state-grid miss |
|---|---:|---:|---:|---:|
| burger_A09 | 71 | 0 | 0 | 0 |
| burger_A15 | 1 | 0 | 0 | 0 |
| qbot_forward_A04 | 14 | 0 | 0 | 1 |
| qbot_forward_A15 | 50 | 0 | 0 | 10 |

**U 的 single-face fields 使用有限 propagation，而 reference 是 stationary。** B → C 的变化可能同时包括单面继续传播和多个障碍物的组合效应，不能把每个初始 miss 都归因于 leaking corner。单独归因需要 matched-horizon 或 converged-single-face control。

![burger_A09: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/burger_A09.png)

![burger_A15: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/burger_A15.png)

![qbot_forward_A04: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/qbot_forward_A04.png)

![qbot_forward_A15: geometry, initializer, full update and active update](../nav_core/benchmarks/results/experiment_a/theory_visualization/qbot_forward_A15.png)

Burger A09 和 QBot A04 的初始图相对 reference 有缺口，update 后填上了。Burger A15 的这个 slice 保留通道；QBot A15 在所选 heading/speed 上，**joint reference 本身就封闭了大部分通道**，C/D 与它一致。这只证明 discrete solver agreement，不证明 physical corridor 不可通行，也不代表旧 detection/fitting blockage 已解决。

复现这些图：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_theory_validation \
  --cases burger_A09 burger_A15 qbot_forward_A04 qbot_forward_A15 \
  --save-arrays --workers 2 --out benchmarks/results/experiment_a/theory_visualization
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_theory_cases
```

[Figure metadata 与 slice statistics](../nav_core/benchmarks/results/experiment_a/theory_visualization/figures.json) · [绘图脚本](../nav_core/benchmarks/plot_theory_cases.py)。保留 PNG/JSON；较大的可重算 NPZ arrays 只在本地保留。前面的 tolerance-refinement 图是总体收敛曲线，这里新增的是实际 case geometry 与 state slices。

### 9.2 实际 exported V₀ reuse：只替换 initializer

2026-12-23，全部 **32 cases** 完成。**这层没有通过 joint-reference equivalence 检查。** 理论所需的 `J_h <= U` 在实际 query 后不一定成立；即使完整 domain update、收紧 tolerance 并继续迭代，偏低的值也不能由 descending update 恢复。这不是 detection、finite windows 或 active-set reactivation 引入的问题，因为这轮没有这些因素。

#### 设置：到底只改了什么？

沿用 §8 的 frozen manifest、ideal rectangles、grid、joint terminal `ell`、monotone reference operator、XY joint-terminal Dirichlet boundary、theta periodic boundary 和 4D speed boundary。`ell` 的 hash、grid coordinates、`dt` 逐 case 与 T1 对照；独立 joint solve 的 sweeps 和 residual 也与原结果核对一致。**完整 update 指原完整离散 domain 的所有 interior nodes，不是无限空间。**

唯一替换的是 single-face field 的来源：

```text
原 T1: ell_i -> 同一 reference operator 的单面求解 V_i -> min_i V_i
本轮:  已导出的 offline V₀ -> placement / transform / query -> min_i queried V_i
随后两者相同: U = min(raw, ell)，设置共同 XY boundary，再做 full-domain G iteration
独立 reference 相同: J_reference = 从 joint terminal ell 出发做 full-domain F iteration
```

这里用的是 production PDE initializer 的 `grid_min_value` 路径：可靠 query 区域内插值，区域外使用现有 analytical lower-bound fallback。它与 CBF 查询侧的 `primitive_extension` 不是同一层；本轮没有额外打开该 extension。每个 state 的 compiled query 都与独立 NumPy query 比较，最大差小于 `1e-10`。保留 float64 以与 T1 精度相同，未引入 production 的 float32 cast。

Burger 使用现有 `241×241×60` table、model horizon 2、reliable XY ±4；forward-only QBot 使用 `385×385×11×36` table、model horizon 1.6、reliable XY ±3.2。完整文件路径和 SHA256 在 result provenance 中。Offline table 与本 reference **并非同一 grid/operator/boundary 的单面求解**；本轮正是测试这种实际 reuse 是否仍保留 ordering，不能预设它成立。

#### 全部 cases 的结果

最终 tolerance `1e-6`，每个 dynamics 汇总 16 cases 的完整 state grids：

| Dynamics | Cases | miss / extra | max value error (full) | max value error (ROI) | max r_down | max r_F |
|---|---:|---:|---:|---:|---:|---:|
| Burger | 16 | 0 / 9,705 | 8.94428 | 7.7486 | 9.124e-07 | 4.2233 |
| Forward-only QBot | 16 | 0 / 26,542 | 7.15542 | 0.131016 | 9.766e-07 | 2.79808 |

`miss = count(V_method >= 0 AND V_reference < 0)`；`extra = count(V_method < 0 AND V_reference >= 0)`。这里 mask 是每个 case 的完整 grid（含所有 heading/speed），然后跨 case 相加，**是离散 state samples 的符号不一致数量，不是 collision 数量或面积**。ROI 沿用 T1 focus 附近的 rotated square（Burger model half-width 1.4，QBot 0.45）。Burger / QBot 的总 samples 分别为 4,335,360 / 51,749,280；grid 与 state dimension 不同，不能仅凭 extra 总数判断哪种 dynamics 更差。Value error 使用 model-value units，不是米；full-domain 最大误差可能远离零水平集，因此另外保留 ROI 和 sign statistics。

`r_down = max(W-F(W),0)` 的最大值只检查仍需下降多少；`r_F = ||F(W)-W||_inf` 检查完整 fixed-point residual。**32 cases 都通过 downward stopping，但都未通过 full fixed-point 检查。** 从 `1e-4 -> 1e-5 -> 1e-6` 收紧停止条件，再额外执行 200 full sweeps，仍没有消除大 value error 与 extra。这里的 extra=0/非零仅相对同一 represented-rectangle reference，不是对 physical obstacles 的安全认证。

![Actual V0 reuse versus compatible direct-field initialization](../nav_core/benchmarks/results/experiment_a/v0_reuse/reuse_refinement.png)

左图：虚线是原 T1 compatible direct-field initializer；实线是实际 V₀ reuse。右图：实际 reuse 的 extra state counts。直接单面构造随 tolerance refinement 接近 reference；实际 reuse 的误差没有相应消失。

#### 确定的 ordering 反例，而不只是“与有限精度 reference 不同”

| Dynamics | raw > ell | raw >= 0 AND ell < 0 | cases U < min(ell) | samples U < min(ell) |
|---|---:|---:|---:|---:|
| Burger | 586,956 | 170 | 15 / 16 | 1,323 |
| Forward-only QBot | 12,912,964 | 1,921 | 16 / 16 | 5,827 |

上表 ordering 统计使用 interior nodes，排除强制设置的 XY boundary。`raw` 是 terminal cap 之前的 query；`U` 已经执行 `min(raw,ell)` 和共同 boundary。Terminal cap 保证上界 `U<=ell`，**不能保证下界 `J_h<=U`**。不能把“raw 有正值”本身当作错误：障碍物外允许为正；应检查是否违反 terminal 或漏掉 terminal-negative samples。

令 `m=min_grid ell`。本 reference 的 propagation 使用非负 convex weights / 控制方向最大值，boundary 也不小于 m；从 ell 出发的每轮值因此都 ≥m，极限必有 `J_h>=m`。找到 `U<m` 就是独立于 reference stopping error 的严格 lower-order 反例：

| Case | U at witness | min(ell) | U − min(ell) | Query branch |
|---|---:|---:|---:|---|
| Burger A09 | -1.704983075 | -1.663638291 | -0.041344784 | reliable interpolation |
| Forward-only QBot A04 | -0.190017390 | -0.154160345 | -0.035857045 | reliable interpolation |

而 `G(W)=min(W,F(W))` 永远不增大任何节点，所以对上述节点有 `G^k(U)<=U<J_h`，不论 k 多大都不可能回到 J_h。**原条件定理仍成立；这层实际 initializer 不满足其前提。** 这也不能被解释成 primitive 的连续数学长度变换一定错误：exported numerical table、旋转重采样、不同 grid/operator/boundary、长面 query extension/fallback 都需要区分。

#### Fallback 是否是唯一原因？独立诊断

仅对 Burger A09、QBot A04 额外做一个 control：将初始 min-winning face 使用 fallback 的节点改成 `ell`，保留可靠插值节点，重新完整 update。此 control 不属于上面的 initializer-only 主实验，也不是已验证的 production fix。

| Case | 原 full value error | reset 后 value error | 原 extra → reset 后 extra | reset 后 r_F |
|---|---:|---:|---:|---:|
| Burger A09 | 8.94427 | 2.65161 | 986 → 368 | 0.544159 |
| Forward-only QBot A04 | 5.15964 | 1.39425 | 1,444 → 1,444 | 0.265886 |

Reset 后把 tolerance 继续收紧到 `1e-8`，这些误差仍然存在。Fallback 显著影响部分 value 差，但不是唯一原因；上述两个 `U<m` witness 就在可靠插值区域。不能把剩余误差全归因于 interpolation 本身，因为这里同时存在 offline/online discrete problem 的兼容性差异。Control 的 comparison 使用 archived joint iterate at `1e-6`；更小 trial residual 本身不是 reference error bound。

#### 如何读新图

配色与 A1 gallery / §9.1 相同，保持 world coordinates：

- **A：** 未改变的 ideal geometry；橙色仍是 ideal faces，没有 detection。
- **B：** 实际 exported V₀ 得到的 U（已做 terminal cap），叠加 joint reference。
- **C：** 完整 domain descending update 后的 W，叠加相同 reference。
- **D：** 整个计算 domain 的 `W − J_reference`。蓝色表示偏低；黑色点线仅表示**初始 min-winning query 的 fallback 分界**，不是 local window，也不是误差归因边界。颜色用 symmetric-log scale，`linthresh=0.01` 只是显示参数，不是 epsilon 或停止阈值。

A–C 共用 geometry/detail limits；D 故意显示完整计算 domain。紫色实线是方法的 zero contour，蓝绿色虚线是 numerical reference；浅蓝为 miss，浅粉为 extra，淡紫为双方均负。图中文字统计该 native heading/speed slice 的全部 XY nodes，而不是只计显示范围；“Max value difference”也是该完整 XY slice 的最大值。表中全 state-grid 数字与 slice 数字不可混用。

| Case | U: slice miss / extra | Full update: slice miss / extra |
|---|---:|---:|
| burger_A09 | 70 / 3 | 0 / 7 |
| burger_A15 | 6 / 3 | 0 / 4 |
| qbot_forward_A04 | 11 / 5 | 0 / 7 |
| qbot_forward_A15 | 44 / 5 | 0 / 6 |

![burger_A09: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/burger_A09.png)

![burger_A15: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/burger_A15.png)

![qbot_forward_A04: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/qbot_forward_A04.png)

![qbot_forward_A15: actual V0 reuse, complete update and signed error](../nav_core/benchmarks/results/experiment_a/v0_reuse/qbot_forward_A15.png)

图中的 reference 始终是**同一 ideal rectangles、同一 reference operator 的数值解**，不是完整 physical obstacles 的解析 ground truth；初始 state 的 native slice 选择与 §9.1 一致。

#### 复现与数据

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_v0_reuse --workers 2
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.v0_reuse_diagnostics
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_v0_reuse --aggregate
```

[32-case summary](../nav_core/benchmarks/results/experiment_a/v0_reuse/summary.json) · [aggregate](../nav_core/benchmarks/results/experiment_a/v0_reuse/aggregate.json) · [ordering witnesses / controls](../nav_core/benchmarks/results/experiment_a/v0_reuse/diagnostics.json) · [figure metadata](../nav_core/benchmarks/results/experiment_a/v0_reuse/figures.json) · [driver](../nav_core/benchmarks/a_v0_reuse.py)。可重算 NPZ 只保留本地；PNG、JSON 和代码保留在 repo。没有更改 navigation defaults 或 production kernel。

### 9.3 Primitive 专项验证：长度、rotation/interpolation、ODP 与 boundary

2026-12-23，按顺序完成 P1、P2、P3。**核心长度平移关系成立；一般 rotation 的数值 reuse 不自动保持 ordering；现有 QBot speed sign-ghost 会破坏常数平移。** 本节是单个矩形实验，不是新的 32-case A1，也不包含 detection、placement 的短面/长面保护或 fallback。使用同一数学 rectangle，直接调用插值，不经过 `place()` 的几何调整。

#### 数学上到底证明了什么？

对相同 dynamics / admissible controls / horizon，安全 value 可写为

$$
V^T_\ell(z)=\sup_u\min_{0\leq s\leq T}\ell(z^u(s)).
$$

给 terminal 减去常数 c，min 和 sup 都可将该常数提出，因此

$$
V^T_{\ell-c}=V^T_\ell-c,\qquad c=L/2.
$$

因此 `ell_L=ell_0-L/2` 对应 `V_L=V_0-L/2`。这里没有更换 trajectories、control constraints 或 dynamics；speed state constraints 不依赖 V，因而不破坏这个连续关系。空间旋转还需要 dynamics/control set 的相应对称性。矩形代替 physical obstacle 的 geometry approximation 是另一层。

离散版本需要 `S_h(W-c)=S_h(W)-c`，并同步平移 terminal 与 prescribed boundary values。Reference 的 convex max-neighbor stencil 具有该性质。因此可以逐步归纳 `F_{ell-c}^N(ell-c)=F_ell^N(ell)-c`。**同一离散 scheme 的 constant-shift identity，并不推出任意角度的 rotate/interpolate 与 solve 可交换。**

还应补充 §9.2 的反例含义：Burger A09 / QBot A04 的连续 rectangle terminal 最小值为 −1.706670 / −0.196637，而 sampled-grid 最小值是 −1.663638 / −0.154160；两个 witness U 为 −1.704983 / −0.190017，低于 sampled minimum，但没有低于连续 minimum。这严格否定对那个 J_h 的 lower ordering，却没有证明 primitive 比连续真值更差。

#### P1 — 单个矩形、同一 grid、无 rotation/fallback

用本地 float64 `finite_reference` 真正从 `ell_0` 求解 V₀，再与从 `ell_0-L/2` 出发的独立求解比较；不是把同一数组重复减常数当作测试。三个 model lengths 是 **0.4、1、2**，每对采用相同 horizon、steps、operator，Dirichlet boundary 同步减去 L/2。Burger：65×65×48，model T=1；QBot：49×49×7×48，model T=0.8，v∈[0.125,1]。

| Dynamics | 三个长度的最大 value discrepancy |
|---|---:|
| Burger | 7.11e-15 |
| Forward-only QBot | 1.42e-14 |

**通过，到 float64 roundoff 精度。** 原始 strict sign counts 也保留：零附近 1e-14 的 roundoff 可能改变符号，不能将其当作真实 BRT 差异。另记录 `miss_robust=count(U>=0 AND D<-1e-7)`、`extra_robust=count(U<0 AND D>1e-7)`；P1 均为 0。这个 1e-7 仅用于诊断统计，不是 solver epsilon，更不是 safety margin。

![Same-grid primitive length validation](../nav_core/benchmarks/results/experiment_a/primitive_validation/primitive_shift.png)

紫色实线为 `V₀−L/2`，蓝绿色虚线为独立矩形求解，橙色为 terminal rectangle。全部为 model coordinates；显示的是 heading=−90°、Burger v=1 / QBot v=0.5625 的 slice。

#### P2 — 只加入 rotation/interpolation，再做 joint grid refinement

固定 L=1、center=(0,0)，测试 **0°、37°、90°**。同一 refinement level 内，canonical V₀ 和 rotated rectangle 都用同一个本地 solver / horizon / grid / boundary rule。Reuse 对 x/y/theta 做逆旋转与 multilinear interpolation，不使用 fallback。Burger T=1、domain half=3.2；QBot T=0.8、half=2.4。

| Level | dx=dy | theta cells | Burger XY grid | QBot XY grid | QBot speed cells |
|---|---:|---:|---:|---:|---:|
| coarse | 0.20 | 24 | 33×33 | 25×25 | 5 |
| medium | 0.10 | 48 | 65×65 | 49×49 | 7 |
| fine | 0.05 | 96 | 129×129 | 97×97 | 11 |

空间、heading、speed 联合 refinement，不能把改进单独归因于 dx。Finite-horizon comparison 使用固定 common samples：XY∈[−1.2,1.2]、step=0.05，24 headings；QBot speeds 固定为 0.125/0.5625/1。每个 level 样本数相同：Burger 57,624，QBot 172,872。

**0°/90° control 均为 roundoff 量级（最大 <1e-13）；37° 结果如下。**

| Dynamics | dx | max error | mean error | slice contour distance | max(J_h − capped U) |
|---|---:|---:|---:|---:|---:|
| Burger | 0.20 | 0.234473 | 0.021889 | 0.098513 | 0.173873 |
| Burger | 0.10 | 0.138474 | 0.008664 | 0.034117 | 0.172137 |
| Burger | 0.05 | 0.101802 | 0.003984 | 0.015677 | 0.125369 |
| Forward-only QBot | 0.20 | 0.214316 | 0.014730 | 0.073031 | 0.130949 |
| Forward-only QBot | 0.10 | 0.123736 | 0.005231 | 0.024508 | 0.141798 |
| Forward-only QBot | 0.05 | 0.085157 | 0.002308 | 0.015677 | 0.108040 |

Value discrepancy 对比匹配 horizon 的 direct rectangle numerical solution。Contour distance 是可视化 slice 内两条 marching-contour 的近似 symmetric Hausdorff distance，线段 densify 间距≤0.002 model units，受评估 grid/轮廓离散误差影响。不是 continuum error bound。

最后一列另做 stationary J_h 求解（full F，tol=1e-8），在**native ROI nodes** 比较 `min(U,ell)` 与 J_h。它不是前面 finite-horizon D；在合法同-grid初始化下，有限 horizon 理论上应位于 stationary limit 之上。这里 37° 下已经出现明显的下穿。该数值是相对 stopped reference 的诊断，不是有严格 error bound 的精确 J_h。

**Value error 和所选 slice contour discrepancy 随 refinement 减小，但 ordering 不自动恢复，sign counts 也不要求单调。** 改用更细 grid 不能单独被当作 `J_h<=U` 的证书。

![Rotation refinement](../nav_core/benchmarks/results/experiment_a/primitive_validation/rotation_refinement.png)

![Coarse and fine rotated rectangles](../nav_core/benchmarks/results/experiment_a/primitive_validation/rotation_examples.png)

37° 图的 heading=−53°，QBot v=0.5625；这是固定 world slice，经插值得到，并非每个 level 都有这个 native heading。浅蓝是 reference-only negative、浅粉是 reuse-only negative、淡紫是双方均负，与 A1 配色一致。

为排除 finite-horizon XY boundary 主要驱动上述结果，另把 medium domain half 扩大 50%，保持 spacing、theta、speed、T 不变。Common ROI 内 reuse/direct 最大变化：Burger 7.07e-9 / 1.09e-9；QBot 8.05e-6 / 9.54e-7，远小于 37° discrepancy。此 control 仅检查 finite-horizon fields；不证明 stationary field 不受 domain 影响。

#### P3 — 现有 ODP 文件与 local solve；单独隔离 speed boundary

现有 export 来自 `optimized_dp` HJSolver、`accuracy=low`、BRT。QBot metadata 明确记录 `solver=odp`；Burger 较早 metadata 未保存 solver 字段，现有 export 路径/历史配置使用 ODP。本地环境没有 ODP/HeteroCL，**没有声称在本机重新运行 ODP**：这里用经单步 parity 校验的 NumPy/Numba low kernel，和已有 ODP 文件比较。

Native export comparison 没有 rotation/interpolation/fallback，使用原始完整 grid 与 horizon：Burger 241×241×60、T=2；QBot 385×385×11×36、T=1.6。Float32，global CFL full steps 加最后一个 partial step。`legacy` 保留 sign ghosts；`speed_only` 只换 constrained speed boundary；`reference` 再把 XY 换成 terminal Dirichlet。Burger 没有 speed axis，所以前两项相同。这里的 reference mode 是 float32/equal-CFL 对照，不是上一节 float64 driver 的逐位复刻。

| Dynamics | Local boundary mode | Steps | full-domain max error | ROI max error |
|---|---|---:|---:|---:|
| Burger | legacy | 124 | 2.86102e-06 | 4.76837e-07 |
| Burger | speed_only | 124 | 2.86102e-06 | 4.76837e-07 |
| Burger | reference | 124 | 4.67266 | 4.76837e-07 |
| Forward-only QBot | legacy | 201 | 1.90735e-06 | 4.76837e-07 |
| Forward-only QBot | speed_only | 201 | 1.90735e-06 | 4.76837e-07 |
| Forward-only QBot | reference | 201 | 1.95259 | 4.76837e-07 |

ROI 为 native XY∈[−1.2,1.2]，包含全部 heading/speed。**改变 XY boundary 后 full-domain 最大差可以很大，ROI 却保持很小；不能据 full-domain max 判断 primitive 内部失效。** 每个 JSON 保留原文件 SHA256、metadata、solver steps 和 speed slices。

为什么 V₀ 文件可以一致，而减去 L/2 后直接矩形求解又不一致？因为 canonical `ell_0>=0`，其 tube value 也非负；而减去 L/2 会产生负值。旧 ghost rule

$$
B(W)=W_0+|W_1-W_0|\operatorname{sign}(W_0)
$$

一般不满足 `B(W-c)=B(W)-c`。当 W₀ 与 W₀−c 的符号不同，边界规则本身变了。即使内部 Hamiltonian 保持平移，这个 boundary 也会破坏离散 identity。

在 medium grid 上用原 production horizon，独立计算 V₀ 和 L=1 的矩形，得到 QBot 的四组控制：

| XY boundary | Speed boundary | max shift discrepancy | robust miss / extra |
|---|---|---:|---:|
| terminal Dirichlet | constrained | 2.86e-6 | 0 / 0 |
| sign ghost | constrained | 1.91e-6 | 0 / 0 |
| terminal Dirichlet | sign ghost + global LF | 0.0886625 | 74 / 0 |
| sign ghost | sign ghost + global LF | 0.0886625 | 74 / 0 |

这里的 miss 是相对**同一种 legacy boundary 的直接矩形解**，不是 physical safety 结果。Speed sign-ghost 下，v_min / middle / v_max slices 的最大差分别为 0.0886625 / 0.0307624 / 0.00913414，说明影响可以传播到 speed interior。Burger 两种 XY boundary 的 shift discrepancy 均≤2.87e-6；本实验中外侧 XY 节点不跨过零，不能因此认为 sign ghost 一般具有平移不变性。

![Speed boundary controls](../nav_core/benchmarks/results/experiment_a/primitive_validation/speed_boundary.png)

**不要混淆两轮结论：§9.2 已使用 constrained-speed reference，因此不能把那轮 actual-reuse mismatch 全部归因于旧 speed ghost。P2 在同一本地 reference 下仍复现 rotation ordering violation；P3 识别的是 production/operator 还需独立修正的 boundary 问题。**

#### 结论与下一步

1. **Primitive 的常数长度变换通过本地数学/数值验证。** 不应把 §9.2 的不兼容概括为“primitive 理论错误”。
2. **一般 rotation 的离散 reuse 会破坏 ordering。** 0°/90° controls、joint refinement 和 domain expansion 把这个因素明确隔离出来；还未将 resampling error 与 Cartesian stencil anisotropy 逐项分离，也未证明 continuum convergence rate。
3. **QBot legacy speed boundary 不兼容 constant shifts。** 应优先为 production operator 做 constrained-speed opt-in 配对验证；不能仅凭这轮测试宣布 navigation 已修好。即使更换 speed boundary，rotation ordering 问题仍存在。
4. 下一步回到 frozen A1，分别量化 speed-boundary correction 与 rotation-compatible initialization。没有加入 epsilon、修改导航 defaults、覆盖 ODP 文件或启动新 detection benchmark。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p2
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.primitive_domain_control
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p3_boundary
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_primitive_validation --stage p3_export
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_primitive_validation
# Kernel checks without the unrelated ODP-dependent test conftest:
cd ..
PYTHONPATH=fast-brt NUMBA_NUM_THREADS=2 /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  fast-brt/tests/test_primitive_audit.py fast-brt/tests/test_theory_reference.py
```

[Aggregate](../nav_core/benchmarks/results/experiment_a/primitive_validation/aggregate.json) · [Domain control](../nav_core/benchmarks/results/experiment_a/primitive_validation/domain_control.json) · [Provenance](../nav_core/benchmarks/results/experiment_a/primitive_validation/provenance.json) · [Benchmark driver](../nav_core/benchmarks/a_primitive_validation.py) · [Local kernel](../fast-brt/fast_brt/primitive_audit.py)。12 项 kernel/reference tests 通过。PNG/JSON 保留；可重算 NPZ 仍只保留本地。没有新增 Markdown 文档。

### 9.4 Production speed correction、独立 resolution refinement 与 frozen A1

本节继续隔离数值因素，不加入 detection、finite spatial windows、异步时间限制或新 interpolation。原 ODP 文件及导航默认设置保留。

#### Production 中具体改了什么？

`Stepper4D(..., speed_boundary="constrained")`、`solve_window(..., speed_boundary="constrained")` 以及 navigation 的 `corner_speed_boundary="constrained"` 已接通同一个 opt-in 分支；默认仍是 `"legacy"`。NumPy、Numba、packed 使用相同 stencil，sync / delayed / thread 通过共同的 SceneFilter 求解入口传递设置。此分支要求 `u_mode="max"`，speed grid endpoints 与 dynamics 的 `v_min/v_max` 一致；不支持把任意截断的 speed window 当成真实 dynamics limits。

对 speed index k，定义

$$
N^-_k(W)=\begin{cases}W_{k-1},&k>0\\W_k,&k=0,\end{cases}
\qquad
N^+_k(W)=\begin{cases}W_{k+1},&k<n_v-1\\W_k,&k=n_v-1.\end{cases}
$$

新的 speed 增量为

$$
\Delta_v W_k=\Delta t\frac{a_{\max}}{\Delta v}
\left[\max(N^-_k(W),N^+_k(W))-W_k\right].
$$

内部是 max-neighbor upwind stencil；`v_min` 保留向内 acceleration / zero，`v_max` 保留向内 deceleration / zero。它替换旧的 speed Hamiltonian + field-dependent LF dissipation，不再读取 speed sign-ghost 来决定该增量。XY、theta、terminal cap、global CFL、stopping/reactivation 和原有 geometry 不变。在固定 XY boundary、periodic theta、合法 CFL 的完整-domain实验中，这对应 §6 的 monotone stencil（production 用 float32，reference 用 float64）。**仅改 speed stencil 不能认证原在线窗口的 frozen exterior 或 initializer ordering。**

这不是修改 `PrimitiveV0.interpolate`，也没有向 primitive 查询范围外虚构一个新的 speed table。端点 PDE boundary 与 table query interpolation 是两件事。

#### 单独增加 theta / XY resolution 的结果

同一个 L=1、rotation=37° rectangle；所有 spacing 使用 model units。Burger 的 half-domain=3.2、T=1；forward-only QBot half=2.4、T=0.8、**固定 7 个 speed nodes**。保留 multilinear interpolation，float64 reference solver，common query states 与 §9.3 一致（57,624 / 172,872 个）。这轮的 canonical V₀ 是本地求解的受控 table，不是重新导出的 production ODP asset。Production Burger / forward-only QBot 的 XY spacing 已分别为 0.05 / 0.025，theta nodes 为 60 / 36；不能把本轮较粗的控制实验直接当成 production resolution 的推荐值。

- theta-only：固定 `dx=dy=0.1`，`n_theta=24/48/96`。
- XY-only：固定 `n_theta=48`，`dx=dy=0.2/0.1/0.05`。
- 另算固定 fine comparison：`dx=0.05,n_theta=96`，speed grid 不变。它仍是 numerical reference，不是 continuum ground truth。
- 每个 setting 同时做 unrotated length-shift control，全部 `max error<1e-12`。

| Dynamics | Comparison | Coarse → middle → fine 的 mean absolute value discrepancy |
|---|---|---|
| Burger | theta-only，paired-grid direct | 0.0117691 → 0.00866406 → 0.00834719 |
| Burger | XY-only，paired-grid direct | 0.0191208 → 0.00866406 → 0.00419924 |
| Forward-only QBot | theta-only，paired-grid direct | 0.00653675 → 0.00523138 → 0.00515487 |
| Forward-only QBot | XY-only，paired-grid direct | 0.0134915 → 0.00523138 → 0.00239151 |

`paired-grid direct` 表示每一级各自的 world-grid direct rectangle solve，因而比较对象也在变。为避免误解，图中同时画了**相对同一个 fine direct field** 的误差。theta 从 48→96 时，paired discrepancy 仅降低约 3.7% / 1.5%，但对 fixed fine reference 的 mean discrepancy 降低约 33% / 16%；不能据此说 theta refinement 完全无用。固定 theta 时 XY 从 0.1→0.05 的 paired discrepancy 降低约 52% / 54%。Max error、zero-set sign counts 不保证单调，refinement 也不自动证明 `J_h<=U`。

![Independent resolution axes](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/axis_refinement.png)

![Independent resolution contour examples](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/axis_contours.png)

紫色实线为 transported V₀−L/2 的 zero contour，蓝绿色虚线为当前 grid 的 direct numerical field，橙色为 rectangle boundary。浅蓝 reference-only negative、浅粉 method-only negative、淡紫双方均负。固定 world heading=−53°，QBot model speed=0.5625。Global rotation 保持相对状态时，primitive 查询仍不变；这里对比的是两个不同数值计算路径，**不是物理 BRT 随 world orientation 改变**。Refinement 同时改变 offline PDE discretization 和 query interpolation，不能将全部差异只归因于 interpolation。

#### 回到实际 V₀ 的 A1 对照

使用原 16 cases × 2 dynamics，包括 negative controls。每个 case 精确重建 T1 的 ideal placed rectangles、grid、joint terminal、outer XY terminal boundary；保持实际 ODP V₀ 文件和 placement 不变。先求 float64 reference，再分别从 `ell`（cold）和 terminal-capped actual `U` 出发，使用 production float32 kernel。全部 interior nodes 初始激活，完整 domain residual closure，`tol=1e-6,max_sweeps=30000,commit_small_changes=False`。这里使用 dependency-tracked active queue，**不是每轮遍历所有点的 full Jacobi**；没有有限 local-window approximation，没有 obstacle-interior freezing，没有 runtime deadline。每个 speed mode 都有自己的 terminal-start baseline。Legacy 严格保留 production 行为：cold / reuse 各自由自己的 initializer 计算并冻结 derivative bounds，因此不能把这两次 legacy solves 称为严格相同的 operator。Constrained 分支没有这个 field-dependent 参数，cold / reuse 才真正共用同一个 operator。

两种 residual 必须分开：

$$
r_G=\|W-\min(W,F(W))\|_\infty,\qquad r_F=\|F(W)-W\|_\infty.
$$

`stats.converged` 目前仅报告 `r_G<=tol`；本 benchmark 另用 NumPy production stencil 对全 interior 独立检查 `r_F`，使用与求解一致的 legacy frozen derivative bounds。`r_G` 小而 `r_F` 大意味着仍存在 upward proposal，不能称为同一 F 的 fixed point。

Forward-only QBot A04 的具体例子：

| Speed mode | cold r_F | actual reuse r_F | cold vs float64 reference max error | reuse vs same-mode cold，ROI miss / extra |
|---|---:|---:|---:|---:|
| legacy | 0.0228644 | 2.02927 | 4.44534 | 40 / 1234 |
| constrained | 9.999e-7 | 2.02927 | 2.24029e-4 | 0 / 1416 |

大 full-domain error 包含远场/边界效应，不能直接解释为 robot 附近的物理碰撞。对照说明：**speed correction 修复了 terminal-start 的 operator 问题，但实际 primitive initializer 的不兼容仍在。** Constrained cold 与 float64 reference 的剩余差包含 float32 和 active finite-tolerance stopping；`1e-6` residual 不是 `1e-6` value-error bound。Sign counts 是离散 state samples 的符号不一致数量，`miss=count(mask & W>=0 & J<0)`，不是 cases 或 collisions。

**完整 32 cases 已完成。** 下表按 dynamics/mode 汇总；pass 指全 interior 的 `r_F<=1e-6`，ROI sign counts 累加该组 16 cases 的全部 heading/speed states。所有 runs 的 downward residual 都通过，因此 full-F failure 不是迭代 budget 用完。

| Dynamics / speed mode | cold full-F pass | 最大 cold r_F | 最大 cold vs float64 reference 差 | reuse full-F pass | reuse vs cold，ROI miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger / legacy | 16/16 | 9.99891e-07 | 0.000145305 | 0/16 | 0 / 2,117 |
| Forward-only QBot / legacy | 0/16 | 0.057355 | 4.56645 | 0/16 | 1,036 / 16,737 |
| Forward-only QBot / constrained | 16/16 | 9.99931e-07 | 0.000330238 | 0/16 | 0 / 19,519 |

Constrained correction 在 16/16 forward-only QBot cases 上使 terminal-start 达到完整 residual 容差；actual V₀ reuse 仍不能作为满足 `J_h<=U` 的已验证 initializer。表中 legacy cold/reuse 的 derivative bounds 不同，只能作为 production 行为对照。最靠近零的 state samples 会受到 float32 / stopping tolerance 影响；不能把 sign counts 等同于实际 collision 风险。完整结果、计时与 provenance 见 [aggregate JSON](../nav_core/benchmarks/results/experiment_a/production_boundary/aggregate.json)。

![Burger A09 production control](../nav_core/benchmarks/results/experiment_a/production_boundary/burger_A09.png)

![Forward-only QBot A04 production speed comparison](../nav_core/benchmarks/results/experiment_a/production_boundary/qbot_forward_A04.png)

![Forward-only QBot A15 production speed comparison](../nav_core/benchmarks/results/experiment_a/production_boundary/qbot_forward_A15.png)

这些图比较紫色 actual-V₀ updated field 与蓝绿色 **terminal-start production baseline**（constrained 共用同一 operator；legacy 的 derivative bounds 随 initializer 改变），不是 physical-obstacle ground truth。每张图为一个 native heading/speed slice，统计表则包含全部 states。

#### 当前决策与复现

1. 保留 constrained-speed 为明确可选的 production correction；本节不将它直接设为导航默认，也不声称 navigation regression 已通过。
2. **暂不要求 mars-14 重算 primitive。** 已有 native ODP replay 足够隔离这个 boundary 问题，单纯扩大 `n_theta` 也不能恢复 initializer ordering。现有 ODP assets 不覆盖。
3. 下一步重点是 rotation/grid-compatible initializer：以现有同-grid single-face direct initialization 作为正确性对照，单独研究如何复用 V₀ 仍保持所需下界。`U=ell` 是已有有效 fallback；只做 terminal cap、加 epsilon、延长 descending iterations 都不能修复已经低于 J_h 的 U。本节没有宣称已经实现新的 certified reusable initializer。
4. Multilinear interpolation 保留；它对同-grid、同权重的 ordered arrays 保序。未经证明直接换 cubic interpolation 可能 overshoot，不是当前的优先修复。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.primitive_axis_refinement
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.a_production_boundary --workers 2
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.summarize_production_boundary
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_axis_boundary
cd ..
PYTHONPATH=fast-brt NUMBA_NUM_THREADS=2 /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
 fast-brt/tests/test_speed_boundary.py fast-brt/tests/test_reactivation.py \
 fast-brt/tests/test_primitive_audit.py fast-brt/tests/test_theory_reference.py
PYTHONPATH=nav_core:fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m pytest -q \
 nav_core/tests/test_forward_study.py nav_core/tests/test_safety.py
```

[Resolution JSON](../nav_core/benchmarks/results/experiment_a/primitive_axis_refinement/summary.json) · [Production A1 JSON](../nav_core/benchmarks/results/experiment_a/production_boundary/summary.json) · [Production driver](../nav_core/benchmarks/a_production_boundary.py)。39 个 kernel/reference tests 和 40 个 navigation integration/safety tests 通过；integration 包括设置到共同 window solver 入口的转发，未运行新闭环导航实验。JSON 保存 source hashes 和 primitive hashes；PNG/JSON 跟踪，NPZ 可重算且 git-ignored。

### 9.5 Primitive grid 与 update grid：ordering 的充分条件及四步实验

本轮完成 **24 个主配置（12 × 2 dynamics）**、6 个 target-domain expansion 对照；每个主配置还比较 1.5 倍 source domain。另有 4 个 obstacle/grid/boundary 共同平移 controls，以及 8 个 ascending-reference bracket 检查。这是新的受控单矩形/双矩形实验，**不是重新运行原 32 个 frozen A1 scenes**。全部本地完成，没有更换 production ODP files、interpolation、navigation defaults，也没有加入 epsilon。

#### `J_h <= U <= ell` 到底如何保证？

设所有 arrays 位于同一个有限 grid，采用共同 monotone propagation operator `S_h`、共同 prescribed boundary `b`，并且

$$
\ell=\min_i\ell_i,\qquad F_\ell(W)=\min(\ell,S_h(W)),\qquad
F_i(W)=\min(\ell_i,S_h(W)).
$$

边界上各 `ell_i` 都覆写为共同 b；下面关系逐点成立。`J_h` 是 joint terminal-start 的 stationary limit，满足 `F_ell(J_h)=J_h`。对每个 face，令

$$
V_i^{(0)}=\ell_i,\qquad V_i^{(k+1)}=F_i(V_i^{(k)}).
$$

因为 `ell<=ell_i`，有

$$
J_h=F_\ell(J_h)\le F_i(J_h).
$$

又因 `J_h<=ell<=ell_i`，单调性给出归纳步骤

$$
J_h\le F_i(J_h)\le F_i(V_i^{(k)})=V_i^{(k+1)}\le\ell_i.
$$

因此对任意有限步数 `N_i>=0`（各 face 可以不同，**不必已经收敛**），

$$
\boxed{J_h\le U=\min_i V_i^{(N_i)}\le\min_i\ell_i=\ell.}
$$

Terminal-start 的单面序列还满足 `F_i(V_i)<=V_i`，进而 `F_ell(U)<=U`。这正是 §6 的保证来自哪里；18 个 reference/audit tests 已通过，其中新增 6 个 3D/4D、不同 finite budgets 的 union-ordering 检查。数学保证来自这些条件与归纳证明，测试只是实现核对。

**所以“没有 rotation 就成立”不够准确。** 完全匹配的离散构造可以成立；只去掉 rotation，却仍存在 spacing、origin phase 或 finite boundary 的不兼容，不保证成立。反过来，即使 rectangles 有任意 rotation，若各单面 field 都在共同 world grid/operator/boundary 上直接重算，上面的证明仍成立。当前受质疑的是 cached discrete V₀ 的 transfer，不是物理坐标变换。

普通 multilinear interpolation 保持同-grid arrays 的相对大小，但不能自动证明 transported field 与另一套 PDE 的 `J_h` 的大小关系。`min(U_raw,ell)` 只保证 upper bound；它修不了 lower bound。

#### 四步如何控制变量？

所有长度为 model units。Canonical terminal 为 `ell_0=max(|x|,sqrt(20)|y|)`，rectangle 为 `ell_L=ell_0−L/2`，本轮 `L=1`，center 指 rectangle center。使用本地 float64 `V₀`，不是 production ODP asset。固定 48 个 heading nodes；Burger speed=1、half-domain=3.2、T=1；forward-only QBot 7 个 speed nodes 覆盖 `[0.125,1]`、`a_max=1.25`、half=2.4、T=0.8。所有 source/target grids 使用相同 finite time partition：Burger 60 steps，QBot 57 steps，排除不同 CFL time step 的干扰。Speed boundary 使用 constrained stencil，theta periodic，XY terminal Dirichlet。

1. **完全匹配：** source/target 分别共同使用 h=0.1 或 h=0.2，相同 domain、origin、orientation、state axes、operator 和 boundary。比较 `V₀−L/2` 与独立的 same-grid rectangle solve。
2. **仅改变 spacing：** source h=0.05→target h=0.1，以及 0.1→0.2。Origin/domain 相同，target nodes 是 source nodes 的子集；代码直接整数 indexing，**不调用 interpolator 生成这些值**。同时验证索引结果与节点上的 interpolation 一致。
3. **仅改变 obstacle 相对 grid 的平移：** h=0.1，rectangle 平移 `(0.05,0.05)`；增加 `(0.1,0.1)` 的整数格 control。World grid 不动，前者确实产生半格 phase/interpolation，后者内部节点无 interpolation。
4. **Rotation：** 单 rectangle 的 90°/37°；两个 parallel、orthogonal、整体旋转 37° 的 orthogonal pair，以及 relative angle=37° 的 pair。Parallel/orthogonal base centers 为 `(-0.4,0)` 与 `(0,0.4)`，parallel control 另用 `(-0.4,-0.3)` 与 `(0.4,0.3)`。一开始的 grid 仍相同。

**每项都保留理论对照：** 在 target grid 上直接计算每个 rectangle 的 finite-horizon field，所有单面使用 joint-terminal boundary，再取 min 得到 `U_oracle`。它不是另一种 reusable V₀ 实现，而是上述充分条件的 correctness control。然后分别从 `U_oracle` 与 transported/capped `U` 做完整-domain G update；joint terminal-start full F 求 numerical reference，tol=1e-9，并继续 200 sweeps。没有 active-set cutoff、local window、obstacle-interior freezing 或 runtime budget。

对 rotated/translated queries，有限 source square 不覆盖某些 target 外侧 nodes 时，该点整个 union initializer 设为 `ell`，这是明确的 **terminal completion**，不是 production lower fallback。所有报告 ROI nodes 均在所有 source tables 的覆盖内。ROI 为 native `x,y∈[-1.2,1.2]`、全部 heading/speed nodes；不只统计画图 slice。Boundary rule 相同不等于 boundary 所在位置相同，因此另做下述 domain controls，不能把这些 transformed tests 声称为有限边界的严格共轭。

#### 结果：仅 spacing mismatch 就足以破坏 ordering

表中为 **ROI `max(J_reference−U,0)`**，U 已做 terminal cap；reference 是给定 target-grid problem 的数值解，不是 continuum ground truth。

| Configuration | Burger | Forward-only QBot |
|---|---:|---:|
| 完全匹配 h=0.1 | ≤1e-12 | ≤1e-12 |
| 完全匹配 h=0.2 | ≤1e-12 | ≤1e-12 |
| 精确 restriction 0.05→0.1 | 0.09814281 | 0.08384342 |
| 精确 restriction 0.1→0.2 | 0.15861919 | 0.13707095 |
| 整数格平移 (0.1,0.1) | ≤1e-12 | ≤1e-12 |
| 半格平移 (0.05,0.05) | 0.16830255 | 0.16317490 |
| 单 rectangle，90° | ≤1e-12 | ≤1e-12 |
| 单 rectangle，37° | 0.17213620 | 0.14172886 |
| 两个平行 rectangles | ≤1e-12 | ≤1e-12 |
| 两个正交 rectangles | ≤1e-12 | ≤1e-12 |
| 整体旋转 37° 的正交 pair | 0.14032614 | 0.15055408 |
| 夹角 37° 的 pair | 0.18177004 | 0.14867072 |

完全匹配的两种 spacing 都达到 roundoff；90° control 也通过（本轮 square XY grid、48 headings 支持该 grid symmetry）。但 **0.05→0.1 的精确 node restriction 已出现约 0.098 / 0.084 的 violation，没有 interpolation，也没有 rotation。** 原因是 fine/coarse stencil 不同：`R S_h != S_H R`；fine-grid nodes 恰好包含 target nodes 并不能让两套 PDE 离散化相同。

Same-grid single-face oracle 在全部 24 配置中的 update 与 reference 的 ROI 最大差为 **9.24283e-10**，支持把失败定位到 transfer compatibility，而不是 min-union 本身。Integer translation、parallel/orthogonal pairs 的初始 ROI lower ordering 接近 roundoff，但 full-domain lower ordering 仍可能被 finite boundary mismatch 破坏；G update 后小偏差可以从外侧传播进 ROI。**表中 ROI 的零不能被当作全域 ordering certificate**；JSON 同时记录 `initial_interior`。

半格平移还有一个不依赖 stopped reference 的明显 witness：在 Burger 上，sampled terminal minimum 是 `−0.2763932023`，某个 U 为 `−0.4446957527`，低于这个 discrete problem 的全局下界。连续 rectangle 的 terminal minimum 仍是 `−0.5`。这说明 primitive 不一定比 coarse-grid reference 更偏离连续真值；它们可能只是不同的 numerical problems。不能为了匹配一个粗 grid，就把抬高 U 当成 physical safety proof。

#### 排除 reference stopping 和有限边界的混淆

对 nested restriction、half translation、single 37° 和 rotated pair 的两种 dynamics，另从 `L0=min(ell)`（边界覆写 b）做完整 F iteration。精确算术下有

$$
L_k\le J_h\le F_\ell^n(\ell).
$$

下方 sequence 单调上升，上方 sequence 单调下降。8 个 checks 的 ROI bracket width 最大为 **3.41251e-08**；观测到的 lower-order gaps 远大于这个量。Burger 的无 interpolation witness：`U=−0.0635981695`，下方 iterate 为 `0.03454463894`，上方 iterate 为 `0.03454463894`。数值证据清楚，但这里是 float64，不声称做了 interval-arithmetic certification。

对 half translation、single 37°、rotated pair，source 与 target half-domain 分别扩大 50%，保持 spacing、origin phase、state axes、dt、T 不变。6 个 target-domain controls 中，ROI reference 最大变化为 **0.000281679**，核心 lower-order gaps 保留；每项还记录单独 source expansion 的 finite-field 与 updated-field 变化。这用于排查这些 cases 的边界敏感性，不是任意 geometry 的 domain-independence 定理。

另外，把 **obstacle、整个 target grid 和 boundary 一起平移** `(0.1,0.1)` 或 `(0.05,0.05)`，两种 dynamics 的 4 个 controls 全域 finite-solve mismatch 最大仅 **1.42109e-14**。因此 translation 本身没有错；保持 world grid 不动时的 phase shift，以及只移动 rectangle 却不匹配有限边界，才是这里的不同数值问题。

![Burger four stages](../nav_core/benchmarks/results/experiment_a/grid_compatibility/burger_four_stages.png)

![Forward-only QBot four stages](../nav_core/benchmarks/results/experiment_a/grid_compatibility/qbot_forward_four_stages.png)

![Burger two-face controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/burger_two_faces.png)

![Forward-only QBot two-face controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/qbot_forward_two_faces.png)

图中第一排为 initial U，第二排为 complete-grid update 后的 W。紫色实线为 method zero contour，蓝绿色虚线为 target-grid numerical reference，橙色为 rectangles；浅蓝 reference-only negative、浅粉 method-only negative、淡紫双方均负。固定 slice：theta=−90°，Burger v=1 / QBot v=0.5625；角标 lower violation 使用全部 ROI states，不仅是这个 slice。Zero contours 接近也不能证明 value ordering。

#### 当前结论与下一步

- **有保证的路径已经明确：** common-grid/operator/boundary 的 single-face construction，再取 min；不需要等待每个 single-face solve 收敛。
- **没有保证的 shortcut 已被反例排除：** 仅令 primitive 更细、只要求 spacing 是整数倍、或者只去掉 rotation，都不自动恢复 ordering。
- 保留同-grid oracle 与 `U=ell` 作为 correctness controls。Reusable transfer 若要直接用于已有定理，需要证明相对 compatible single-face fields 的上界性质，或加入有依据的 upper error envelope；经验 epsilon 和普通 interpolation 不能替代这个证明。本轮尚未实现这种 certified reusable transfer。
- 不改变原 ODP assets，不要求 mars-14 新计算；先解决这个离散兼容性设计，再接回 detection / windows / runtime acceleration。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.primitive_grid_compatibility --target-expansion-controls
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.grid_compatibility_brackets --robots burger
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.grid_compatibility_brackets --robots qbot_forward
/opt/miniconda3/envs/hj_nav/bin/python -u -m benchmarks.grid_boundary_controls
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_grid_compatibility
cd ..
PYTHONPATH=fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
 fast-brt/tests/test_theory_reference.py fast-brt/tests/test_primitive_audit.py
```

[Summary / target-domain controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/summary.json) · [Burger brackets](../nav_core/benchmarks/results/experiment_a/grid_compatibility/brackets_burger.json) · [QBot brackets](../nav_core/benchmarks/results/experiment_a/grid_compatibility/brackets_qbot_forward.json) · [Joint translation controls](../nav_core/benchmarks/results/experiment_a/grid_compatibility/translated_domain_controls.json) · [Driver](../nav_core/benchmarks/primitive_grid_compatibility.py)。每个 case 保存 geometry、grid、common dt、source hashes、field hashes、residuals、计时与完整/ROI 指标；PNG/JSON 保留，NPZ 可重算且忽略。没有新增 Markdown 文档。

### 9.6 实际 V₀ 与 primitive-aligned local update（2026-12-23）

**这次 method initializer 直接使用现有 ODP NPZ 中的 V₀。** 没有用重新求解的 single-face field 替换 primitive。实现：[fast_brt/aligned.py](../fast-brt/fast_brt/aligned.py)；实验：[primitive_aligned.py](../nav_core/benchmarks/primitive_aligned.py)。这是 opt-in prototype；navigation scheduler、原来的 world-axis windows 和 online defaults 尚未改变。

#### 明确的 grid contract

| 项目 | Burger | Forward-only QBot |
|---|---|---|
| 实际文件 | `v0_dubins_3d_linear_alpha20_low.npz` | `v0_dubins_4d_forward_linear_alpha20_low.npz` |
| 原始数组 shape | 241 × 241 × 60 | 385 × 385 × 11 × 36 |
| 继承的 spatial spacing | 0.05 model units | 0.025 model units |
| 继承的 heading nodes | 60，间隔 6°，periodic | 36，间隔 10°，periodic |
| 继承的 speed nodes | 常速 v=1 | 全部 11 个，0.125…1，间隔 0.0875 |
| 本次 patch | 49 × 49 × 60 | 97 × 97 × 11 × 36 |
| Spatial domain / 统计 ROI | `[-1.2,1.2]²` / `[-0.6,0.6]²` | 相同，均为 model units |
| Physical conversion | length=0.1 m；time=1 s | length=1.6 m；time=2 s |
| Export horizon | 2 model time units | 1.6 model time units |

`PrimitiveAlignedPatch` 从实际 V₀ 的 XY axes 取 stride=1 的整数 index slices，并继承**全部** theta/speed nodes。不再对 world-window center 重新取整，也不重新生成另一套 heading resolution。Native state order 是 `(x,y,theta)` / `(x,y,v,theta)`；navigation 的 `(x,y,theta,v)` 调用前须重排。使用 model units、radians、alpha=20 的 linear value encoding。Frame 原点是 **rectangle center**，不是 free-facing face midpoint。

统一 operator 是已有的 convex max-neighbor LF/Euler stencil，由 `MonotoneReference` 及 compiled kernels 实现：`F(W)=min(ell,S_h W)`，descending update 为 `G(W)=min(W,F(W))`。Theta periodic，speed endpoints 使用 constrained rule，XY boundary 固定，CFL=0.8。读取 float32 V₀，prototype 中以 float64 演化。统一的是**这两条 prototype 路径**；不表示原始 ODP export 或当前 default navigation solver 的 boundary 已全部一致。

仍有这些差异：小 patch boundary 不同于 export 大 domain 的 sign ghost；QBot constrained speed stencil 不同于旧 ODP 的 speed sign-ghost/global-LF；精度与时间步划分不同；finite-horizon V₀ 不一定 stationary。本原型明确拒绝 long-face collapse 与 reliable domain 外查询，不静默切换 lower fallback。每个 JSON 保存完整 axes、units、frame、dt、实际文件 SHA256、代码 hashes 和 transfer counts。

#### 同一个 V₀，两条 continuation 路径

Anchor rectangle center 为 c，角度为 beta，R 是对应的 planar rotation：

$$
p'=R^T(p-c),\qquad \theta'=\theta-\beta,\qquad v'=v.
$$

Anchor initializer 是**直接数组索引**：`U_i=V0[x_slice,y_slice,...]−L_i/2`。整个 scene 旋转/平移后，patch nodes 跟随旋转/平移，所以 initializer 无需 interpolation。这是坐标变换，没有把数据 resample 到固定 world grid。

两种 Dubins dynamics 都满足 `Rᵀ[v cos(theta),v sin(theta)]=[v cos(theta′),v sin(theta′)]`；angular rate 与 acceleration 不变。Gradient 转换为 `grad_p V=R grad_p′ V`，theta/speed components 不变。查询返回 multilinear interpolant 的 derivative，并在非 grid knots 处用 finite differences 检查。

每个配置从**相同的 capped actual V₀ union、相同 boundary data** 开始做 8 个 full-F steps，对照 compiled canonical propagation、独立 vectorized stencil，以及先计算 world dynamics 再投影到 anchor grid directions 的 propagation。两条路径都没有以重新计算的 single-face field 初始化，也不要求 V₀ 继续迭代后保持不变。另外比较 direct-node query、已有 `PrimitiveV0.min_value` API，以及整个 scene/state 一起变换后的查询。固定 seed=20261223，每个 case 抽取 2,048 个 query nodes；continuation 则检查所有 patch nodes。

#### 本轮 `V_i^direct` 究竟是什么

对**一个 represented rectangle**，`V_i^direct` 指从其 terminal field 出发，在本 patch、指定 operator 和相同 fixed XY data 下得到的 finite-horizon 数值解。它只是 evaluator，既不是解析解，也不是新的 primitive。双 rectangle 的 finite evaluator 则解**联合** terminal；它与 min-union 的差还包含本来希望 local update 处理的 corner interaction，不能全称作 interpolation error。

主实验 boundary 是外圈 XY nodes 上的 `b=min(raw_union,ell)`，从实际 initializer 取值后保持不变。Cold evaluator 与实际 V₀ continuation 共用 b。因此测的是**给定 cached exterior 时的局部一致性**。由于 b 本身来自 V₀，这里的吻合不能独立证明完整 physical BRT 或窗口外数值准确。另做 b=ell 的 terminal-boundary control，专门检查更换 boundary 问题的影响。

| Single primitive，在 export horizon 比较 | ROI 内最大 absolute difference | 整个 patch interior 最大差 |
|---|---:|---:|
| Burger，L=0.6 / 1 / 2 | 三者均 1.37440e-6 | 三者均 2.85374e-5 |
| Forward-only QBot，L=1 | 2.47314e-5 | 0.0164090 |

长度和值都用 model units。QBot 外侧 interior 的差更大，不能只展示中央 ROI 的小误差。本比较保留上述 boundary/operator/time-history 差异，不是 primitive reuse 的普遍 error bound。Single-primitive 继续 8 步后，全场最大变化分别是 **0.000145235 / 0.00593159**（Burger / QBot），但两种坐标描述仍只差 roundoff。这里正确保留了 finite export horizon 的影响，没有假设 V₀ 必须 stationary。

#### 第二个 primitive 与 ordering

Anchor 在 local frame 的 `(0,0)`；第二个 rectangle center 为 `(0.4,0.4)`，长度 1，相对角度为 0°、90° 或 37°；anchor 长度也是 1。然后整个 scene 的 anchor 放到 world `(1.234,−0.789)`，整体旋转 37°。这个整体 rigid transform 与两个 faces 的**相对**夹角是两件事。所有 rectangles 都在 patch 内，所有 primitive queries 都在 reliable source domain 内。

Parallel / orthogonal 第二个 face 可以直接取 source nodes：0.4 是两种 spacing 的整数倍，90° 也是两种 heading spacing 的整数倍。37° 第二个 face 需要 resampling，程序显式记录计数。保存 raw union 和 `U=min(raw_union,ell)` 两份数据。Terminal cap 保证 `U<=ell`，不自动保证 `J_h<=U`。

Fixed-point evaluator 从 joint terminal 开始做 full F，使用相同 b、tol=1e-8、budget=6,000；独立 lower sequence 从 global terminal minimum 加同一 b 出发。我们的方法从实际 union 出发做 full G。没有 active-set 截断、obstacle-interior freezing、detection 或 runtime deadline。ROI 统计包含全部 theta/speed；JSON 同时保存 full-interior 指标。`miss=count(mask AND W>=0 AND J_h<0)` 是**离散 state samples 的符号不一致数量**，不是 collision 次数或连续面积。

| Dynamics / 配置 | 第二个 face resampling | Initial ROI max(J_h−U,0) | Update 后 ROI 最大 absolute difference | Update 后 miss / extra |
|---|---:|---:|---:|---:|
| Burger / single_L1.0 | — | 4.85443e-08 | 4.85443e-08 | 0 / 0 |
| Burger / parallel | 0/144060 | 4.85443e-08 | 4.85443e-08 | 0 / 0 |
| Burger / orthogonal | 0/144060 | 4.85443e-08 | 4.85443e-08 | 0 / 0 |
| Burger / oblique37 | 144060/144060 | 0.122376 | 0.122376 | 0 / 24 |
| Forward-only QBot / single_L1.0 | — | 9.99413e-08 | 9.99413e-08 | 0 / 0 |
| Forward-only QBot / parallel | 0/3725964 | 9.99413e-08 | 9.99413e-08 | 0 / 112 |
| Forward-only QBot / orthogonal | 0/3725964 | 9.99413e-08 | 9.99413e-08 | 0 / 0 |
| Forward-only QBot / oblique37 | 3725964/3725964 | 0.0811146 | 0.0811146 | 0 / 220 |

这些 cases 的 compiled 与独立 vectorized continuation 在检查步数内完全一致；从 world dynamics 投影后的 continuation 最大差不超过 2.22e-15。采用 node snapping 后，整体 rigid-query difference 为 0；已有 query API 的差小于 1e-14。Gradient finite-difference error 小于 2e-8。ROI reference upper/lower bracket 最大宽度为 6.18e-7。因此 aligned cases 中约 1e-7 的 gap 应解读为 numerical-scale discrepancy，不是严格 exact-arithmetic ordering certificate。37° 的 0.122376 / 0.0811146 则远大于对应 reference brackets（小于 6.23e-9）。

37° 结果是给定 sampled problem 的 ordering 反例，不只是 cold reference 没迭代完；其 lower-bracket witness 仍显著为正。G 可以降低过大的 initializer，却不能把已经低于 J_h 的值抬高，所以继续 descending iterations 也修不好这一部分。Zero contours 看起来接近，不代表 value ordering 成立。

Boundary control：Burger single L=1 在小 patch 使用 b=ell 时，ROI lower gap 为 **0.0488484**；换成 cached primitive boundary 后为 **4.85e-8**。把 terminal-boundary patch 扩大到 `[-2.4,2.4]²`，中央 gap 也降到 **4.85e-8**，finite-time ROI discrepancy 降到 **1.37369e-6**。但大 patch 改过的边缘附近仍有较大 full-F residual；这是中央 ROI 的 boundary sensitivity check，不是全域等价证明。即使 anchor 没有 interpolation，boundary mismatch 仍须单独处理。

37° 差异属于 rotated canonical field 到 anchor-grid PDE 的整个 transfer，包括 resampling 与 stencil compatibility。本轮没有把纯 interpolation error 和离散 PDE 的方向误差单独拆开；它不说明 rigid-coordinate formula 写错。

![37° ordering gaps](../nav_core/benchmarks/results/experiment_a/primitive_aligned/ordering_gaps.png)

Heatmaps 显示 37° 第二个 face 的 U−J_h / W−J_h。蓝色表示 lower-order violation，黑色星号标记 initial ROI 最大 gap，色阶截断于 ±0.15。与 zero contour 不同，这张图可以看到零水平集之外的 value-order 问题。

![Burger aligned prototype](../nav_core/benchmarks/results/experiment_a/primitive_aligned/burger_aligned.png)

![Forward-only QBot aligned prototype](../nav_core/benchmarks/results/experiment_a/primitive_aligned/qbot_forward_aligned.png)

上排：实际 V₀ union；下排：full-G local update。紫色是 method zero contour，青色虚线是 matched-patch numerical reference，橙色是 represented rectangle boundary。灰色点线正方形是统计 ROI。浅蓝 / 粉色 / 淡紫分别表示 reference-only / method-only / 共同为负。每列选取包含该配置最大 initial ROI lower-order gap 的 theta/speed slice；图内数字统计**所有** ROI states。本次研究 grid，坐标明确使用 anchor frame 和 model units，不是 navigation world map。

#### 决策与复现

**保留 aligned prototype。** 它消除了 anchor resampling，并验证整体 rigid transform 下 scalar query、dynamics、gradient 的一致性。但它**尚未保证任意 geometry 的 ordering**；下一步只集中处理第二个 primitive 的 37° transfer，研究有依据的 upper-bound construction。提高 resolution 或经验 epsilon 都不构成证明。Boundary compatibility 作为独立条件保留。暂时不需要新的 mars-14 export，也尚未接入 asynchronous navigation/window caching。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.primitive_aligned --robots burger --overwrite
$PY -u -m benchmarks.primitive_aligned --robots qbot_forward \
  --cases single_L1.0 parallel orthogonal oblique37 --overwrite
$PY -u -m benchmarks.primitive_aligned --robots burger --boundary terminal --overwrite
$PY -u -m benchmarks.primitive_aligned --robots burger --cases single_L1.0 \
  --half 2.4 --boundary terminal --suffix _expanded --overwrite
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_primitive_aligned
cd ..
PYTHONPATH=fast-brt $PY -m pytest --noconftest -q \
  fast-brt/tests/test_aligned.py fast-brt/tests/test_primitive_audit.py \
  fast-brt/tests/test_theory_reference.py fast-brt/tests/test_speed_boundary.py
```

`--overwrite` 明确要求在代码改变后重算；否则只 resume 完全匹配的 checkpoints。[汇总 JSON](../nav_core/benchmarks/results/experiment_a/primitive_aligned/summary.json)。保留 JSON/PNG；NPZ arrays 已 ignore，可重现生成。测试覆盖 native-node reads、独立 continuation、frame/dynamics/gradient 转换、第二个 face 的对齐和 fallback/collapse 拒绝，共 **30 tests passed**。没有新增 Markdown 文档。

### 9.7 实际 cached union 在 ordering 成立后，能否收敛到 J_h？（2026-12-23）

**可以，在明确的离散假设下成立；actual cached V₀ 仍然是核心。** 这次区分三个问题：conditional convergence theorem、未经修改的 exported union 实际如何演化，以及恢复 initializer 的假设后能否消除误差。使用 §9.6 同样的两个 NPZ assets 和 single / parallel / orthogonal / 37° 配置。没有 online detection、asynchronous delay、active-set selection、obstacle-interior freezing 或 realtime deadline。

#### 把条件性结论写清楚

固定 geometry、有限 calculation domain、boundary data b，以及 monotone、continuous 的 operator `F(W)=min(ell,S_h W)`。这里 ell 的 boundary nodes 已设置为指定 b。用 descending cold sequence 定义目标 discrete reference：

$$
J_h=\lim_{k\to\infty}F^k(\ell),\qquad G(W)=\min(W,F(W)).
$$

假设 cold sequence bounded below，initializer 与它使用相同 boundary，并满足 `J_h<=U<=ell`。由 continuity 得到 `F(J_h)=J_h`。再由 G 的 monotonicity 和 cold sequence 的 descending 性质：

$$
J_h=G^k(J_h)\le G^k(U)\le G^k(\ell)=F^k(\ell)\longrightarrow J_h.
$$

因此，**从这个 U 出发的 full descending iteration 会收敛到同一个 J_h**。U 不必已经是 fixed point，也不必等于 direct single-face solve；它可以来自实际 cached V₀，只要 ordering/boundary 假设满足。这里指定的是 cold-sequence limit，不需要宣称所有可能的 fixed points 都唯一。这是 discrete statement，不是证明有限 domain 的 J_h 等于 continuous physical BRT。

反过来，如果某个 state s 满足 `U(s)<J_h(s)`，任何 descending iterate 都有 `W_k(s)<=U(s)<J_h(s)`。这个 initial deficit 就是无法消除的误差下限。可能出现 `G(W)=W`，但 `F(W)>W`；仅凭 downward residual 很小，不能宣布已到达 J_h。

#### 实际实验与 ordering control

沿用 §9.6 的 domain / boundary：实际 V₀ spacing、全部 theta/speed nodes；XY domain 为 `[-1.2,1.2]²`；b 是 frozen capped cached union。更新的是这个**完整 calculation domain 的所有 interior states**，不再只统计上一轮的中央 ROI。Finite boundary 仍然定义当前问题；“full update”不代表无限空间，也不代表 exterior 已获得独立认证。开始前逐项核对 initializer / terminal SHA256 与 §9.6 完全一致。

Reference upper / lower sequences 使用相同 b，分别迭代到 residual tolerance=1e-12，budget=12,000。Upper 从 ell 出发；lower 从 `min(ell)` 加 boundary b 出发。这样直接缩小 reference bracket，而不是把 residual 误当成 error bound。所有记录都报告 full-interior bracket width。

跑两条 complete-grid G traces：

1. **未经修改的 actual cached union：** 仍是原来的 length shift、placement、min 和 terminal cap。没有用 direct field 替换 initializer。
2. **Reference-assisted ordering control：** 测量 `delta_ref=max_s(upper−U,0)+1e-12` 并向上取整；interior 使用 `U_test=min(ell,U+delta_ref)`，boundary b 保持不变。逐 node 验证 `upper<=U_test<=ell`。这里仍是同一个 actual cached field 加 scalar，但明确只用作 **theorem diagnostic**。Scalar 的确定依赖 cold reference，所以它不是 online procedure、不是 default epsilon，也没有解决 reference-free upper-bound transfer。尤其不建议把 37° case 所需的大 lift 用于部署。

Checkpoints 为 0、1、2、4、…、8,192 sweeps；只有独立检查到 downward residual 在 float64 下等于 0 时才提前停止。每个 checkpoint 记录 full-F residual、downward-G residual、相对 upper reference 的误差、超出 reference bracket 的距离、terminal-order violation 和离散符号计数。每个 block 都检查 monotone decrease 与 boundary 不变。`full_f` cold fields 只用于 evaluator / calibration control；所有 method traces 都从实际 V₀ 出发。

<!-- CONVERGENCE_RESULTS -->

§9.6 aligned cases 中约 1e-7 的 gap 是**数值上很小**，不是严格满足 theorem premise。所以 raw trace 即使 queue 耗尽，也不一定达到零误差。恢复 ordering 的 control 直接回答“假设成立后能否收敛”，不能把它包装成原始 raw union 已经满足 ordering。

![完整 calculation domain 的收敛曲线](../nav_core/benchmarks/results/experiment_a/primitive_convergence/convergence.png)

紫色：未经修改的 cached union；青色：同一 field 加上明确依赖 reference 的 scalar lift；灰色点线：独立 upper/lower reference bracket width。曲线统计每个 interior state，不是某个 slice，也没有 online deadline。当 method iterate 比已经停止的 upper reference 更接近 fixed point 时，两者还可能相差一个 bracket-width 量级。

![Full fixed-point residual](../nav_core/benchmarks/results/experiment_a/primitive_convergence/full_residual.png)

![37° ordering control](../nav_core/benchmarks/results/experiment_a/primitive_convergence/oblique_control.png)

最后一张图固定同一个 witness theta/speed slice，对照 initial、raw update 后、ordering-control update 后。蓝色表示低于 numerical reference，星号是 full-interior 最坏 initial lower-order witness。三列的 geometry/operator/boundary 完全一致。

#### 为何 placement 后 ordering 会不成立？

整体 rigid-coordinate invariance 仍然成立。这里要求更强：transfer 后的 cached field 必须与 **target stencil** 兼容。令 T_i 表示 length-shifted canonical field 的 placement/resampling，一般有：

$$
F_{i,h}^{\mathrm{target}}(T_iV_0)
\ne T_i(F_h^{\mathrm{canonical}}V_0).
$$

对于一般相对角度，target neighbors 映射到 canonical frame 后，是旋转过的 off-node 位置。“先演化 canonical array 再 interpolation”和“先 interpolation，再按 target-grid stencil 演化”不是同一个离散操作。Multilinear interpolation 可以保持两份 source arrays 在相同 weights 下的相互 ordering，但不能自动保证这个 interpolant 与独立离散化的 target-grid J_h 的 ordering。`min` 不会凭空补上某个 constituent field 缺少的单侧界。

新增 sparse diagnostic 对**同一个 actual winning primitive** 计算上述两条 one-step paths，dt 和 constrained monotone operator 相同。只在 interpolation 所需的 canonical nodes 计算一步，不重新求解 canonical primitive，也不更换 initializer。这样可排除 coordinate formula 写错或 finite-horizon reinitialization 不一致的干扰。

<!-- CONVERGENCE_WITNESSES -->

One-step commutator 定位的是 transfer/stencil incompatibility；不宣称它等于最终 fixed-point error，也没有单独区分 interpolation error 与 directional PDE discretization error。37° negative controls 表明：initializer 已经低于所需 discrete reference 时，再增加 descending iterations 也修不好。

#### 下一步与复现命令

保留当前 convergence mechanism，也保留完整方法主线：**offline actual V₀ → length reuse/placement → primitive union → online local update**。接下来要解决的是 oblique placement 的 lower-order error 如何在不依赖 reference 的情况下被控制，以及 boundary compatibility。本次 scalar diagnostic 是对 theorem hypothesis 的证据，不是这一问题的解决方案。没有改变 production defaults 或 assets，这些测试不需要 mars-14 新任务。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.primitive_convergence --robots burger
$PY -u -m benchmarks.primitive_convergence --robots qbot_forward --cases single_L1.0 parallel
$PY -u -m benchmarks.primitive_convergence --robots qbot_forward --cases orthogonal oblique37
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_primitive_convergence
cd ..
PYTHONPATH=fast-brt $PY -m pytest --noconftest -q \
  fast-brt/tests/test_aligned.py fast-brt/tests/test_primitive_audit.py \
  fast-brt/tests/test_theory_reference.py fast-brt/tests/test_speed_boundary.py \
  fast-brt/tests/test_transfer_diagnostics.py
```

两条 QBot 命令可并行，写入不同 checkpoints；已有、来源完全匹配的结果会 resume。[Driver](../nav_core/benchmarks/primitive_convergence.py)、[sparse diagnostic](../fast-brt/fast_brt/transfer_diagnostics.py)、[汇总](../nav_core/benchmarks/results/experiment_a/primitive_convergence/summary.json)。**32 tests passed**，包含两种 state dimensions 和 speed endpoints 的 sparse/full-field propagation parity。结果属于 float64 numerical evidence，不是 interval-arithmetic certificate。继续更新现有文档，没有新增 Markdown。

### 9.8 为什么 direct union 可以，而 scaled cached union 不行？Reference-free bound（2026-12-23）

**本轮定位了主要缺口：37° second face 的 placed cached field 会低于同一 target operator 下的 single-face direct field，并进一步低于 joint J_h。`min` 本身没有破坏原本成立的 ordering；它继承了某个输入 field 已存在的 lower-order violation。** 同时实现并验证了两种不读取 reference 的 sufficient initializer constructions：cold-seeded cached-floor envelope，以及从 actual cached union 启动的 warm upward projection + supersolution certificate。后者避免了 terminal 冷启动，但两者仍有完整 target-grid propagation 成本；不能称为免费 transfer 或已经解决 online efficiency。

#### 对象与实验：V₀ 始终是实际 offline asset

继续使用 §9.6 的两份 NPZ，Burger / forward-only QBot，各测 parallel、orthogonal、37° 共 6 个 two-face cases。Anchor rectangle 的 center=(0,0)、angle=0；second rectangle 的 center=(0.4,0.4)、angle=0/90/37°；L=1，均为 model units。统一全局 rotation=37° 后，计算 grid 跟随 anchor primitive，保留 native XY spacing、全部 theta/speed nodes，计算区域 `[-1.2,1.2]²`。这些是专门隔离 transfer 的构造案例，不是新增的 A1 detection/navigation 成绩。

- `P_i`：实际 cached V₀ 的 length shift + placement/query，再由对应 rectangle terminal `ell_i` cap。Anchor 从 native nodes 读取；第二个 face 在需要时 interpolation。共同 XY boundary b 使用原 cached union，所有 fields 均施加同一 b。
- `ell=min_i ell_i`：这两个 **represented rectangles** 的 joint terminal；不是 physical obstacle 的独立真值。
- `F_i(W)=min(ell_i,S_h W)`，`F(W)=min(ell,S_h W)`：同一 target grid、monotone constrained-speed stencil 和 b。
- `D_i=F_i^N(ell_i)`：只用于对照的 finite single-face direct field。不是解析解，也不是重新 export 的 canonical V₀。N=`ceil(export_horizon/dt)`：Burger=124，forward-only QBot=201；实际 horizon=N·dt，略大于 export horizon，精确值记录在 JSON。
- `J_h=lim F^k(ell)`：该 joint terminal、operator 和有限 boundary problem 的 stationary discrete reference。独立 upper/lower sequences 用 tolerance=1e-11、budget=12,000；保存 bracket width，不把 residual 直接当 error bound。

为何 direct union 有 ordering？由于 `ell_i>=ell`，`J_h<=ell_i` 且 `F_i(J_h)>=F(J_h)=J_h`。Monotonicity 给出对任意有限 N：

$$
D_i=F_i^N(\ell_i)\ge J_h,
\qquad J_h\le\min\{\ell,\min_iD_i\}\le\ell.
$$

这里不要求 single-face solve 已收敛，但要求同一 operator / boundary / terminal ordering。不同 boundary 下的 arbitrary direct fields 不能直接套用这个证明。对实际 `P_i=T_i(V_0-L_i/2)`，目前没有同样的 target-grid dominance；相对位姿的连续数学 invariance 不会自动赋予离散插值场这一性质。

#### Hybrid replacement：究竟哪个 face 导致 ordering 失败？

仅把某一个 `P_i` 换成 diagnostic `D_i`，其他量完全不变。下表统计 **整个计算区域 interior 的全部 states**，指标为 `max(J_h−U,0)`；不是 negative-set 面积或 collision count。

| 37° pair 的 initializer | Burger | Forward-only QBot |
|---|---:|---:|
| 两个 actual cached fields：min(P₀,P₁) | 0.122376 | 0.0811146 |
| 只替换 anchor：min(D₀,P₁) | 0.122376 | 0.0811146 |
| 只替换 oblique face：min(P₀,D₁) | 1.99883e-7 | 2.24155e-7 |
| 两个 direct fields：min(D₀,D₁) | 1.77636e-15 | 8.88178e-16 |

所有 union 都再 cap by ell。Parallel / orthogonal 的 raw deficit 仅约 2e-7，主要 witness 与 §9.7 的 float32 terminal quantization 一致；不能把“很小”说成严格为零。37° pair 中，替换 oblique face 就消除了主要 deficit，替换 anchor 没有效果。

![Hybrid ordering diagnosis](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/hybrid_diagnosis.png)

Burger 的一个具体 state 是 anchor coordinates `(x′,y′,theta′)=(0,0.1,36°)`：

| Field | Value |
|---|---:|
| P₀ | −0.052786410 |
| P₁（37°） | −0.265643364 |
| D₁ | −0.139562055 |
| joint J_h | −0.143266996 |
| 下文构造的 B₁ | −0.139079068 |

`min(P₀,P₁)` 在此选中 P₁，已经比 J_h 低约 0.1224，descending update 无法再升回来。D₁ 与 B₁ 均位于 J_h 上方，允许后续 joint update 向下收敛。**这不是长度公式 `V₀−L/2` 失效的证据；是经过 placement 后，与 target discretization 的 one-sided compatibility 失效。** §9.3 已单独验证同一 operator 下的 length shift；§9.7 的 same-cache one-step commutator 则直接显示 resampling 与 target propagation 不交换。误差包含 interpolation 和 grid/stencil discretization，不能全部称为 interpolation error。

#### 排除共同 boundary 对单 face 差异的混淆

共同 b 来自 joint union，因此 single-face direct 解也会受另一 face 在窗口 boundary 上的低值影响。直接报告 `max|P_i−D_i|` 会混入这一影响：Burger common-boundary 对照中可达约 4，而主要 **lower deficit** 只有约 0.126。为此另跑每个 face 冻结其 **own cached boundary** 的 direct control：

| Own-boundary control，全 interior | Burger max abs / max(D−P,0) | Forward-only QBot max abs / max(D−P,0) |
|---|---:|---:|
| Anchor face | 2.92860e-5 / 1.99883e-7 | 0.0165034 / 2.24155e-7 |
| 37° face | 0.126086 / 0.126086 | 0.0811147 / 0.0811147 |

所以 oblique deficit 并未随 joint boundary 的移除而消失。Anchor 的两侧 absolute discrepancy，尤其 QBot 的 0.0165，还包含 native export / target operator、horizon、有限边界传播等差别；本轮没有把这些剩余正向误差逐项归零。Own-boundary control 仅用于归因；它不替代上面需要 common b 的 joint ordering 证明。

#### 不依赖 reference 的 construction：cached-floor upper envelope

为每个实际 placed field `P_i<=ell_i`，构造：

$$
B_i^0=\ell_i,\qquad
B_i^{k+1}=\min\bigl\{B_i^k,\ell_i,\max\{P_i,F_i(B_i^k)\}\bigr\},
\qquad U_{\mathrm{bound}}^k=\min\{\ell,\min_i B_i^k\}.
$$

Boundary 始终为共同 b。实现输入只有 **actual P_i、ell_i、target operator、step budget**；没有 `D_i`、`J_h`、reference-derived scalar 或 reference-error mask。Benchmark 先构造全部 bound checkpoints，再计算 stationary reference 用于验收。`P_i` 在每次传播中都是 floor：`E_i^k=B_i^k−P_i>=0`，返回的是实际 cache 加 spatial error envelope，而不是把 cached asset 换成新的 direct field。

**为什么任意 budget 都有效？** 若 `B_i^k>=J_h`，则

$$
F_i(B_i^k)\ge F_i(J_h)\ge F(J_h)=J_h.
$$

于是更新中的 `B_i^k`、`ell_i` 和 `max(P_i,F_i(B_i^k))` 都不小于 J_h；它们的 min 仍不小于 J_h。初始 `B_i^0=ell_i>=J_h`，归纳即得

$$
P_i\le B_i^{k+1}\le B_i^k\le\ell_i,
\qquad J_h\le U_{\mathrm{bound}}^k\le\ell\quad\text{for every }k.
$$

这允许 arbitrary relative angle 的 P_i，因为证明不再预设 P_i 自己满足 lower ordering；代价是 **从已知 upper terminal 启动 envelope**。随后由 §9.7 的 squeeze proof，完整 descending joint update 收敛到同一个 J_h。Finite budget 控制 initializer 有多接近 cached field，不控制这条 ordering 证明是否成立。

实现采用 Numba + float64，关闭 fastmath，对 stencil 的每次 subtraction / nonnegative multiplication / addition 使用 `nextafter(...,+inf)` outward rounding；min/max 保持 bound。严格 CFL margin 保证 stored-coefficient stencil 单调。证明针对 **存储的 float64 coefficients、sampled terminals 和指定 boundary** 的实数 operator；不是对 trigonometric sampling、原始 float32 V₀、geometry coverage 或连续 physical BRT 的 interval certificate。新增测试用 80-digit Decimal 检查 one-step upper rounding，并检查 monotone descent、terminal cap、cached floor 和 boundary；加上下文 warm certificate 的相关 suite 共 **38 passed**。

Residual-only scalar correction 仍不能直接代替此 construction。没有额外 comparison / contraction / exit-time bound，`residual很小` 不推出距指定 cold fixed point 很近；一般 monotone operator 甚至可能有多个 fixed points。这里依赖的是从 ell 开始的 inductive bound，而不是用 residual 猜 epsilon。

#### 数值结果、可视化与成本

每个 face 的 budgets 为 8 / 32 / 128 / 256 sweeps，所有 checkpoints 均检查共同 reference。下面是 37° pair 的 256-budget 结果：

| 指标（全 interior） | Burger | Forward-only QBot |
|---|---:|---:|
| max(U_bound−raw union) | 0.126564 | 0.0812382 |
| mean(U_bound−raw union) | 0.00115451 | 0.000217330 |
| 与 raw union 差≤1e-6 的 state samples | 85.18% | 93.71% |
| max(J_reference−U_bound,0) | 0 | 0 |
| 完整 G update 后 max absolute error | 7.85683e-12 | 2.47130e-11 |
| 完整 G update 后 full-F residual | 7.39031e-12 | 9.48619e-12 |
| Reference upper/lower bracket width | 3.53138e-11 | 5.80675e-10 |
| 记录的两 face envelope wall time | 1.52 s | 60.53 s |

这些 retention percentages 是数值差≤1e-6 的比例，**不是 exact locked nodes、节省的计算比例或 speedup**。记录的 wall time 包含运行环境/JIT 与并发竞争影响，不是 paired performance benchmark。当前 kernel 是完整 grid sweep，QBot 有约 357 万 interior states；本轮没有做 active-set acceleration。Burger 两个 envelopes 在约 153 / 212 sweeps 不再发生 float64 下降；QBot 的 256 budget 不需要等到 envelope 自身 fixed point，就已经有 inductive ordering。

Parallel / orthogonal 在 256 budget 时，两个 dynamics 的全部 interior samples 与 raw union 差均≤1e-6。6 个 pair controls 的逐项 ordering、reference bracket、joint continuation、source hashes 和 timings 见 [summary](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/summary.json)。Direct-union 和 bound-union 两种 continuation 都有独立验收。

![Bound fields](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/bound_fields.png)

每行固定一个 witness heading / speed，坐标为 anchor frame。第 1/2/4 列底色分别是 raw cached union、direct union、bound 完整 update 后相对 J_h 的 signed error；蓝色表示低于 J_h，色标裁剪到±0.15。第 3 列是非负 correction `U_bound−U_raw`。紫色实线是该列 field 的 zero contour，teal 虚线是 J_h=0，星号是 raw ordering 的 worst witness；完整 state-space 指标见表，不能只凭这个 slice 判断全部 states。

![Envelope budgets](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/bound_budgets.png)

**Initializer upper bound 不等于 safety-value conservativeness。** `U_bound>=J_h` 时，U_bound 的 negative set 可以比 J_h 小；本次 37° pair 在 joint update 前仍有 Burger 2,157 / QBot 15,227 个 `miss=count(mask AND U_bound>=0 AND J_reference<0)`，完整 update 后两者的 miss / extra 均为 0。该 bound 的作用是避免 downward-only iteration 被错误低值锁住；它不意味着可以跳过 local update，把 bound 直接当 certified safety filter。

#### 更直接的路线：actual-cache warm start + discrete supersolution certificate

上面的 cold envelope 证明适用范围较宽，但计算代价明显。本轮进一步利用 **当前 Burger / forward-only QBot stencil 的空间结构**，得到不需要从 ell 出发的 sufficient certificate：

$$
U\le B\le\ell,\qquad B|_{\partial\Omega}=b,\qquad F(B)\le B
\quad\Longrightarrow\quad J_h\le B\le\ell.
$$

这不是仅凭 monotonicity 就能宣称的结论；还用到 finite XY domain、共同 fixed boundary、严格 nonnegative stencil weights，以及 **每个 speed node 都严格正、固定 theta/v 时存在通往 XY boundary 的 positive-weight spatial path**。当前两种 dynamics 满足这些条件；含 v=0 的 normal-QBot 不直接适用，代码会拒绝。

**Discrete comparison proof：** 假设 `d=max(J_h−B)>0`。最大点不在共同 boundary，而且由于 `J_h<=ell`，该点满足 `B<ell`。`F(B)<=B` 因而给出 `S_h B<=B`；另一方面 `J_h=F(J_h)<=S_h J_h`。于是

$$
d\le (S_hJ_h-S_hB)(s)\le d.
$$

第二个不等式来自 convex nonnegative stencil 与 `max(a)-max(b)<=max(a-b)`。要取等号，所有 positive-weight、control-independent spatial neighbors 必须也达到同一个最大差 d。选择 `|c_x|`、`|c_y|` 中较大的那个分支，沿固定 theta/v 和固定方向重复前进；正 speed 保证权重非零，有限 rectangle grid 保证最终到达 XY boundary。但 boundary 上差为 0，矛盾。因此 d≤0。这里利用的是存储 stencil 的 finite-domain maximum principle，不是 continuous dynamics 必须离开区域的假设。

据此，从 actual cached **union U** 出发，直接做向上 projection：

$$
B^0=U,\qquad B^{k+1}=\min\{\ell,\max(B^k,F_{\uparrow}(B^k))\},
$$

其中 `F_up` 对每项 stencil arithmetic 做 outward upper rounding，满足 `F_up(B)>=F(B)`。迭代保持 `U<=B^k<=ell`，只提升需要提升的 values；没有用 direct field 替换 V₀，也没有从 terminal 冷启动。**只有完整 sweep 检查确认 `F_up(B)<=B`、violating_nodes=0 时，才返回 certified=True。** Positive residual 即使只有 1e-10，也不会冒充 certificate。有限 budget 中途结果可能仍低于 J_h，不能像 cold envelope 那样 anytime 使用。

这条论证与 §9.7 不冲突：原始 `G(W)=min(W,F(W))` 固定点只说明 `W<=F(W)`，方向相反。这里要求的是 **supersolution `F(B)<=B`**，并且额外证明了该 stencil 的 comparison principle。两种不等式不能混用。

新增 kernel 的输入仅为 U、ell、operator；benchmark 在完成 certificate 之后才读取 NPZ 中的 J / lower arrays 做验收。单元测试覆盖 3D / 4D 的 full supersolution check、完整 joint descent、80-digit Decimal 下的真实 stencil inequality，以及对 zero-speed 情况的明确拒绝。

两个实际 cached 37° pairs 已完成，结果如下：

| Warm projection 指标 | Burger | Forward-only QBot |
|---|---:|---:|
| 严格 certificate 所需 full sweeps | 167 | 836 |
| 最终 outward positive residual / violating nodes | 0 / 0 | 0 / 0 |
| max correction | 0.126557 | 0.0812382 |
| mean correction | 0.000923580 | 0.000207348 |
| 与 raw union 差≤1e-6 的 samples | 86.98% | 94.00% |
| 完全未改动的 samples | 61.20% | 71.10% |
| 完整 joint update 后 max error | 7.85483e-12 | 2.12802e-11 |
| Projection + certificate 记录 wall time | 1.00 s | 102.04 s |
| 后续 joint update 记录 wall time | 0.30 s | 51.75 s |

上述全部比例与 max error 都使用 full interior states。QBot 在 512 sweeps 时 positive residual=2.075e-11，仍有 108,494 个违反严格 inequality 的节点，因此明确拒绝 certificate；836 sweeps 才为零。**Warm start 并不等于这版实现已经更快：QBot 的严格 certificate 成本仍高于 256-budget cold envelope。** 目前只证明路线可行；不是 speedup benchmark，更不是 online-ready。完全未改动的比例也不等于可提前冻结的比例：upward propagation 中暂未改动的节点仍可能被邻居后续激活。

![Warm initializer certificate](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/warm_certificate.png)

左图是同一 witness slice 的非负 correction；右图记录全 interior 的 outward positive residual，只有最终 0 才通过 certificate；log axis 上将 0 画在 1e-18，仅用于显示。Warm bound 在 joint update 前仍有 2,136 / 15,198 个 discrete sign misses；完整 update 后 miss / extra 均为 0。因此同样不能把 initializer certificate 当成 final safety certificate。

[Warm kernel](../fast-brt/fast_brt/initializer_certificate.py)、[warm benchmark](../nav_core/benchmarks/primitive_upward_certificate.py)、[Burger result](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/burger_upward_certificate.json)、[forward-only QBot result](../nav_core/benchmarks/results/experiment_a/primitive_initializer_bound/qbot_forward_upward_certificate.json)。包含这组 tests 的完整相关 suite：**38 passed**。

#### 当前决定与下一步

保留 actual offline V₀ + local update，不需要现在去 mars-14 重算 primitive。本轮得到两种 **reference-free sufficient constructions**：cold envelope 可在任意 budget 保持 bound；warm upward projection 保留实际 cached union 作为起点，但必须完成 discrete supersolution certificate。它们都仍需 target-grid propagation，不是只靠 cached query / interpolation 的低成本 certified transfer，也未解决任意 online window 的 exterior/boundary 合法性。

下一步应优先测 warm projection 的 dependency-aware active set，把 full sweep 改成正确的受影响节点更新，最后仍保留完整 outward certificate。Cold envelope 保留为独立 correctness / anytime baseline；其中 `B_i=P_i` 的节点可由 monotone descent + floor 精确冻结，但“接近 floor”不能直接冻结。Geometry revision 后复用旧 bound 仍需新证明。上述 sparse acceleration 尚未实现，先以本节完整算例和证明作为验收基准。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.primitive_initializer_bound --robots burger qbot_forward
$PY -u -m benchmarks.primitive_face_boundary_control --robots burger qbot_forward
$PY -u -m benchmarks.primitive_upward_certificate --robots burger qbot_forward
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_initializer_bound
cd ..
PYTHONPATH=fast-brt $PY -m pytest --noconftest -q \
  fast-brt/tests/test_aligned.py fast-brt/tests/test_primitive_audit.py \
  fast-brt/tests/test_theory_reference.py fast-brt/tests/test_speed_boundary.py \
  fast-brt/tests/test_transfer_diagnostics.py fast-brt/tests/test_upper_envelope.py \
  fast-brt/tests/test_initializer_certificate.py
```

Main driver 仅 resume source/asset hashes 完全匹配的 checkpoints，不静默使用旧结果。JSON/PNG 保留；NPZ arrays 被 ignore，可复现生成。[Kernel](../fast-brt/fast_brt/upper_envelope.py)、[benchmark](../nav_core/benchmarks/primitive_initializer_bound.py)、[boundary control](../nav_core/benchmarks/primitive_face_boundary_control.py)。没有更改 production defaults 或 primitive assets；继续更新现有文档，没有新增 Markdown。

### 9.9 A1 全部 32 cases：actual V₀ → max certificate → min update（2026-12-23）

本节把 §9.8 的两个 oblique prototype 扩大到原 A1 的 **16 cases × 2 dynamics**，继续优先验证 correctness，不设 online real-time deadline。所有初始化都来自原实际 offline V₀；没有用 `V_i^direct` 或 reference 替换 initializer。

#### 一个具体 case：ordering violation 与 leaking corner 不是同一种误差

![Ordering versus leaking](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/ordering_vs_leaking.png)

图中沿用 §9.8 的 Burger 37° two-rectangle case，固定 theta′=36°、v=1，坐标为 anchor frame 的 model units。灰色是 represented rectangles，紫色实线为实际 cached union 的 zero contour，teal 虚线为同一 joint discrete problem 的 J_h=0。右图给出同一 state 上的数值，避免只凭 zero contour 判断 value ordering。

- **A 点 `(0,0.1,36°)`：** cached V₁=U=−0.265643，`V₁^direct`≈−0.139562，joint J_h≈−0.143267。`V₁^direct−J_h` 只有 +0.003705，而 `V₁−V₁^direct`≈−0.126081，合起来使 U 比 J_h 低约 0.122376。A 点的 U 与 J_h 都为负，没有 sign miss；这里展示的是 initializer 的 lower-order violation，不能把它称为 leaking corner 漏判。
- **B 点 `(−0.45,−0.30,36°)`：** U≈+0.035736，而 J_h≈−0.003923，发生 sign miss。额外把两个 `V_i^direct` 都迭代至 stationary（full-F residual <1e-12），它们的 min 在 B 点仍≈+0.035736。因此此处差距并非只由 cached interpolation 或有限 single-face horizon 造成；joint update 需要描述两个 rectangles 共同决定的 reachability。

这两个点可以在同一场景、同一 heading slice 中并存。**“Primitive 在 leaking corner area 不够准确”不足以概括问题：** 一类是 scaled/placed cached values 对 target discretization 的单边误差；另一类是即使 single-face 解准确，取 min 仍没有完成 joint reachability propagation。前者可能要求向上修正，后者通常要求向下 joint update。不能把整个 U 统一抬高或降低后就宣称完成。

还有一个更直接的 negative control：**Burger A13 是单个 wall / 一个 represented rectangle，没有两个 faces 组成的 leaking corner；其 raw initializer 在原 central ROI 仍有约 0.176422 的 lower-order deficit。** A13 保留了 production 的非零 long-face collapse 参数（0.114802 model units），所以不是一个仅改变 rotation 的干净对照，不能把这 0.176422 全归给 interpolation。但它足以说明这类 ordering violation 并不要求 leaking corner 存在；它涉及实际 reuse/query 与 target discrete problem 的兼容性。

该小图只有 represented rectangles，没有 LiDAR 或 physical-obstacle ground truth；[witness 数值及 stationary controls](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/witness.json) 可以复查。它解释 mechanism；下面的 32-case batch 才负责扩大验证范围。

Joint coupling 的直觉也可以这样理解：单独避开 obstacle 1 与单独避开 obstacle 2，可能各自需要不同的 control。分别优化再取 min，一般不等于在同一个 control 下同时满足两个 obstacle 的 joint problem。这是即使 single-face 解准确，仍然需要 joint local update 的原因；它与 cached placement 的 numerical discrepancy 是独立的问题。

#### 固定 problem contract，保留原 initializer

本轮重建 §9.1 / §9.2 的原 A1 theory-first problems：理想 C-space faces → inward placed rectangles，**未加入 detection**。Same-rectangle joint reference 与 method 使用完全相同的 ell、grid、operator 和 boundary。与 §9.8 anchor-aligned 小窗口不同，本轮刻意恢复原 A1 的 world-coordinate calculation grids，验证 max/min 方法能否处理原先已经失败的 initializer：

| 配置 | Burger | Forward-only QBot |
|---|---|---|
| Cases | A01–A16，含 negative controls | A01–A16，含 negative controls |
| Model XY spacing | 0.1 | 0.05 |
| Theta nodes | 30，periodic | 30，periodic |
| Speed nodes | v=1 | 11 nodes，0.125–1 |
| Domain | 原归档各 case 的完整 domain，包含所有 rectangles 及 margin | 原归档 99×99 XY domain |
| Outer XY boundary b | joint ell 的固定 boundary values | 同左 |
| PDE operator | 同一 monotone constrained-speed stencil；CFL=0.8 | 同左 |

使用 production `grid_min_value` 查询实际 V₀，保留该路径已有的 interpolation、out-of-domain fallback 和 face settings；做 `U=min(raw,ell)` 并施加共同 b。**逐例断言 raw / U SHA256 与 §9.2 完全相同**，不是偷偷换一个更好的 initializer。也逐项核对 terminal hash、rectangle placement、grid origin / spacing / axes 和 dt。

因此本轮 full-domain 的大 deficit 不应全部归因于 37° interpolation：它还可能包含 source/target spacing、theta resolution、fallback 和 boundary 兼容性。实验问题是：给定原实际 query 得到的这个 U，是否能 reference-free 地恢复 ordering 并完整收敛？它不试图证明原始 raw U 已精确等于单-face解。

#### 两阶段 method 与独立验收

```mermaid
flowchart LR
  A["Actual offline V₀"] --> B["Length reuse + placement + terminal cap: U"]
  B --> C["Upward max iteration"]
  C --> D{"Full outward certificate passes?"}
  D -->|No| C
  D -->|Yes| E["Certified initializer B: J_h ≤ B ≤ ell"]
  E --> F["Descending min iteration"]
  F --> G["Updated field W"]
  H["Same ell / grid / operator / boundary"] --> I["Independent upper / lower references"]
  G --> J["Full-state numerical validation"]
  I --> J
```

1. **Upward initializer correction：** 从该 U 开始，执行 §9.8 的 `B←min(ell,max(B,F_up(B)))`。扫描完整 state-space interior，不冻结 obstacle interior，不使用 candidate corners 或局部 queue。必须完整检查 `F_up(B)<=B`，positive residual=0、violating_nodes=0，才接受 B；不能用 tolerance=1e-6 等替代 certificate。同时检查 `U<=B<=ell` 和 boundary 未改变。
2. **Descending joint update：** 从 certified B 开始执行 `W←min(W,F(W))`，完整 grid 迭代，tolerance=1e-11。之后独立计算 full-F residual，避免把单独的 downward residual 当成正确 fixed point。
3. **最后才计算 reference：** Upper 从 ell、lower 从 global-min terminal 加相同 b 出发，各自 full-F solve 到 tolerance=1e-12。记录 independent reference bracket width。Reference arrays 不参与前两个 method 阶段。
4. **数值验收：** certificate 必须严格通过；各 solve 到达 stopping condition；full-F residual≤1e-10；reference bracket≤1e-8；完整 interior 的 `max|W−J_reference|<=1e-8`；certified B 不低于 reference lower，允许 1e-12 评估 roundoff。所有 thresholds 在 batch 前固定。

每个阶段 30,000 sweeps 是异常保护上限，不是 online deadline；达到上限却未满足验收会记录为失败。Case-level checkpoints 支持重启复用已完成、source/settings hashes 相同的 cases。所有报告的 error/count 都按完整 `(x,y,theta)` 或 `(x,y,v,theta)` state space 统计，同时另存原 ROI 指标；不能仅凭展示的一个 heading/speed slice 宣称全状态通过。

#### 结果与 stage conclusion

**32/32 全部通过预先固定的验收条件，可以 wrap up 本阶段的“actual cached V₀ + 完整域两阶段离散求解”验证。** 不是只看了两个 oblique cases，也没有换掉失败的 initializer。

| Dynamics | Cases / certificate / final pass | Max final error | Max full-F residual | Max reference bracket | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 / 16 | 5.75611e-11 | 8.27249e-12 | 9.16633e-12 | 0 / 0 |
| Forward-only QBot | 16 / 16 / 16 | 3.58659e-10 | 9.70513e-12 | 7.68328e-11 | 0 / 0 |

所有 certificate 的 outward positive residual 和 violating_nodes 均严格为 0。Final error 是全部 interior states 的 max absolute difference；sign counts 为离散 state samples 的符号不一致数量，`miss=count(mask AND W>=0 AND J_reference<0)`、`extra=count(mask AND W<0 AND J_reference>=0)`。不是 collision count，也不是连续空间面积。

| Dynamics | Raw U miss / extra | Certified B miss / extra | Updated W miss / extra |
|---|---:|---:|---:|
| Burger | 15,299 / 4,067 | 18,662 / 0 | 0 / 0 |
| Forward-only QBot | 20,161 / 21,051 | 26,235 / 0 | 0 / 0 |

这也说明为什么 max 与 min 两个阶段都需要：B 恢复 ordering，但不等于最终 J_h，仍然可能有 sign misses；完整 joint update 才消除剩余差距。

![All 32 cases](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/all_cases.png)

左列是 full-interior max absolute error；橙色 certified B 的误差没有变成 0 是正常的，它只满足 initializer bound。右列是 full upward sweeps，不是 online latency。

| Case / geometry | Burger certificate sweeps | Burger final error / figure | QBot certificate sweeps | QBot final error / figure |
|---|---:|---:|---:|---:|
| A01 / L | 257 | [3.18e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A01.png) | 669 | [2.93e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A01.png) |
| A02 / L | 229 | [3.96e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A02.png) | 681 | [3.47e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A02.png) |
| A03 / L | 272 | [4.07e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A03.png) | 678 | [3.59e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A03.png) |
| A04 / L | 302 | [4.11e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A04.png) | 677 | [3.12e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png) |
| A05 / L | 296 | [4.24e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A05.png) | 655 | [2.64e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A05.png) |
| A06 / L | 240 | [3.92e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A06.png) | 667 | [2.86e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A06.png) |
| A07 / L | 263 | [2.9e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A07.png) | 659 | [2.62e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A07.png) |
| A08 / L | 242 | [3.71e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A08.png) | 682 | [2.8e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A08.png) |
| A09 / L | 298 | [4.35e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png) | 675 | [3.3e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A09.png) |
| A10 / L | 287 | [3.51e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A10.png) | 687 | [3.07e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A10.png) |
| A11 / L | 241 | [3.24e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A11.png) | 679 | [3.44e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A11.png) |
| A12 / L | 279 | [3.58e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A12.png) | 670 | [3.2e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A12.png) |
| A13 / wall | 219 | [3.88e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A13.png) | 679 | [1.92e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A13.png) |
| A14 / convex | 307 | [4.26e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A14.png) | 646 | [2.63e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A14.png) |
| A15 / corridor | 272 | [4.55e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A15.png) | 692 | [3.51e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A15.png) |
| A16 / separated | 368 | [5.76e-11](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A16.png) | 714 | [2.31e-10](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A16.png) |

表中的 error 链接可打开全部 **32 张 figures**。每图上排为 nearest initial heading/speed slice，下排为 raw initializer 最大 deficit 的 heading/speed slice；前三列使用共同 XY view，依次为 U、certified B、最终 W，紫色为该 field 的 zero contour，teal 虚线为 joint J_h=0。最后一列覆盖完整 XY domain；颜色自动放大约 1e-10 或更小的 residual error，不能把显眼颜色误解为显著 BRT mismatch。Worst-state 星号在完整 domain panel 中可见，可能位于前三列 detail view 外。

![Burger A09](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/burger_A09.png)

![Forward-only QBot A04](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/qbot_forward_A04.png)

**Stage wrap-up：** 保留 offline canonical V₀ 作为核心。当前可以明确分开三件事：length reuse 的数学结构；实际 scaled/placed query 对 target discrete operator 的 initializer compatibility；满足 certificate 后的完整 joint convergence。前两者不能混称为“primitive 一定精确”，但 initializer correction 与完整 continuation 现在已有 conditional proof 和 32/32 的一致数值证据。

这个结论严格针对固定 represented rectangles、共同 finite grid/operator/boundary。它不证明 detection 覆盖 physical obstacles，不证明任意 online window 的 frozen exterior 合法，也不证明变化中的地图、CBF 控制或实时 deadline 已解决。下一阶段以本轮结果为冻结的 correctness baseline，再逐项接回 frozen detection、finite windows 或加速；不要同时改变 geometry 和 solver 后混合归因。

[Summary](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/aggregate.json). 相关 kernel tests **38 passed**；root / fast-brt `git diff --check` 通过。没有改变 production defaults。


#### 复现命令

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.a_initializer_certificate --workers 4
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache $PY -m benchmarks.plot_a1_certificate
# 单独复查指定案例（已完成且 hashes 相同则复用）：
$PY -u -m benchmarks.a_initializer_certificate --cases burger_A09 qbot_forward_A04 --workers 2
```

[Batch driver](../nav_core/benchmarks/a_initializer_certificate.py)、[plot / witness controls](../nav_core/benchmarks/plot_a1_certificate.py)。不改变 production defaults；不重算或替换 offline V₀；不新增 Markdown 文档。PNG/JSON 保留，slice NPZ 与运行中 checkpoints 不纳入 Git。

## 9.10 Frozen detection + actual V₀ + complete max/min update（2026-12-23）

本轮只将 §9.9 的 ideal represented geometry 替换为**真实初始 scan 生成并冻结的 geometry**。仍使用 actual cached V₀、reference-free upward certificate 和完整 descending update。A1 验证静态正确性；real-time deadline、异步发布与 closed-loop 留给 A2。

```text
Physical scene + frozen initial state
  → 一次 t=0 LiDAR scan（known pose，zero range noise）
  → occupancy map → 当前 detection → Detected C-space obstacle boundaries
  → inward rectangle placement + unknown=occupied frontier rectangles
  → 冻结 geometry（保存 faces、rectangles、map evidence 和 hashes）
  → actual cached V₀ query → U=min(ell_detected, min_i V_i)
  → B ← min(ell_detected, max(B, F_up(B)))，完整检查到 certificate 通过
  → W ← min(W, F(W))，完整 interior 迭代到 tolerance
  → 最后独立计算 references；reference 不进入 initializer 或 update
```

**冻结内容与边界：** 沿用 manifest 的 32 cases、seeds、initial states、LiDAR extrinsics/range/beam count、map resolution，`face_tol_cells=1.5`、`short_face_support=True`、`inward` 和 `unknown=occupied`。Unknown policy 在这里通过 frontier primitives 表示，**并不等于把所有 unknown cells 都作为 solid terminal region 填满**。一次 scan 不包含 unseen backsides。新的 geometry 与历史 gallery 的 faces / obstacle rectangles / frontier segments 另做逐项 parity 检查。

Grid、theta/speed axes、CFL 和 `MonotoneReference` 沿用 §9.9。Burger spatial spacing 为 0.01 m（30 headings），forward-only QBot 为 0.08 m（30 headings × 11 speeds）；具体 XY domain 沿用各 case 的 archived theory grid。Geometry 改变后 joint terminal `ell_detected` 及其 XY boundary 数值自然改变，固定边界规则仍为 `b=ell_detected|boundary`。每个 case 的 method 和 matched reference 使用完全相同的 terminal / boundary。这里不声称有限 domain 等价于无限空间；部分 Burger initial positions 在该 archived domain 之外，仅在 scene panel 标注，不能读取域外 updated value。

**实际 primitive 保留：** initializer 用 production `grid_min_value` 的 actual V₀ placement / length reuse，包括已有 interpolation、fallback 和 long-face collapse，然后施加 terminal cap 和共同 XY boundary。这与 §9.9 一致；不把 `primitive_extension` / `window_extension` 的 CBF margin surrogate 混入 PDE values。没有 candidate-corner gate、frontier-pair exclusion、seed restriction、active queue 或 local-window 截断；全部 represented rectangles 共同进入完整 solve。因此不能把本轮耗时当作 production local-update latency。

**停止与验收：** upward 阶段必须取得完整 outward-rounded 检查 `F_up(B)<=B`，positive residual 与 violating nodes 都为零；`max` 的中间结果不算 certified。Descending tolerance 为 `1e-11`；随后 upper/lower terminal-start references 使用 `1e-12`。通过条件保留 §9.9：reference bracket 与 final max error ≤ `1e-8`、完整 F residual ≤ `1e-10`，并核查 B 不低于 reference lower bound。`max_sweeps=30000` 是失败保护上限，触顶未收敛不会标记通过；不是 online deadline。JSON 单独保存各阶段 wall time、sweeps、evaluations 和 residual。

**两个不同的比较：**

- **Solver consistency：** `W` 对同一 detected rectangles 的 numerical reference。这里 grid/operator/terminal/boundary 全匹配，统计全部 interior states，判断完整 max/min 流程是否算对。
- **Physical-scene diagnostic：** 完整 physical boxes（含 room walls）经 circular footprint 得到 `ell_physical=(box_distance-radius)/model_length`，同一 grid/operator 上作 stationary solve，并独立检查 upper/lower bracket。Physical solve 使用自身 terminal 的 XY boundary，**与 detected solve 的 boundary 数值不同**；terminal encoding 也不同，因此不把两者的 value difference 当 solver error，或把所有 sign differences 归因于 detection。本轮尚未控制这部分 boundary/domain/encoding 影响。它不是 analytic / continuum ground truth，也没有新增 mars-14 ODP 计算。

所有 `miss/extra` 都是**离散 samples 的符号不一致数量**：`miss=count(mask AND method>=0 AND reference<0)`，`extra=count(mask AND method<0 AND reference>=0)`。保留 full-state interior / original ROI / observed-center masks；另从保存的 nearest-initial-heading/speed slice 统计 physical collision-free (`clearance>=0`) 的 XY samples，避免把 physical obstacle 内部遗漏和机器人前方的危险 states 混为一谈。`observed_center` 只代表 robot center 所在 occupancy cell 被观测，不保证整块 footprint 或未来轨迹可见；空 mask 不参与统计。

<!-- DETECTION_RESULTS_START -->
**Occupied baseline 状态补充：** Burger 16/16 已通过；QBot A01–A04 的 descending update 已触及 30,000 sweeps 上限但未收敛，references 仍在计算。不是“只剩等待就已经通过”，也不证明 theory 不收敛；它说明目前的 iteration budget 不足以完成这组实际离散问题。Frontier 是否是主要原因需要和 free 组配对检查。

| Case | Descending sweeps | Full F residual | Converged |
|---|---:|---:|---|
| qbot_forward_A01 | 30000 | 3.7871284e-06 | False |
| qbot_forward_A02 | 30000 | 3.6834947e-06 | False |
| qbot_forward_A03 | 30000 | 3.3510025e-06 | False |
| qbot_forward_A04 | 30000 | 3.9139592e-06 | False |

### 当前结果（2026-12-23）

**进度：16/32 已完成，16 个通过 solver 验收，16 个待完成。** QBot 完整求解仍在运行；不能把 pending cases 算作通过。这个区域由 batch publisher 随结果更新。

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.1e-10 | 0 / 0 |
| forward-only QBot | 0 / 16 | Pending | — | — |

Solver 表统计**全部 interior state samples，相同 detected rectangles / grid / operator / terminal / boundary**。Physical-scene discrepancy 不计入这个通过条件。

下面是 **nearest-initial-heading/speed、physical collision-free、observed-center** 的 XY slice counts，不能与上表的 full-state counts 混用：

| Dynamics | XY samples | Raw miss → updated miss | Raw extra → updated extra |
|---|---:|---:|---:|
| Burger | 43,557 | 2,078 → 929 | 5,265 → 6,912 |

这些 sign differences 仍包含 geometry、unknown policy、encoding、有限 domain/boundary 的影响，不自动构成 detection/safety guarantee。`observed_center` 不代表整个 footprint 可见。

| Dynamics | Upward sweeps | Upward time (s) | Descending time (s) |
|---|---:|---:|---:|
| Burger | 303–475 | 2.46–9.06 | 0.59–1.80 |

时间为多 case 并发下的完整离线求解耗时，不是 online latency。

![Overview](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/all_cases.png)

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [5.77e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A01.png) | Pending |
| A02 | [5.52e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A02.png) | Pending |
| A03 | [5.87e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A03.png) | Pending |
| A04 | [5.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A04.png) | Pending |
| A05 | [8.45e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A05.png) | Pending |
| A06 | [7.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A06.png) | Pending |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A07.png) | Pending |
| A08 | [3.89e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A08.png) | Pending |
| A09 | [5.4e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png) | Pending |
| A10 | [5.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A10.png) | Pending |
| A11 | [3.17e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A11.png) | Pending |
| A12 | [5.12e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A12.png) | Pending |
| A13 | [6.74e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A13.png) | Pending |
| A14 | [1.1e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A14.png) | Pending |
| A15 | [7.61e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png) | Pending |
| A16 | [4.46e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A16.png) | Pending |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/physical_free_slice_comparison.json)
<!-- DETECTION_RESULTS_END -->

### 复现与文件

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.a_detection_certificate --unknown occupied --out outputs/a1_occupied_rerun --workers 3
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_occupied_rerun
$PY -m benchmarks.a_detection_audit --out outputs/a1_occupied_rerun
# 仅渲染指定 cases，不重算 PDE：
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_occupied_rerun --cases burger_A09 burger_A15 qbot_forward_A04
```

[Runner](../nav_core/benchmarks/a_detection_certificate.py) · [plots](../nav_core/benchmarks/plot_a_detection_certificate.py) · [geometry / independent numpy query audit](../nav_core/benchmarks/a_detection_audit.py)。结果在 `nav_core/benchmarks/results/experiment_a/a1_detection_certificate/`；JSON/PNG 保留，scan evidence 与 slice NPZ / 运行中 checkpoints 不纳入 Git。完成结果仅在 source/settings hashes 一致时复用；不同输入请指定新 `--out`。历史 ideal-geometry 和旧 detection-window results 保留，没有改 production defaults。


## 9.11 unknown=free 对照与新的默认策略（2026-12-23）

**Unknown policy 更新（2026-12-23）：默认 `unknown=free`。** Python safety-filter API、`run_sim.py`、ROS2 node/launch 和新的 detection-A1 runner 使用 free；occupancy map 仍保留 UNKNOWN，只有已检测的 obstacle faces 进入默认 primitive/BRT。Frontier 只表示 observation boundary，不自动作为 physical obstacle。MPPI 本来就把 unknown 当作可通行。Free 不是“未知区域已证明安全”；需要在后续 A2 中检查 sensing range、occlusion 和 dynamics 的组合。`--unknown occupied` 仍可显式选择保守策略。Frozen `benchmarks/study.yaml` 与既有 scenario manifests 保留显式 occupied 以复现旧结果；新的 A1 runner 在相同 cases 上显式 override policy 并写入独立目录。

与 §9.10 使用相同 scan、检测、footprint offset、fitting、cached V₀、grid/operator/boundary **规则**、certificate 和 tolerance，只去掉 frontier primitives。Obstacle faces 与已知障碍物并没有删除；terminal 和边界数值会随 geometry 改变。Free 与 occupied 分别保存在 `a1_detection_free/` 与 `a1_detection_certificate/`，不能合并计数。

### Burger 配对结果：frontier policy 的实际影响

两组 Burger 各 16/16 通过 matched detected-geometry solver 验收；`free` 组最大误差 `1.41856e-10`，最终 full-state miss/extra=`0/0`。逐例检查确认 scan evidence、detected obstacle faces、obstacle rectangles 和 physical-reference slice 相同；free 组只省略 frontier rectangles。

在 **nearest-initial-heading/speed slice + physical collision-free + observed-center** 的同一组 43,557 个 XY samples 上：

| Policy | Physical-reference miss | Physical-reference extra |
|---|---:|---:|
| occupied | 929 | 6,912 |
| free | 1,480 | 2,348 |

这是减少保守性与增加遗漏之间的实际 trade-off，不是 blanket safety improvement。参考场景中未表示的 obstacles、approximation 与边界仍需单独分析；这些 counts 不是 navigation collision count。

**Burger A15：** 两组都保留 6 个 detected obstacle rectangles。去掉 15 个 frontier rectangles 后，在通道中心线 `p(t)=t[cos(rotation),sin(rotation)]`、`t∈[-0.4,0.4] m` 的 401 个 bilinear-interpolated samples 上，updated field 的负值点由 **79 → 0**，最小值从 **−0.204474 → +0.369648**（model value）。因此这条固定 nearest-initial-state slice 上，frontier 引起的 blockage 确实消失；不是证明了所有 heading/speed 或一条闭环轨迹可行。

[配对记录](../nav_core/benchmarks/results/experiment_a/a1_detection_free/policy_pairing_partial.json) · [occupied A15](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png) · [free A15](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png)。Safety tests **36 passed**；ROS-stub / conversions tests **20 passed**。QBot 仍在计算，不能外推 Burger 结论。

**QBot A04 中间结果：** `free` 的 max certificate 已通过，完整 descending update 在 **2,686 sweeps** 达到 `F residual=9.81393e-12`；`occupied` 在 **30,000 sweeps** 后仍为 `3.91396e-6`。同一 scan/obstacle faces 下省略 frontier 改善了这个 case 的收敛速度，但 free 的独立 reference/bracket 检查尚未结束，不能提前计为完整 case pass。[阶段记录](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_A04_policy_progress.json)。

<!-- DETECTION_FREE_RESULTS_START -->
### unknown=free 结果（2026-12-24 stage closure）

**进度：32/32 已完成，31 个通过 solver 验收，0 个待完成。** Practical agreement：32/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。 A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。 未通过（不能声称收敛）：qbot_forward_A11.

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 15 | 0.000451 | 0 / 0 |

Solver 表统计**全部 interior state samples，相同 detected rectangles / grid / operator / terminal / boundary**。Physical-scene discrepancy 不计入这个通过条件。

**主流程已拆分：solver 验收后立即保存/发布，不再运行 stationary physical PDE。下面的 physical 表仅保留之前已经计算的 diagnostics；`Not run` 不代表 solver 失败，也不与失败的 physical reference 混计。**

下面是 **nearest-initial-heading/speed、physical collision-free、observed-center** 的 XY slice counts，不能与上表的 full-state counts 混用：

| Dynamics | Accepted / computed physical references | Not run separately | XY samples | Raw miss → updated miss | Raw extra → updated extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16/16 | 0 | 43,557 | 2,614 → 1,480 | 1,902 → 2,348 |
| forward-only QBot | 0/11 | 5 | — | Withheld | Withheld |

这些 sign differences 仍包含 geometry、unknown policy、encoding、有限 domain/boundary 的影响，不自动构成 detection/safety guarantee。`observed_center` 不代表整个 footprint 可见。

**Physical reference 独立验收：未通过 convergence/bracket 检查的结果，不绘制蓝色 overlay、不纳入上表 counts。Raw diagnostic arrays/counts 仍保留。即使通过 discrete convergence，也未证明 continuum accuracy。**

| Dynamics | Upward sweeps | Upward time (s) | Descending time (s) |
|---|---:|---:|---:|
| Burger | 226–577 | 1.74–12.72 | 0.01–1.91 |
| forward-only QBot | 668–983 | 71.36–109.34 | 69.24–1101.06 |

时间为多 case 并发下的完整离线求解耗时，不是 online latency。

![Overview](../nav_core/benchmarks/results/experiment_a/a1_detection_free/all_cases.png)

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [6.94e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A01.png) | [3.98e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A01.png) |
| A02 | [4.67e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A02.png) | [1.55e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A02.png) |
| A03 | [5.66e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A03.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A03.png) |
| A04 | [5.81e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A04.png) | [4.73e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png) |
| A05 | [3.96e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A05.png) | [1.4e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A05.png) |
| A06 | [6.19e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A06.png) | [1.25e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A06.png) |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A07.png) | [1.56e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A07.png) |
| A08 | [3.91e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A08.png) | [6.85e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A08.png) |
| A09 | [3.8e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A09.png) |
| A10 | [3.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A10.png) | [5.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A10.png) |
| A11 | [3.47e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A11.png) | [0.000451](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A11.png) **practical only** |
| A12 | [4.63e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A12.png) | [1.02e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A12.png) |
| A13 | [4.02e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A13.png) | [9.32e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A13.png) |
| A14 | [4.38e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A14.png) | [1.44e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A14.png) |
| A15 | [1.42e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png) | [4.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A15.png) |
| A16 | [7.22e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A16.png) | [1.58e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A16.png) |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png)

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)

32/32 geometry/scan replays 与 historical gallery 一致，逐 case source/assets/baselines 已验证（包含归档 runner）；独立 numpy query slice 最大差异 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).
<!-- DETECTION_FREE_RESULTS_END -->

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -u -m benchmarks.a_detection_certificate --unknown free --workers 2
$PY -m benchmarks.plot_a_detection_certificate
$PY -m benchmarks.a_detection_audit
$PY -m benchmarks.a_detection_publish --watch
# Explicit historical-policy comparison, separate output directory:
$PY -u -m benchmarks.a_detection_certificate --unknown occupied --out outputs/a1_occupied_rerun --workers 2
```


### A16：独立直行 witness 检查旧 physical reference

**新增 physical-reference 反例（2026-12-23）：中间 gap 可以直行穿过，旧蓝色并非精确 ground truth。** 两障碍的 physical gap 为 **0.760 m**，robot diameter 为 **0.570 m**，C-space 净余宽 **0.190 m**。在旧图一个实际存储的 XY sample `(0.304343, -0.390749) m`，取与图相同的 `theta=128.06°`、`v=0.758503 m/s`，旧 reference 为 **−0.0185063**；但 admissible control `a=0, omega=0` 的 exact straight trajectory，在其完整 **3.223820 s** horizon 内、包括 room walls，continuous-time footprint clearance 下界为 **+0.0784173 m**。

验证用 `dt_sample≤0.0005 s`；由于 signed obstacle distance 是 1-Lipschitz，整条直线的 clearance 下界为 `min(sampled clearance) − v*max(dt_sample)/2`，不是仅凭采样点没有碰撞。对应连续问题的 value 至少为 `0.0784173/1.6=+0.0490108`，与旧数值 reference 的负号矛盾。因此旧图包含可证实的 **false-unsafe / over-conservative numerical classification**；不能要求我们的方法覆盖全部旧蓝色，再把未覆盖部分全算作真实 unsafe miss。

这条 witness 从 gap 前上述状态出发，不是从原 scenario initial position 直接沿原 heading 走；后者恒定 control 会碰撞。也只验证旧图的 finite horizon，不是 infinite-horizon viability。Gap 原点 `(0,0)` 的旧 reference bilinear query 约为 **+0.0048676**，所以图中不是每个 gap 点都为负。旧 reference 的 spatial spacing 为 **0.08 m**、30 heading nodes（一格 12°）、11 speed nodes，且使用旧 LF / speed-boundary 路径；后续受控审计已定位：8 cm → 4 cm spatial refinement 消除了这个 witness 的负号；单独修正 speed boundary、细化 theta/speed 或减小 time step 都没有消除。直接 PDE nodes 上也存在 false-unsafe，不只是 query interpolation。完整证据和图见 [45：A16 reference 审计](45_a1_reference_audit.md)。

完整 max/min 收敛到指定 discrete `J_h` 与逼近连续物理 BRT 是两层不同验证。本反例针对旧 physical-reference 的物理准确性，不推翻同一 grid/operator 下的 convergence 检查，也不宣称新 stationary reference 已有同样的问题。

[Witness 数据](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [复现脚本](../nav_core/benchmarks/a16_straight_witness.py)

![A16 safe straight passage versus archived numerical reference](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.png)


### 9.12 主 solver 与 physical accuracy 已拆分（2026-12-23）

**执行变化，不改变方法的数值问题。** 主 `a_detection_certificate` 现在只执行 `scan → detected rectangles → actual cached V₀ union → max certificate → full min update → same-geometry reference/bracket`。验收后先原子写入 slices，再发布 result JSON；不再等待或计算 stationary physical PDE。`physical_clearance` 仍计算用于画真实 C-space boundary，但这是解析 geometry query，不是另一份 PDE。

已经完成的 27 个 cases 原样复用，源码已归档并校验。恢复时要求 settings、所有 scientific source、V₀ assets、grid/reference baselines 一致；唯一允许变化的是有归档证据的 runner orchestration。剩余 A11/A13/A14/A15/A16 用新流程续跑；旧 checkpoint 没有完整 field，不能从其中恢复中间数值解。旧 occupied batch 已停止，其已完成数据和 source archive 保留。迁移记录见 [pipeline_split.json](../nav_core/benchmarks/results/experiment_a/a1_detection_free/pipeline_split.json)。

**Regression：** Burger A01 新旧 `U/B/W/J` slices 逐元素一致，全部 comparison metrics 一致；新结果没有 `physical_start`，明确记录 `physical_reference.status=not_run`。另有 6 项 resume-integrity tests，拒绝 source/asset/baseline/tolerance 改变、缺少 slices 或 archive 被修改。完成、失败、未运行 physical diagnostics 三种状态分别显示；不把 `not_run` 计为 reference 失败。

Physical accuracy 改为独立 pilot，配置在 [physical_reference.yaml](../nav_core/benchmarks/physical_reference.yaml)：

- Cases：Burger A15、forward-only QBot A04/A16。
- 固定 physical horizon：Burger 2.0 s、QBot 3.2 s。按 CFL 选择步数，再调整 `dt`，使总 horizon 精确匹配；不是追求 stationary residual。
- 同一个 domain/origin，nested XY refinement：Burger 1 → 0.5 cm，QBot 8 → 4 cm；theta 30 nodes、speed 11 nodes 保持不变。
- 使用 float64 `MonotoneReference`，theta periodic、constrained speed endpoints、XY 固定 physical terminal。只用完整 physical boxes + footprint，不使用 detection/V₀。
- 对同一组 XY queries、actual initial heading/speed，计算 `a=omega=0` straight-control witnesses。每 0.005 s 或更细采样，并用 `min(clearance_samples) − speed*max(dt_sample)/2` 给出 continuous-time clearance 下界。红点表示这些已证实安全的 witnesses 被 numerical field 判成负值；没有红点不证明全部安全分类正确。
- 单独存放 finite-horizon fields/results，不与 stationary method fields 混作 matched-horizon 比较。`completed=true` 与 `accuracy_certified=false` 可以同时成立；完成计算不代表获得 ground truth。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
# 主 A1：校验并复用已有结果，只求缺失 cases。
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate --workers 5
# 独立 physical finite-horizon pilot，不延迟主 A1 保存/验收。
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_physical_reference --workers 2
# 主结果逐 case 更新现有 README、report、gallery。
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_publish --watch
```

主结果的最新完成数在 §9.11 generated table；physical pilot 数据/图片在 [a1_physical_finite](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/)。详细 reference 误差分析见 [45](45_a1_reference_audit.md)。本次没有更改 online navigation defaults 或放宽 solver tolerances。

## 10. 已记录的后续顺序

**2026-12-23 reference 审计：先补齐 physical-reference 验收，再解释 physical miss/extra。** A16 旧 finite-horizon reference 已被 admissible straight witness 证实有 false-unsafe；spatial refinement 定位了 coarse-grid numerical diffusion。新 detection batch 中 same-geometry solver 验收与 physical-reference 验收必须分开，未收敛 physical overlays 已隐藏。下一步固定 physical horizon，做 resolution / trajectory-witness 检查；完整证据见 [45](45_a1_reference_audit.md)。

**§9.9 stage closure：** 32/32 actual-V₀ max/min full-domain cases 已通过，本阶段冻结为 correctness baseline。下一轮一次只改变一个因素；若加入 frozen detection，保持当前 actual V₀ → upward certificate → descending update 和统一 operator，不必再退回用 `V_i^direct` 作为 method initializer。

**§9.8 更新：** Oblique cached face 已被 hybrid controls 定位；reference-free upper-envelope baseline 已实现并验证。实际 cached union 的 warm supersolution certificate 也已通过；当前首要任务是加速其 propagation，并验证 boundary/exterior 的适用性。下面保留 earlier investigations 的顺序；不能再把“没有任何 reference-free sufficient construction”作为当前结论。

**T0/T1/T2 reference 检查已完成；加速必须保留已验证的 operator / ordering / certificate 前提。** 按以下顺序接回实际系统：

1. **Actual V₀ initializer bounds 已有 correctness baseline，先加速并扩大适用性：** §9.2–9.7 定位 lower-order violations、length shift / rotation / speed-boundary 与 grid compatibility；§9.8 进一步用 hybrid controls 定位 oblique face，并实现 cold envelope 与 warm supersolution certificate。下一步在同一 contract 下验证 dependency-aware active set 和完整 certificate，再处理 boundary/exterior 的适用范围。Terminal cap、global-minimum clamp 或增加 descending sweeps 单独仍不能恢复 ordering；warm upward projection 需要本节的新 comparison proof，不能推广到未满足条件的 dynamics。
2. **同一批 cases 接入 frozen detection：** 加入真实 LiDAR → detection → C-space faces → rectangle placement，随后冻结 geometry，继续不限制实时计算。Updated field 先与**同一批 detected rectangles** 的完整 joint-terminal solve `J_detected,h` 比较；再独立将其 unsafe set 与 physical-C-space numerical reference `J_physical,h` 比较，检查 geometry error。对齐 grid、operator、boundary、horizon；直接比较 value 差还需要兼容的 terminal encoding。两者都不能自动称为 continuum ground truth。
3. **再加入 finite spatial windows：** 以匹配的 complete-domain reference 为基准，加入 window selection、frozen exterior 与 seed heuristics，建立 coverage/boundary 条件或测量偏差。
4. **再处理变化中的 observations：** frontier policy、geometry coverage/boundary 数量、revision/cache/publication；之后再考虑 acceleration、asynchronous scheduling 和 real-time budget。
5. 再更新 A2/B navigation 结果和 Gazebo 部署。

此前“独立测试 detection 时保留 direct single-face solves”的建议用于隔离尚未验证的 reuse；§9.9 已完成实际 reuse + certificate 的完整验证，因此现在可固定这条实际 V₀ pipeline、只改变输入 geometry，再加入 detection。`V_i^direct` 保留为独立 diagnostic，而非 method initializer。关键区分是：`W_updated≈J_detected,h` 检查 solver consistency，`J_detected,h≈J_physical,h` 检查 geometry 是否足够准确；前者不推出后者。增加迭代时间也不能补回未观测或未表示的障碍物。Frozen-detection benchmark 现已在 §9.10 启动，当前进度和通过条件以该节为准。

之前提出的 tolerance/initializer/boundary/unified-active-set 顺序保留。核心 reference 验证现已完成；迁移结论前仍需对齐 production boundary/operator 前提。已有 runtime fixes 和历史结果继续保留。
