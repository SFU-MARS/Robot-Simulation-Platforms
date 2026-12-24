# A1 Reference、统计口径与 detected-geometry local update 审计

更新：2026-12-23

## 拆分后的 finite-horizon pilot 已完成

主 A1 不再计算 stationary physical reference，详见 [49 §9.12](49_theory_first_a1.md)。独立 pilot 使用 [physical_reference.yaml](../nav_core/benchmarks/physical_reference.yaml)，从完整 physical geometry 计算固定时域 field；其结果不会输入主方法，也不与 stationary method 做不同 horizon 的误差比较。

| Case | Horizon | XY refinement | 可证明安全的 straight witnesses | False-unsafe witnesses，coarse → fine | 两次 PDE 耗时 |
|---|---:|---|---:|---:|---:|
| Burger A15 | 2.0 s | 1 → 0.5 cm | 235 | 0 → 0 | 1.53 + 9.05 s |
| forward-only QBot A04 | 3.2 s | 8 → 4 cm | 120 | 0 → 0 | 6.17 + 39.79 s |
| forward-only QBot A16 | 3.2 s | 8 → 4 cm | 35 | **2 → 1** | 8.25 + 50.15 s |

Witness queries 为固定 `17×17` world-coordinate positions 加 actual initial position；A16 另加入上一轮已验证的测试点。所有 queries 使用各 case 的 actual initial heading/speed，并保持零 control。通过 1-Lipschitz clearance bound 验证整条有限时域轨迹。它们是有限个明确的 counterexample checks，**不是全 state-space 的误判率，也不是新 navigation cases**。

A16 的旧 witness 在 4 cm 下 value 已变成 `+0.00128678`。但另一点 `(0.229891, -0.231210) m` 仍为 `−5.8873e-5`，其整段 3.2 s straight trajectory 的 clearance 下界为 **+0.0369865 m**。因此即使符号误差看起来很小，也有独立证据说明它是 false-unsafe。不能把“4 cm 修好了一个点”解释为整张 reference 已正确。

每例结果均标记 `completed=true, accuracy_certified=false`。包括没有 sign counterexamples 的 A15/A04，其 value 与 admissible-trajectory lower bounds 仍有 discrepancy；两级 refinement 不是 global convergence/error certificate。当前先保留这些 diagnostics，后续再选择更细 grids / 更多 witness controls / domain checks，不重新阻塞主 A1。

[Pilot summary](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/summary.json) · [Burger A15](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/burger_A15.png) · [QBot A04](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/qbot_forward_A04.png)

![A16 independent finite-horizon pilot](../nav_core/benchmarks/results/experiment_a/a1_physical_finite/qbot_forward_A16.png)

## A16 physical-reference 误判的定位（2026-12-23）

**确认：旧蓝色 physical numerical reference 在 A16 存在 false-unsafe，不能作为精确 physical ground truth。受控测试定位到 coarse spatial discretization / numerical diffusion 是这个反例的关键因素；不是单纯的配色、query interpolation 或 speed ghost。** 下面的旧实验数据继续保留，但相对于 physical reference 的 sign differences 不能自动解释为真实 unsafe misses。

### 同一 state、geometry、domain 和 horizon 的对照

测试 state 为 `(x,y,theta,v)=(0.304343,-0.390749,2.235041,0.758503)`，物理单位 m/rad/s。Physical gap 为 0.760 m，robot diameter 为 0.570 m，中心可通过的净宽为 **0.190 m**。`a=omega=0` 的 exact straight trajectory 在约 **3.223820 s** 内，包括 room walls，continuous clearance 下界为 **+0.0784173 m**；相同 signed-distance encoding 下，连续问题的 value 至少为 **+0.0490108**。这是一个 admissible-control lower bound，不需要依赖另一份 PDE reference。

| 对照 | XY spacing | Heading / speed nodes | 测试 state 的 value |
|---|---:|---:|---:|
| 旧 kernel 完整重放 | 8 cm | 30 / 11 | −0.0185063 |
| 仅改为 constrained speed stencil | 8 cm | 30 / 11 | −0.0180907 |
| 在 corrected stencil 上仅细化 theta | 8 cm | 60 / 11 | −0.0139170 |
| 在 corrected stencil 上仅细化 speed | 8 cm | 30 / 21 | −0.0189162 |
| 在 corrected stencil 上细化 XY | **4 cm** | 30 / 11 | **+0.00123492** |
| 保留 8 cm，仅匹配 4 cm run 的 time step | 8 cm | 30 / 11 | −0.0180553 |

XY grids 为相同 domain、origin 的 nested grids。Refinement 对照保持总 horizon；float32 time-step 累积差小于 `1.4e-7 s`。4 cm 和 time-step-only 两项恰好使用相同 200 steps / elapsed horizon，因此符号改善不能归因于单独减小 `dt`。这些是有限时域对照，不是把 stationary iterate 多运行一些 sweep。

排查证据：

- **绘图/重放：** 旧 kernel 对完整 `301×301` display array 的重放差异为 **0**；测试值来自真实存储 field，不是看图猜测。
- **初始 geometry：** 测试点解析 terminal 为 `+0.1843311`，其 coarse-grid terminal query 为 `+0.1850671`，不是一开始就被划进 obstacle。
- **插值：** 组成该 query 的 16 个邻接 PDE nodes 中，旧 kernel 与 corrected kernel 均有 **10 个**节点的直接存储 value 为负，但各自存在正 clearance 的直行 witness。误判已经发生在 nodes，不能只修 interpolation。
- **speed boundary：** 修正使该点仅提高约 `4.16e-4`，没有消除负号。Speed ghost 是此前发现的真实问题，但不是这个 A16 反例的主要来源。
- **kernel/precision/远端 XY boundary：** 独立 float64 vectorized stencil、固定 XY terminal boundary，与 corrected float32 kernel（extrapolated XY boundary）在该 query 仅差 **8.35e-12**。这个局部对照没有发现 kernel 代数或浮点精度能解释 `~1e-2` 误差的证据；不推广为全域 boundary equivalence。

### 为什么 spatial grid 能把通道涂蓝？

这个一阶 LF spatial term 可写成 upwind neighbor mixing。例如 `f_x>0` 时，其 x contribution 为 `dt*f_x*(W[x+dx]-W[x])/dx`。有限 `dx` 下，它除了 transport，也带来 **numerical diffusion**：邻近 states 的低 value 会影响本来存在精确避障轨迹的 state。这里 19 cm 的净通道仅相当于 **2.375 个 8 cm spacing**，对这种扩散非常敏感。Theta discretization 也会影响结果，但单独加倍 theta nodes 没有解决本例误判。

**4 cm 只纠正了这个 witness 的符号，不等于 reference 已准确。** 它的 `+0.00123492` 仍低于独立 witness 给出的连续 value 下界 `+0.0490108`，因此这个点仍至少有约 `0.04778` 的 value discrepancy。不能把最新一次 grid refinement 再直接命名为 ground truth；也不能推出整张 coarse BRT 都是连续 BRT 的保守外包。

![A16 reference controlled audit](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/reference_audit.png)

### 对当前 A1 比较的影响

必须分别回答三个问题：

1. `W_updated ≈ J_detected,h`：同 detected rectangles / grid / operator / terminal / boundary 的 **discrete solver consistency**。现有 max certificate + full min update 的通过结果仍有意义，不受这份旧 physical overlay 的反例直接否定。
2. `J_detected,h` 与 `J_physical,h` 的 sign differences：还包括 geometry、encoding、boundary 及两者的 discretization error。不能直接全部算成 detection/local-update 错误。
3. `J_physical,h,T` 与连续 physical BRT：需要独立 trajectory witnesses 和 grid/time/domain checks。A16 已证明旧 reference 在这一层不够准确。

**本轮还发现新 stationary physical overlay 的独立验收没有被展示充分。** 检查时，新 `unknown=free` 已完成 16 个 Burger 和 11 个 forward-only QBot：same-detected-geometry solver 全通过；Burger physical references 16/16 通过 discrete convergence，而 QBot physical references **0/11** 通过。QBot upper solve 达到 30,000 sweeps，upper/lower bracket 仍约 `0.67–0.72`；这不是一个已经获得可信 stationary reference 的结果。该统计是本次快照，最新进度以 [49](49_theory_first_a1.md) 为准。

已修正 publisher/renderer：未通过 physical-reference 验收时，不画蓝色 overlay，图内标明 **`Physical overlay WITHHELD`**；这些 cases 不纳入有效 physical-reference count 表。Raw arrays 和原始诊断 counts 保留，新增 acceptance 标记。分类填充也改为不插值的 categorical shading，避免把类别 0 到 2 的过渡错误染成类别 1 的蓝色细边。历史图不覆盖。

下一步应先固定 physical-reference horizon 和验收标准，继续 reference resolution/witness 检查，再恢复 physical miss/extra 的解释；不要仅通过提高 stationary iteration budget 来声称已经修正 continuum error。旧 rectangle A1 的 `13,954 → 16` / `3,083 → 27` 仍是可复算的离散符号差异，不因此成为连续安全性证据。

复现（repo root 下）：

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a16_straight_witness
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a16_reference_audit
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a16_reference_audit
```

[Audit script](../nav_core/benchmarks/a16_reference_audit.py) · [Witness](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [XY refinement](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/audit_xy_half.json) · [Time-step control](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/audit_time_fine.json)

## 以下保留此前审计

**后续进展：** terminal-cap runtime 修复和新配对 regression 见 [47](47_deployment_correctness.md)。本篇 fields、扩大窗口/refinement 对照及图片仍是修复前归档。

本次针对 **Burger A09、forward-only QBot A04/A05/A06**，检查四图图集中 M5 没有覆盖 physical reference 的部分。保留原始 A1/A2、gallery fields 和 runtime defaults；下面的补 residual、扩大窗口和 reference refinement 都是独立 offline diagnostics。

## 1. Reference BRT 从哪里来？

**不是解析解，不是新计算的 `optimized_dp`/ODP 结果，也不是经过 convergence study 认证的 ground truth。** 当前是本仓库的一阶 full-grid Lax–Friedrichs HJ numerical reference。Physical geometry 已知，不等于它的 numerical BRT 没有误差。

需要区分三份 reference：

| 名称 | Terminal geometry | 用途 |
|---|---|---|
| 原始 A1 rectangle reference | Scenario 提供的 ideal approach faces，经 inward placement 生成的 rectangles | 原 A1 的 `13,954 → 16` 和 `3,083 → 27` |
| Gallery physical reference | 完整 physical boxes + 圆形 footprint，包含 room walls | 四图版 C/D 中相同的蓝绿色虚线 |
| 本次 detected-rectangle reference | 当前 initial scan 实际产生的 obstacle rectangles，不含 frontier rectangles | 固定检测结果，检查 M5 在其实际 modeled geometry 上还剩多少差异 |

Physical reference 初始化为

`ell_phys(x,y) = (min_box signed_distance((x,y), box) - footprint_radius) / model_length`，

再 broadcast 到全部 heading/speed nodes。`signed_distance` 对 boxes 的计算是解析的；**从 `ell_phys` 传播得到 BRT 的步骤不是解析的**。

两种 full-grid solver 都从 `W^0 = ell` 开始，每个 step 更新所有 grid nodes：

`W^(k+1) = min(W^k, ell, S_h(W^k))`。

`S_h` 使用一阶单侧差分、LF numerical dissipation 和 CFL time step。Avoidance control 用 `H(x,p)=max_u p·f(x,u)`。Burger 为 `(x,y,theta)`，forward-only QBot 为 `(x,y,v,theta)`；heading periodic，XY 使用当前实现的 extrapolated ghost values，QBot 的 acceleration 在 speed limits 处受到约束。

Requested horizon 是 Burger **2 s**、forward-only QBot **3.2 s**；实际运行 `ceil(T/dt)` 步。初版 XY spacing 分别是 **1 cm / 8 cm**，30 个 heading nodes，4D 有 11 个 speed nodes。Local update 则朝 stationary target 迭代。它们的终止目标不相同，不能把任何 `extra_negative` 自动解释为算法错误。

[Full-grid 3D 与计数](../nav_core/benchmarks/a_values.py) · [Full-grid 4D](../nav_core/benchmarks/forward_leak.py) · [Gallery reference](../nav_core/benchmarks/a1_overlay.py)

Full-grid 与 local update 共享底层 stencil/kernel。因此原 A1 能检验 initialization/局部执行/组合的差异，但不是两个独立 solver 之间的交叉验证。后续若做 ODP cross-check，还需要对齐 dynamics、geometry、terminal encoding、horizon、grid 和 boundary conventions。

## 2. 13,954 → 16、3,083 → 27 是怎么数的？

本次从归档 `values/*.npz` 重新计算，32 个 cases 的每个计数字段都与 `a1.json` 一致。主表只汇总 **A01–A12 的 L-shaped cases**。

每 case：

1. 在 `focus` 附近取 `61 × 61` 个 XY positions。Burger 半宽 0.14 m，QBot 半宽 0.72 m。
2. 取 `rotation + pi + {-15°, 0°, +15°}` 三个 heading slices。它们通常**不等于** initial heading；QBot speed 使用该 case 的 initial speed。
3. 排除 ideal placed rectangles 内部的点。
4. 对所有剩余 state samples，分别读取 primitive union、local-update value、ideal-rectangle full-grid reference。

**数字标注：离散 state samples 的符号不一致数量（reference-negative 这一方向）**，定义为：

`miss = count(mask AND V_method >= 0 AND V_reference < 0)`，

`N_extra = sum(mask & (V_method < 0) & (V_ref >= 0))`。

| A01–A12 | 有效 state samples | Reference negative | Primitive miss → local-update miss | Primitive extra → local-update extra |
|---|---:|---:|---:|---:|
| Burger | 95,970 | 29,180 | 13,954 → 16 | 0 → 519 |
| forward-only QBot | 118,587 | 14,729 | 3,083 → 27 | 1,028 → 2,962 |

这些是相关的离散 state samples，**不是 collision 次数，也不是面积比例**。没有采用 epsilon；严格的零阈值也会计入非常靠近零的浮点符号差异。

你指出的四个 cases 在原 A1 的 `miss` 分别是：Burger A09 **826 → 5**；QBot A04 **507 → 0**、A05 **120 → 0**、A06 **236 → 3**。这些结果不能移植到新 gallery：新图的 geometry、reference geometry、heading、显示范围及 sampling 都改变了。

## 3. 当前 online detection → local PDE update 流程

逐行实现说明见 [Candidate corners 与 local windows](46_candidate_windows.md)：包含全部 seed 条件、grouping、三种半径、冻结边界、stopping criterion，以及四例实际 pairs/windows。当前优先级是冻结 detection，隔离 local update 的误差。

### 3.1 从 LiDAR 到 primitive union

`scan + known pose → accumulated OccupancyGrid → occupied components / free-facing contours → fitted enclosing faces → footprint offset → inward rectangles → transformed V_0 → min_i V_i`。

- 每条 ray 累积 pass/hit evidence，得到 FREE / OCCUPIED / UNKNOWN。Gallery 只做一帧 t=0 scan，真正 online 会继续积累。
- 从 occupied components 对应的 free-facing boundary 提取折线，进行 simplification、corner snapping、shallow-angle merging，并将拟合线向 free side 平移以包住分配给它的观测点。
- 加入 circular footprint offset；`short_face_support` 尝试避免短 face 的方向误差在 offset 后被放大。Frozen setting 的 `face_tol_cells=1.5`，对应 Burger 3 cm、QBot 6 cm。
- Inward placement 把 primitive rectangle 的 free-facing edge 对齐 detected C-space face，厚度向 obstacle 一侧延伸。**包住已分配的 boundary samples，不等于 rectangles 覆盖整个 physical C-space obstacle。** 背面、端部、厚度及未观测区域都需要单独看。
- `unknown=occupied` 时还加入 unknown-space frontier 的 primitive contributions。Planner 与 filter 的 unknown policy 分别配置；此处分析的是 filter field。

### 3.2 哪些位置触发 local update？

当前不是先证明某个位置会发生 leakage 再求解，而是使用 **geometric candidate heuristic**：

1. 对 placed faces 的 free-facing segments 两两检查距离；距离不超过 `gap=0.3 model units` 即生成 candidate，包括接触、相交、接近的 faces。对应 Burger **3 cm**、QBot **48 cm**。这不是同一物理长度。
2. Burger 用 `cover` grouping，QBot 用 `cost` grouping 合并附近 candidates。当前允许 convex candidates。
3. 按配置移除含 frontier 的 pairs，并从 PDE terminal/seed faces 中移除 frontier faces；frontiers 仍保留在最终 primitive union。
4. 只处理机器人附近、可能被查询的 windows；已有窗口的 clipped face geometry 变化不超过 reuse tolerance 时复用，否则重算。

[Candidate/window 构造](../fast-brt/fast_brt/corner.py) · [Online 调度与筛选](../nav_core/nav_core/safety/scene.py)

### 3.3 一个 window 中具体求什么？

- `U = min_i V_i`：从该窗口相关 faces 的 **fresh primitive values** 初始化。
- `ell = min_i ell_i`：同一批 placed rectangles 的 terminal field。
- 初始 active seeds 选在 face-pair switching band：`abs(ell_i-ell_j) < 1.5*sqrt(alpha)*dx`，还要求在 corner reach 内、至少一个 face 的 free side，并做一层 stencil dilation。
- 对 active nodes 做 descending Jacobi update：`V_new = min(V_old, ell, S_h(V_old))`。
- 节点变化超过 `tol=1e-4` 时，重新激活它及 stencil neighbors。Obstacle interiors (`ell<=0`) 和 XY 外侧两层 nodes 冻结。
- `active_set warm start` 只利用旧 activity 调整 fresh seeds 的顺序，不直接继承旧 value cap。本图只有一个 snapshot，无旧窗口可 warm-start。
- 正常停止条件是 queue empty 或达到 sweep cap：Burger 2,000，forward-only QBot 8,000。**Queue empty 不等于全窗口 downward residual 已小于 tol。**

Burger 标准 window half-width 0.35 m，usable half-width 0.23 m；QBot 根据 positive speed floor 的 braking-distance heuristic 和 grouping 生成更大的窗口。它们是数值域选择，不是 stationary BRT 的严格影响半径。本次三个 QBot windows 的 half-width 为 3.36–3.52 m，usable half-width 为 2.40–2.56 m。

最终查询是 primitive margin 与各 local-window margin 的 minimum。`window_extension` 在 usable inset 外提供连续 query surrogate；它不是在那里继续解了 PDE。Gallery 已同步完成求解，**不存在 A2 的 asynchronous publication delay**，因此本次缺口不能归因于结果尚未发布。

## 4. 四个案例的受控检查

为检查“robot 面前”的差异，本次固定使用 gallery 的 `301 × 301` XY samples 和真实 initial heading/speed，取：

`physical_free & dot(xy-focus, start_xy-focus) >= 0`。

这是可复现的 **approach-side diagnostic mask**，不是安全判据，也不是重新定义正式 A1 benchmark。表中计数不与原 A1 汇总混加。除 QBot A04 的 1 个点外，本次这些 physical-reference miss points 都位于 initial grid 的 observed-FREE cells，但这不意味着未来轨迹可能遇到的整个 physical obstacle 已经被完整观测。

### 4.1 固定 method field，更换 numerical reference

| Case | Physical ref：M4 → M5 | Rectangle ref：M5 miss | Physical ref，XY 减半：M5 miss | Rectangle ref，XY 减半：M5 miss |
|---|---:|---:|---:|---:|
| Burger A09 | 478 → 196 | 37 | 189 | 74 |
| forward-only QBot A04 | 1591 → 378 | 0 | 367 | 148 |
| forward-only QBot A05 | 727 → 320 | 17 | 351 | 132 |
| forward-only QBot A06 | 651 → 102 | 8 | 147 | 151 |

“XY 减半”仅细化 reference：Burger 1 → 0.5 cm，QBot 8 → 4 cm；heading/speed nodes 不变。M4/M5 fields 保持原 gallery 数据。结果对 reference resolution 明显敏感，尤其是 rectangle terminal，因此不能把某个 coarse reference 下的 0 miss 当作精确性证明。Fine reference 也尚未被证明收敛。

### 4.2 继续迭代与扩大窗口

| Case | 初始最大 downward residual | Rescan 轮数 | 最终最大 residual | Physical miss：原 → reactivation → 大窗口 |
|---|---:|---:|---:|---:|
| Burger A09 | 0.00656655 | 22 | 0.00009992 | 196 → 196 → 196 |
| forward-only QBot A04 | 0.01462305 | 31 | 0.000099997 | 378 → 375 → 378 |
| forward-only QBot A05 | 0.01871134 | 200 | 0.00013357 | 320 → 320 → 320 |
| forward-only QBot A06 | 0.01241988 | 200 | 0.00015801 | 102 → 102 → 102 |

每轮扫描全部 unfrozen nodes，重新激活 `r_down > 1e-4` 的点。**A05/A06 在 200 轮预算结束时仍未完全达到 tol**，不能标为 residual-converged。Residual 使用 raw solver value units，不是米。这些 continuation 仍未显著减少 physical-reference 缺口。

扩大窗口时保持 spacing 和原 faces，将 half-width 增加 1 model unit：Burger 增加 0.1 m，QBot 增加 1.6 m。它没有消除四个案例的 physical-reference 缺口。Burger A09 对 coarse rectangle reference 的 miss 从 37 降到 19，说明窗口范围仍会影响局部数值结果；QBot 的全部 physical misses 本来就在 usable window 内。

### 4.3 Terminal encoding 和 local grid 的独立对照

| Case | 同一 detected rectangles：weighted-linear miss | signed-distance miss | 原 physical misses 同时被 rectangle-SDF reference 判负 |
|---|---:|---:|---:|
| Burger A09 | 37 | 246 | 82 / 196 |
| forward-only QBot A04 | 0 | 0 | 0 / 378 |
| forward-only QBot A05 | 17 | 73 | 29 / 320 |
| forward-only QBot A06 | 8 | 20 | 0 / 102 |

这里只改同一批 rectangles 的 terminal encoding，使用相同 coarse grid/horizon。Burger A09 的差别尤其明显。因此“physical reference 与 rectangle reference 的不同”包含 geometry 和 numerical encoding sensitivity，不能直接作为纯 geometry error 的测量。QBot A04/A06 的主要 physical misses 在 rectangle-SDF reference 中仍不为负，支持优先检查其 physical-vs-modeled collision geometry。

**QBot A04 local-grid pilot：** 将 local spacing 从 8 cm 改为 4 cm，保留同一物理窗口、heading/speed grid 和 frozen halo 的物理宽度，并按 `dt_new/dt_old` 缩放 tol。对 4 cm rectangle reference，miss **148 → 23**；对 4 cm physical reference，miss **367 → 309**。这验证 local discretization 有实质影响，但该变体仍没有消除 physical-reference 差异，也未完成 full residual closure。它不是仅修改一个纯 spacing 参数的 benchmark；tol 和 halo layers 作了对应调整。

### 4.4 逐 case 读图

A 显示 physical C-space 与 detected rectangles；B 固定 M5，叠加 physical、weighted-linear rectangle 和 signed-distance rectangle references；C 只细化 physical reference。红点是本次 approach-side mask 中 reference 为负、M5 非负的 samples；黑色 x 是 initial position。图中的线均为当前数值结果，不代表 certified ground truth。

**Burger A09。** Physical-reference 缺口分布在 face/端部和 corner 邻域。196 个 coarse physical misses 中 101 个在 usable inset 外；增大窗口改善了部分 rectangle-reference 差异，却没有减少 physical miss。Residual completion 也未改变分类。Encoding 对照改变计数很明显，因此不能简单判为一个 corner seed 漏检或完全归因于 fitting。

![Burger A09 audit](../docs/figures/a1_audit/burger_A09.png)

[PNG](../docs/figures/a1_audit/burger_A09.png) · [SVG](../docs/figures/a1_audit/burger_A09.svg)

**forward-only QBot A04。** 主要缺口在 L 内侧的 BRT front，全部在 usable window 内。Coarse rectangle reference 下没有 miss，但 fine rectangle reference 下出现 148 个；local grid 加密后降到 23。Physical reference 的主要缺口对 padding、residual completion 和 reference XY refinement 均较稳定，仍需检查 terminal geometry coverage。

![forward-only QBot A04 audit](../docs/figures/a1_audit/qbot_forward_A04.png)

[PNG](../docs/figures/a1_audit/qbot_forward_A04.png) · [SVG](../docs/figures/a1_audit/qbot_forward_A04.svg)

**forward-only QBot A05。** 缺口包含两个 face/end 区域及 corner 附近；全部在 usable window 内。Residual reactivation 达到 200 轮预算后仍略超 tol，原 physical miss 数没有下降；扩大窗口也没有帮助。Rectangle reference 的 miss 同时依赖 encoding 和 resolution。不能把这个案例报告为“已经完全修复”。

![forward-only QBot A05 audit](../docs/figures/a1_audit/qbot_forward_A05.png)

[PNG](../docs/figures/a1_audit/qbot_forward_A05.png) · [SVG](../docs/figures/a1_audit/qbot_forward_A05.svg)

**forward-only QBot A06。** 主要缺口在一侧 face/end 附近，全部在 usable window 内。原 physical misses 与 weighted-linear / signed-distance rectangle-reference misses 不重合。扩大窗口和 residual reactivation 没有解决该缺口；后者 200 轮后也仍未完全满足 tol。应先检查对应 terminal geometry，再区分 reference 与 local discretization。

![forward-only QBot A06 audit](../docs/figures/a1_audit/qbot_forward_A06.png)

[PNG](../docs/figures/a1_audit/qbot_forward_A06.png) · [SVG](../docs/figures/a1_audit/qbot_forward_A06.svg)



## 5. 如何理解结果与下一步

必须拆开三件事：

1. **Geometry coverage**：detected rectangles 是否表达了相关 physical C-space collision set。Local PDE 只能根据输入 `ell` 传播，不能补出未包含在 terminal geometry 中的真实物体。即使完全解对 rectangle-scene BRT，也不自动得到 physical-obstacle BRT。
2. **Discrete local solver closure**：geometric seeds 与 threshold reactivation 是否遗漏了仍有较大 downward residual 的 nodes；fixed boundary 和 query inset 是否影响结果。本次确实发现 queue-empty 后 residual 未全部达标，应该改进停止诊断，但它不能单独解释这些 physical-reference 缺口。
3. **Reference reliability**：full-grid reference 也是有限分辨率计算。XY refinement、heading/speed refinement、domain/horizon 对齐，以及独立 solver cross-check 应分开验证。

当前优先顺序：**冻结四个 snapshot 的 detected rectangles，先隔离 local solver 的 seed/reactivation/stopping，再检查 boundary/query coverage 和 numerical resolution**。Geometry coverage 的差别保留为诊断背景，暂不优先优化 detection。把 residual completion 做成明确的 offline validation gate，并在相同 geometry 上比较匹配的 numerical problems；是否放到 online solver，要单独测时。具体验收顺序见 [46 §13](46_candidate_windows.md)。

这里不把 `epsilon` 当成已经解决问题的办法，也不把 enlargement 或 `max_sweeps` 增加作为通用修复。局部 PDE 在其 modeled geometry 上的误差，与 modeled geometry 本身漏掉 physical collision set，需要分别处理。

## 6. 复现与文件

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache XDG_CACHE_HOME=/private/tmp/rsp-font-cache

# 前提：已按 gallery 文档生成全部 fields
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_audit --workers 2
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_sensitivity --workers 2
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_audit --sdf-only --workers 1
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_local_resolution
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_audit_plot
```

[Baseline audit](../nav_core/benchmarks/results/experiment_a/a1_audit.json) · [Encoding control](../nav_core/benchmarks/results/experiment_a/a1_encoding.json) · [Local-grid pilot](../nav_core/benchmarks/results/experiment_a/a1_local_resolution.json) · [Input/source hashes](../nav_core/benchmarks/results/experiment_a/a1_audit_provenance.json) · [Sensitivity records](../nav_core/benchmarks/results/experiment_a/a1_sensitivity.json) · [完整四图图集](experiment_a1_gallery.md) · [Local-update theorem 与停止规则](44_local_update_convergence.md)

数组分别保存到 `nav_core/outputs/experiment_a1_audit/` 和 `nav_core/outputs/experiment_a1_sensitivity/`。本次改变的是诊断脚本与文档；未修改 runtime local solver、fitting defaults 或已冻结结果。


<a id="burger-a15-audit"></a>

## 7. Burger A15：通道是否真的被堵住？

A15 暴露了 **frontier、fitting conservativeness 和 local-grid numerical conservativeness** 三个不同问题，不能归为一个原因。

### 7.1 Initial scan 的两处 narrowing

真实两面墙之间的净宽为 **0.342 m**；减去 robot diameter `2 × 0.124 m`，robot-center 可用的 C-space corridor 宽度为 **0.094 m**。沿初始 heading 直行 1.6 m 的 physical clearance 最小约 **4.36 cm**，因此真实场景确实可通过。

为量宽，定义 `s` 沿通道中心线、原点在 corridor center；`r` 为横向偏移。这是诊断坐标，不替换 gallery 的 world coordinates。

- **入口 fitting：** 初始 detected rectangles 在 `s∈[-0.611,-0.574] m` 直接侵入通道中线。这已经发生在 terminal geometry 阶段。Obstacle-only primitive field 的中线负值区间为 `[-0.640,-0.574] m`，local update 扩为 `[-0.656,-0.574] m`。
- **Observation frontier：** `s∈[-0.314,-0.243] m` 的第二处负值区间来自 frontier contribution。去掉 frontier 后，这段 obstacle-only M5 margin 为正；M4/M5 在这段相同。当前 `unknown=occupied` 是通过 frontier primitives 表达边界，不是给所有 unknown cells 的 field 直接赋负值。
- **初始图并非完全封死：** 在 `r∈[-0.0469,0.0469] m` 的 101 个横向 samples 上，未发现整个截面均非正；从 `s=-0.6` 到 `s=0.5` 的 sampled positive XY region 仍连通。这不保证该 estimated state-space field 中有可执行路径，但说明不能仅凭粗线条判定完全闭合。

沿真实几何已经检查过的直线路径，在前进 0.2 m、0.4 m 位置追加 scan，frontier 中线负值区间分别移动到 `[-0.111,-0.040] m`、`[0.092,0.165] m`。这是主动收集 observation 的离线诊断，不是 controller 成功运行的结果。

![Burger A15 initial snapshot attribution](../docs/figures/a1_audit/burger_A15_corridor.png)

### 7.2 后续 snapshot 确实出现 M5 artificial closure

追加 **+0.2 m scan** 后，detected rectangles 已不占据中心线，M4 的 positive slice 仍连通；M5 却在 `s∈[-0.644,-0.301] m` 让整个采样横截面非正。移除 frontier 后仍然如此。Fresh solve 与复用窗口的结果在该诊断 grid 上完全一致，排除了旧窗口复用是这个 snapshot 的原因。

+0.4 m snapshot 的 fresh/reused fields 存在差别，但两者都保留这类入口封闭，因此不能把全部问题推给缓存。

进一步选择中心线 `s=-0.45 m`、实际 initial heading `14.892°` 的 state。Baseline obstacle-only M5 margin 为 **−0.001408 m**。但存在一个明确的 admissible witness：

1. `v=0.1 m/s, omega=0`，直行 1.1 m；
2. 然后保持 `omega=1 rad/s`，以 `R=0.1 m` 持续转圈。

完整 physical scene 包含 room walls。直线和圆弧都使用解析轨迹，并用 signed-distance 的 1-Lipschitz 性质将密集采样 clearance 转成连续路径下界：**约 0.03259 m > 0**。此外，从该 state 沿同一方向的无限射线，与该 snapshot 所有 detected obstacle rectangles 的解析 slab-intersection 检查均无相交。

因此，这个 state 的负值不能解释为“真实 dynamics 下确实不可避碰”。它是当前 frozen-geometry 数值估计的 **false positive / extra conservativeness**；不是只能依赖另一份 numerical reference 才能观察到的差异。

### 7.3 固定 geometry 的 local-grid sensitivity

以下均为 +0.2 m snapshot 的 fresh solve，保持 initial heading、geometry 和其余配置；去掉 frontier contribution 来隔离 local solver。Refinement 保留当前 tol/sweep cap，因此是敏感性检查，不是严格的 convergence study。

| Local grid | 整个横截面非正的 `s` 范围 | `s=-0.45 m` 的 obstacle-only M5 margin |
|---|---|---:|
| XY 1 cm，30 headings（12°） | `[-0.644,-0.301] m` | −0.001408 m |
| XY 1 cm，60 headings（6°） | `[-0.493,-0.366] m` | −0.000279 m |
| XY 1 cm，120 headings（3°） | 未发现 | +0.000136 m |
| XY 0.5 cm，30 headings（12°） | 未发现 | +0.000055 m |
| XY 0.5 cm，120 headings（3°） | 未发现 | +0.001903 m |

Burger 的导出 primitive table 本来有 **60 个 heading nodes**，当前 local update 默认降到 **30 个**。窄通道的可行 heading band 可能比 12° 更窄，heading/XY numerical dissipation 与插值可以抹掉正值通路。两种 refinement 都改善结果，不能只归因于某一个维度。较小正 margin 也不能作为整个 field 的安全保证。

![Burger A15 feasible witness and resolution sensitivity](../docs/figures/a1_audit/burger_A15_resolution.png)

这使 A15 适合作为 **已知 feasible witness 的 false-positive regression case**。后续应同时检查危险区域漏判和可行通路被错误封闭；仅要求 updated BRT 更大不足以评价方法。这里直接增加 epsilon 会进一步扩大 negative set，不能处理这个问题。本次不修改 runtime defaults。

[Corridor diagnostics](../nav_core/benchmarks/results/experiment_a/a15_corridor.json) · [Grid variants and witness](../nav_core/benchmarks/results/experiment_a/a15_resolution.json)

```bash
# 在上面的 nav_core 环境中
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a15_corridor
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a15_resolution
```

## 8. 为什么 forward-only QBot 更敏感？是多一维导致的吗？

多出的 speed state 会影响计算和 numerical error，但不能把当前差异直接归因于维度。两种 robot 的 dynamics、尺寸、sensing、geometry fitting 和物理网格精度也不同。

| Setting | Burger | forward-only QBot |
|---|---:|---:|
| State | `(x,y,theta)` | `(x,y,theta,v)`；PDE order 为 `(x,y,v,theta)` |
| Speed | 固定 0.1 m/s | 0.1–0.8 m/s |
| `omega_max` | 1 rad/s | 0.5 rad/s |
| Instantaneous minimum turning radius `v/omega_max` | 0.1 m | 0.2–1.6 m |
| Footprint radius | 0.124 m | 0.285 m |
| Map resolution / fitting tolerance | 2 cm / 3 cm | 4 cm / 6 cm |
| Local/reference XY spacing | 1 cm | 8 cm |
| Local heading nodes | 30 | 30 |
| Local speed nodes | 不需要 | 11；物理 spacing 0.07 m/s |
| A15 physical C-space width / XY spacing | 9.4 cm / 1 cm ≈ 9.4 cells | 19 cm / 8 cm ≈ 2.4 cells |

4D 不等于独立求解 11 份 3D BRT。Hamiltonian 中有 `a * partial_v V`，相邻 speed slices 相互耦合，且 `v` 同时影响 XY transport；speed bounds 还需要边界处理。Global CFL 也增加 `a_max / delta_v` 项：

`dt <= CFL / (v_max/dx + v_max/dy + a_max/dv + omega_max/dtheta)`。

相同 XY/heading grid 下，11 个 speed nodes 先增加约 11 倍节点数，再叠加 time-step、active propagation 和窗口尺寸的变化。以上一轮实际窗口为例，Burger A09 是 `71×71×30 = 151,230` nodes，QBot A04 是 `89×89×11×30 = 2,613,930` nodes，约 **17.3 倍**；这不是普遍的运行时间比例。

在理论上，只要同样满足 operator、initializer、seed coverage、reactivation 和 boundary 条件，local-update 收敛论证并不因为 state dimension 从 3 变 4 就失效。**2D primitive 指的是障碍物几何复用；value/PDE 仍是 full-state 3D/4D 问题。**

当前不能根据图中观感认定 QBot 的问题数“多很多”。按相同 approach-side mask、只要求至少出现一个 physical-reference miss 的宽松口径，Burger 为 13/16，QBot 为 14/16；这个口径包含近零符号差异、未观测 geometry 等，也不统计 A15 这类 extra conservativeness，不能当成性能排名或维度因果实验。[逐 case 数字](../nav_core/benchmarks/results/experiment_a/a1_dynamics_context.json)。

现有证据支持优先检查 **narrow-passage resolution、speed/heading resolution、geometry fitting 和 residual stopping**。应先在固定 snapshot 上完成这些受控比较，再决定配置，不能只靠改变 dynamics 或扩大 unsafe set 来得到更好看的结果。
