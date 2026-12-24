# 47 Deployment correctness：从理论条件到 online 实现

更新：2026-12-22。

**P1 后续进展：** [48](48_stopping_reactivation.md) 已实现 residual-checked stopping / reactivation。下方 P0-only residual 表是历史阶段；四个 windows 目前已达到所列 residual tolerance，但 physical-reference misses 仍存在。两个阶段分开记录。

本篇记录五个问题的证据、第一项 runtime 修复及后续验收标准。这里的 **primitive = V₀**；`U_raw = min_i V_i` 是 placement / interpolation 后在当前 window 查询的组合场；`ell = min_i ell_i` 是同一组 placed rectangles 的 terminal field；`J` 是指定 grid、operator、boundary 下，从 `ell` 完整迭代得到的 stationary limit。它不是未经误差分析的 continuous physical-world ground truth。

## 1. 五个问题的判断

| 问题 | 当前判断 | 状态 |
|---|---|---|
| Primitive union 出现正值，违反初始化条件 | **正值本身正常；`U_raw > ell` 才违反上界。** 已发现 `ell<=0` 时仍有正值，而且这些 nodes 被 frozen | P0 已修初始化，完成四例及 A15 regression；下界仍未证明 |
| Window 没有覆盖全部所需 update area | **没有完整 coverage 保证**。但 A04/A05/A06 已检查的 physical-reference misses 都在 usable window 内，不能全部归因于窗口太小 | P1：固定 geometry 后验证 operator / residual / boundary / resolution |
| Unknown frontier 堵住通道 | A15 的一段负值确实来自 frontier；另一段来自 fitting；后续 snapshot 的 M5 closure 在移除 frontier 后仍存在 | P2：做隔离对照，暂不凭 A15 修改全局 default |
| Detection 会突变；不变 obstacle 是否还会计算 | Fitting / split / merge 可以改变 geometry；没有“fully detected 后永久冻结”机制。满足 cache reuse 条件时不重求 PDE，但 detection 仍运行 | P3：geometry revision、复用和 publication 一致性 |
| Detection / primitive placement 覆盖所有 detected obstacles | 当前没有这样的 end-to-end guarantee；局部 contour support 不等于有限 rectangles union 的完整包含关系 | P4：明确 coverage target，再比较 boundary 数量与成本 |

这些问题说明 **条件定理和当前部署实现之间还有缺口**。不能从“理论在假设下正确”推出当前 M5 满足这些假设，也不能从一次修复推出整个 navigation 已有 safety guarantee。

## 2. P0：修复 initializer 与 terminal 的不相容

### 2.1 正值与 ordering 是两回事

例如某个 free state 上 `J=-0.1, U_raw=0.1, ell=0.2`，虽然 `U_raw>0`，仍满足 `J<=U_raw<=ell`。这正是 local update 可能需要向下传播的情况。相反，`ell=-0.01, U_raw=0.002` 就违反上界，不能以“primitive 已收敛”为理由忽略它。

理论充分条件及证明见 [13 §13.4](13_online_local_update.md) 与 [46 §17](46_candidate_windows.md)。离线 table 收敛，并不自动保留 rotation / transfer / interpolation 后的 ordering。尤其当 terminal 是直接计算，而 primitive 是有限 grid 上的插值，两者可能不一致。

旧 `solve_window` 先查询 `U_raw`，随后将 `ell<=0` 的 nodes 冻结在这个值。这样一个最初为正的 obstacle node 永远不会被 active queue 修正；增加 sweep cap、扩大 seeds 或等待 asynchronous publication 都不能修正这个 frozen node。

### 2.2 当前代码改了什么

在 [`fast_brt.corner.solve_window`](../fast-brt/fast_brt/corner.py) 计算 `ell` 后、创建 frozen values 和 4D derivative bounds 前，执行：

```python
# active_set / cold: U is the fresh primitive union.
# legacy value mode: the historical-value cap has already been applied.
np.minimum(U, ell, out=U)  # W0 = min(U, ell)
```

`active_set` 仍只借用旧 active mask 的优先顺序，`cold` 不使用历史，legacy `value` 仍会先取旧场的 min。terminal cap 适用于三者以及 NumPy / Numba / packed backends。本次没有增加 epsilon，没有修改 candidate、grid、window size、unknown policy、MPPI 或 asynchronous scheduling。

这个操作保证 **当前 window native grid 的 `W0<=ell`**；后续 descending update 保留此上界。若原来已有 `J<=U` 且 `J<=ell`，则也保留 `J<=W0`。但它不能恢复已经低于 `J` 的 initializer，不能证明 frozen obstacle interior 的数值就是正确 stationary value，也不保证 query extension、未计算区域或 stale window 对新 geometry 同样成立。

### 2.3 四个真实 snapshots 的 paired regression

固定原 detection、geometry、grid、seeds、tolerance 和 sweep cap，重求四个 local windows；reference 和原图集 arrays 保持不变。完整记录见 [a1_terminal_cap.json](../nav_core/benchmarks/results/experiment_a/a1_terminal_cap.json)。

| Case | 原始 `count(U_raw-ell>1e-4)` | Frozen obstacle 上的正值 nodes，前 → 后 | Physical-reference `miss`，前 → 后 | `extra`，前 → 后 |
|---|---:|---:|---:|---:|
| Burger A09 | 1,911 | **31 → 0** | 196 → 193 | 2,583 → 2,583 |
| forward-only QBot A04 | 82,533 | **483 → 0** | 378 → 371 | 7,532 → 7,544 |
| forward-only QBot A05 | 70,714 | 0 → 0 | 320 → 319 | 3,157 → 3,159 |
| forward-only QBot A06 | 76,298 | **135 → 0** | 102 → 102 | 5,265 → 5,265 |

四例 `count(W0>ell)` 均为 **0**；对旧 suspect nodes 的最终 scene queries 也没有残留严格正值（含 `>1e-10` 检查）。表的 frozen count 在完整 PDE state grid 上统计，不能与右侧 heading/speed slice 的 miss 相加。

右侧是 **离散 state samples 的符号不一致数量**：

```text
miss  = count(mask AND V_method >= 0 AND V_reference < 0)
extra = count(mask AND V_method < 0 AND V_reference >= 0)
mask  = physical C-space clearance > 0 AND approach side
```

`approach side` 用 `dot(xy-focus, initial_xy-focus)>=0` 定义；samples 使用各 case 的 initial heading / speed。Reference 是已归档的 physical-obstacle numerical field，**不是解析解或已认证 ground truth**。这些是 detected-geometry diagnostics，不能替换原 ideal A1 的汇总数字，也不是 closed-loop collision 数量。

修复后 miss 仍明显存在，因此 P0 是必要的局部逻辑修复，不是完整解释。有限 active queue、tolerance 和由初始化计算的 4D bounds 也意味着两次最终场并非必然逐点下降；JSON 同时记录了 window increases / decreases，不能把 terminal cap 描述成“所有最终值仅向下平移”。本轮三个 QBot 的 fixed bounds 前后相同，因此不能把这些案例的差别归因于 bounds 改变。

### 2.4 A15 negative control：避免只看 BRT 是否扩大

Burger A15 追加 `+0.2 m` scan 后，在完全相同的 default grid 上做 obstacle-only query：

| 量 | 原归档 | terminal cap 后 |
|---|---:|---:|
| `s=-0.45 m` 中线 state margin | −0.001408 m | −0.001425 m |
| 采样横截面全非正的 `s` 区间 | `[-0.644,-0.301] m` | 同左 |
| 此类离散截面数量 | 344 | 344 |

这个 state 已有 admissible straight-then-loiter witness，continuous clearance lower bound 约 **0.03259 m**。原 witness 和 grid refinement 见 [45 §7](45_a1_reference_audit.md)。因此 P0 没有解决这个 false positive，甚至局部 margin 略微变负。之后同时检查 **miss 和已知 feasible witness**，不能只以扩大 negative set 作为成功。

## 3. P1：分清 window coverage 与窗内数值问题

当前 candidate 是几何启发式：相近 face segments 生成 pairs，再 grouping 成 windows；seed 位于 corner reach 内、至少一张 face 的 free side，并处于 terminal switching band。Seed broadcast 到 heading / speed 后膨胀一层。`reach` 是初始激活范围，不是传播的硬截止；但 outer XY layers 和 obstacle interiors 被 frozen。完整例子见 [46](46_candidate_windows.md)。

当前仍缺少三个证据：所有需要修正的 interactions 都产生 candidate；每个必要 residual component 都被激活或重新激活；固定 window boundary 不会污染所需查询区域。`stats.converged` 当前表示 active queue 停止，不等于全域 residual 验证通过。

**P0 后已完成第一项 P1 检查：** 用独立 NumPy stencil 扫描 whole-window unfrozen nodes，保留该次 solve 的 4D fixed bounds，计算 `r=W-min(W,ell,S_h(W))`。四例都返回 `converged=True`，但仍有：

| Case | `count(r>1e-4)`，修复前 → 后 | 修复后 `max(r)`，raw value units |
|---|---:|---:|
| Burger A09 | 1,126 → **1,118** | 0.006567 |
| forward-only QBot A04 | 44,671 → **41,962** | 0.009180 |
| forward-only QBot A05 | 42,127 → **44,445** | 0.007632 |
| forward-only QBot A06 | 41,044 → **47,005** | 0.012420 |

该 residual 包含一步 pseudo-time increment，**不是米、`residual/dt` 或距离正确 BRT 的 value error**；冻结的 obstacle/outer nodes 不计入此表，其 terminal consistency 已在 P0 单独检查。正 residual 确认 queue completion 还没有提供全窗 fixed-point 条件，但尚不能据此解释所有 physical-reference misses。因此 P1 优先验证 stopping / reactivation，再评估 window size。

已有 counterchecks 不能忽略：

- QBot A04/A05/A06 的已检查 physical-reference misses 都在 usable inset **以内**；half-width 增加 `1 model unit = 1.6 m` 没有减少它们。Burger A09 增加 `0.1 m` 也未减少 physical-reference miss，但 same-rectangle miss 从 37 降为 19。
- 原场上额外 residual reactivation 对四例 physical miss 影响很小：`196→196, 378→375, 320→320, 102→102`。不能把“扩大 active set”当成已验证解法。
- A15 加密 XY 或 heading grid 会改善封闭；默认 Burger local solver 仅 30 headings，而 primitive table 有 60。QBot 的 physical XY spacing 更粗，speed 与 spatial/heading transport 耦合，不能视作独立的 3D slices。

**下一步固定顺序：** 在上述 residual 检查基础上，对齐同一 rectangle terminal、grid、numerical operator（含 4D fixed bounds）和 boundary 的 full-update reference；然后分别改变 seeds、reactivation、domain/padding 与 grid resolution。比较 `value error / miss / extra / witness margin / time / node count`。先隔离离散求解误差，再比较 physical-obstacle reference，避免把 geometry error 误判为 solver error。

**验收：** 对所选固定离散问题说明 residual 和 boundary 条件是否满足，剩余不同来自哪一层；保留 A15 feasible witness。若只有有限 tolerance 的实验 agreement，就如实报告，不称为全局 convergence 或 continuous safety proof。原 expanded-window / refinement 数据是 P0 前实验，后续需在新 initializer 下复核。

## 4. P2：unknown frontier policy 的决策方式

`unknown=occupied` 当前通过 **frontier primitives** 表达未知边界，不是把所有 unknown state values 直接设为负；`corner_frontier=False` 时，frontier 不进入 local PDE 的 pair / terminal，但目前 grouping 在移除它们之前进行，仍可能改变 window center/size。

A15 初始 scan 中，frontier 单独产生 `s∈[-0.314,-0.243] m` 的负值带；移除它有改善。入口处另有 fitting rectangles 侵入中线；追加 scan 后还有 **无 frontier 也存在的 M5 closure**，见 §2.4。因此不能推断改成 unknown-free 就解决 A15。

先做两个不同对照：固定 detected rectangles/windows，只消去 query 中的 frontier contribution，以隔离 attribution；再用完全相同 scans、seeds 和 controller 运行真正的 `unknown=free` pipeline，允许其 grouping 相应改变。选择 A15 narrow passage 和 forward-only blind-corner cases，记录 false blockage、miss、physical collision、intervention、deadline 和 solve cost。是否改 default 由配对证据决定。

`unknown=free` 的准确含义是 **不对未观测区域施加 obstacle constraint**，不是证明那里没有障碍物。对于不能停车的 dynamics，sensing range、遮挡、速度和更新延迟必须一起评估。当前保留原 default，未添加新的 planner 设置。

## 5. P3：geometry 更新与复用，不等于每帧重求 PDE

当前 [`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) 每周期从累积 map 提取 geometry，并调用 [`ObstacleTracker.update`](../nav_core/nav_core/mapping/tracking.py)。Tracker 保持 IDs、用 tolerance 报告 events，但返回的是本次重新拟合的 faces；**没有 `updated` event 不等于 geometry 完全没变**。

当分类 map 和 fitting settings 完全不变时，确定性的 obstacle extraction 不应仅因 robot pose 改变而改变 physical obstacle faces。但 robot 选择的邻近 windows 可以改变，新增 observation 也会改变 frontier / fitting。Map 的 hit/pass ratio 判定不是 occupied-only 单调增长；静态 physical obstacle 不等于估计 occupancy 或 fitted rectangles 必然嵌套增长。新点引发 split / merge、short-face removal、junction 重算时，`ell` 和 `U_raw` 可以跳变。

当前 cache 匹配 window center，再比较 window 内 clipped face segments 的双向采样距离，默认 `corner_reuse=1.5 map cells`。满足条件且已有结果时会复用，不重求 PDE；不满足时重新排队，等待期间可能继续查询旧 window。移出附近 slot 集合后再返回，即使 obstacle 未变也可能重算。它不是永久的每 obstacle cache，也不是 full rectangle terminal 的等价性检查。

**待实施：** 先给同一 map 的重复查询建立“geometry 完全相同、无额外 solve”的 regression；然后引入包含 rectangle dimensions / normals、grid、dynamics/operator settings 的 geometry revision，区分 identical、approximate reuse、stale 和 pending。Publication 必须核对 result revision 与当前 geometry 的相容性；对同一组固定 probe states 记录 `Δell / ΔU / Δh`，再考虑 hysteresis，不能只 suppress tracker events。

**验收：** exact-repeat、轻微 contour growth、split/merge、window 离开后返回、计算中 geometry 改变等序列都有可解释的 request/reuse/publication 日志。不能通过冻结尚未观察完整的障碍物来减少更新次数。

## 6. P4：明确 coverage 对象，再选择 boundary 数量

必须区分 LiDAR hits、observed occupied cells、physical obstacles、footprint-inflated C-space set、fitted faces、placed rectangles，以及动态 BRT。当前 [`_run_faces` / `extract_obstacles`](../nav_core/nav_core/mapping/obstacles.py) 的 support shift 可以约束分配给该 face 的 contour samples；但 finite endpoints、minimum length、连接处和 inward rectangle thickness 仍需检查。**一侧 support line 包住 samples，不等于有限 rectangles union 包住完整 occupied-cell footprint expansion。**

Coverage benchmark 的第一层 target 定义为 `O_known ⊕ robot_disk`，其中 `O_known` 是已观测为 occupied 的完整 cells union；另外保留 simulator physical geometry 作误差诊断。不能把有限 LiDAR scans 声称为任意位置的完整 physical obstacle coverage。

在固定 A1 snapshots 和 sequential scans 上，联合记录 uncovered area / maximum gap、overcoverage、feasible connectivity、face count、candidate/window count、PDE nodes/time、`miss/extra` 和 revision jumps。之后比较 fitting tolerance、short-face support 与 boundary 简化，不只追求更少 faces。

若目标是对 represented geometry 的 **所有位置** 证明 coverage，需要检查集合包含关系（例如保守 polygon/cell cover，或带误差界的距离证书）；仅增加 grid samples 得到的是 empirical benchmark。Coverage 成立也只解决 geometry 这一层，不能代替 `J<=W0`、local-update equivalence 或 sampled-data HJ-CBF 的证明。

## 7. 复现与当前验证范围

新增诊断脚本 [`a1_terminal_cap.py`](../nav_core/benchmarks/a1_terminal_cap.py) 需要本机已保存的 `nav_core/outputs/experiment_a1_audit/` 和 `experiment_a1_overlay/` arrays，以及已安装的 Burger / forward-only QBot primitives。它先逐点核对重建的 raw initializer / terminal 和原 archive，然后只重求新的 local windows；输入/源码 SHA256 写进结果，运行前后核对历史 arrays 未改变。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_terminal_cap

PYTHONPATH=.:../fast-brt NAV_CORE_REQUIRE_V0=1 NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m pytest -q \
  tests/test_safety.py tests/test_warm_start.py tests/test_forward_study.py \
  tests/test_window_boundary.py tests/test_primitive_extension.py

cd ../fast-brt
PYTHONPATH=. NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m pytest --noconftest -q \
  tests/test_corner.py tests/test_corner_packed.py tests/test_query.py
```

验证结果：**51 个 navigation tests passed；59 个 fast-brt tests passed，4 个 ODP reference tests skipped**。新增 parametrized regression 覆盖 3D/4D、NumPy/Numba/packed、cold/active_set/value，包括零次 sweep 下也必须成立的 terminal cap、冻结节点与已相容输入不变。

图集、原 ideal A1 和 A2 仍是修复前的归档结果，本次没有重跑完整 benchmark 或更新 Overleaf figures。新 arrays 位于 `outputs/experiment_a1_terminal_cap/`，新 JSON 单独保存；在完成 P1 前不把历史 navigation outcomes 标成修复后的表现。
