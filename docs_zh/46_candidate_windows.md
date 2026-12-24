# Candidate corners 与 local windows：当前实现逐步说明

更新：2026-12-22

**Runtime 后续进展：** 初始化已改为在 frozen nodes 和 4D bounds 之前执行 `W0=min(U_raw,ell)`。下方 worked arrays 和配图保留修复前数值，包括 §17.2 的正值 frozen nodes。修复、配对 regression 与剩余 correctness 计划见 [47](47_deployment_correctness.md)。

**Stopping 后续进展：** [48](48_stopping_reactivation.md) 已替换下方归档例子的 queue-only completion rule。当前 `converged=True` 必须通过 whole-window unfrozen residual 检查，遗漏 nodes 在同一总 budget 下重新激活；它不认证 window boundary 或 value error。

本篇固定 detection 的输出，专门回答 **local update 在哪里启动、更新哪些 states、何时停止、在哪里使用，以及为什么仍可能没有覆盖 reference-negative states**。它记录当前实现，不把窗口/seed heuristics 写成已经满足理论充分条件。理论条件见 [13](13_online_local_update.md)，已有数值审计见 [45](45_a1_reference_audit.md)。§14–17 新增实际例子、配图、前三轮 Jacobi replay 与 initialization 检查；没有改变 runtime defaults 或重跑完整 benchmark。

**建议先按例子读，再查参数表：** [§14 Burger A09](#walkthrough-burger) → [§15 forward-only QBot A04](#walkthrough-qbot) → [§16 三种 dynamics 为什么不同](#walkthrough-dynamics) → [§17 理论与实现的潜在问题](#theory-gaps)。§1–13 保留为实现细节索引。

**配色与 A1 gallery 一致：** physical obstacles 深灰 `#45515c`；detected C-space boundaries / rectangle approximation 橙色 `#d56b1c`（填充透明度 0.18）；robot 红色 `#b7313c`；frontier 灰色 `#6d7781`。算法专用标记另用金色 candidate crosses、蓝灰 seed masks、深灰实线/虚线 window/inset；最终 correction footprint 用 gallery 的 method 紫色 `#8d329e` **虚线**，区别于 gallery 的 BRT zero-contour 实线。两份图共用 `a1_plot_style.py`，避免色值漂移。

## 1. 先统一计数与当前问题

原 A1 的 Burger **13,954 → 16**、forward-only QBot **3,083 → 27**，标注为：

**离散 state samples 的符号不一致数量（reference-negative / method-nonnegative 这一方向）**。

```text
miss = count(mask AND V_method >= 0 AND V_reference < 0)
extra = count(mask AND V_method < 0 AND V_reference >= 0)
```

一个 sample 是完整 state：Burger `(x,y,theta)`，forward-only QBot `(x,y,v,theta)`。这些 query samples 不必与 PDE 原生 grid nodes 重合，value 可以来自 interpolation。它们不是碰撞次数、独立场景数量、XY 面积或全部双向符号差异。`miss + extra` 才包括这两种方向。原 A1 的 mask、geometry、三个 heading slices 与 gallery 不同，不能把原数字标到 gallery 上当作其统计。

当前优先级是 **冻结 detected rectangles → 隔离 local execution / stopping / boundary / discretization 的影响**。Physical reference 仍保留为应用层诊断；检测拟合优化后置。同 geometry 的数值比较已经存在残余 miss，因此不能把剩余问题全部归因于 detection。

## 2. 从 detection 输出到 local update 的完整链路

```text
accumulated OccupancyGrid
  → detected C-space obstacle boundary
  → inward placed rectangles / primitive instances
  → append unknown-frontier primitives when unknown=occupied
  → face-pair distance test: candidate corners
  → group candidates into WindowSpecs
  → remove frontier pairs/faces from PDE problem
  → robot-distance gate; reuse / submit / publish
  → fresh U = min_i V_i, terminal ell = min_i ell_i
  → geometric seed band, broadcast over heading/speed
  → active-queue stationary PDE sweeps
  → retain usable inset; optional query extension
  → min(primitive margin, available window margins)
```

入口为 [`SceneFilter.scene`, `corner_windows`, `_solve_window`](../nav_core/nav_core/safety/scene.py)。A1/gallery 强制 fresh synchronous solve；A2 的 frozen manifest 使用 delayed FIFO。**A1 中看见的缺口不存在“异步结果尚未发布”的解释。**

`V_0` 是 offline primitive table；`V_i` 是 placement 后的 instance。Detection 已包含 footprint offset；PDE terminal 使用 placed rectangles，不再对每个 window 重做 footprint inflation。

## 3. Candidate corner 到底如何判断？

代码：[`face_segments`, `_segment_distance`, `find_corners`, `corner_concave`](../fast-brt/fast_brt/corner.py)。

每个 rectangle 用 `(center c, half_len h_l, half_wid h_w, beta)` 表示。令

```text
t = (cos(beta), sin(beta))
n = (-sin(beta), cos(beta))              # free-facing normal
front = c + h_w*n
segment = [front - h_l*t, front + h_l*t]
```

遍历所有 `i < j`，计算两个 free-facing **segments** 的最短 Euclidean distance：

- 非平行且相交：distance 为 0，candidate position 是交点。
- 否则检查双方 endpoints 到另一 segment 的投影，取最近的一对；candidate position 是两最近点的中点。
- `distance <= gap` 就保留 `(point, i, j)`，默认 `gap=0.3 model length units`。

所以 endpoint 接触、交叉、靠近的平行 faces、convex 外角都可能产生 candidate。**此处没有检查 `V_i` 是否真的发生 competing controls，也没有比较 full-grid BRT 或计算 PDE residual。Candidate 是几何预筛选，不是 leakage 已被证实。** 反过来，当前规则也没有证明所有 leakage 都能被这个距离阈值捕获。

| 参数                    |  Burger | forward-only QBot |
| ----------------------- | ------: | ----------------: |
| 1 model length unit     |   0.1 m |             1.6 m |
| `gap=0.3`             |  0.03 m |            0.48 m |
| frozen`corner_convex` | `all` |           `all` |

可选 `corner_convex=skip` 会只保留 `corner_concave=True`：某条 face 上离 candidate 超过该 face 长度 1/4 的 endpoint，位于另一 face 的 free side，法向投影超过 `1e-3*length`。这是另一个几何 heuristic。`last` 只配合 priority queue 把 convex windows 往后排；当前 A1/A2 没用它。

## 4. Candidate 如何合并成 windows？

先设 base half-width `h0=reach_size+extra`、base usable half-width `r0=h0-edge`。XY window 始终与 **world axes 对齐**，不跟 obstacle rotation 旋转。

**Burger：`cover` grouping。** 按 candidate 遍历顺序，加入第一个满足 `norm(point-group_center)<=r0/2` 的 group；group center 更新为全部成员的平均值。不满足就新建 group。Half-width 固定为 `h0`。这是顺序相关的 greedy grouping；center 后移后没有重新证明每个旧成员仍满足最初的距离条件。

**QBot：`cost` grouping。** 初始每 candidate 一个 group。设 group candidate bounding box 为 `[lo,hi]`：

```text
center = (lo+hi)/2
h = max(h0, max(hi-lo)/2 + r0/2 + edge)
cost(h) = (2*ceil(h/dx - 1e-9)+1)^2
```

每次选择 `cost(A)+cost(B)-cost(A∪B)` 最大且为正的合并，并要求 `h(A∪B)<=max_half`；默认 `max_half=2*h0`。没有正收益就停止。这只优化 XY node 数的代理指标，**不是通过 residual 或 safety importance 决定合并**。相同 dynamics 的 theta/speed 维数相同，因此在 cost 中省去这两个固定乘数。

`WindowGrid.around` 把 half-width 向上取整到 `dx` 的倍数：`cells=ceil(h/dx-1e-9)`、`n_xy=2*cells+1`。Center 不 snap 到全局 grid，因此相邻 observation 重建的 windows 可以有不同 grid phase。

Window 的 PDE faces 不限于触发 pair：rectangle 满足

```text
max(abs(rect_center-window_center)) <= h + hypot(half_len,half_wid)
```

就加入 `spec.faces`。这是宽松的 bounding-circle 筛选，可能加入并不实际相交的 rectangle。**其他 nearby faces 参与 `ell` 和 `U`，但只有 `spec.pairs` 参与 geometric seeds。**

当前实际顺序是 **先用所有 faces（含 frontier）构造/group windows，再删除 frontier pairs/faces**。因此即使 `corner_frontier=False`，frontier 仍可能影响 group center/大小；若删除后没有 obstacle–obstacle pair，整窗跳过。文中记录这一实现细节，不声称它已经被证明是某个 miss 的原因。

## 5. 三种不同的“半径”，不要混在一起

| 设置                              | Burger                        | forward-only QBot                                                 |
| --------------------------------- | ----------------------------- | ----------------------------------------------------------------- |
| XY spacing`dx`                  | 0.1 model = 1 cm              | 0.05 model = 8 cm                                                 |
| `reach_size`：window sizing     | `v0.reach=2` model = 0.20 m | positive-speed-floor braking heuristic，当前为 0.8 model = 1.28 m |
| `extra`                         | 1.5 model = 0.15 m            | 0.8 model = 1.28 m                                                |
| base half-width`h0`             | 0.35 m                        | 2.56 m，cost grouping 可再放大                                    |
| query inset`edge`               | 1.2 model = 0.12 m            | 0.6 model = 0.96 m                                                |
| base usable half-width`h0-edge` | 0.23 m                        | 1.60 m                                                            |
| `reach_seed`：seed XY circle    | `v0.reach` = 0.20 m         | **`v0.reach` = 2.56 m**，不是 1.36 m                      |
| heading nodes                     | 30，12° spacing              | 30，12° spacing                                                  |
| speed nodes                       | 无                            | 11，physical spacing 0.07 m/s                                     |

Forward-only 的 window sizing 在 `forward_reach` 中计算（全部 model units）：

```text
t_brake = min(T, (v_max-v_min)/a_max)
D = v_max*t_brake - 0.5*a_max*t_brake^2 + v_min*(T-t_brake)
reach_size = ceil(1.5*D/dx - 1e-9)*dx
```

本次已读取安装的 forward-only primitive table，确认 `T=1.6`、`v_min=.125`、`v_max=1`、`a_max=1.25`，得到 `D=.50625`、`1.5D=.759375`，向上取整为 **0.8 model = 1.28 m**。对应的 **base half-width 为 2.56 m，base usable half-width 为 1.60 m**。第 11 节另列 grouping 后已保存 windows 的真实尺寸。

`reach_size` 只决定初始数值域，并不是 stationary BRT 的严格影响半径。Forward-only `_solve_window` 特意把 `reach_seed` 覆盖到完整 `v0.reach`，避免把 braking sizing radius 错当成 seed coverage。**Seeds 不是最终允许更新的区域**：后续 activity 可以向 window 内任何非冻结节点传播。

## 6. 何时真的提交、复用、发布？

`SceneFilter.corner_windows` 的 gate 是

```text
max(abs(window_center-robot_xy)) <= v0.reach + window_half
```

它使用整窗 half-width，是 L-infinity 距离 gate，不是 time-to-collision 测试。未满足就跳过。

每个当前 spec 寻找最近且尚未分配的旧 slot；center 的 L-infinity 距离不能超过 `(half-edge)/2`。随后：

1. 用 Liang–Barsky 把相关 free-facing segments clip 到当前 XY square。
2. 新旧 clipped segment sets 每 `corner_reuse/2` 采样一次，双向检查 sample 到另一组 segments 的最近距离是否都 `<=corner_reuse`。
3. 满足则复用旧 window；否则提交 fresh solve。默认 `corner_reuse=1.5 map cells`，Burger 3 cm / QBot 6 cm。这是 sampled Hausdorff-like 检查，**没有比较完整 rectangle terminal、face normals 或新旧 value error**。
4. 有正在运行的 job 时通常等它完成；priority/deadline 的 waiting job 可被最新 geometry 替换。等待期间使用旧 window，没有旧 window 就只有 primitive union。

`sync` 阻塞求解并立即可用；`delayed` 先实际计算，再按 measured/model service time 在 simulation clock 中延迟发布；`thread` 使用一个 background worker。Frozen A2 是 FIFO，按构造/提交顺序，不按距离排序。可选 `priority` 以离机器人最近的 candidate 排序，`deadline` 结合 reach 距离、最大速度、service estimate 与 CBF risk 排序；这些不是 A1 残余误差的解释。

## 7. Window 里的初始值和 seed 到底是什么？

代码：[`solve_window`](../fast-brt/fast_brt/corner.py)。

对 `spec.faces` 中的 rectangles，计算

```text
U(z) = min_i V_i(z)                  # fresh primitive-table queries, float32
ell_i(x,y) = max(abs(x_local)-h_l, sqrt(alpha)*(abs(y_local)-h_w))
ell(z) = min_i ell_i(x,y)             # broadcast to theta / v
```

`U` 使用 raw primitive query path，不是最终 `Scene.primitive_extension` 的 margin surrogate。理想理论中的 “exact discrete single-obstacle fixed points 的 min” 与此处的 interpolation/exported-table `U` 不是自动相同。

对每个 `(p,i,j)`：

```text
near = hypot(X-p.x, Y-p.y) <= reach_seed
front = ((XY-c_i)·n_i >= h_w_i) OR ((XY-c_j)·n_j >= h_w_j)
switch_band = abs(ell_i-ell_j) < 1.5*sqrt(alpha)*dx
seed_xy |= near AND front AND switch_band
```

这里比较的是 **terminal rectangle fields `ell_i, ell_j`，不是 `V_i, V_j`**，也没要求 i/j 是此处全体 faces 中最小的两个。另一个 face 可以主导 `ell`；所以它是 seed heuristic，不是精确 active interface。`band` 是 raw terminal-value 差值阈值，不是直接以米解释的等宽空间带。

然后把 `seed_xy` broadcast 到 **所有 headings、全部 speeds**，沿每一 state axis 做一次 ±1 neighbor dilation（theta periodic），排除 `ell<=0` 与冻结外边界。初始 seeds 不只取当前机器人 heading/speed。

`active_set warm start` 保留 fresh `U` 与上述完整 cold seeds，只将旧 `U_old-V_old>tol` 的 activity 映射到新 grid，优先排列其中重合的 seeds。它**不继承旧低值、不增加 cold seed coverage**。所有 seeds 同一轮 Jacobi 同时更新，优先排序不等于异步提前获得安全解。Legacy `warm_start=value` 才是 `U=min(U,old_values)`；当前 frozen setting 不用它。

## 8. PDE 一步具体做什么？

对当前 active queue 的每个 state node，从同一份旧场读取一阶左右差分 `D^-V,D^+V`，平均得到梯度 `p`，取 avoidance Hamiltonian `H(z,p)=max_u p·f(z,u)`，加 LF numerical dissipation，再做 Euler step：

```text
S_h(V) = V + dt * [H(z,p) + 0.5*sum_d(alpha_d*(D_d^+V-D_d^-V))]
F(V) = min(V, ell, S_h(V))
```

这里采用代码的 look-back / pseudo-time 正方向约定。Burger controls 是 turn rate；QBot controls 是 acceleration 与 turn rate，speed endpoints 禁止继续向速度区间外加速。Theta periodic；speed 不 periodic，ghost derivatives 使用当前实现的 extrapolation。

Global CFL step：

```text
3D: dt = 0.8 / (v/dx + v/dy + w_max/dtheta)
4D: dt = 0.8 / (|v|_max/dx + |v|_max/dy + a_max/dv + w_max/dtheta)
```

这是 model pseudo-time step，不是 wall-clock computation time；active nodes 的更新次数不同，不能把 `sweeps*dt` 视为一个全域统一 finite horizon。

4D 的 `dV/dv` global derivative bounds 从 initializer 计算一次，用于 LF speed dissipation 的 control bounds：归档例子是 fresh `U`，当前代码是 terminal-capped `W0`。Full-grid reference 的 bounds 处理必须单独对齐，不能只说“同一个 kernel”就认为算子完全一致。已归档三个 QBot cases 的 bounds 初末均跨零，尚无证据表明这一 control-sign regime 变化导致当前缺口。

Numba 编译加速同一 active-queue algorithm；当前 `corner_local_cfl=False`，没有采用 experimental Local CFL 或 packed backend。Numba 能加速计算，不能自动补齐 seed coverage 或 boundary 条件。

## 9. 冻结哪些 nodes？怎么传播？何时停止？

冻结两类 nodes（下方 U 指归档例子的初值；当前代码对应 terminal-capped W0）：

- `ell<=0` 的 rectangle interiors/boundary，保留初始 `U`，并非每次写回 `ell`。
- XY 四侧最外两层 grid nodes，保留初始 `U`。Theta 与 speed axes 不按这条 XY 规则冻结。

注意 **两层 frozen boundary ≠ query inset `edge`**。以 Burger 为例：grid 从 center−35 cm 到 center+35 cm，每侧最外两层不动；查询主域只有 center±23 cm；两者之间有 PDE buffer。Padding 能减小部分边界影响，但没有独立证明固定 `U` 的边界始终正确。

每轮：

```text
new = F(V)[queue]                         # Jacobi: read old field first
changed = abs(new - V[queue]) > 1e-4
V[queue] = new                            # even sub-tolerance decreases are written
queue = dilate(queue[changed]) AND NOT frozen
```

因此传播可以走出 seed circle，但依赖一个由 `>tol` 的 changes 连起来的路径。未被 seeds/邻居覆盖的 residual 不会自行进入 queue；小于 tol 的多次变化也可能影响以后应重新检查的节点。

停止条件：queue empty 或 sweep cap（Burger 2,000，forward-only QBot 8,000）。`stats.converged=True` 的准确含义是 **queue empty**。当 queue 已空，单纯把 cap 提高到 100,000 也不会再做任何更新。

全窗 residual 另定义为

```text
r(z) = V(z) - min(V(z), ell(z), S_h(V)(z)) >= 0
```

只在非冻结域统计。`tol=1e-4` 与表中的 residual 都使用 raw solver value units，不是米，也不是 residual/dt。默认求解结束**没有全窗扫描 `max(r)<=tol`**。即使另外确认了 residual tolerance，也仍不是到正确 BRT 的 value error bound；更不能据此保证 zero-level-set 的符号完全一致。Theory 还需要正确 initialization/order、相同 operator、boundary compatibility、完整 seed coverage 和充分 reactivation。

## 10. 最后在哪里查询更新结果？

`w.values` 只在 `max(abs(xy-center))<=half-edge` 的 usable inset 内 multilinear interpolation；外面返回 `+inf`，从 minimum 中失效。Frozen A1 gallery 开启 `window_extension`：将 query XY 投影到 closed inset 得到 anchor，设 Euclidean distance 为 d：

```text
if d < edge:
    h_window = V_window(anchor)/max(1,sqrt(alpha)) + d*edge/(edge-d)
else:
    h_window = +inf
h_final = min(h_primitive, h_window_1, h_window_2, ...)
```

Inset 内 d=0；外侧 penalty 连续上升，在 `d→edge` 发散。它解决硬 query cutoff 的跳变，**不是在外侧继续解 PDE，也不是完整 BRT coverage 的证明**。

多个 windows 各自从 fresh U 独立求解，没有跨窗口交换 updated values 或 residual；最后才取 minimum。重叠 windows 的 minimum 本身不等于对全部 faces 联合重求 PDE。四个审计案例各只有一个最终 window，尚不能把该一般性限制当成这四例的原因。

固定 geometry/state/query conventions 时，`h_M5<=h_M4`，所以 M5 的负值集合包含对应 M4 的负值集合。但这只说明相对 M4 扩大，**不说明已包含 reference BRT**，也不保证闭环改变控制后 collision 一定更少。

## 11. 四个 case 的实际 windows 与 stopping 证据

下表来自已保存 [a1_audit.json](../nav_core/benchmarks/results/experiment_a/a1_audit.json)，不是本次新实验。每 case 一个最终 window；center/half 的单位 m，seed count 是全 state grid 的初始 region 数，不是 XY 面积；该统计在最后排除 frozen XY layers 之前记录。

| Case                  | Center (world XY)      | Half / usable half | Grid           | Obstacle faces / candidate pairs | Initial seeds | Sweeps | 非冻结域 max residual / 超 tol nodes |
| --------------------- | ---------------------- | ------------------ | -------------- | -------------------------------: | ------------: | -----: | ------------------------------------ |
| Burger A09            | (0.08867, 0.14784)     | 0.35 / 0.23        | 71×71×30     |                            2 / 1 |         5,430 |    228 | 0.006567 / 1,126                     |
| forward-only QBot A04 | (−0.71449, 1.22750)   | 3.52 / 2.56        | 89×89×11×30 |                            6 / 4 |       412,500 |  1,448 | 0.014623 / 44,671                    |
| forward-only QBot A05 | (−1.58152, 0.00000)   | 3.52 / 2.56        | 89×89×11×30 |                            4 / 2 |       232,980 |  3,169 | 0.018711 / 42,127                    |
| forward-only QBot A06 | (−1.21945, −1.29700) | 3.36 / 2.40        | 85×85×11×30 |                            5 / 3 |       301,620 |  4,411 | 0.012420 / 41,044                    |

四个都 `converged=True`，都未触及 cap；但全窗 residual 不小于 `1e-4`。这是已经确认的 **停止指标与全窗 residual criterion 不一致**，不是推测。

Candidate locations（m）及 obstacle face indices：

| Case                  | `(x,y; i,j)`                                                                                                       |
| --------------------- | -------------------------------------------------------------------------------------------------------------------- |
| Burger A09            | `(0.08867,0.14784; 0,1)`                                                                                           |
| forward-only QBot A04 | `(−1.13285,0.70271; 0,1)`；`(−0.29213,0.43521; 1,2)`；`(−0.22407,1.02049; 2,3)`；`(0.06342,1.49963; 3,4)` |
| forward-only QBot A05 | `(−0.45918,−0.00026; 0,1)`；`(−1.29507,0.88206; 1,2)`                                                         |
| forward-only QBot A06 | `(−2.68608,−2.70441; 0,4)`；`(−0.33006,−0.38723; 1,2)`；`(−1.15500,−0.49034; 2,3)`                       |

这些是实际 detected faces 的 interaction candidates，不是原 scenario 的单个 ideal L vertex。原始 JSON 保留完整精度。Gallery 的黑色 `Detail view` 框只是显示范围，不能当成上表 PDE window。

## 12. 哪些因素已经被证据支持，哪些仍未解释？

以下统一用 [45 §4](45_a1_reference_audit.md) 的 approach-side diagnostic mask，**不是原 A1 headline counts**。

| Case                  | 固定 detected rectangles，coarse reference 下 M5 miss | 同 rectangles，仅 reference XY 减半后 M5 miss |
| --------------------- | ----------------------------------------------------: | --------------------------------------------: |
| Burger A09            |                                                    37 |                                            74 |
| forward-only QBot A04 |                                                     0 |                                           148 |
| forward-only QBot A05 |                                                    17 |                                           132 |
| forward-only QBot A06 |                                                     8 |                                           151 |

这组实验固定了 modeled geometry，却仍存在符号差异。Fine reference 还不是 certified ground truth；表格说明 **不能用 coarse-reference 零 miss 声称 local update 已经完整正确**。

- **Stopping/reactivation 确有缺口，但不是当前图中全部缺口的解释。** 重复全窗 residual 检查并重新激活后，Burger A09 与 QBot A04 分别 22 / 31 passes 达到该 residual tolerance；QBot A05/A06 做到 200 passes 仍未满足。Physical-reference miss 分别 196→196、378→375、320→320、102→102，变化很小。
- **Window/query coverage 有影响，但不能只靠扩大窗口解决。** Half-width 增加 1 model unit 后，四例 physical-reference miss 不变；Burger A09 的 same-rectangle miss 从 37 降到 19。原 Burger A09 的 37 个 same-rectangle miss 中 34 个在 usable inset 外；三个 QBot 的 physical-reference misses 都在 usable inset 内，不能解释为尚未进入查询窗口。
- **Resolution 是已经观察到的 local numerical 因素。** QBot A04 把 local XY 从 8 cm 细化到 4 cm，并按 dt 缩放 tol、保持 frozen halo 物理宽度，对同一 fine rectangle reference 的 miss 从 148 降到 23。仍不为零；这是一组耦合的 numerical refinement，不是纯单变量 dx 实验。
- **不能靠无限扩大负值解决问题。** Burger A15 已有 admissible safe trajectory witness，而粗 local grid 会错误封闭通道；提高 heading/XY resolution 后通道恢复。必须同时监控 `miss` 与 `extra`，保留 A15 safe-passage check。

## 13. 后续 local-update 验收顺序

1. **冻结输入。** 保存 rectangles、pairs、window grids、fresh U、ell、frozen mask、seed mask、model/grid metadata。Detection 不变，不换 controller，不混入异步等待。
2. **先区分执行误差。** 在同一个 window、同一 U/ell/operator/frozen boundary 上，用全非冻结域更新或 residual rescan completion 对照 active queue。记录 queue-empty、residual-passed、cap-hit 三个独立状态；先不要把现有 `converged` 当作全局 convergence。
3. **再检查 spatial truncation。** 扩大计算域，保持 overlap grid alignment、spacing、terminal、seed、operator 对齐，在固定 interior query set 上检查结果是否稳定；独立标记 query-only extension。此前“加大 half”实验不等同于所有边界误差已经排除。
4. **最后做 discretization sensitivity。** XY / theta / speed 分别细化，tol 与 dt 的尺度关系明确记录。对同 geometry 的 reference 报告 `miss/extra`、value magnitude、离 zero contour 的距离，并保留 physical reference 应用层对照。

这是验收计划，不是已经完成的修复或证明。现有 evidence 支持优先诊断 **local solver / stopping / query domain / numerical resolution**；不需要先重新优化 obstacle fitting，也不建议现在用一个任意 epsilon 掩盖差异。

<a id="walkthrough-burger"></a>

## 14. 跟着 Burger A09 完整走一遍

### 14.1 先把 face、candidate 和 window 分开看

先给三个名词各一个具体含义：**candidate 是“从哪个 XY 位置开始怀疑多面 interaction”的点；window 是“为这组 interaction 分配的有限计算域”；seeds 是“第一轮真正送进 PDE kernel 的 state nodes”**。它们都不是直接画出来的 unsafe set。Local update 要解决的是：单独面对 F0 和 F1 时各有一个可行避障 control，但两个 control 未必能同时成立；联合 PDE 才把两条约束放进同一个 future control problem。

![Burger A09：实际 detected faces、candidate 与 PDE window](../docs/figures/a1_windows/burger_A09_windows.png)

左图是当前 initial scan 的结果：深灰为 physical obstacles，橙色线是 **Detected C-space obstacle boundary**，半透明橙色是 inward placed rectangles，红色圆圈/圆点和箭头是 initial robot footprint、position 与 heading。`F0/F1` 是代码中两个 obstacle faces 的索引；金色叉 `C0` 是它们生成的 candidate。右图黑实线是完整 PDE window，深灰虚线是 usable inset，灰色边框示意冻结的最外两层；不是 gallery 的 `Detail view` 框。

读左图时，先只看两条橙色线。实际 endpoints 为（world metres，表内四舍五入）：

| Face | Endpoint a           | Endpoint b         |
| ---- | -------------------- | ------------------ |
| F0   | (−0.13824, 0.54763) | (0.08867, 0.14784) |
| F1   | (0.08867, 0.14784)   | (0.55485, 0.11373) |

它们在 `(0.08867,0.14784)` 接触，segment distance 约为 0，小于 `gap=0.03 m`，所以得到

```text
C0 = (point=(0.08867, 0.14784) m, face_i=0, face_j=1)
```

此时算法只知道“两条 faces 在这里相互作用”，还没解 PDE，也没证明这里真的漏判。整份 scene 另有 16 个 frontier faces；所有 faces 初始共产生 16 个 candidate pairs，经过 grouping/frontier 筛选等步骤，这个 snapshot 最终只有上述一个 obstacle pair 参与 local solve。

### 14.2 从 C0 得到具体 grid

这里只剩一个 pair，`cover` 无需把多个 obstacle candidates 合并。最终 center 正是 C0，half-width 为 0.35 m：

```text
PDE x ∈ [−0.26133, 0.43867] m
PDE y ∈ [−0.20216, 0.49784] m
dx = dy = 0.01 m
n_xy = 2*(0.35/0.01)+1 = 71
n_theta = 30
full state grid = 71*71*30 = 151,230 nodes
```

扣除 `edge=0.12 m` 后，usable half-width 为 0.23 m。这里不是“只求虚线框”：**PDE 在黑框内的非冻结 nodes 上传播，最终直接查询主要使用虚线框内的值。** 外侧 buffer 的目的，是让固定 boundary 对查询区域的影响减弱。

### 14.3 Seeds 不是把整个 window 一次性激活

![Burger A09：near、front、switching band 与最终初始 seeds](../docs/figures/a1_windows/burger_A09_seeds.png)

四个 panels 按以下顺序读。所有彩色 masks 都是 **算法选择位置的 mask，不是 BRT**：

1. **左上 near：** 以 C0 为圆心，取半径 0.20 m 内的 XY nodes。这里来自 `reach_seed=v0.reach`，不是 window half-width 0.35 m。
2. **右上 front：** 两个 free-facing half-planes 做 **OR**。只要在任一 face 的 free side 就可以；不是必须位于两个 faces 中间的小扇形。它也使用 face 所在的无限直线，不额外要求投影落在 segment 长度内。
3. **左下 switching：** 蓝灰色是 `abs(ell_0-ell_1)<band`。它用便宜的 XY terminal geometry 猜测两面可能竞争的位置，避免先扫描完整 heading/speed field；这是 computational heuristic。这里是完整 rectangle terminal values，不是两条无限直线的 Euclidean distance，所以可能有多条分支；不是只有朝向开口的一条 bisector。金色轮廓是再同时满足 near、front、`ell>0` 的位置。
4. **右下 initial active set：** 先把三项交集 broadcast 到 headings，再扩张一层 stencil neighbors，并排除 `ell<=0` 和 frozen XY layers。蓝灰色最终有 **181 个 XY nodes**，每个都包含 30 个 headings，因此初始 queue 为 **5,430 个 state nodes**。

该 pair 的三项交集在 dilation/最终排除之前为 112 个 XY nodes。Dilation 后数量不必简单等于加一圈：有些新增点又会被 rectangle/frozen masks 排除。

右下紫色虚线表示 **最终在至少一个 heading 上满足 `U−V>tol` 的 XY 投影**，不是 BRT boundary，也不是所有曾被访问的 nodes。它明显越过初始蓝灰色 seeds，说明 seeds 只是计算起点。它也延伸到靠近 frozen boundary，不能仅凭“留了 padding”便认为 boundary 一定不影响内部。

### 14.4 用一个真实 node 手算 seed 判断

取这个 grid 上 C0 正上方一格：

```text
p = (0.08866902, 0.15784353) m
distance(p,C0) = 0.01 m < 0.20 m        → near=True
位于至少一个 face 的 free side          → front=True
ell_0(p) = 0.22074710
ell_1(p) = 0.44602120
abs(ell_0-ell_1) = 0.22527410
band = 1.5*sqrt(20)*0.1 = 0.67082039   → switching=True
ell(p) = min(ell_0,ell_1) > 0          → 不属于冻结的 rectangle interior
```

`ell` 和 `band` 是 **raw model value units**，不能把 `0.6708` 当成 67 cm。这个 XY 点先为所有 30 个 headings 入队；执行 PDE 时，不同 heading 的 Hamiltonian 与变化量不同，因此下一轮可以只保留其中一部分 headings。

### 14.5 激活之后具体发生什么？

已重放前三轮实际 Jacobi 更新（使用归档 fresh U 与同一 operator）：

| Sweep | 本轮 queue nodes | 变化超过 tol 的 nodes | 下一轮 queue nodes |
| ----- | ---------------: | --------------------: | -----------------: |
| 1     |            5,430 |                 2,088 |              4,253 |
| 2     |            4,253 |                 3,147 |              5,697 |
| 3     |            5,697 |                 4,168 |              7,134 |

第一轮先读这些 nodes 的邻居，算 `min(V,ell,S_h(V))`。有 2,088 个变化超过 `tol`，于是把它们与沿 x/y/theta 的直接 neighbors 放回 queue；去重及排除 frozen 后成为 4,253 个。第二、三轮 activity 又扩展。因此 queue 大小可以先减再增，不是每次只缩小。

归档完整 solve 在第 228 sweep 因 queue empty 停止，最终 65,172 个 state nodes 相对 U 降低超过 tol；这是最终变化数，不是 unique visited nodes。结果仍留有全窗 residual，见 §11。**这一例子已经说明：选到正确 corner、确实启动传播，不等于最后所有应改的 states 都已改完。**

<a id="walkthrough-qbot"></a>

## 15. 再走 forward-only QBot A04：哪里相同、哪里不同？

### 15.1 一次 scan 得到的不是“一个 L、两个 faces”

![forward-only QBot A04：六个 faces、四个 retained pairs 和实际 window](../docs/figures/a1_windows/qbot_forward_A04_windows.png)

图中的 F0–F4 是 L-shaped obstacle 附近检测得到的多个 segments；F5 是上方 room-wall 的 detected C-space face，也参与该 window 的 terminal。它不是 frontier。红色圆圈和箭头表示机器人的初始 footprint 与 heading。右图灰色点线才是 frontier segments，未进入 PDE terminal。

当前 scene 有 **6 个 obstacle faces + 17 个 frontier faces**，最初几何测试产生 46 个 pairs。最终这个 window 保留四个 obstacle–obstacle pairs：

| Candidate | Faces   | World position (m)   |
| --------- | ------- | -------------------- |
| C0        | F0 / F1 | (−1.13285, 0.70271) |
| C1        | F1 / F2 | (−0.29213, 0.43521) |
| C2        | F2 / F3 | (−0.22407, 1.02049) |
| C3        | F3 / F4 | (0.06342, 1.49963)   |

四个 pairs 都实际接触，distance 约为 0。因此虽然 QBot 的 `gap=48 cm` 很大，**本例不是靠这个大阈值才把它们选进去**。一个 physical corner 周围出现多个 candidates，是 face segmentation 和几何配对的结果，不代表四处都已被证明发生 leakage。

### 15.2 为什么实际 half-width 是 3.52 m，而 base 是 2.56 m？

最终 `cost` grouping 得到：

```text
center = (−0.71449, 1.22750) m
half = 3.52 m
usable half = 3.52 − 0.96 = 2.56 m
grid = 89*89*11*30 = 2,613,930 state nodes
```

这里有一个已经核实的工程细节：**先用包含 frontier 的 candidates grouping，之后才删除 frontier pairs/faces**。所以 PDE 不处理 frontier，不代表它们没有影响 window size。

本次仅重建 grouping、没有重求 PDE 的对照：如果先拿掉 frontier faces，再对完全相同的 6 个 obstacle faces grouping，仍得到包含四个 pairs 的一窗，但 center 为 `(−0.53471,0.96742) m`、half 为 **2.56 m**、grid 为 **65×65×11×30=1,394,250 nodes**。当前 89² 的 XY node 数约是该对照的 1.875 倍。

这证明 frontier 的处理顺序在本例中扩大了计算域；**没有证明较小窗口的 value 同样准确，也没有测得相同倍数的运行时间收益**。它属于 grouping/计算代价问题，不是这四个 candidates 被漏检的证据。

### 15.3 用 C1 说明 seed 选择，公式与 Burger 完全相同

![forward-only QBot A04：C1 的三个 seed 条件与全部 pairs 的 union](../docs/figures/a1_windows/qbot_forward_A04_seeds.png)

左上/右上/左下只解释 C1=`F1/F2` 的 near/front/switching 条件；右下则是 **四个 pairs 的 seed union**，再 dilation/exclusion。金色点线圆的半径是完整 primitive horizon travel `reach_seed=2.56 m`，不是 braking sizing reach 1.28 m。

四个 pairs 的 raw seed XY 数分别为 **204、212、421、212**；它们会重叠，所以 union 为 **886**，不是四项直接相加。经过 dilation 与 obstacle/frozen exclusion，初始 active XY 为 **1,250**。

与 Burger 不同的是，每个 XY 点现在展开为 `11 speeds × 30 headings`：

```text
initial queue = 1,250 * 11 * 30 = 412,500 state nodes
```

再取一个实际 node 做数值判断：

```text
p = (−0.23449105, 0.42750000) m
distance(p,C1) = 0.05815074 m < 2.56 m
front = True
ell_1(p) = 0.03578870
ell_2(p) = 0.00062618
difference = 0.03516253
band = 1.5*sqrt(20)*0.05 = 0.33541020
```

所以 near/front/switching 都通过。排除所有 rectangles 内部后，该点仍可激活。这里仍是 raw model values；band 数字比 Burger 小，不代表物理上的 seed band 更窄，因为两种模型的 length scaling 不同。

### 15.4 多一个 v 维为什么影响传播？

PDE 此时含 `a*∂V/∂v`。某个 `(x,y,v,theta)` 的 value 不仅依赖相邻位置/heading，也依赖相邻 speeds。加速/减速改变后续 XY motion，所以不能只在机器人的 initial speed 上解一张 3D PDE。

| Sweep | 本轮 queue nodes | 变化超过 tol | 下一轮 queue nodes |
| ----- | ---------------: | -----------: | -----------------: |
| 1     |          412,500 |      128,265 |            285,091 |
| 2     |          285,091 |      152,928 |            293,898 |
| 3     |          293,898 |      182,123 |            327,840 |

同一个 XY seed 中，有的 heading/speed 组合变化较大，有的变化较小，所以一轮之后 queue 不再是整齐的“XY mask × 所有 state slices”。归档 solve 到 1,448 sweeps queue empty，最终 900,832 个 state nodes 降低超过 tol；仍留下 §11 的 residual。

**两种 dynamics 用的是同一套 candidate/seed/active-queue 框架。** 差异是 dynamics、长度/时间 normalization、window sizing heuristic、grouping、grid 与 stencil；不是给 QBot 另换了一种 local-update theorem。

<a id="walkthrough-dynamics"></a>

## 16. 为什么 Burger、normal-QBot、forward-only QBot 配置不同？

| 项目                    | Burger                                               | normal-QBot                          | forward-only QBot                        |
| ----------------------- | ---------------------------------------------------- | ------------------------------------ | ---------------------------------------- |
| Physical dynamics       | `xdot=v cos(theta), ydot=v sin(theta), thetadot=w` | 再加`vdot=a`，受 speed limits 约束 | 同 normal-QBot，改 speed lower bound     |
| Speed                   | 恒定 0.1 m/s                                         | −0.2 至 0.8 m/s                     | 0.1 至 0.8 m/s                           |
| Controls                | `w`，最大 1 rad/s                                  | `a,w`，最大 0.5 m/s² / 0.5 rad/s  | 同 normal-QBot                           |
| 能否停至 v=0            | 否                                                   | 能                                   | 不能                                     |
| Length / time units     | 0.1 m / 1 s                                          | 1.6 m / 2 s                          | 1.6 m / 2 s                              |
| Window grouping         | `cover`                                            | `cost`                             | `cost`                                 |
| Base sizing reach       | 0.20 m，primitive-horizon travel                     | 0.96 m，1.5×stopping distance       | 1.28 m，positive-floor braking heuristic |
| Base half / usable half | 0.35 / 0.23 m                                        | 2.24 / 1.28 m                        | 2.56 / 1.60 m                            |
| Seed radius             | 0.20 m                                               | 0.96 m                               | 2.56 m，完整 horizon travel              |

**Burger：** 不能停车，只能转向。最小转弯半径是 `v/w_max=0.1 m`。当前以 primitive horizon 2 s 的 travel 0.2 m 做 sizing/seed 启发式。它不是 joint stationary influence 的严格上界。

**normal-QBot：** 可以从最大前进速度 0.8 m/s 制动到 0，直线 stopping distance 为 `v²/(2a)=0.64 m`；乘经验系数 1.5 得 0.96 m。历史 window/seed 设计利用了“能停车”的能力，但这仍是 sizing heuristic，不是对所有复杂 geometry 的证明。

**forward-only QBot：** 同样最大制动，只能到 0.1 m/s。先用 1.4 s 从 0.8 降到 0.1，这段走 0.63 m；primitive horizon 共 3.2 s，剩余 1.8 s 仍走 0.18 m，总共 **0.81 m**。乘 1.5 得 1.215 m，向 8 cm grid 上取整为 **1.28 m**。由于不能一直停车等待，这个 braking distance 不是 stationary reach 的界；当前 seed 又单独扩大到 `v_max*T=2.56 m`。

需要区分**由物理能力决定的差异**和**为了计算量作出的选择**：

- 是否有 v 轴、是否允许停止/倒车、`a*∂vV` 和 speed-boundary treatment，是 dynamics 的实质差异。
- `cover/cost`、30 headings、8 cm grid、1.5 sizing factor、`extra/edge` 是工程选择；不存在“4D 数学上必须用 cost 或 8 cm”的结论。
- QBot 的 primitive model length 更大，所以同一个 `gap=0.3` 变成 48 cm；这也不是证明 48 cm 足以抓住全部 interactions。
- 两个例子的全 grid node 数比为 `2,613,930/151,230≈17.28`。这同时包含不同 XY 大小和 11 个 speed nodes，不应说成“多一维就固定慢 17 倍”。

<a id="theory-gaps"></a>

## 17. 理论上可能有哪些问题？哪些已经有证据？

### 17.1 先把理想定理说准确：关键是 initialization ordering

定义同一离散问题的 `F(W)=min(ell,S_h(W))`，从 `ell` 全域迭代的 stationary limit 为 `J`。实际 descending update 是 `G(W)=min(W,F(W))`。

在有限 grid 上，若 F 连续、order-preserving，terminal-start 完整迭代有下界，并且 **`J<=U<=ell`**，则完整 G 迭代从 U 出发收敛到 J。理由是每轮都有

```text
J <= W^k <= F^k(ell)
```

右侧收敛到 J，夹逼即可。这是当前 Overleaf 中的 conditional discrete proposition；**不要求单面 fields 必须先完全 stationary**。

一个充分的 U 构造是：每个 `V_i` 都由**相同 grid/operator/兼容 boundary** 从自己的 `ell_i` 出发传播有限步，然后取 minimum；这也能保持 `J<=U<=ell`。相反，“某个 field 满足单面 fixed-point equation”本身并不能保证它是 terminal-start 所选的那个解，不能单独拿来推出 `J<=U`。已同步校准 [13 §13.4](13_online_local_update.md) 的旧简写。

真正困难的是：我们的 U 来自旋转、placement、export table interpolation；当前 window 还更改了边界并只执行 active queue。因此这条定理**提供了需要验证的条件，不是已认证当前在线输出的结论**。

### 17.2 新确认：`U<=ell` 会被破坏，而且错误符号可能被冻结

本次直接检查两个例子的 archived fresh U 和同一 window terminal ell：

| 检查（全 state nodes）                 |   Burger A09 | forward-only QBot A04 |
| -------------------------------------- | -----------: | --------------------: |
| `count(U-ell>1e-4)`                  |        1,911 |                82,533 |
| `max(U-ell)`，raw value              |      0.05010 |               0.02728 |
| `ell<=0 AND U>0`，随后被冻结         | **31** |         **483** |
| 上述 nodes 中 final scene margin 仍 >0 | **31** |         **471** |
| 这些正 final margins 的最大值          |     0.263 mm |              2.208 mm |

已验证所有这类 nodes 都在 usable inset 内，且 archived final window values 与初始 U **逐点相同**：不是缺少 window publication，不是 query support 外，也不是 iteration cap，而是 `frozen=ell<=0` 根本不允许它们更新。Final scene query 已包含 primitive/window extensions 与其他 scene contributions。

这些是 **modeled rectangles 上的原生 PDE state nodes**，不是 physical collision 次数，也不是 gallery 的 `miss` mask。数值余量很小；它们不足以解释所有可见 BRT 缺口，但说明“rectangle 内反正已经 negative，所以冻结没关系”这个实现前提并不总成立。

**已实施的后续修复：** 初始化在 freezing 前执行 `W0=min(U_raw,ell)`，恢复上界 ordering，且在已有 `J<=U_raw` 和 `J<=ell` 时保留下界；它**不能证明当前 interpolated U_raw 原本就满足 `J<=U_raw`**，更不是完整 correctness 修复。上表仍是修复前归档；[47](47_deployment_correctness.md) 记录修复后正值 frozen nodes 归零，以及仍存在的 reference misses。

### 17.3 Candidate / seed coverage 仍没有充分性保证

可能存在两类遗漏：

- **候选层遗漏：** face segments 没有靠近到 gap 内，但其 dynamic avoidance demands 已相互冲突。纯空间 gap 测试没有检查这种 state-space interaction。
- **seed 层遗漏：** 即使有 candidate，`ell_i≈ell_j` 是 terminal switching band；真正需要修正的可能是某些 headings/speeds 下 `V_i≈V_j` 或更一般的非零 Bellman/HJ residual。二者不必在同一位置。

这里是**理论上没有排除的情况**，不是声称 A09/A04 的全部 miss 已定位到漏 seed。两个例子都选到了相应 candidates、activity 也确实传播。已有 residual reactivation 对 physical-reference miss 改善很小，不能把扩大 seeds 当作已验证的万能解法。

### 17.4 Finite threshold 使 active queue 不等价于完整迭代

完整 stencil update 需要所有会受 dependency changes 影响的 nodes 得到重新检查。当前只传播 `abs(delta)>tol` 的事件：多个 sub-tolerance changes 可以累积，而一个遗漏的 residual component 也不一定被当前 seed 连到。

Burger A09 第 228 轮 queue empty 之后仍有 1,126 个 unfrozen nodes 的 downward residual 超 tol，是实际反例：**当前停止 criterion 不能代替 full-window residual criterion**。无论增大 cap 或使用 Numba，都不会改变这个逻辑。

而且 downward residual 只检查 `V-G(V)`；原 equation 的 residual 是 `F(V)-V`。如果 `F(V)>V`，G 会把它截回 V，于是 downward residual 为零，但 F 的 fixed-point equation 并未满足。

一个纯逻辑的 scalar 例子：`ell=2`，`F(w)=min(2,0.5*w+0.5)`，terminal-start limit 为 `J=1`。如果误差给出 `U=-0.2`，则 `G(U)=min(-0.2,0.4)=-0.2`，永远无法上升到 1。这个 toy operator 不是 Burger 的实测 PDE；它说明**“只下降”无法纠正低估初值，也不能单独证明 reference equivalence**。

### 17.5 有限 window、冻结 interior、query extension 都改变了问题

- Frozen outer XY layers 相当于指定 boundary data；如果 joint update 本应改变这些值，局部解与全域解不是同一个 boundary-value problem。
- Seeds 的初始 radius 不限制传播时间。跑向 stationary 时，不能只用 primitive 的有限 horizon travel 当作“padding 永远足够”的证明。
- 即使 frozen interior 已经 negative，保留不同 magnitude 的 U 与使用 ell 仍可能影响邻居的 numerical diffusion；修正符号一致性后还需要比较 value/boundary treatment。
- `window_extension` 是 query surrogate，保证的是拼接更连续；不是某个 PDE extension theorem。多个 windows 的 minimum 也不会自动补齐跨窗口 interaction。

这些是需要对齐 operator/domain 的问题，不等于证明 spatial windows 不能用。需要在固定 interior query set 上比较扩大并对齐的 grids，而不是只检查 window 内是否包含机器人。

### 17.6 Numerical monotonicity 与 continuous BRT 不是同一个结论

理想 proposition 要求 order-preserving F。当前 CFL 对 interior stencil 的稳定性有帮助，但不自动证明所有 speed/XY ghost rules、4D fixed derivative bounds、插值与组合查询都满足同一 comparison property。应检查的是实际离散 map，而不仅是 PDE 的连续表达式。

即使解决所有局部执行问题、精确得到离散 J，XY/theta/v resolution 与 interpolation 仍会影响 zero contour。A04 的 8→4 cm 对照、A15 的通道误封闭已经说明这一点。`residual<tol` 不提供 uniform value-error bound；没有该 bound，就不能把任意 epsilon 宣称为 safety certificate。

A2 还额外有 map/geometry 随时间变化、异步发布、sampled HJ-CBF feasibility 等问题；这些不解释本篇 fresh synchronous A1 的缺口，应在 local field 验证之后另行处理。

### 17.7 现在应如何排序？

1. **P0：terminal/initialization/frozen 一致性。** 用上面的 31 / 483 个 nodes 建 regression，检查 `U<=ell` 以及 obstacle states 不会被正值冻结。先处理已经确认的逻辑不一致。
2. **P0：把停止含义拆开。** 同 geometry、同 grid、同 boundary 下，对照完整更新与 active queue，分别记录 `queue_empty`、downward residual、equation residual、cap-hit。先作为 offline acceptance，不直接增加 online 每周期成本。
3. **P1：seed completeness 与 boundary/domain。** 分开改变 seed policy、frozen boundary 和 window size，保持其他设置一致。Grouping-before-frontier-filtering 可作为单独的计算量优化候选，不能与 correctness 实验混改。
4. **P2：resolution 与 query。** 分别细化 XY/theta/v，检查 query extension 与 native grid 分类；同时保留 A15 的可行通道，避免只追求降低 miss 而无限增大 extra。

这次没有宣布某个单一原因解释全部 A1 缺口。新增结论是：除了已知 queue stopping 问题，**fresh U 与 frozen obstacle terminal 的符号不一致也已被直接验证**，因此可以先做有明确 regression 的修正，而不是继续泛泛调大 epsilon/padding。

### 17.8 图与数值如何复现？

脚本：[a1_window_walkthrough.py](../nav_core/benchmarks/a1_window_walkthrough.py)。数据：[a1_window_walkthrough.json](../nav_core/benchmarks/results/experiment_a/a1_window_walkthrough.json)。依赖本地已有 `outputs/experiment_a1_audit/` 归档，不会重算或覆盖原 A1 fields。

```bash
cd nav_core
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
XDG_CACHE_HOME=/private/tmp/rsp-font-cache \
PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_window_walkthrough
```

脚本重建 detection/window，核对 archived grid、pairs、terminal arrays、initial-region count，重放前三个 Jacobi sweeps，检查 frozen-value 与最终 query，再生成四张 PNG/SVG。最终 PDE field 仍取自已有归档；grouping-only 对照也没有重新求解 PDE。
