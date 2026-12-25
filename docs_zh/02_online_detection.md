# 02 Online detection：从 LiDAR scan 到 boundary 和 ell

更新：2026-12-25。

**Detection 做两件事：累积“哪里观测到障碍物”的 evidence，以及从这些 evidence 拟合可供 primitive reuse 的 boundary。** 下面先看整个流程，再按图中的模块解释。实验用了哪些参数、结果是否通过，放在对应实验文档；本章只说明方法和代码如何工作。

![Method flow](../docs/figures/detection_flow.png)

<details>
<summary>流程图源码（Mermaid）</summary>

```mermaid
flowchart TD
  A["1. LiDAR scan + 对应时刻的 sensor pose"] --> B["2. 累积 hits / passes，得到 occupancy map"]
  B --> C["3. Obstacle components + FREE/non-FREE contour"]
  C --> D["4. 拟合直线、朝 free space 平移、处理 endpoints"]
  D --> E["Detected C-space boundaries: a, b, normal"]
  E --> F["5a. Inward placement + cached V0 queries → union U"]
  B --> G["5b. Occupied cells + robot footprint → ell"]
  F --> H["Local-update solver：U 提供初值，ell 定义障碍物区域"]
  G --> H
  B --> I["6. 下一次 scan：重新检查 map / geometry 是否改变"]
  I --> C
```

重画上面的 PNG（不需要 Mermaid 插件，也不运行 PDE）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python nav_core/scripts/plot_primitive_geometry.py
```

</details>

图中 `5a/5b` 是当前完整更新方法的数据接口。已有 navigation `SceneFilter` 仍有自己的 rectangle/window 路径；**画出这个接口不表示新的 `ell` 与 certified max/min 已接入 production navigation**。执行状态在 [03](03_local_update.md#local-execution) 说明。

<a id="scan-pose"></a>
## 1. Scan 必须配上正确时刻的 sensor pose

每束 ray 的角度是相对 LiDAR 的角度，range 是以米为单位的距离。将它放到 world coordinates 时，用的是 **LiDAR pose**，不是直接用 robot center：sensor mounting offset 由 robot profile 指定，`sensor_pose()` 做相应变换。

Simulation 使用当前 state 生成 sensor pose；ROS 接口用 pose history 对应 scan timestamp。这样避免把旧 scan 按新的 robot pose 放入地图。当前是 known-pose mapping，不在这个模块中估计 SLAM pose；输入 pose 的误差会传到后面的 map 和 boundary。

Timestamp 对齐与 pose interpolation 见 [conversions.py](../ros2/fastbrt_nav/fastbrt_nav/conversions.py)，实际 scan callback 见 [nav_node.py](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py)。

`OccupancyGrid.integrate_scan()` 对 ranges 的处理是：

| Reading | 处理 |
|---|---|
| `range_min <= range < range_max` | 沿 ray 记录 free evidence，在 endpoint cell 记录 hit |
| `+inf` 或 `range >= range_max` | 视为有效范围内没有 return，沿 ray 记录 free evidence，不制造 endpoint obstacle |
| `NaN`、`-inf`、小于 `range_min` | 跳过，不把整条 ray 当作 free |

<a id="mapping"></a>
## 2. 从 scan 到 occupancy map

### 2.1 Grid 和 ray integration

Map cell 用 `(row_y, column_x)` 索引，中心位置是 `origin + (column+0.5, row+0.5)*resolution`。当前实现沿 ray 以半个 cell 的距离采样，free samples 停在 endpoint 前约半个 cell；实际 hit 独立写入 endpoint cell。它是当前采用的 ray rasterization，不是对连续 ray 与所有 cells 交集的精确几何计算。

同一 scan 中，一个 cell 最多增加一次 hit 或 pass；如果两者都出现，**hit 优先**。这样不会因为同一帧很多 grazing rays，把一个刚看到的 surface cell 立即覆盖成 free。

### 2.2 默认 counts model 如何分类？

每个 cell 保存累计 `hits` 和 `passes`。令 $N=\mathrm{hits}+\mathrm{passes}$，默认 `tau=0.2`：

$$
\mathrm{state}=\begin{cases}
\mathrm{UNKNOWN},&N=0,\\
\mathrm{OCCUPIED},&N>0\ \text{且}\ \mathrm{hits}/N\geq\tau,\\
\mathrm{FREE},&\text{其余已观测 cells}.
\end{cases}
$$

例如 `hits=1, passes=3` 时比例为 0.25，仍是 OCCUPIED；之后累计到 `hits=1, passes=5` 时比例约为 0.167，就会变成 FREE。**即便 physical obstacle 没有移动，累计 map 的 classification 也可能变化。** 不应把“环境静态”直接等同于“map 只增长”。

默认 `graze=0.3` 还保护已经有 obstacle evidence 的 cells：只有 ray 从 cell center 附近通过，才给它增加 pass；仅擦过 corner 的 ray 不足以否定已有 hit。代码同时保留 clipped log-odds model，但它不是 counts model，也不能混用参数解释。

### 2.3 UNKNOWN 与 unknown=free 是两层含义

Map 始终保留 UNKNOWN 标签。`unknown=free` 表示后续 geometry / planning 不把 unknown frontier 自动建成障碍物，**不是删掉 UNKNOWN，也不是宣称未观测空间安全**。显式选择 `unknown=occupied` 时，frontier 可以进入 modeled boundary；它是 sensing/occlusion 的边界，不一定是真实墙壁。

MPPI 和 HJ 使用同一份累计观测，navigation 时不预先知道完整 obstacles map。Simulator 的 physical map 用来 raycast 和评估，不是给 nominal controller 的隐藏输入。

具体实现见 [occupancy.py](../nav_core/nav_core/mapping/occupancy.py)。

<a id="contours"></a>
## 3. 从 occupancy 找到属于各 obstacle 的 contour

### 3.1 Obstacle components

先取 OCCUPIED mask，用 `bridge` 做小范围 dilation 后进行 8-connected labeling；随后把非原始 occupied cells 的 label 清零。**Dilation 只帮助判断哪些 cells 属于同一 component，不把扩出来的区域永久写成 occupied。** 因此相近 objects 可能拥有同一 ID，但这个 ID 本身不是完整 polygon。

### 3.2 Contour 与连续 runs

在 FREE mask 上用 marching squares 提取值为 0.5 的轮廓，即 FREE/non-FREE 的分界。Non-FREE 可能是 occupied，也可能是 unknown；所以 contour 不是 physical CAD boundary。

代码查找 contour 背后的 occupied component，把同一 obstacle 对应的连续点列组成 run。夹在同一 obstacle 两段之间的短 gap 可以按 `max_gap` 补标签；没有 obstacle label 的 run 不作为普通 obstacle face。闭合 contour 还会调整起点，避免把一条直边从中间切开。

<a id="fitting"></a>
## 4. 从 contour 拟合 Detected C-space obstacle boundary

### 4.1 Simplification 和 normal

先用 Douglas–Peucker 减少点数，再做 corner snapping 和 shallow-turn merging。之后在每段 midpoint 两侧查询 FREE 状态，选择朝向 free space 的单位 normal `n`。Curve 通常会得到多段线，不强行拟合成一条。

### 4.2 为什么还要把直线向外推？

简化后的 chord 可能穿过原始 contour。我们把 contour samples 分配给最近的 segment；对 anchor 为 $a$ 的 line，assigned samples 为 $p_j$，robot radius 为 $r$：

$$
\delta=\max\{0,\max_j n^\top(p_j-a)\}+r.
$$

将 line 移动 $\delta n$。第一项让这些 assigned samples 留在 line 的 obstacle 一侧；第二项加入 footprint。`offset=0` 得到 fitted physical faces，`offset=r` 得到 **Detected C-space obstacle boundaries**。

这只说明 assigned samples 与该直线的相对位置。它不说明最终有限长度 rectangle 覆盖了整个 occupied region，更不能覆盖未观测 obstacle。

### 4.3 Endpoints 和 short-face support

相邻 shifted lines 有明显夹角时，用交点连接；近乎共线或平行时，用代码规定的 midpoint 方式连接。Open run 的两端沿 tangent 延长 `offset`。这会产生类似 square corner 的外包，而 circular robot 的精确 C-space boundary 是 rounded corner，两者可能有保守性差异。

`short_face_support` 用邻近 contour support 重新估计短 chord 的方向，并检查不能反转原来的转角或产生不合理的近似平行连接。它不同于 placement 中的 minimum-length extension：前者改 fitted line，后者为了查询 primitive 而延长 face。

### 4.4 参数和输出

| Parameter | Detector 默认值 | 含义 |
|---|---:|---|
| `bridge` | 1 cell | Component labeling 时跨小 gap |
| `max_gap` | 4 contour vertices | 补同一 obstacle 的短 label gap |
| `tol` | 1.5 cells | Simplification tolerance；caller 可覆盖 |
| `min_turn_deg` | 20° | 识别 corner / 合并浅转角 |
| `min_len` | 1 cell | 丢弃过短输出 faces |
| `offset` | 0，C-space 调用时用 radius | Footprint offset |
| `short_face_support` | False，显式 option | 短 chord 的方向修正 |

输出包括 `Face(a,b,normal,obstacle)` 和相邻 faces 的 `Corner`。这些 detector corners 不等于所有需要 PDE update 的 candidates：local update 还会考虑不同 runs/objects 的相互影响。

本节执行代码在 [obstacles.py](../nav_core/nav_core/mapping/obstacles.py)；参数单位是 cells 还是 metres 必须分清，例如同为 1.5 cells，在 2-cm 与 4-cm maps 上分别是 3 cm 与 6 cm。

**查看 polygon fitting**（参数在命令中显式给出）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python scripts/detect_demo.py \
  --seed 0 --polygons 6 --shapes poly --views 30 --scans 5 \
  --range 1.5 --rays 360 --noise 0.01 --res 0.02 --offset 0.124 \
  --out outputs/detection/polygons.png
```

<a id="geometry-output"></a>
## 5. Detection 的两个输出如何交给 local update？

### 5.1 Boundaries → cached V₀ → union U

每条 detected C-space boundary 用 endpoints、length、normal 做 inward placement，再查询实际 cached `V₀`，得到 $V_i$；取 $U_{\rm raw}=\min_iV_i$。具体坐标和长度公式见 [01](01_primitive.md#placement)。

这个 `U_raw` 提供一个有 dynamics 信息的初值。但是“有限线段相接”不代表“各自 inward rectangles 的内部没有 gap”，所以不能只凭 faces 看起来相连，就认为 rectangles 包住了 occupied region。

### 5.2 Occupied cells + footprint → ell

为了不在 face-to-rectangle 转换中丢掉已经观测到的障碍物区域，完整更新方法直接从 occupied cells 定义 `ell`。对每个 closed square cell $Q$，用它的 signed distance $d_Q$，在 physical units 中：

$$
\ell_{\rm phys}(p)=\min_{Q\in\mathrm{occupied}}d_Q(p)-r.
$$

再除以 length unit 转到 model units，并沿 heading/speed axes 复制。它的 nonpositive set 是 occupied 方格的 union 加一个圆形 robot footprint；**footprint 只加一次**。Unknown cells 不填进去，也不额外做 convex hull。代码见 [collision.py](../nav_core/nav_core/mapping/collision.py)。

因此两条路径的作用很明确：`U_raw` 帮助开始求解，`ell` 决定本次到底对哪个障碍物区域求 BRT。改变 `ell` 后，要在新问题上重新检查 initializer；不能直接假设旧的 bound 仍成立。`ℓ` 在这里是 level-set function；overlap 内不要求等于整个 union 的精确 signed distance。

<a id="geometry-revisions"></a>
## 6. 下一次 scan 来了，哪些东西可能改变？

Map 从累计 evidence 重新分类，faces 也重新提取。`ObstacleTracker` 用 occupied-cell overlap 维持 IDs，报告 new、merged、split、updated、removed；ID 不变不表示 endpoints、normal 或 `ell` 不变。ROS tracker 与 `SceneFilter` 的 C-space geometry tracking 也不是同一个对象。

是否复用 PDE 结果，要看 **`ell`、grid、operator、boundary 所定义的问题是否相同**。Physical obstacle 静止、robot pose 相同，甚至 faces 不变，都不足以保证问题不变。反过来，如果这些输入都不变，就不必重新求解相同问题。当前 navigation 的 window reuse 还有 tolerance 和 usable-region 条件，见 [03](03_local_update.md#local-execution)。


### 6.1 “离散问题没有变化”具体比较什么？

当前 certified benchmark 先计算完整 `ell` 数组的 SHA256，再把它与 grid/operator/boundary contract 一起构成 reuse key。Contract 包含 array shape、origin、spacing、theta/speed nodes、dynamics 参数、单位、CFL/dt 和 boundary rule；运行 protocol 还固定验收精度，并检查实现与 asset 的 source hashes。**不是比较图片、obstacle ID、faces 数量，也没有用 epsilon 把小变化忽略掉。**

```text
problem key = hash(grid/operator/boundary contract, hash(ell array))
key 已存在，并且对应 field 已通过验收 → 复用这个完整 field
key 不存在 → 新问题，需要求解并检查
```

如果 fitting 只改变 faces/endpoints，而 `ell` 和离散配置不变，已收敛的联合 field 也可以继续复用：raw initializer 变了，但最终求解的问题没变。这针对当前 certified complete-update 路径；直接查询 raw primitive union 的 M4 并不自动拥有这个不变性。

这里比较 `ell` 的全部数值，不只比较 `ell<=0` 区域，因为 initializer bound、boundary values 和离散 value iteration 都使用这些数值。Robot 在同一个固定 world grid 内移动，只是换了查询 state，不会单独使 stationary field 失效；moving grid、dynamics 或 boundary 改变则是另外的问题。

`ell` 表示**已观测 occupied cells 加 robot footprint**，不是完整 physical ground truth。`unknown=free` 下，UNKNOWN→FREE 或 hits/passes 数量变化，如果没有改变 OCCUPIED 集合，就不改变这个 `ell`。扫描仍持续积分，不能为了复用而停止接收新 evidence。

<a id="geometry-reuse"></a>
### 6.2 怎样尽可能复用不变的 observed geometry？

新增 opt-in [OccupiedLevelCache](../nav_core/nav_core/mapping/reuse.py) 先比较 OCCUPIED mask 与几何配置，避免每帧先重算整个 `ell` 才发现它没变。它只缓存 geometry，尚未接入 production navigation：

| 当前变化 | 处理 | 保留什么 |
|---|---|---|
| Occupied mask、map origin/resolution、query coordinates、footprint 全部相同 | 直接返回已缓存 `ell` | 全部已观测 geometry 的计算 |
| 只有新增 occupied cells | 只计算新增 cells 的 level，再与旧 `ell` 取 `min` | 所有旧 cells 的贡献 |
| 删除 occupied cells，或同时新增/删除 | 完整重建 `ell` | 不继续沿用可能过于保守的旧 minimum |
| Query grid、footprint 或 map 坐标配置变化 | 完整重建 | 不跨不相容配置复用 |

判断基于**累计 occupancy map**，不是当前这一帧的 hits。一个 obstacle 暂时离开 LiDAR 视野，不会因此自动从缓存 geometry 删除；只有 accumulated classification 真的改变，才按上述规则处理。若噪声使 occupied/free 来回变化，当前仍如实更新，不用 cache tolerance 隐藏这种变化。

仅新增时成立的原因是定义本身就是对 cells 取 minimum：

$$
\ell_{\rm new}(p)=\min\{\ell_{\rm old}(p),\min_{c\in C_{\rm added}}[d(p,c)-r]\}.
$$

因此这一步没有引入拟合 tolerance 或额外膨胀。删除时，旧 minimum 可能来自被删除 cell，简单加一个新 minimum 不能撤销它；当前先采取完整重建，之后再研究更细的 component/tile cache。

**不要把 geometry reuse 和联合 BRT reuse 混为一谈。** 一个 obstacle 没变，它的 cells 或 primitive queries 可以复用；但新增另一个 obstacle 可能产生联合 leaking-corner interaction，影响原 obstacle 周围的 BRT。只有整个离散问题相同，才能直接复用完整 BRT；否则先用旧 field 做 warm start，再通过 certificate 和更新处理传播。不能凭“这个 object 没变”就冻结其附近的 PDE nodes。

`ObstacleTracker` 的 stable IDs 适合追踪 object；其 `updated` event 使用 endpoint tolerance，不能替代 exact occupied-mask / `ell` 判断。Per-face primitive query cache 也应使用精确 placement 参数、`V₀` identity、grid 和 query policy；当前新增实现只缓存 `ell`，尚未把 per-face cache 宣称为已完成。

验证 geometry cache（无 PDE solve）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m pytest -q tests/test_observed_reuse.py
```

<a id="boundary-brt-inclusion"></a>
## 7. Geometry coverage 能保证什么？

要区分“detected 线段位于真实边界外侧”和“整个障碍物区域被包含”。令 $K_{\rm phys}$ 是真实障碍物加 footprint 的区域，$K_{\rm rep}=\{p:\ell(p)\leq0\}$ 是本次求解所表示的区域。对相同 dynamics、controls、horizon 和相容的 boundary：

$$
K_{\rm phys}\subseteq K_{\rm rep}
\quad\Longrightarrow\quad
\operatorname{BRT}_T(K_{\rm phys})\subseteq\operatorname{BRT}_T(K_{\rm rep}).
$$

因为无法避免进入较小的区域时，也无法避免进入包含它的区域。若只覆盖一部分 boundary，上面的前提不成立。另一种足够条件是完整的 closed boundary barrier：从它外侧开始的连续 trajectory，进入 obstacle 前必先穿过 barrier；当前局部 open faces 不自动满足这个条件。

对于离散 **value ordering**，还需要共同 monotone operator/grid、有序的 boundary，以及例如 $\ell_{\rm rep}\leq\ell_{\rm phys}$ 的数值条件；单凭几何包含不能比较两种任意 encoding 的 value。

<a id="coverage-plan"></a>
### 7.1 如何检查 detection？

先看 scan 是否实际观测到所讨论的 surface，再依次对比 occupancy、contour samples、fitted C-space boundaries 和最终 `ell<=0` 区域。记录哪里少覆盖、哪里多覆盖、是否误封 passage；不要把 sensing range 外的缺口与已经看到却在转换中丢失的缺口混在一起。具体 case、指标和图片属于 [A1.1](04.1_experiment_a1.1.md)。

![Curve contour 与拟合直线](figures/detect_curve_zoom.png)

**查看 curve fitting：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python scripts/detect_demo.py \
  --seed 0 --polygons 6 --shapes curve --views 30 --scans 5 \
  --range 1.5 --rays 360 --noise 0.01 --res 0.02 --offset 0.124 \
  --out outputs/detection/curves.png
```

这些带 noise 的 demos 用于看 geometry，不是完整 safety proof。当前方法的细节直接在本章维护；旧版本的结果和参数应放在对应实验记录中，以 commit/hash 追溯，不作为理解当前流程的必读跳转。
