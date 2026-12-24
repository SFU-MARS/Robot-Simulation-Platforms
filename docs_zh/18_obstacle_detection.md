# 18 从 Occupancy Grid 到 Obstacle Faces（含 Frontier）

**Unknown policy 更新（2026-12-23）：默认 `unknown=free`。** Python safety-filter API、`run_sim.py`、ROS2 node/launch 和新的 detection-A1 runner 使用 free；occupancy map 仍保留 UNKNOWN，只有已检测的 obstacle faces 进入默认 primitive/BRT。Frontier 只表示 observation boundary，不自动作为 physical obstacle。MPPI 本来就把 unknown 当作可通行。Free 不是“未知区域已证明安全”；需要在后续 A2 中检查 sensing range、occlusion 和 dynamics 的组合。`--unknown occupied` 仍可显式选择保守策略。Frozen `benchmarks/study.yaml` 与既有 scenario manifests 保留显式 occupied 以复现旧结果；新的 A1 runner 在相同 cases 上显式 override policy 并写入独立目录。


**阅读范围：** 本篇讲 LiDAR / occupancy 到 faces 的 detection，不包含完整 PDE 求解过程。Candidate / window / seed 构造见 [46](46_candidate_windows.md)，原始 seed pass 和 stopping / reactivation 见 [48](48_stopping_reactivation.md)。当前优先执行的静态 theory-first A1 验证协议见 [49](49_theory_first_a1.md)。

2026-11-30。本文解释 navigation 如何把累积的 LiDAR 地图转换成 safety filter 使用的直线 `faces`。重点是建立直觉：代码到底输出了什么、三种边界有什么区别，以及 face length 为什么通常会偏长。

更完整的数学定义见 [03 §3.0](03_mapping.md)。对应代码主要在：

- [`occupancy.py`](../nav_core/nav_core/mapping/occupancy.py)：LiDAR scan → occupancy grid；
- [`obstacles.py`](../nav_core/nav_core/mapping/obstacles.py)：occupied cells → obstacles、faces、corners；
- [`boundary.py`](../nav_core/nav_core/mapping/boundary.py)：safe free space 和 frontier edges；
- [`tracking.py`](../nav_core/nav_core/mapping/tracking.py)：跨 control periods 的 stable IDs 和 events。

## 18.1 先记住：这里有三种不同的“边”

它们都来自同一张 `OccupancyGrid`，但用途不同：

| 输出                     | 调用                                                                     | 几何含义                                                                                 | 用途                                                                  |
| ------------------------ | ------------------------------------------------------------------------ | ---------------------------------------------------------------------------------------- | --------------------------------------------------------------------- |
| **Physical faces** | `extract_obstacles(grid, offset=0)`                                    | 包住 detected obstacle boundary 的直线；没有加 robot radius                              | 日志、obstacle events、side-length estimate                           |
| **C-space faces**  | `extract_obstacles(grid, offset=r)`                                    | 在同一套拟合中额外朝 free space 外移 robot footprint radius`r`；open ends 也延长 `r` | safety filter 在这些 faces 上放 HJ primitives                         |
| **Frontier edges** | `boundary_edges(grid, footprint_radius=r)` 中 `kind="frontier"` 的边 | 已知 safe free space 与 unknown space 的分界                                             | `unknown="occupied"` 时也作为 primitives；`unknown="free"` 时不用 |

其中 `r` 是 footprint radius：Burger 为 `0.124 m`，QBot 为 `0.285 m`。

整个流程可以先简化成：

```text
LaserScan + known pose
        ↓
accumulated OccupancyGrid
        ↓
UNKNOWN / FREE / OCCUPIED cells
        ├── extract_obstacles(offset=0) ──→ physical faces + length estimates
        ├── extract_obstacles(offset=r) ──→ C-space obstacle faces
        └── boundary_edges(radius=r) ─────→ frontier edges
                                                   ↓
                              C-space faces + frontier edges
                                                   ↓
                                          place HJ primitives
```

这里做的不是 semantic object detection，也不是从单帧 point cloud 识别“桌子”或“箱子”。它只从累积网格中寻找 connected occupied components，并用少量直线把它们朝 free space 的边界包起来。

想先看图：§18.13 用一个 box 和五个 boxes 把流程走一遍；需要写进 paper：§18.14 给出 algorithm 形式的描述。

## 18.2 输入：OccupancyGrid 里存了什么

每个 grid cell 累积两个计数：

- `hits`：LiDAR ray 在这个 cell 终止；
- `passes`：LiDAR ray 穿过这个 cell。

默认 counting model 按下面的规则分类：

```text
never observed                         → UNKNOWN
hits / (hits + passes) >= tau          → OCCUPIED
otherwise                              → FREE

tau = 0.2
```

`graze=0.3` 还会保护已有 hit evidence 的 cells：一条 ray 只有真正靠近 cell centre 穿过时才增加 `passes`，只擦过 cell corner 不会把 obstacle evidence 清掉。实现见 [`OccupancyGrid.integrate_scan`](../nav_core/nav_core/mapping/occupancy.py#L77)。

后面的 obstacle detector 不再读取 raw scan；它只读取当前的 `grid.state()`。因此所有 faces 表示的是“截至现在，累积地图里已经看到的部分”。还没被 LiDAR 看见的 obstacle surface 不可能出现在 physical faces 里。

## 18.3 `extract_obstacles` 输出什么

入口是 [`extract_obstacles`](../nav_core/nav_core/mapping/obstacles.py)：

```python
om = extract_obstacles(grid, offset=0.0)

om.labels       # 每个 occupied cell 属于哪个 obstacle；0 表示不是 occupied
om.n            # obstacle component 数量
om.faces        # List[Face]
om.corners      # List[Corner]
```

一个 `Face` 包含：

```text
obstacle    obstacle ID
a, b        face 两个端点，world coordinates
normal      指向 free space 的 unit normal
length      ||b - a||
```

一个 `Corner` 表示同一段 obstacle boundary 上两个相邻 faces 的连接处：

```text
faces       两个 face indices
point       交点
turn        两个 faces 的转角
convex      相对 obstacle 而言是否为 convex corner
```

要注意：`Face.length` 是 detector 对“已经看到的这一段 obstacle side”的估计，不是 ground-truth object size。

## 18.4 Physical faces 是怎样得到的

下面按代码执行顺序说明，但把相近的操作合并成六个阶段。

### 阶段 A：把 occupied cells 分成 obstacles

[`label_obstacles`](../nav_core/nav_core/mapping/obstacles.py#L65) 先把 occupied mask 膨胀 `bridge=1` cell，再做 8-connected component labelling，最后只保留原本 occupied 的 cells。

这样做的目的，是避免一两个漏测 cells 把同一面 wall 切成两个 obstacle IDs。代价是两个相距很近或接触的 objects 可能被视为同一个 obstacle。

### 阶段 B：提取 FREE 与 non-FREE 的边界

代码对 `FREE` mask 使用 marching squares，提取 `0.5` contour。可以把它理解为：

```text
FREE cell centre  ── contour ──  OCCUPIED or UNKNOWN cell centre
```

这里的 `0.5` 不是第四种 map state，而是 binary samples `FREE = 1` 与 `non-FREE = 0` 中间的 contour threshold。若一条 grid edge 两端的 cell-centre values 分别为 1 和 0，marching squares 对 scalar field 做 linear interpolation；解 `I=0.5` 后，crossing 正好位于两个 cell centres 的中点。算法对每组 2-by-2 cell centres 的四条边都做这个判断，再按照该组的 binary pattern 连接 crossings。输出因此是一条有顺序的 polyline，而不是无序 point cloud。

得到的 contour 是一串很密的 points。它可能围成 closed loop，也可能因为一端接到 unknown space 而成为 open run。

### 阶段 C：判断每一段边界属于哪个 obstacle

每个 contour point 都查看其后方最近的 non-FREE cell：

- 最近 cell 属于 occupied component `i` → label 为 obstacle `i`；
- 最近 cell 是 unknown 或 map exterior → label 为 `0`，表示 frontier。

contour 按 label 被切成 runs。夹在同一个 obstacle 两段之间、长度不超过 `max_gap=4` 个 contour vertices 的短 frontier gap，会被补成该 obstacle，避免一小块漏测把一条 wall 切断。

`extract_obstacles` 只继续处理 obstacle-labelled runs；frontier 由另一条 pipeline 处理，见 §18.6。

### 阶段 D：把密集 contour 简化成几条直线

每个 obstacle run 会依次经过：

1. `Douglas–Peucker` simplification，默认 tolerance 为 `1.5 cells`；
2. `snap_corners`：marching squares 会把 sharp convex corner 切成一条短 chamfer，代码把它还原成两条长边的交点；
3. `_merge_shallow`：如果 turn `< 20°`，而合并后的 chord 仍能在允许误差内表示所有 contour points，就删除这个 shallow vertex。

这一步的目标不是恢复 object 的每一条 CAD edge，而是得到少量、稳定、足够保守的 straight faces。于是：

- straight noisy wall 通常变成一个 face；
- curved surface 变成多个 short faces；
- 一个 20-sided polygon 的相邻 sides 每次只转 `18°`，可能被合并成 8–9 个 faces。

### 阶段 E：把拟合线向 free space 推到能够包住所有检测点

这是最容易误解、也最重要的一步。

一条 simplified segment 只是 least-detail approximation，可能切进某些 contour points。代码先把每个 contour point 分给最近的 segment，然后沿 free-space normal `n` 测量这些 points 偏出 segment 的距离：

```text
shift = max(0, largest deviation toward free space) + offset
```

再把整条 segment 沿 `n` 平移 `shift`。

直观上，可以想象拿一把直尺拟合 noisy wall，然后把直尺朝 free space 移动，直到所有 detected boundary points 都落在直尺的 obstacle side：

```text
free space
                  final enclosing face
                  ───────────────────
       ·   ·  ·   detected contour points
████████████████  obstacle side
```

因此 face 对已经检测到的 boundary 是 enclosing / conservative 的。`offset=0` 只补偿拟合误差；`offset=r` 还会额外扩张 robot radius。

### 阶段 F：计算 endpoints、faces 和 corners

相邻两条 shifted lines 的交点成为共同 endpoint。open run 的两端没有相邻 line，所以直接使用各自端点；当 `offset>0` 时还会沿 face direction 各延长 `offset`。

最终：

- `face.length = ||b-a||`；
- `< 1 cell` 的 face 被删除；
- 相邻 faces 的 turn `>= 20°` 时记录一个 `Corner`。

主要默认参数汇总：

| 参数             |             默认值 | 作用                                                 |
| ---------------- | -----------------: | ---------------------------------------------------- |
| `bridge`       |             1 cell | 跨过小的 occupied-cell gaps 连接 obstacle components |
| `max_gap`      | 4 contour vertices | 补上同一 obstacle 中间的短 frontier gap              |
| `tol`          |          1.5 cells | Douglas–Peucker line-fit tolerance                  |
| `min_turn_deg` |               20° | 小于该角度的 shallow turn 尝试合并                   |
| `min_len`      |             1 cell | 删除更短的 faces                                     |
| `offset`       |          0 或`r` | physical faces 或 C-space faces                      |

## 18.5 从 physical face 到 C-space face

同一张地图会调用 `extract_obstacles` 两种方式：

```python
physical = extract_obstacles(grid, offset=0.0)
cspace   = extract_obstacles(grid, offset=profile.footprint_radius)
```

这两次调用会分别从 grid 拟合 faces；C-space faces 不是在调用结束后简单复制 physical faces，而是在 line-shift 阶段额外加入 `r`。几何关系可以理解为：

```text
            free space
────────────────────          C-space face, offset = r
          ↑ r
────────────────────          physical face, offset = 0
████████████████████          physical obstacle side
```

在 C-space 中，robot 被当作 point，obstacle 向 free space 扩张 footprint radius `r`。open ends 也延长 `r`，所以 corner 是 square expansion，比真实 circular Minkowski sum 的 round corner 更保守。

[`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) 使用 C-space faces，并通过 [`place_faces`](../nav_core/nav_core/safety/scene.py#L143) 把 offline `V0` primitive 放在每条 face 上。primitive 采用 inward placement：primitive rectangle 的 free-facing side 与 C-space face 重合，rectangle thickness 位于 obstacle side。

所以完整关系是：

```text
detected obstacle cells
    → enclosing physical face
    → expand by robot radius
    → C-space face
    → place an HJ primitive
```

## 18.6 Frontier edge 是怎样得到的

### Frontier 是什么

`frontier` 是 known safe free space 与 unknown space 的边界。它不一定对应真实 wall；很多 frontier 只是 LiDAR range limit 或 obstacle 后方的 occlusion shadow。

在 `unknown="occupied"` 模式下，unknown space 被视为 blocked，因此 frontier 也必须进入 safety model。在 `unknown="free"` 模式下，不加入 frontier。

### 提取过程

[`boundary_edges`](../nav_core/nav_core/mapping/boundary.py#L166) 的处理过程是：

1. `safe_free_mask(grid, footprint_radius=r)` 删除距离 OCCUPIED、UNKNOWN 或 map exterior 不足 `r` 的 free cells；
2. 对 safe mask 做 marching squares；
3. 查看每个 boundary point 后方最近的 blocked cell：OCCUPIED → `obstacle`，UNKNOWN → `frontier`；
4. 分段后做 Douglas–Peucker 和 `snap_corners`；
5. 删除长度 `< 0.5 cell` 的 edges。

这里的 safe mask 已经按 footprint radius 收缩，所以 frontier 不再做一次 `offset=r` 平移。

### Frontier 与 obstacle face 的区别

|                          | C-space obstacle face         | Frontier edge                |
| ------------------------ | ----------------------------- | ---------------------------- |
| 背后是什么               | detected OCCUPIED cells       | UNKNOWN cells / map exterior |
| 是否做 enclosing shift   | 是                            | 否；safe mask 已经收缩       |
| 是否 merge shallow turns | 是                            | 否                           |
| 是否稳定                 | 随 obstacle evidence 逐渐稳定 | 经常随每次 scan 向外移动     |
| 是否进入 primitive union | 是                            | 仅`unknown="occupied"` 时  |

`SceneFilter` 先加入 C-space obstacle faces，再把 frontier edges 接在后面，一起交给 `place_faces`。

Corner local update 默认只修 obstacle-face pairs，不修带 frontier 的 pairs（`corner_frontier=False`）。原因是 frontier 每次 scan 都可能移动，容易让 corner window 不断失效；frontier primitive 仍然一直保留在 ordinary primitive union 中。实验中不修 frontier corners 节省了 23–32% 的 corner computation，collision 结果没有变化，见 [13 §13.7](13_online_local_update.md)。

在 obstacle face 接到 frontier 的位置，C-space open end 会延长 `r`。两条属于不同 runs 的 faces 因此可能在 corner 内部交叉。`find_corners` 现在先检查 segment intersection，所以这种 crossing 也会被识别为 corner；2026-11-29 以前的版本会漏掉，见 [13 §13.9](13_online_local_update.md)。

## 18.7 每个 control period 都重新检测，Tracker 负责稳定 ID

地图是 accumulated 的，但 geometry extraction 每个 control period 都重新执行：

```text
current accumulated grid
        ↓
extract obstacles and fit faces from scratch
        ↓
ObstacleTracker matches new components to previous stable IDs
```

因此这里没有对 raw LiDAR points 做 scan-to-scan data association。`ObstacleTracker` 只在 extraction 之后，根据 occupied-cell overlap 匹配 obstacle components：

- 新 component 与旧 component 有最多 shared cells → 继承旧 ID；
- 多个旧 components 合成一个 → `merged`；
- 一个旧 component 分裂 → 主要部分保留 ID，其他部分为 `split`；
- face 数量、corner 数量或 endpoints 明显变化 → `updated`；
- component 消失 → `removed`。

小于 4 cells 的 component 会被追踪，但暂时不发布 event，避免单个 noisy hit 产生大量日志。

Stable ID 不会冻结 face geometry。随着地图看到更多 obstacle，使用同一个 ID 的 faces 仍然可以增长、合并、分裂或移动。

当前有两个用途相近但独立的 tracker：

- ROS node 对 physical faces 做 tracking，用于 `/obstacle_events` 和 visualization；
- `SceneFilter` 对 C-space faces 做 tracking，保存 stable obstacle IDs 和本周期的 diagnostic events。

Local corner update 不直接由这些 events 触发；它每个 period 都从当前 placed faces 找 corners，并比较 face geometry 是否变化到足以让已有 window stale。

## 18.8 只看到 obstacle 一部分时会发生什么

一个 side 只被 LiDAR 看见一小段时，detector 只能为这段 visible boundary 生成 face。随着 robot 移动和地图累积，visible extent 通常增长，但 refitting 可能让 face 数量和 individual endpoints 暂时变化；不能假设每一条 face 都逐周期单调变长。

下面的实验让 robot 围绕一个 6-sided polygon 观察。真实 perimeter 为 `1.71 m`，其中有一个 concave vertex；LiDAR range `0.8 m`，range noise `1 cm`：

| 观察角度              | −90° | −60° |  0° | 30° | 60° | 90° | 120° |   完全看见后 |
| --------------------- | -----: | -----: | ---: | ---: | ---: | ---: | ----: | -----------: |
| detected faces        |      3 |      4 |    4 |    4 |    6 |    8 |     6 |            6 |
| face lengths 总和     |   0.66 |   0.87 | 1.03 | 1.31 | 1.47 | 1.62 |  1.90 | 1.91–1.92 m |
| visible true boundary |    35% |    52% |  55% |  69% |  81% |  91% |  100% |         100% |
| nearby frontier edges |      4 |      7 |    4 |    5 |    5 |    2 |     1 |            0 |

完全看见后，6 个 detected faces 对应 6 条真实 sides；真实 `0.50 m` 的底边估计为 `0.56 m`。总长度比 perimeter 大约 11%，主要来自 enclosing shift 和 corner endpoint displacement。

这个例子也说明：frontier 不是额外的 obstacle surface。obstacle 没看全时，frontier 封住 unknown side；看全以后，这些 nearby frontier edges 自然消失。

## 18.9 Curved surfaces 怎样表示

detector 的输出永远是 straight faces，所以 circle 或 ellipse 会变成 enclosing polygon。Marching squares 先在 occupied cells 外得到密集、略带 stair-step 的 contour；Douglas--Peucker 在偏差不超过 fitting tolerance 时，把连续 arc samples 替换成 chords；enclosing shift 再把每条 chord 朝 free space 推，直到分配给它的所有 contour samples 都落在 obstacle side。相邻 shifted lines 求交后，结果看起来像包在 detected curve 外的一圈 tangent-like polygon：

```text
              enclosing faces
             ____----____
          __/             \__
        /      detected       \
       |        curve           |
        \                       /
          --__             __--
              ----_____----
```

在直径 `20–33 cm`、map resolution `2 cm` 的实验中：

- 每条 curve 生成约 7–9 个 faces；
- face 到真实 curve 的距离约 2–4 cm；
- 46 个 faces 的 length error 平均 `+3.1 cm`，最大 `+6.7 cm`。

用当前代码重跑 checked-in experiment：6 个 circles / ellipses、30 个 LiDAR viewpoints、每个 viewpoint 5 帧 scan、360 rays、`1 cm` range noise、`2 cm` cells，得到 `46` 个 physical faces；六条 curves 分别被表示成 `8, 7, 8, 8, 7, 8` 个 faces。只统计 fully seen curve portions，face-length error 的 mean 为 `+3.1 cm`，median absolute error 为 `2.9 cm`，maximum absolute error 为 `6.7 cm`。复现时请比较几何统计量，绘图环境不同可能产生不同的 PNG 文件。

curvature 越大，在同一 simplification tolerance 下需要的 faces 越多。较大的 tolerance 会产生更少、更长的 chords，但需要更大的 enclosing shift；较小的 tolerance 会用更多、更短的 faces 跟随 curve。最终 faces 位于 detected curve 的 free-space exterior，因此 conservative 地包住 detected boundary；这不代表 unseen physical surface 已经被重建。

![Curved obstacles represented by enclosing straight faces。Blue dashed curves 是 ground truth；detected straight faces 及其 normals 形成 outer polygon。](figures/detect_curve_zoom.png)

复现命令：

```bash
cd nav_core
PYTHONPATH=. python scripts/detect_demo.py \
  --seed 0 --polygons 6 --shapes curve --views 30 --scans 5 \
  --range 1.5 --rays 360 --noise 0.01 --res 0.02 --offset 0.124 \
  --out outputs/detect_curve.png
```

## 18.10 Face length 有多准确

[`detect_demo.py`](../nav_core/scripts/detect_demo.py) 用随机 straight-sided polygons、circles 和 ellipses 模拟 360-ray LiDAR，再用 navigation 中完全相同的 `OccupancyGrid` 和 detector 估计 faces。

只统计对应 true boundary 已经完整看见的 faces：

| 场景                                 | faces | mean error | median absolute error | maximum absolute error |
| ------------------------------------ | ----: | ---------: | --------------------: | ---------------------: |
| 6 个随机 polygons，3 个 viewpoints   |    15 |    +1.9 cm |                2.1 cm |                 9.4 cm |
| 同样 polygons，30 个 viewpoints      |    25 |    +3.6 cm |                4.5 cm |                12.1 cm |
| circles / ellipses，30 个 viewpoints |    46 |    +3.1 cm |                2.9 cm |                 6.7 cm |

误差大多为 positive，也就是 faces 偏长。这符合 enclosing design，但要注意：“偏长”只说明 detected boundary 被保守包住，并不代表 unseen obstacle geometry 已经被覆盖。

主要误差来源：

1. **Grid discretization**：obstacle surface 穿过的 cells 本身就有约一个 cell 的厚度；
2. **Largest-deviation shift**：整条 face 的 shift 由最外侧 contour point 决定，一个 outlier 可以把整条 line 推出 1–2 cells；
3. **Sharp corners**：shifted lines 的交点会随 corner angle 放大 endpoint error，角越尖越明显；
4. **Shallow-turn merging**：两条真实 sides 的 turn `<20°` 时，可能合成一个更长的 face；
5. **Residual chamfers**：非常尖的 corner 有时仍会留下 6–9 cm 的 short diagonal face。

### Closed contour seam 修复

Douglas–Peucker 必须保留 polyline 的 first point。对于 closed contour，这个 first point 可能恰好落在一条 straight side 的中间，于是同一条 side 会被错误拆成两个 faces。

现在 [`_run_faces`](../nav_core/nav_core/mapping/obstacles.py#L142) 会先做一次 rough simplification，找到 turn 最大的真实 corner，再把 closed contour 从该 corner 开始。回归测试 `test_closed_outline_does_not_split_a_side_at_its_seam` 使用保存的真实 grid [`closed_outline_grid.npz`](../nav_core/tests/data/closed_outline_grid.npz)。修复后前面的 6-sided polygon 完整观测时稳定为 6 个 faces。

## 18.11 两套 corner detection 不要混在一起

系统里有两种 corner：

| Corner source                    | 找什么                                                      | 用途                                        |
| -------------------------------- | ----------------------------------------------------------- | ------------------------------------------- |
| `ObstacleMap.corners`          | 同一个 boundary run 上相邻 faces 的交点                     | obstacle description、events、visualization |
| `fast_brt.corner.find_corners` | 所有 placed face pairs 中 endpoint 相接、相近或相交的 pairs | local HJ corner update                      |

第二种更广：它可以找到不同 runs、不同 obstacle IDs 之间的近邻，也可以找到内部 crossing faces。因此 local update 不能只依赖 `ObstacleMap.corners`。

`convex` / `concave` 都是相对 obstacle geometry 而言：

| 类型                    | 例子                                                       | Primitive union 的典型 leakage   |
| ----------------------- | ---------------------------------------------------------- | -------------------------------- |
| convex obstacle corner  | box 的 outside corner                                      | 较小，约`0.15 turning radius`  |
| concave obstacle corner | L-shaped wall 的 inside corner；free-space wedge`<180°` | 较大，可接近`1 turning radius` |

[`corner_concave`](../fast-brt/fast_brt/corner.py#L548) 用 face geometry 区分这两类；crossing faces 计为 concave。Corner-window grouping 和 local update 见 [13](13_online_local_update.md) 与 [16](16_safety_conditions.md)。

## 18.12 如何复现和读图

```bash
cd nav_core
PYTHONPATH=. python scripts/detect_demo.py
PYTHONPATH=. python scripts/detect_demo.py --views 30 --out outputs/detect_demo_full.png
PYTHONPATH=. python scripts/detect_demo.py --shapes curve --views 30 --out outputs/detect_curve.png
PYTHONPATH=. python scripts/detect_demo.py --noise 0.02 --range 0.8 --seed 2
```

`--shapes` 可以是：

- `poly`：straight-sided random polygons；
- `curve`：circles 和 ellipses；
- `mixed`：两者混合。

脚本输出的三栏总览图按下面的顺序读：

1. occupancy map、ground-truth objects 和 LiDAR viewpoints；
2. physical faces，以及 `estimated / true` length、convex ▲ 和 concave ● corners；
3. C-space obstacle faces 和 grey dashed frontier edges。

放大图中，blue dashed lines 是 true sides，red lines 是 detected faces，编号与 terminal table 对应：

- [partial observation](figures/detect_partial.png)
- [fully observed polygons](figures/detect_full_zoom.png)
- [curved surfaces](figures/detect_curve_zoom.png)

调试 navigation 中的 obstacle detection 时，建议依次检查：

```text
1. grid.state() 是否把 cells 正确分成 UNKNOWN / FREE / OCCUPIED
2. extract_obstacles(offset=0) 的 physical faces 是否合理
3. extract_obstacles(offset=r) 的 C-space expansion 是否合理
4. boundary_edges(radius=r) 的 frontier 是否符合 unknown policy
5. ObstacleTracker events 是否只是 ID/geometry updates，而不是地图分类错误
```

这样可以先区分问题来自 mapping、line fitting、footprint expansion，还是 tracking，而不是把所有异常都归到 “obstacle detection” 上。

## 18.13 用图走一遍：一个 obstacle 和多个 obstacles

先看结论：

- **C-space face 的长度就是 primitive 的长度**：safety filter 在每条 C-space face（以及每条 frontier edge）上放一个 primitive，primitive rectangle 的长度 `L = ‖b − a‖`（短于 `L_min` 时对称延长），BRT 由 `V₀` 平移、旋转后减去只和 `L` 有关的常数得到。physical face 的 length 只用于日志和 events。
- **obstacle 的个数由 connectivity 决定，不由 object 的个数决定**：接触或相距不超过 1 cell 的 objects 会合成一个 obstacle。
- **safety filter 不看 obstacle ID**：所有 faces 都进 primitive union；local update 用 `find_corners` 在所有 faces 之间找 corners，也包括不同 obstacles 之间的近邻。

三张图都由 [`detect_examples.py`](../nav_core/scripts/detect_examples.py) 生成（360-ray LiDAR，1 cm range noise，2 cm cells），用的是 navigation 里同一套 `OccupancyGrid`、`extract_obstacles` 和 `boundary_edges`。

### 流程分步图

![detection pipeline](figures/detect_pipeline.png)

从左到右对应 §18.4 的阶段：

1. **OccupancyGrid**：white = FREE，black = OCCUPIED，grey = UNKNOWN；黑色 cells 连成的一块就是一个 obstacle（阶段 A）。
2. **contour 和 labels**：FREE mask 的 0.5 contour 是一串很密的 points；每个 point 看后方最近的 non-FREE cell，属于 obstacle（purple）或 unknown（frontier，orange）（阶段 B、C）。这个 box 已经看全，所以都是 purple。
3. **simplification**：Douglas–Peucker、`snap_corners`、合并 `< 20°` 的 turns，得到几条 straight segments（green）。它们会切进一些 points（阶段 D）。
4. **enclosing shift**：每条 segment 朝 free space 推到所有 points 都在它的 obstacle side，得到 physical faces（red，数字是 `Face.length`）；再加 robot radius `r` 得到 C-space faces（dash-dot），primitives 放在这上面（阶段 E、F 和 §18.5）。

### 例子 1：一个 0.40 m × 0.20 m 的 box

![example 1](figures/detect_example1_one_box.png)

**(a) 只从南边看一次**：1 个 obstacle、3 个 physical faces。南边整条都在视野里，但估成 `0.32 m`，两端各有一个 `0.08 m` 的斜面：边界在两个 corners 拐进了 occlusion shadow，拐弯的部分被拟合成短 faces。三条合起来覆盖 x ∈ [−0.23, 0.22]，包住了看到的部分。box 的北侧和两侧还没看到，由 frontier edges（orange）封住。

**(b) 绕一圈之后**：6 个 faces，而真实是 4 条 sides：

| 真实 side | 估计                                                                   |
| --------- | ---------------------------------------------------------------------- |
| 东 0.20 m | 0.24 m                                                                 |
| 西 0.20 m | 0.21 m                                                                 |
| 南 0.40 m | 0.32 + 0.12 m（noise 造成一个 21° 的 kink，刚好超过 20° 的合并阈值） |
| 北 0.40 m | 0.39 + 0.10 m（西北角留下一个 residual chamfer）                       |

这正是 §18.10 列的误差来源：faces 偏长（enclosing 和 grid discretization）、接近阈值的 kink、残余 chamfer。都是保守方向，但“一条 face 对应一条真实 side”并不总成立。

### 例子 2：五个 boxes 变成三个 obstacles

![example 2](figures/detect_example2_five_objects.png)

真实情况：A（0.30 × 0.30）和 B（0.30 × 0.20）接触；C、D（0.20 × 0.20）之间有 2 cm gap；E（0.20 × 0.20）单独。五个 viewpoints 各扫一次：

| objects | obstacle | faces | 说明                                                                             |
| ------- | -------- | ----- | -------------------------------------------------------------------------------- |
| A + B   | 2        | 7     | 接触，合成一个；B 接到 A 的地方是一个**concave corner**（green dot）       |
| C + D   | 1        | 6     | 2 cm gap ≤ 1 cell，被`bridge=1` 连上；西侧一条 `0.43 m` 的 face 横跨 C 和 D |
| E       | 3        | 4     | `0.24–0.26 m`，真实都是 `0.20 m`                                            |

由此可以看出：

1. 合并之后，face length 描述的是合并体的外轮廓（例如 C + D 的 `0.43 m`），不再对应单个 object 的 side；但 robot 要绕开的本来就是外轮廓，safety 不受影响。
2. 合并会产生 concave corner，这正是 primitive union 漏得最多、需要 local update 的地方（§18.11）。
3. 小 object 的相对误差更大：E 每条 side 偏长 4–6 cm，相对约 20–30%，因为偏差是按 cells 计的固定量。

`ObstacleTracker` 在这个地图上发出 3 个 `new` events，对应三个 obstacles。

## 18.14 Algorithm 形式（paper 写法）

### 问题设定

robot pose 已知，每个 control period 得到一帧 2D scan。目标是维护一组线段 `F = {(a_k, b_k, n_k)}`（`n_k` 指向 free space），满足：

1. **enclosing**：所有已观测到的 obstacle boundary points 都在线段的 obstacle side；
2. **compact**：段数少、几何稳定，可以直接放 HJ primitives。

### Algorithm 1：occupancy update（每帧 scan）

```text
Algorithm 1  OccupancyUpdate(grid, pose x_k = (p_k, θ_k), scan Z_k = {(φ_j, r_j)})
 1: for each ray j with r_j ≥ r_min and r_j ≠ NaN do
 2:     u_j ← (cos(θ_k + φ_j), sin(θ_k + φ_j));  ρ_j ← min(r_j, R)
 3:     if r_j < R then H ← H ∪ {cell(p_k + r_j u_j)}                  ▷ hit cell
 4:     P ← P ∪ {cell(p_k + t u_j) : 0 ≤ t < ρ_j − δ/2}                 ▷ traversed cells
 5: P ← P \ H;  drop from P every cell with hits > 0 that no ray passes within γδ of its centre   ▷ graze guard
 6: h_c ← h_c + 1 for c ∈ H;   m_c ← m_c + 1 for c ∈ P
 7: s(c) ← OCC if h_c ≥ τ (h_c + m_c) > 0;  FREE if h_c + m_c > 0;  else UNK      ▷ τ = 0.2
```

这是 known-pose counting model（reflection map）：`h / (h + m)` 估计 ray 在该 cell 被挡住的频率。

### Algorithm 2：face extraction

```text
Algorithm 2  ExtractFaces(s, offset)                    ▷ offset = 0: physical, = r: C-space
 1: O ← {c : s(c) = OCC};  label ← CC₈(dilate₁(O)) ∩ O        ▷ obstacles = connected occupied components
 2: Γ ← MarchingSquares(1[s = FREE], level 1/2)              ▷ dense boundary polylines (closed or open)
 3: for each q ∈ Γ: ℓ(q) ← label(nearest non-FREE cell to q) ▷ 0 if UNK / outside: frontier
 4: split Γ into maximal runs of constant ℓ; give short 0-runs (≤ g vertices) between equal labels that label
 5: for each run ρ with ℓ(ρ) = i > 0 do
 6:     if ρ is closed then rotate ρ to start at the sharpest vertex of DP(ρ, ε)
 7:     V ← MergeShallow(SnapCorners(DP(ρ, ε)), ψ_min, 2ε)    ▷ a few straight segments
 8:     for each segment k = [v_k, v_k+1] of V do
 9:         n_k ← unit normal of the segment pointing into FREE space
10:         Q_k ← points of ρ whose nearest segment is k
11:         s_k ← max(0, max_{q ∈ Q_k} (q − v_k)·n_k) + offset    ▷ enclosing shift
12:         line_k ← {x : (x − v_k)·n_k = s_k}
13:     a, b ← intersections of consecutive lines; extend the free ends of an open run by offset
14:     emit faces (a_k, b_k, n_k, i) with ‖b_k − a_k‖ ≥ min_len, and a corner where turn ≥ ψ_min
15: return faces, corners
```

参数：`ε = 1.5 cells`，`ψ_min = 20°`，`g = 4`，`min_len = 1 cell`。第 1 行对应流程图第 1 步，第 2–4 行对应第 2 步，第 6–7 行对应第 3 步，第 8–14 行对应第 4 步。

### Algorithm 3：primitive placement

```text
Algorithm 3  PlacePrimitives(C-space faces F_c, frontier edges F_u, V₀)
 1: for each segment f = (a, b, n) ∈ F_c ∪ F_u do
 2:     L ← max(‖b − a‖, L_min);  g_f ← (centre behind the face by half the thickness, heading of b − a)
 3:     V_f(x) ← V₀(g_f⁻¹ x) − shift(L)                        ▷ BRT of a rectangle of length L
 4: V(x) ← min_f V_f(x);  repair V at corners by the stationary local update
```

### 性质

> **Proposition (enclosing).** For every observed boundary point `q` of run `ρ` assigned to face `k`, `(q − a_k)·n_k ≤ s_k − offset`: all observed obstacle boundary points lie on the obstacle side of the face's line, and a C-space face keeps an extra margin `offset = r`.

这只对**已观测到的** boundary 成立。没看到的 surfaces 不在任何 face 里，靠 frontier edges（`unknown="occupied"`）进入 safety model。

### 可直接改写的段落

> We maintain a known-pose occupancy grid with a counting model: each cell accumulates the number of LiDAR rays that end in it (hits) and that traverse it (passes), and is classified as occupied when the hit ratio exceeds τ = 0.2. Obstacles are the 8-connected components of occupied cells after a one-cell dilation, so touching objects form a single obstacle. We extract the boundary of the free space as the 1/2-level set of the free-cell indicator, label each boundary point by the component of its nearest non-free cell (or as frontier when that cell is unobserved), and fit each obstacle-labelled run with a few straight segments (Douglas–Peucker with tolerance 1.5 cells, corner snapping, and merging of turns below 20°). Each segment is then translated along its free-space normal by the largest deviation of the boundary points it represents, so that every observed boundary point lies on the obstacle side; consecutive translated lines are intersected to obtain the face endpoints. Translating by an additional robot radius r yields configuration-space faces, on each of which we place a primitive whose length equals the face length.
