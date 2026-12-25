# 02 Online detection：从 LiDAR 到 primitive geometry

更新：2026-12-24。

机器人从 unknown map 开始，将累积 scan evidence 转成 fitted C-space faces，再放置 inward rectangles 复用 cached primitive。Detection 不重建未观测的 physical obstacles。当前 runtime 和 detection follow-up 的 **unknown 默认 free**；历史 occupied-policy 结果另外归档。

**Triangle terminal generality 对照（2026-12-24）：** 规则固定、无 case-specific 调参；cached rectangle `V₀` 只提供 initializer，terminal 使用精确 joint triangle。A09 恢复了大 rectangle 版本误判的 safe samples，但 A01 留有 0.348 mm 的 target gap，且该点已有 occupied-cell collision evidence。保留为 ablation；下一步以明确的 observed collision geometry 建立 coverage 条件。[全部 protocol、结果和反例](experiment_a1_1_detection.md#triangle-terminal-ablation)。

**Joint-aware placement 原型（2026-12-24）：** 已完成 32-case geometry audit 与 Burger A09 / forward-only QBot A04 两例 complete max/min；两例均通过 matched-geometry strict checks。A09 的 4 个已证 unsafe 漏判修复，同时 7 个 physical-safe samples 新变为负值；保留 opt-in，先优化覆盖与保守性的权衡。8 个 negative controls 未触发 patches。详见 [算法、前后图和结果](experiment_a1_1_detection.md#joint-placement-prototype)。

## 1. 术语与 data flow

| Term | 含义 |
|---|---|
| Physical obstacle | 真实场景几何，用于合成 sensing 和评估 |
| Physical C-space obstacle boundary | Physical obstacle 经 robot footprint 膨胀后的边界 |
| Detected physical face | 从观测 occupancy 拟合、未加 footprint offset 的 enclosing face |
| Detected C-space obstacle boundary | 加 robot-radius offset 的 fitted face；当前 gallery 的 orange |
| Rectangle approximation | 用于实例化 $V_0$ 的有限厚度 inward geometry |
| Frontier | Observed/unobserved 分界，不自动代表 obstacle |

![Detection pipeline](figures/detect_pipeline.png)

```text
scan + timestamped sensor pose
  → occupancy evidence: FREE / OCCUPIED / UNKNOWN
  → obstacle components 与 FREE/non-FREE contours
  → obstacle-labelled runs → simplified enclosing faces
  → footprint offset + endpoints → C-space faces
  → inward rectangles → actual cached V0 queries
```

MPPI 和 HJ 使用同一份累积观测；navigation 时都不预先获得完整 obstacle map。Simulator ground truth 只负责 ray casting、scenario feasibility 和 scoring。

## 2. 从 scan 到 occupancy evidence

Rays 按 sensor range 和 pose 更新经过的 free cells 以及有限距离 hits。UNKNOWN 保持独立状态；ROS 用 pose history 对应 scan timestamp。Sensor mounting offset 和角度采样来自 robot/sensor profile，细节见 [mapping reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/03_mapping.md) 和 [ROS interface](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/06_simulation_and_ros.md)。

`unknown=free` 是 query/geometry policy，不删除 UNKNOWN evidence。显式 `unknown=occupied` 会额外把 frontier 加入 modeled obstacle boundary，历史 study manifests 记录了这个选择。

## 3. 按执行顺序的 face extraction

| Stage | 操作 | 关键限制 |
|---|---|---|
| Components | Occupied mask 膨胀辅助 bridge、8-connected labeling，再保留原 occupied cells | 很近的 objects 可能共享 ID |
| Contour | FREE mask 上 0.5 marching squares | 是 FREE/non-FREE 样本边界，不是 CAD edge |
| Labels/runs | 归属 occupied component 或 frontier，补同一 object 的短 gap | Occlusion 可拆分或连接 runs |
| Simplification | Douglas–Peucker、corner snapping、shallow-turn merging | 更少 segments 可能需要更大 enclosing shift |
| Enclosing lines | 给 segments 分配 contour samples，向 free space 推移 | 只建立 line-side 性质，不是全局 physical coverage |
| Offset/endpoints | 加 footprint offset，求相邻 shifted lines 交点，延长 open ends | Finite segments 和 corners 处理仍影响 coverage |

对 anchor 为 $a$、朝 free space 的 normal 为 $n$ 的 segment，assigned samples 为 $p_j$、footprint offset 为 $r$：

$$
\delta=\max\{0,\max_j n^\top(p_j-a)\}+r.
$$

将 line 移动 $\delta n$，可对这些 assigned samples 建立局部 enclosing half-plane relation。它**不能证明**最终有限 thin rectangles 的 union 包含所有 observed occupied cells、全部 physical C-space boundary 或未观测区域。Endpoint joins、labels、短面删除和后续 placement 都需要考虑。

| Parameter | Detector default | 作用 |
|---|---:|---|
| `bridge` | 1 cell | 跨小 evidence gaps 连接 components |
| `max_gap` | 4 contour vertices | 补同一 obstacle 的短 frontier gap |
| `tol` | 1.5 cells | Fit tolerance；caller 可以覆盖 |
| `min_turn_deg` | 20° | Corner / shallow-merge threshold |
| `min_len` | 1 cell | 移除更短 faces |
| `offset` | 0 或 radius | Physical / C-space extraction |
| `short_face_support` | 显式 option | 用相邻 contour support 重拟合短 chords |

完整原始 pseudocode、endpoint construction 和单/多障碍物例子保留在 [detection archive](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/18_obstacle_detection.md)。代码见 [obstacles.py](../nav_core/nav_core/mapping/obstacles.py)。

## 4. Footprint、短面与 placement

`extract_obstacles(grid, offset=0)` 和 `extract_obstacles(grid, offset=radius)` 都从 grid 重新拟合。Open endpoints 沿 tangent 延长 offset；joined lines 可能形成 square corner，与 circular footprint 的 rounded Minkowski boundary 不同。这可能在 PDE update 前就封闭窄通道。

Short-face support 用 contour support 改善短 chord 方向并保留 enclosing construction；它与 primitive minimum-length extension 不同。历史 normal-QBot 的 `6 cm + short_face_support` 中，6 cm 是 4-cm map 上的 1.5 cells，不是 Burger 2-cm map 上也必须采用的统一物理 tolerance。

Inward placement 将 rectangle free-facing edge 对齐到 detected C-space face；length、thickness、minimum-length extension、long-face collapse 见 [primitive](01_primitive.md)。更精细 fitting 会增加 segments、candidate pairs 和 PDE 工作量，应同时比较 coverage、误封通道与 computation。

## 5. Frontier policy 与 geometry changes

当前 free policy 不放置 frontier primitives。Occupied policy 可能在 sensing range 或 occlusion 边界封闭空间；历史通道问题有一部分来自这个模型，而不是真实墙壁。Free policy 又可能导致较晚发现障碍物，因此 sensing range、dynamics、occlusion 和 publication delay 仍需配对 navigation 验证。

Geometry 每次从 accumulated map 重新提取。`ObstacleTracker` 按 occupied-cell overlap 匹配，记录 new、merged、split、updated、removed。稳定 obstacle ID 不等于 faces 固定。ROS tracker 描述 physical faces；`SceneFilter` 独立追踪其 C-space geometry。

Local-update jobs **不只是由 tracker event 触发**：每轮对当前 placed faces 做 pairing/grouping，并与可复用 window geometry 比较。Associated geometry 未改变时可以在 tolerance 下复用；新 observations、refitting、normal、endpoints、frontier 消失，都可能在 physical object 静止时改变 field。见 [candidate windows](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md) 和 [online conditions](03_local_update.md#local-execution)。

Detector corners 连接同一 contour 的相邻 faces；local-update candidates 还可能来自跨 run/object、接近的 endpoints 和 crossing segments。Detector corner list 不是完整 PDE seed list。

## 6. 如何评估准确性

- **Geometry diagnostics**：比较 observed contour samples、fitted faces、真实 C-space boundary 与 placed rectangles，分别统计 under-coverage、excess coverage、人工封闭通道。
- **Detection follow-up**：一次 initial scan 后冻结 geometry，再比较 solver。32 次 scan/geometry replays 和 independent cached-query checks 已保留，但 solver pass count 不是 detection-coverage theorem。
- **Navigation diagnostics**：跨 map/window revisions 固定 robot state，区分 perception jump 和 query-window switch，再看实际 command / trajectory。

![曲线边界与 fitted faces](figures/detect_curve_zoom.png)

历史 curved-obstacle 实验产生多个 tangent-like segments；有限 noisy polygons/curves 不能证明任意位置的 coverage。后续 coverage benchmark 需要分别定义 visibility、masks、robot footprint、几何 coverage/distance criteria 和 endpoint/corner 处理。Physical-reference 数值误差另见 [audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。


**Sensing-scope correction（2026-12-24）：** 先排除 sensing range / observation 不完整的 cases。完整 physical-obstacle range gate 通过 Burger 6/16、forward-only QBot 7/16；Burger A04/A08/A11 与 QBot A03 移出主诊断组。优先 A09：全部 obstacles 在 0.8 m range 内，两个 front faces 均有无遮挡与 scan evidence，但 represented rectangles 仍有 endcap gap。完整 range、完整 observation、完整 collision-target coverage 分别验收。[筛选标准与结果](experiment_a1_1_detection.md#sensing-scope-gate)。

**A1.1 geometry diagnosis（2026-12-24）：** 32/32 scan snapshots 已复现原 faces。A09 的 faces 共享端点，缺口在有限 inward rectangles 的 endcaps 后方；A04/A11 分属不同 occupancy components，未作 C-space 联合连接；A08 缺 local face。该历史诊断按上方 sensing gate 重新筛选后再决定修复。[证据、逐 case 统计与图](experiment_a1_1_detection.md#endpoint-diagnosis)。

**A1.1 joint coverage：** Burger A09 与 forward-only QBot A04 都存在“faces 已连接、独立 inward rectangles 漏掉 joint 内侧”的结构。缺口在 `(a,b,normal)` → rectangle union 的 region construction 阶段出现；不是把已有 polygon 删除，也不是 speed dimension 引起。[逐步定位与配图](experiment_a1_1_detection.md#joint-construction-step)。

<a id="boundary-brt-inclusion"></a>
### 6.1 Boundary coverage 何时能推出 BRT inclusion？

这里必须区分 **orange fitted segments** 与 PDE 实际使用的 **filled rectangle union**。令 $K_{\rm phys}$ 为真实 physical obstacles 经 robot footprint 膨胀后的 collision set，$K_{\rm rep}=\bigcup_iR_i$ 为 placed rectangles 的 union；在完整 state space 中，将这些 XY sets 与允许的 heading/speed axes 作笛卡尔积。

对相同 dynamics、admissible controls、horizon $T$ 和相容的 domain/boundary 语义，连续 avoidance BRT 满足：

$$
K_{\rm phys}\subseteq K_{\rm rep}
\quad\Longrightarrow\quad
\operatorname{BRT}_T(K_{\rm phys})\subseteq
\operatorname{BRT}_T(K_{\rm rep}).
$$

理由是每条进入 $K_{\rm phys}$ 的 trajectory 同时进入 $K_{\rm rep}$；如果所有 admissible controls 都无法避免前者，也无法避免后者。它说明扩大 collision target 会扩大或保持 unsafe BRT，不要求两套 value 的数值相同。

**完整 boundary barrier 是另一个充分条件，但有明确作用域。** 若整个 $\partial K_{\rm phys}\subseteq K_{\rm rep}$，对从 $K_{\rm phys}$ 外部出发的连续 trajectories，进入 physical collision set 必先穿过这层 barrier。因此在这些初始 states 上也可推出包含关系，即便 rectangle union 没有填满 obstacle 内部。若覆盖的是更外侧的 enclosing closed boundary，initial state 还需在该 enclosing region 外部。这使用 closed-set collision / 接触即碰撞的定义；不是有限 grid 上严格负值计数的自动证明。

当前 detector 输出的是局部、可能 open 的 finite segments，而不是已经认证的完整 closed barrier。某段 orange line 在真实边界外侧，只建立局部 line-side 关系；经过 finite-length / inward-thickness placement 后，endpoints、接缝或其他未观测处仍可能留下可穿越路径。所以“orange 看起来 cover”不能直接视为上述任一前提已经满足。Unknown=free 和 observed-center mask 也不补齐这些前提。

**离散层另验。** 几何集合包含不自动给出不同 encodings 的 pointwise value ordering。一个足够的离散条件是共同 monotone propagation/grid、$\ell_{\rm rep}\leq\ell_{\rm phys}$ 和相应有序的 boundary values；此时 terminal-start iterations 保持 ordering。A1 的 max certificate 只认证给定 $\ell_{\rm rep}$ 问题的 initializer，不能补齐 physical geometry coverage。

<a id="coverage-plan"></a>
### A1.1：分离 detection 与 rectangle representation 的 coverage

主 [A1](04_experiment_a1.md#pipeline) 不使用 detection，已在固定 represented rectangles 上完成 32/32 strict numerical validations。加入 detection 的测试证明了另一个问题：Burger A01/A09 存在同一 state 对 physical obstacles 必然碰撞、对 represented rectangles 却存在安全轨迹的反例。因此不能只增加 PDE iterations，也不能仅凭 orange boundary 看起来贴合就认为 target containment 成立。[独立反例与图](experiment_a1_1_detection.md#gap-certificates)。

下一步保留 actual cached V₀ 和 max/min solver，先做以下单因素检查；这是待执行计划，不是已完成的修复。

1. **固定两个反例。** 保存 scan、pose、occupancy、原始 contour samples、fitted segments、offset faces、placed rectangles 及每步参数；全程保持同一 physical state。
2. **逐层定位 coverage loss。** 比较 ideal faces 与 detected faces，再分开检查 footprint offset、端点连接、simplification、inward thickness 和 rectangle union。先确定是未观测到、拟合漏掉，还是 face-to-rectangle representation 留洞，不能统称 LiDAR 错误。
3. **定义可主张的覆盖范围。** Unknown=free 不表示 unseen obstacles 不存在。Observed robot-center mask 也不意味着整个 footprint 或未来轨迹都可见。用明确的 observed geometry/visibility scope 统计 under-coverage、excess coverage 和 corridor connectivity；不要求单次 scan 重建整张 physical map。
4. **再验证 BRT 与 navigation。** 几何修改后重新冻结 target，重新执行 strict matched-geometry A1 流程，并单独复查 physical witnesses，随后扩大到 32 cases。几何保守性、同离散问题的 solver convergence 和 continuous safety 是三个不同检查。

若在同一 dynamics/horizon 及相容的边界语义下，represented **collision set** 包含 physical collision set，则连续 avoidance BRT 具有相应的集合包含关系；仅覆盖几条 boundary segments 不足以推出这个前提。离散 value ordering 还要求相容 terminal encoding、grid、operator 和 boundary，不能仅由几何包含直接宣称。

## 7. 复现与相关证据

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/detect_demo.py --seed 0 --polygons 6 --shapes poly \
  --views 30 --scans 5 --range 1.5 --rays 360 --noise 0.01 \
  --res 0.02 --offset 0.124 --out outputs/detection/polygons.png
$PY scripts/detect_demo.py --seed 0 --polygons 6 --shapes curve \
  --views 30 --scans 5 --range 1.5 --rays 360 --noise 0.01 \
  --res 0.02 --offset 0.124 --out outputs/detection/curves.png
```

Geometry demos 使用显式 noise/range，不是 noiseless A1 manifest。当前 frozen-detection commands 和全部图片见 [A1](04_experiment_a1.md#reproduction)、[gallery](05_experiment_a1_gallery.md)。

[normal-QBot geometry audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/29_qbot_geometry.md)、[fit comparison](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/30_qbot_fit.md)、[controller/feedback comparisons](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/35_qbot_feedback.md)、[Burger fitting control](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/39_burger_feedback.md) 都保留原 settings，不能将其 success rate 改称当前 max/min pipeline 的成绩。
