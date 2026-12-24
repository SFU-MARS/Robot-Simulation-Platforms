# 02 Online detection：从 LiDAR 到 primitive geometry

更新：2026-12-24。

机器人从 unknown map 开始，将累积 scan evidence 转成 fitted C-space faces，再放置 inward rectangles 复用 cached primitive。Detection 不重建未观测的 physical obstacles。当前 runtime 和 frozen-detection A1 的 **unknown 默认 free**；历史 occupied-policy 结果另外归档。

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
- **Frozen A1**：一次 initial scan 后冻结 geometry，再比较 solver。32 次 scan/geometry replays 和 independent cached-query checks 已保留，但 solver pass count 不是 detection-coverage theorem。
- **Navigation diagnostics**：跨 map/window revisions 固定 robot state，区分 perception jump 和 query-window switch，再看实际 command / trajectory。

![曲线边界与 fitted faces](figures/detect_curve_zoom.png)

历史 curved-obstacle 实验产生多个 tangent-like segments；有限 noisy polygons/curves 不能证明任意位置的 coverage。后续 coverage benchmark 需要分别定义 visibility、masks、robot footprint、几何 coverage/distance criteria 和 endpoint/corner 处理。Physical-reference 数值误差另见 [audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。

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
