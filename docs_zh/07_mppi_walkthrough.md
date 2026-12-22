# 07 默认导航流程：`MPPI + hj_backup`

这篇文档用当前默认配置走完一个 control period。它不依赖某一次实验的具体数字，重点是回答：数据从哪里来、经过哪些 objects，以及最后由谁决定实际 control。

默认命令：

```bash
cd nav_core
PYTHONPATH=. python scripts/run_sim.py
```

等价的关键参数是：

```text
robot   = burger
nominal = mppi
filter  = hj_backup
unknown = occupied
```

一句话概括：

```text
LiDAR → accumulated grid → MPPI proposal
                          → HJ proposal
                          → backup certificate
                          → executed control
```

## 7.1 启动时创建什么

### Robot profile

[`load_profile`](../nav_core/nav_core/robots/profile.py) 从 [`robots/burger.yaml`](../robots/burger.yaml) 读取：

- physical dynamics：`v`、`w_max`、footprint radius；
- sensor：range、minimum range、offset、scan rate；
- map：origin、size、resolution；
- control period：`ctrl_dt`；
- offline value file：`base_value`。

这些参数同时供 simulation、MPPI 和 safety filter 使用。不要在各模块里另外写一套机器人尺寸或速度。

### World 与 robot map

在 ROS-free simulation 中，[`World.from_sdf`](../nav_core/nav_core/sim/world.py) 读取 SDF collision boxes。`World` 是 ground truth，只用于生成 LiDAR 和判断真实 collision；controller 不能直接访问它。

机器人自己维护的是 [`OccupancyGrid`](../nav_core/nav_core/mapping/occupancy.py)。初始时所有 cells 都是 `UNKNOWN`，之后只根据 scan 和已知 pose 累积 evidence。

### Nominal controller

[`make_nominal(profile, "mppi")`](../nav_core/nav_core/nominal/__init__.py) 创建 MPPI。MPPI 关心 task completion：它在当前地图上寻找朝 goal 前进、同时避开已知 occupied cells 的控制。

MPPI 不提供 safety guarantee。它把 unknown cells 当作可规划区域，因此会主动探索，也可能计划进入尚未观测的危险区域。

### Safety filter

[`make_filter(profile, "hj_backup")`](../nav_core/nav_core/safety/__init__.py) 创建 [`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py)。构造时会：

1. 加载 profile 指定的 offline `V₀`；
2. 检查 `V₀` 的 dynamics、encoding、accuracy 和 release hash；
3. 建立 `SceneFilter` 所需的 obstacle tracker；
4. 初始化 backup witness 状态。

默认的 `hj_backup` 不启用 corner local update。它的 safety boundary 来自 backup certificate；如需研究 local update，可在 experiment 或 ROS 参数中显式设置 `corners=true`。

## 7.2 一个 control period 的完整顺序

主循环是 [`run_episode`](../nav_core/nav_core/sim/loop.py)。ROS node 的 `on_control` 使用同样顺序。

### Step 1：在 sensor pose 上生成或读取 scan

LiDAR 不一定装在 robot state `(x, y)` 的原点。代码先用 profile 的 `sensor.offset` 算出实际 sensor pose：

```text
robot pose + sensor offset → lidar pose
```

Simulation 调用 `World.raycast`；ROS 使用 `/scan` message，并根据 message timestamp 在 odometry history 中插值出当时的 pose。

### Step 2：把 scan 积分进 `OccupancyGrid`

[`OccupancyGrid.integrate_scan`](../nav_core/nav_core/mapping/occupancy.py) 更新每个 cell 的两个计数：

```text
hits    ray 在这里结束
passes  ray 穿过这里
```

默认 counting model：

```text
hits + passes == 0                  → UNKNOWN
hits / (hits + passes) >= 0.2       → OCCUPIED
otherwise                           → FREE
```

`graze=0.3` 防止只擦过 cell corner 的 rays 抹掉已有 obstacle evidence。这里得到的是 accumulated map，不是单帧 scan segmentation。

### Step 3：MPPI 产生 `u_nom`

MPPI 先构造 [`CostMap`](../nav_core/nav_core/nominal/mppi.py)：

- `obst`：到最近 occupied cell 的距离；
- `c2g`：绕开 inflated occupied cells 后到 goal 的 geodesic distance。

然后在上一周期的 control sequence 附近采样多条候选 trajectories，使用 robot dynamics 前向模拟，按 cost 加权，输出第一步：

```python
u_nom = nominal.control(x, goal, grid)
```

Burger 的 `u_nom` 是 turn rate `w`；QBot 的 `u_nom` 是 `(a, w)`。

### Step 4：从 grid 构造当前 `Scene`

[`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) 重新读取当前 accumulated grid。

对于默认的 `unknown="occupied"`：

1. [`free_region`](../nav_core/nav_core/mapping/boundary.py) 提取已知 safe free region，供 backup witness 检查；
2. [`extract_obstacles(grid, offset=r)`](../nav_core/nav_core/mapping/obstacles.py) 提取 C-space obstacle faces；
3. [`ObstacleTracker`](../nav_core/nav_core/mapping/tracking.py) 为 obstacle components 维持 stable IDs；
4. [`boundary_edges`](../nav_core/nav_core/mapping/boundary.py) 提取 frontier edges，把 unknown boundary 也当作 obstacle geometry。

`r` 是 robot footprint radius。physical faces、C-space faces 和 frontier 的区别见 [18](18_obstacle_detection.md)。

### Step 5：把 faces 变成 reusable HJ primitives

[`place_faces`](../nav_core/nav_core/safety/scene.py) 调用 `PrimitiveV0.place`，把同一个 canonical `V₀` 放到每条 face 上：

```text
face endpoints + free-space normal
        ↓
primitive length, pose and rectangle
        ↓
translate / rotate query coordinates
        ↓
query the same offline V₀
```

默认使用 inward placement：primitive rectangle 的 free-facing side 与 C-space face 重合，rectangle thickness 位于 obstacle side。

多个 primitives 的初始组合值为：

```text
U(x) = min_i V_i(x)
```

如果显式启用 `corners=true`，系统还会在 nearby corner windows 中运行 stationary local update，并在窗口内使用：

```text
min(primitive union, corrected corner value)
```

这是局部在线 HJ solve，不是重新计算全地图 BRT。细节见 [13](13_online_local_update.md)。

### Step 6：HJ 先产生本周期 proposal

[`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py) 先检查执行 `u_nom` 的 sub-steps 是否始终保持在 HJ margin 之外。

- 如果是，HJ proposal 就是原始 `u_nom`；
- 如果不是，每个 sub-step 查询 `hj_control`，得到 HJ avoidance control。

Burger 每个 control period 为 `0.2 s`，filter 使用四个 `0.05 s` sub-steps。输出因此不是一个 scalar，而是一组 zero-order-hold controls。

这里的 HJ proposal 仍不是最终决定。Primitive union 会在 corners 处 leak，在线 correction 也有延迟和数值误差，所以 proposal 还要经过 backup gate。

### Step 7：backup gate 验证 proposal

[`BackupFilter._gate`](../nav_core/nav_core/safety/backup_filter.py) 做两项检查：

1. proposal 本周期的 trajectory 是否一直留有 geometric clearance；
2. proposal 结束后的 state 是否能找到新 witness。

Witness 是一条可以提交的 safe continuation：

- Burger / Dubins 3D：一段 rollout，最后进入完全位于 safe region 内的 loiter circle；
- QBot / Dubins 4D：一段 rollout，最后刹停到 `v=0`。

结果只有两种：

```text
proposal 通过 → 执行 proposal，并提交新 witness
proposal 失败 → 拒绝 proposal，继续执行上一周期已提交的 witness
```

因此 `hj_backup` 的 fail-closed boundary 是 witness validation。Local HJ update 可以改善 HJ proposal，但不能单独替代这张 certificate。

### Step 8：执行并记录结果

Simulation 用 robot model 精确积分每个 sub-step，并在 ground-truth `World` 中检查 collision 和 goal。ROS node 则按 sub-period timer 发布 `/cmd_vel`。

每个 episode 至少记录：

- `status`：`reached`、`collision`、`timeout`、`init_failed` 等；
- trajectory 和 executed controls；
- intervention counts；
- final grid 和 obstacle events；
- corner solve counts / time（如启用）。

评估时要同时看 collision rate 和 task completion rate。`timeout` 或 `init_failed` 虽然没有 collision，也不等于任务成功。

## 7.3 四种 filter 的差别

| Filter        | 谁提出 control                                  | 谁做最终安全检查 | 典型用途                             |
| ------------- | ----------------------------------------------- | ---------------- | ------------------------------------ |
| `backup`    | nominal                                         | witness gate     | certificate baseline                 |
| `hj`        | nominal 或 HJ avoidance                         | 没有 backup gate | 研究 primitive union 与 local update |
| `hj_cbf`    | 离散 candidates 中最接近 nominal 的可行 control | 没有 backup gate | 研究较平滑的 HJ intervention         |
| `hj_backup` | nominal 或 HJ avoidance                         | witness gate     | 当前默认                             |

`hj` 或 `hj_cbf` 在一批 experiments 中零碰撞，不应自动表述为形式上的 safety guarantee。两者仍受 sensing、corner repair deadline、离散时间和 value approximation 影响。

## 7.4 Burger 与 QBot 的主要区别

|                                     | Burger            | QBot                     |
| ----------------------------------- | ----------------- | ------------------------ |
| State                               | `(x, y, theta)` | `(x, y, theta, v)`     |
| Control                             | `w`             | `(a, w)`               |
| Nominal output                      | turn rate         | acceleration + turn rate |
| Backup terminal behavior            | loiter circle     | brake to stop            |
| Default corner correction for`hj` | on                | off，计算仍较慢          |
| Control period                      | `0.2 s`         | `0.1 s`                |

其余数据流——scan、grid、faces、primitives、filter——保持相同。

## 7.5 推荐的调试顺序

当 trajectory 不符合预期时，按下面顺序检查：

```text
1. profile 和 V₀ 是否匹配 robot dynamics
2. scan 是否在正确 timestamp / sensor pose 上积分
3. grid 的 UNKNOWN / FREE / OCCUPIED 是否正确
4. MPPI 的 CostMap 和 u_nom 是否合理
5. C-space faces / frontier 是否合理
6. HJ proposal 是否发生 intervention
7. backup 为什么接受或拒绝 proposal
8. episode 是 collision、timeout 还是 certificate failure
```

不要只看“机器人没撞”。如果 backup 长时间拒绝所有 commands，或者 nominal 无法完成任务，系统仍然没有达到 navigation objective。

## 7.6 继续读哪里

- Mapping 和 obstacle geometry：[03](03_mapping.md)、[18](18_obstacle_detection.md)
- MPPI 实现：[04](04_nominal.md)
- Filter 与 witness：[05](05_safety_filter.md)
- Online corner correction：[13](13_online_local_update.md)
- Sensing / delay conditions：[16](16_safety_conditions.md)
- 按函数 review 代码：[17](17_code_review_guide.md)
