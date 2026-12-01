# 17 Code review guide：按实际运行顺序检查

更新：2026-11-30。

这篇不是算法推导，而是一张 implementation map。Review 时从 command-line entry 开始，沿实际调用链检查，避免只看某个 class 就误判整个系统行为。

当前默认：

```text
nominal = mppi
filter  = hj_backup
unknown = occupied
```

Review 的两个核心问题：

1. implementation 是否和计划一致；
2. safety、task completion 和 online deadline 是否被分别验证。

## 17.1 先确认 review 的运行配置

不同 filter 的 claim 不同。开始 review 前先写清楚：

| 配置 | 主要用途 | Certificate boundary |
| --- | --- | --- |
| `none` | nominal baseline | 无 |
| `backup` | witness-certificate baseline | geometric continuation |
| `hj` | classic HJ / corner-repair experiment | 无 backup certificate |
| `hj_cbf` | discrete HJ-CBF experiment | 无 backup certificate |
| `hj_backup` | 当前默认 | witness validation |

不要把 `hj` / `hj_cbf` 某批 runs 中的 zero collision 写成和 `hj_backup` 相同的 guarantee。

## 17.2 离线：生成 reusable `V₀`

### 命令

```bash
cd fast-brt

# Burger / Dubins 3D
python -m fast_brt export-v0 --config configs/v0_dubins_3d.json

# QBot / Dubins 4D
python -m fast_brt export-v0 --config configs/v0_dubins_4d.json

# 本地小网格，不需要 odp
python -m fast_brt export-v0 \
    --config configs/v0_dubins_4d_coarse.json --solver numpy
```

### 调用链

| 顺序 | 检查什么 | 代码 |
| --- | --- | --- |
| 1 | config 是否为 BRT、linear、low，dynamics 参数是否正确 | [`config.py`](../fast-brt/fast_brt/config.py)、[`configs/`](../fast-brt/configs/) |
| 2 | canonical initial value `l0` 是否表示 length-zero face | [`v0.py`](../fast-brt/fast_brt/v0.py)、[`primitive.py`](../fast-brt/fast_brt/core/primitive.py) |
| 3 | solver 是否每步执行 BRT recursion | [`solve_v0`](../fast-brt/fast_brt/v0.py) |
| 4 | output meta 是否记录 dynamics、alpha、encoding、accuracy 和 horizon | [`export_v0`](../fast-brt/fast_brt/v0.py) |
| 5 | release hash 是否与 robot manifest 一致 | [`robots/v0_release.yaml`](../robots/v0_release.yaml) |

这里求的是 full-state BRT：Burger 为 `(x, y, theta)`，QBot 为 `(x, y, v, theta)`。Online obstacle geometry 是 2D，不等于“2D BRT”。

### 快速测试

```bash
cd fast-brt
python -m pytest -q tests/test_v0.py tests/test_query.py tests/test_corner.py
```

## 17.3 Online startup

### 默认命令

```bash
cd nav_core
python scripts/fetch_v0.py --all
PYTHONPATH=. python scripts/run_sim.py
```

[`run_sim.main`](../nav_core/scripts/run_sim.py) 依次创建：

1. [`RobotProfile`](../nav_core/nav_core/robots/profile.py)：robot、sensor、map、units；
2. [`World`](../nav_core/nav_core/sim/world.py)：只供 simulation raycast / collision ground truth；
3. [`MPPI`](../nav_core/nav_core/nominal/mppi.py)：默认 nominal；
4. [`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py)：默认 safety filter；
5. [`OccupancyGrid`](../nav_core/nav_core/mapping/occupancy.py)：robot 自己的 accumulated map。

Review checkpoint：`World` 不应泄露给 nominal 或 filter。它只能生成 scan、检查真实 collision 和画 ground truth。

## 17.4 每个 control period

主循环：[`run_episode`](../nav_core/nav_core/sim/loop.py)。

| 顺序 | 数据变化 | 关键代码 | Review 问题 |
| --- | --- | --- | --- |
| 1 | robot pose → sensor pose | [`RobotProfile.sensor_pose`](../nav_core/nav_core/robots/profile.py) | LiDAR offset 是否应用？ |
| 2 | raycast / `/scan` → range data | [`World.raycast`](../nav_core/nav_core/sim/world.py) | `nan`、`inf`、`range_min` 是否符合 REP 117？ |
| 3 | scan → accumulated grid | [`OccupancyGrid.integrate_scan`](../nav_core/nav_core/mapping/occupancy.py) | 当前默认是否为 counts `tau=0.2` + `graze=0.3`？ |
| 4 | pose + goal + grid → `u_nom` | [`MPPI.control`](../nav_core/nav_core/nominal/mppi.py) | nominal 是否只优化 task，而不冒充 safety layer？ |
| 5 | grid → `Scene` | [`SceneFilter.scene`](../nav_core/nav_core/safety/scene.py) | footprint、unknown policy、frontier 是否一致？ |
| 6 | `u_nom` + Scene → executed controls | filter classes | 最终 gate 在哪里？ |
| 7 | dynamics integration | [`run_episode`](../nav_core/nav_core/sim/loop.py) | 每个 sub-step 是否检查 collision / goal？ |

Mapping 的完整几何过程见 [18](18_obstacle_detection.md)。

## 17.5 `Scene`：从 grid 到 HJ value

### A. Backup region

[`free_region`](../nav_core/nav_core/mapping/boundary.py) 从 footprint-shrunk free cells 中取 robot 所在 connected component。

- `unknown=occupied`：unknown 在 region 外；
- `unknown=free`：只有 detected occupied cells 在 region 外。

Review checkpoint：`unknown=free` 需要额外 sensing assumption，不能只因为 simulation 没撞就称为 safe。

### B. C-space obstacle faces

[`extract_obstacles(grid, offset=r)`](../nav_core/nav_core/mapping/obstacles.py) 每个 period 从当前 grid 重新拟合 C-space faces。[`ObstacleTracker`](../nav_core/nav_core/mapping/tracking.py) 只提供 stable IDs 和 events，不冻结 geometry。

`unknown=occupied` 时，[`boundary_edges`](../nav_core/nav_core/mapping/boundary.py) 还会加入 frontier edges。

Review checkpoint：physical faces、C-space faces 和 frontier 不能混用；见 [18 §18.1](18_obstacle_detection.md)。

### C. Primitive placement

[`place_faces`](../nav_core/nav_core/safety/scene.py) 调用 [`PrimitiveV0.place`](../fast-brt/fast_brt/query.py)：

```text
face endpoints + free normal
        ↓
inward rectangle placement
        ↓
transform query state into local frame
        ↓
interpolate the same offline V₀
```

Review checkpoints：

- short faces 是否延长到 `l_min`；
- long faces 是否只 cap thickness、不截短 physical length；
- free-space normal 是否朝向正确；
- state order 是否在 QBot query 时从 `(x,y,theta,v)` 转为 `(x,y,v,theta)`。

### D. Optional corner correction

启用 `corners=true` 时：

1. [`find_corners`](../fast-brt/fast_brt/corner.py) 找相近、相接或相交的 face pairs；
2. [`corner_windows`](../fast-brt/fast_brt/corner.py) grouping nearby corners；
3. [`solve_window`](../fast-brt/fast_brt/corner.py) 从 primitive union 开始做 stationary BRT update；
4. `Scene.value`、`hj_margin`、`hj_control` 在 window 内取 corrected value。

默认不修 frontier corners。`sync` 当场求解，`delayed` 在 simulation 中如实计入 solve latency，`thread` 用于 ROS background worker。

Review checkpoint：local update 只会降低 union value，但“更保守”不等于 end-to-end certificate；还要检查 repair arrival deadline 和 stale window。

## 17.6 Filter decision

### `backup`

[`BackupFilter`](../nav_core/nav_core/safety/backup_filter.py)：

```text
simulate nominal for one period
        ↓
trajectory has clearance and endpoint has a witness?
        ├── yes: accept and commit new witness
        └── no:  execute previously committed witness
```

Burger witness 以 loiter circle 结束；QBot witness 以 `v=0` 刹停结束。

### `hj`

[`HJFilter`](../nav_core/nav_core/safety/hj_filter.py) 预测 nominal sub-steps；一旦进入 margin，就切换到 HJ optimal control。它没有 committed continuation。

### `hj_cbf`

[`HJCBFFilter`](../nav_core/nav_core/safety/cbf_filter.py) 每个 sub-step 在有限 candidates 中选满足 discrete barrier condition、且最接近 nominal 的 control。候选有限、time sampled、value approximate，因此当前仍是 empirical method。

### `hj_backup`

[`HJBackupFilter`](../nav_core/nav_core/safety/hj_filter.py) 先运行 HJ proposal，再把 proposal 交给与 `backup` 相同的 `_gate`。如果 proposal 没有 safe continuation，就执行 committed witness。

这是当前默认，也是 review safety boundary 时最重要的一条调用链。

## 17.7 Experiments 应怎样 review

Runner：[`filter_batch.py`](../nav_core/experiments/filter_batch.py)。Paired statistics：[`paired_compare.py`](../nav_core/experiments/paired_compare.py)。

至少核对：

- same maps、starts、goals、random seeds；
- same profile、V₀ release、unknown policy；
- only one intended variable changes；
- report `reached / collision / timeout / init_failed`，而不是只报 collision；
- report minimum clearance、intervention / rejection rate、decision latency；
- corner experiments report solve latency、queue wait 和 stale-window usage。

当前最关键的 controlled comparisons：

1. `hj_cbf + MPPI` with / without local update：验证 repair 是否改变 pure-HJ safety behavior；
2. `hj_backup` with / without local update under the same witness certificate：验证 repair 是否真正改善 task completion 或 efficiency；
3. current default `MPPI + hj_backup` vs baselines：验证 safety 与 completion 的整体 tradeoff。

## 17.8 ROS 2 path

入口：[`nav_node.py`](../ros2/fastbrt_nav/fastbrt_nav/nav_node.py)。

```text
/odom history ─┐
               ├─ timestamp-align every /scan
/scan queue ───┘
        ↓
integrate accumulated grid
        ↓
nominal + filter
        ↓
sub-period timer publishes /cmd_vel
```

Review checkpoints：

- scan 使用其 timestamp 对应的 interpolated odometry，而不是 latest pose；
- sensor timeout 时发送 zero velocity，并丢弃本周期剩余 commands；
-恢复后 backup filter 重新 commit witness；
- `corner_mode=thread` 不阻塞 control callback；
- launch defaults 与 CLI 一致：`mppi + hj_backup + unknown occupied`。

完整上机步骤见 [14](14_ros2_desktop_test.md)。

## 17.9 建议阅读顺序

1. `run_sim.py` 与 `run_episode`：先看整个 loop；
2. `SceneFilter.scene`：理解 region、faces、frontier 和 primitives；
3. `HJBackupFilter.__call__` → `BackupFilter._gate`：确认默认 decision boundary；
4. `PrimitiveV0.place/value/query`：确认 reusable primitive；
5. `find_corners` → `solve_window`：确认 online local update；
6. `filter_batch.py`：确认 evaluation 没有只看 safety、忽略 task completion；
7. `nav_node.py`：最后检查 ROS timing 与 frame conversion。
