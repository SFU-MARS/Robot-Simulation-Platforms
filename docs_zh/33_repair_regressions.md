# 33 Local HJ update 为什么会改变闭环结果

[后续 controller 实验](34_qbot_controller.md) 补充了 Burger 116 在 22.95 s 的控制变化和 QBot 查询边界回放。[离线查看四张图](figures/qbot_controller.html)

**保留 study 默认配置。** Burger 配对实验中，local update 总体降低了碰撞数，也有少数干预导致回退。这里分开检验三个机制。查询范围硬切换会触发额外的速率约束失败。即便场连续，接近严格门槛时也可能改变动作。几何碰撞之前，有限控制集可能已经无法满足 CBF。[逐例数据和重跑结果](../nav_core/benchmarks/results/paired_20261215/report.json)同时记录了改善和回退。

## 理论上能保证什么

固定几何的理想问题中，单个 linear rectangle 的 V₀ 长度平移在 [query.py](../fast-brt/fast_brt/query.py) 所列假设下是精确的。2D 描述障碍物几何，BRT 仍在完整的 3D 或 4D 状态空间中。固定 horizon、动力学和目标集，记 Jᵢ(u) 为同一条轨迹对障碍物 i 的最小有符号目标值，正值表示安全。于是

```text
V_joint = max_u min_i Jᵢ(u) ≤ min_i max_u Jᵢ(u) = V_primitive
{V_primitive ≤ 0} ⊆ {V_joint ≤ 0}
```

不同 face 可能需要互相冲突的避障动作。因此 primitive union 可能漏掉危险状态。这个包含关系不能直接推广到 LiDAR 拟合几何与真实物理世界的比较。数值插值、余量、有限窗口和过期几何都可能造成双向误差。单张可视化切片无法证明所有 heading、speed 和 scene 上的包含关系。

固定 h、初始 h₀ ≥ 0，并且每步都满足 hₖ₊₁ ≥ 0.8 hₖ，就能归纳出所有采样时刻 hₖ ≥ 0.8ᵏ h₀ ≥ 0。当前实现可能找不到满足严格约束的候选，转而最大化后继 h。新场发布也能在同一状态改变 h。采样时刻的归纳结论无法单独保证真实几何安全或采样间安全。

[M0](27_filter_benchmark.md) 直接执行 MPPI，M4 用 primitive HJ-CBF 投影同一 planner 的 proposal，M5 再加入 corner repair。M0 没有 safety filter，也不构成理论上界。需要分别看碰撞、到达和超时。降低 value 既可能压低后继余量，也可能降低当前状态算出的门槛。离 nominal 最近的可行动作和后续观测序列都可能随之改变。

## Padding 和两处切换

![Burger PDE padding 和配对回退中第一次不同的动作](figures/padding_decisions.png)

Burger 标准窗口半宽 35 cm，其中 reach 20 cm、extra 15 cm。PDE 网格边长 70 cm，间距 1 cm。最外两层固定在初始 primitive minimum。在线有效区从四边各向内缩 12 cm，剩余边长 46 cm。这圈 **padding** 用来减弱外边界条件对内区的影响，既不强制有效区边缘两侧相等，也不增加物理障碍物净距。左图画的是标准窗口，[窗口构造和默认值](../fast-brt/fast_brt/corner.py)使用 model units。

- 原始 corner 查询在有效区外返回无穷大。进入有效区时，scene 的最小值突然计入已修正的窗口值。固定地图下，002 在边缘的跳变量为 91.62 mm。可选的 [window extension](31_window_boundary.md) 在有效区外 d < b 时，把边界值加上 d b / (b − d)，b 为 padding 宽度。该项趋于无穷时由 primitive minimum 接管。
- 另一处切换在 V₀ 的 reliable box 边界，从插值切换到解析下界。[Primitive extension](32_primitive_feasibility.md) 将归一化边界值减去投影距离，再与原有下界结合。002 截面相邻点的变化由 20.94 mm 降至 0.003 mm。两种 extension 都不修改 PDE，也不平滑相邻 scan 之间的几何变化。

## P0 · 配对因果检查

补跑了 120 个开启 primitive extension 的 Burger M4，保持 profile、seed、地图、inward placement、unknown occupied 和 MPPI 一致。Extended M5 在此基础上加入带 window extension 的 local update。两组 reserve 均为零。四组实验均核对轨迹、输入、终止事件和命令。其余实验复用[之前的日志](32_primitive_feasibility.md)。

| Burger，每组 120 例 | 到达 | 碰撞 | 超时 |
|---|---:|---:|---:|
| M0 | 100 | 20 | 0 |
| 原版 M4 | 103 | 17 | 0 |
| 原版 M5 | 110 | 8 | 2 |
| Extended M4 | 103 | 17 | 0 |
| Extended M5 | 112 | 6 | 2 |

原版 M5 让 10 个 M4 碰撞案例变为到达，但原本到达的 002 和 030 改为碰撞，100 改为超时。Extended M5 让 12 个配对 M4 碰撞案例到达，另 2 个变为超时。原本到达的案例中，2 个变为碰撞，1 个变为超时。Extended M4 自身在 100 也碰撞，因此上次将这例单独归因于 local update 并不准确。已有 QBot M0、M4、M5 结果依次为 116/1/3、95/1/24、96/0/24。M4 和 M5 的 24 个超时案例完全相同。

[首个动作对照](../nav_core/benchmarks/repair_regression.py)先核对首次分歧之前的状态及 proposal，再完整复现 M5。只把第一个不同的 50 ms 动作替换为配对 M4 命令，保留该周期其余计划，下次 scan 恢复闭环重规划。下表的两个动作均在 **M5 场**上评估。Slack 为 h(next) − 0.8 h(now)，单位 mm。

| Extended 案例 | t (s) | ω M4 → M5 (rad/s) | Slack M4 → M5 | 通过 / 测试 | M5 → 替换一次 |
|---|---:|---:|---:|---:|---|
| 002 | 5.70 | −0.654 → −0.500 | −0.223 → +0.120 | 7/10 | 碰撞 → 到达 |
| 108 | 4.85 | +0.081 → +1.000 | −1.767 → −1.754 | 0/10 | 碰撞 → 到达 |
| 116 | 6.95 | +0.003 → +0.500 | −0.181 → +0.002 | 3/10 | 超时 → 超时 |

002 原先 4.80 s 的窗口切换已修正，这次是更晚的一次可行投影改变了结果。108 的 fallback 大幅转向只多得到 0.013 mm。两例替换动作都违反 M5 的严格门槛，这个对照只能说明敏感性，不应直接在线覆盖控制。原版三例回退在单次替换后均到达。Extended 116 在 100 s 内离目标最近 0.660 m，15% 的周期修改了动作，未触发现有冲突检测窗口。[时限加倍](../nav_core/benchmarks/timeout_probe.py)并复现完整前缀后，200 s 仍超时，导航失败原因尚未完全定位。

## P1 · 预警及干预

在 480 条 Burger M4/M5 轨迹上重建累积栅格和当前矩形，不使用未来 scan。用 −1 至 +1 rad/s 的 9 个恒定角速度检查矩形相交。要求起始 h 为正、当前 200 ms 计划的严格 CBF 全部通过、从当前状态至少有一条 2 s 转向轨迹能避开矩形、从计划终点出发却没有任何候选能避开矩形，才触发预警。终点延续测试独立于前缀，前缀另行检查。有限转向库全部失败不能证明所有控制均不可行。

- **Rolling** 从终点继续看 2 s，比当前状态多看 200 ms。Extended M5 的 6 个碰撞案例全部提前 1.175–2.375 s 触发，也有 6 个到达案例触发。
- **Fixed end** 从终点继续看 1.8 s，确保预测终点相同。Extended M5 只剩 002 和相同的 6 个到达案例触发。5 个碰撞预警来自额外预测时长，rolling 信号本身不能证明当前动作消耗了最后一种可行转向。

[实验性干预](../nav_core/benchmarks/turn_intervention.py)按与 nominal 的距离检查相同角速度，要求整个预测时段内恒定转向无矩形接触，并满足前 200 ms 的全部 4 条严格 HJ-CBF 约束。只执行一个周期，然后重新规划。没有合格候选则保留原计划。该实验增加有限几何预判，不承诺执行后续 backup。策略不使用 ground truth，不改 MPPI cost，也不放宽 HJ 速率约束。

| 方法 | Rolling 触发，碰撞 / 到达 / 超时 | Rolling 到达/碰撞/超时 | Fixed end 触发，碰撞 / 到达 / 超时 | Fixed end 到达/碰撞/超时 |
|---|---:|---:|---:|---:|
| 原版 M4 | 16/8/0 | 101/19/0 | 3/5/0 | 102/18/0 |
| 原版 M5 | 8/3/1 | 113/5/2 | 2/3/0 | 112/6/2 |
| Extended M4 | 17/8/0 | 102/18/0 | 3/7/0 | 102/18/0 |
| Extended M5 | 6/6/0 | 114/4/2 | 1/6/0 | 113/5/2 |

重跑了全部 73 个 rolling 和 30 个 fixed-end 预警案例，核对首次干预前的原始轨迹前缀。未触发的案例沿用原结果。Extended M5 rolling 恢复 002 和 022，本轮没有新增碰撞。Extended M4 新增 076 碰撞。这些 test cases 已检查过，在新地图和新 seeds 验证前，将预警实验与正式 study 分开。

## P2 · 连续 swept checks

[arc_bounds](../nav_core/nav_core/safety/swept.py) 用分离轴检查 Dubins 弦段与每个有向矩形。模型单位速度为 1，弧线与线性插值的距离上界为 |ω| Δt² / 8。按此误差扩大矩形半边长可排除接触，缩小后仍相交可确认接触，中间区域保留为不确定。Burger 最大转速下 50 ms 对应 0.03125 mm。只统计实际执行段，包括最后可能只执行 25 ms 的半步。

| 方法 | 已执行圆弧 | 两端为正但确认接触的圆弧 | 不确定圆弧 | 确认接触的碰撞案例 | 确认接触的到达案例 |
|---|---:|---:|---:|---:|---:|
| 原版 M4 | 49,853 | 10 | 2 | 17/17 | 12 |
| 原版 M5 | 61,285 | 3 | 1 | 8/8 | 16 |
| Extended M4 | 50,736 | 10 | 1 | 17/17 | 13 |
| Extended M5 | 63,526 | 4 | 2 | 6/6 | 17 |

所有碰撞案例的已执行轨迹上都曾确认矩形相交，部分成功案例也如此。检查针对冻结的拟合 faces，包括 frontier。不能直接等同于真实碰撞，也不能证明地图完整覆盖。Extended M5 中 012、108 有采样间接触并碰撞，043、112 有采样间接触但到达。目前检查只用于诊断。本轮未验证 QBot、Gazebo 或在线时延。

## 复现

从仓库根目录进入[仿真环境](19_simulation_runs.md)，需要第 27 和 32 节的完整日志。若按第 32 节复跑，请修改 m5 指向生成的 test_cone。使用全新的输出路径。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=outputs/all_filters_20261215/burger
m5=outputs/feasibility_20261215/test_cone
a=outputs/paired_repeat
python -m benchmarks.feasibility_comparison "$a/configs" --prepare
python -m benchmarks.run --config "$a/configs/m4_cone.yaml" --robot burger --methods M4 \
  --split test --out "$a/m4_cone" --workers 4
python -m benchmarks.repair_regression "$base" "$base" > "$a/changed_original.jsonl"
python -m benchmarks.repair_regression "$a/m4_cone" "$m5" --extension > "$a/changed.jsonl"
python -m benchmarks.timeout_probe "$m5" burger_test_116 --extension > "$a/timeout.json"
run_swept_comparison() {
  local folder="$1" method="$2" label="$3" action="$4"
  shift 4
  python -m benchmarks.swept_audit "$folder" "$method" "$@" --out "$a/${label}_audit.jsonl" &&
  python -m benchmarks.turn_intervention "$folder" "$method" "$a/${label}_audit.jsonl" "$@" > "$a/$action.jsonl" &&
  python -m benchmarks.turn_intervention "$folder" "$method" "$a/${label}_audit.jsonl" "$@" --fixed-end > "$a/${label}_fixed.jsonl"
}
run_swept_comparison "$base" M4 original4 action_original4
run_swept_comparison "$base" M5 original5 action_original5
run_swept_comparison "$a/m4_cone" M4 extended4 action4 --extension
run_swept_comparison "$m5" M5 extended5 action5 --extension
python -m benchmarks.swept_report "$a" > "$a/report.json"
python -m benchmarks.padding_figure "$a" "$a/padding.png"
```
