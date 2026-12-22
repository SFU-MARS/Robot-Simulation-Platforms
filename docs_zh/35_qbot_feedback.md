# 35 QBot 障碍物拟合与实际执行动作反馈

[下一轮实验](36_defaults_coverage.md) 已把 6 cm support 配合 D 和 D_mean 扩展到完整的 M4/M5 对照。以下保留上一轮结果。

[离线查看路径、控制和两处边界的四张图](figures/qbot_feedback.html)

**在已检查的 120 例中，4 cm + P1-D 是当前完整评估过的 M5 方案中最值得保留的一组。** 它与固定 cost 的 M0、加入同样 feedback 的 M4 都到达 116 次。逐例比较，只有两个结局不同。058 从碰撞变成到达，080 从到达变成超时，另三个超时共有。一个碰撞事件不足以证明碰撞风险降低。保留原 dynamics、benchmark 默认值和 ROS controller，P2 暂缓。

![4 cm 下原始 M5 和实际动作反馈的路径对照](figures/qbot_feedback_routes.png)

[实验结果与逐例变化](../nav_core/benchmarks/results/qbot_feedback_20261215/report.json) · [058 逐帧回放](../nav_core/benchmarks/results/qbot_feedback_20261215/contact.json) · [080 事后诊断](../nav_core/benchmarks/results/qbot_feedback_20261215/080.json)

## 两处空间边界的修复进展

两种修正都已作为可选的 [CBF margin 查询](../nav_core/nav_core/safety/scene.py) 实现。它们保留离线表，无需额外求解 PDE。本次 QBot 的 fitting 和 feedback 对照均关闭这两个开关，避免混杂。

- **Local window。** 保留 PDE 求解域与 padding。对可查询区域外距离为 d 的点，只投影 xy 到边缘 P，保持 heading 和 speed。padding 宽度为 b，在 d < b 处把窗口值延拓为 m(P) + db/(b−d)。加项趋于无穷前，primitive 就会接管最小值。[Burger 002 截面](31_window_boundary.md) 原先 91.62 mm 的硬切换消失。延拓不能恢复窗口外的全域 PDE 解。
- **Primitive V₀。** 在可靠表格外，解析下界 B 为负时继续采用 B，否则在归一化长度单位下取 max(B, m(P)−d)。[Lipschitz extension](32_primitive_feasibility.md) 让同一冻结场景中的相邻采样差从 20.94 降至 0.003 mm。这里用到了理想值函数的空间正则性和数值边界样本，保留负下界的分支仍可能切换，没有全局误差或连续性保证。

Burger M5 原始到达 / 碰撞 / 超时为 110 / 8 / 2，仅开启 window 为 112 / 7 / 1，两项均开启为 112 / 6 / 2。建议下一轮 Burger 比较保留两个 extension，额外 reserve 为零。原始 QBot 120 条轨迹中只有 3 个候选 substeps 进入窗口，去掉这些窗口时没有一次改变动作。[QBot 末段回放](34_qbot_controller.md) 中，单独启用 primitive extension 也没有改变 2,100 次 primitive-only 决策。当前证据不支持把 QBot 的持续停滞归因于这两处边界。LiDAR 重新拟合和新窗口发布仍能在同一状态引起跨帧变化。

## P0 · Obstacle fitting

沿用[原对照](27_filter_benchmark.md)的三类地图，每类 40 个配对案例，固定完整起点、xy 目标和 MPPI、LiDAR seeds。无噪声，上限 100 s，4 cm 地图网格，半径 28.5 cm，inward placement，HJ-CBF 使用 unknown occupied。MPPI 使用同一张累积地图，对 unknown 乐观处理。M4、M5 共用零 reserve 的 strict CBF。M5 增加 active-set、global CFL、FIFO 和模型延迟下的 local update。本轮 QBot 未开启两种 boundary extension。

[短边方案](30_qbot_fit.md)保留 6 cm 拟合容差，只有连续轮廓支持时才修正短边方向。4 cm 方案全局收紧简化和合并容差。两者使用同一个物理 footprint。整个实验的 MPPI 软距离衰减尺度固定为 8 cm。

| 方法 | 到达 / 碰撞 / 超时 | 每千个计划子步的 strict failure |
|---|---:|---:|
| M0 | 116 / 1 / 3 | — |
| M4 · 6 cm | 95 / 1 / 24 | 2.71 |
| M5 · 6 cm | 96 / 0 / 24 | 3.81 |
| M4 · 4 cm | 110 / 1 / 9 | 3.42 |
| M5 · 4 cm | 110 / 1 / 9 | 10.93 |
| M4 · 6 cm + support | 110 / 1 / 9 | 2.52 |
| M5 · 6 cm + support | 110 / 1 / 9 | 3.57 |
| M4 · 4 cm + P1-D | 116 / 1 / 3 | 4.29 |
| **M5 · 4 cm + P1-D** | **116 / 0 / 4** | **11.29** |

保持 shifted MPPI 时，两种新拟合的结局逐例相同。相对 4 cm，M5 的短边方案把 strict failure 从 531/48,600 降到 173/48,466，总 PDE 更新量从 309.6 亿降到 284.2 亿（−8.2%）。两种方案在 shifted MPPI 下都失去了原 M5 在 058 的成功。[30](30_qbot_fit.md) 还给出了噪声与旋转测试，目前没有一种拟合在所有指标上占优。

4 cm 加 D 后，M5 干预的周期数从 6,393 降至 769，但轨迹改变后总 PDE 更新量升至 329.8 亿，每千子步的 strict failure 略升。零次观测碰撞不能当作安全证明。累计运算量和暴露时间都受路径与时长影响。

### 058 是拟合漏掉了碰撞点吗？

[离线回放](../nav_core/benchmarks/qbot_contact.py) 从每条轨迹重建最后三秒的观测，检查**首次采样碰撞时的车体中心**是否已落入当时膨胀后的障碍物矩形，排除 frontier。未来位置只在离线评估时使用。两个版本的最后一段都始终覆盖了该点。在同一状态比较前后两帧的 raw margin，这段时间内没有出现由地图变化直接造成的正转负。

| M5 拟合 | 碰撞时刻 | 碰撞前已持续观测到覆盖 | 末段首次 strict 失败的周期 | 速度 | 当时物理间距 |
|---|---:|---:|---:|---:|---:|
| 4 cm | 13.31 s | ≥2.91 s | 12.70 s | 0.788 m/s | 264 mm |
| 6 cm + support | 13.17 s | ≥2.97 s | 12.40 s | 0.800 m/s | 273 mm |

这两个控制周期开始时，raw margin、修正后 margin 以及前一帧在同一状态下的 raw margin 都吻合。碰撞点在当时已有表示。此前的路径选择、值函数近似和后继可行性仍需分开判断。现有结果不能说明碰撞必然发生，也不能排除更早的拟合影响。

在 4 cm 轨迹的 12.10 s 固定当前状态，上一帧与当前帧的 raw margin 从 103.74 降到 46.76 mm。限制最小值的障碍物 face 方向从 0° 切换到 78.69°，两次查询均在可靠表内。使用同一观测，短边方案降至 56.91 mm。这个跨帧变化没有跨零，也不能单独解释碰撞。

![058 碰撞前和 022 控制反馈对照](figures/qbot_feedback.png)

上排虚线在固定的未来碰撞位置查询矩形，负值代表该位置被覆盖。实线是移动机器人当前位置的 HJ margin。下排实际加速度取两个子步均值便于比较，D 真正反馈给 planner 的是最后一个子步。

## P1 · MPPI warm start

[MPPI](../nav_core/nav_core/nominal/mppi.py) 在 filter 修正首个动作之前已把计划向前移一位。下一轮始终从实际状态出发。上一周期只提供一次执行记录，planner 需要的是 30 步 sampling center。[仿真 callback](../nav_core/nav_core/sim/loop.py) 在完整控制周期结束后接收经过限幅、已执行的两条 50 ms 命令，终止时被截断的序列不会反馈。[实验代码](../nav_core/benchmarks/qbot_feedback.py) 只在发生 intervention 后改下一轮的 sampling center，未干预时保留原来的移位。未加入自适应 cost、额外 HJ rollout cost 或 backup。

- A 保留原 shifted plan。
- B 把 sampling center 清零。
- C 在移位后的第 k 步加上 0.7ᵏ × (最后执行动作 − nominal proposal)，并按物理输入约束限幅。
- **P1-D** 把实际执行的最后一个 (a, ω) 重复到下一轮 sampling horizon。D_mean 用两个等时子步的均值，均值不一定产生相同的状态转移。两组都要先让 MPPI 重新采样和规划，才会下发下一条命令。

| 4 cm M5 策略 | Dev 30 到达/碰撞/超时 | 六个冲突 + 058 到达/碰撞/超时 | 080 事后检查 |
|---|---:|---:|---|
| A | 28/0/2 | 0/1/6 | 到达 |
| B | 28/0/2 | 5/0/2 | 到达 |
| C | 27/0/3 | 1/1/5 | 超时 |
| D | 27/1/2 | 7/0/0 | 超时 |
| D_mean | 28/0/2 | 7/0/0 | 超时 |

只有 D 扩展到了完整 120 对 M4、M5。M4 重跑 52 例，M5 重跑 55 例，另外 68、65 例在还有后续决策时没有改动过 nominal command，直接复用。M0 不会触发这个 feedback。7 个诊断 case 已包含在 120 中，不能重复计数。短边方案与 D 组合后，这 7 例也全部到达，058 用时 68.05 s。组合尚无全量结果。

- **058。** 4 cm M5 加 D 走了较长的绕行路线，65.52 s 到达，最小采样间距 175.2 mm。同样反馈下 M4 仍在 10.78 s 碰撞。4 cm M5 单独使用原 warm start 也会撞。说明这里存在 repair 和 planner 的交互。
- **080。** 原 shifted M5 行驶 2.626 m 到达。D 在 100 s 内累计行驶 18.53 m 仍未到达，最后 10 s 速度符号改变四次，17/100 个周期被修改，没有 strict failure。机器人在前后往复运动。事后试验中，清零可以到达，换成均值却在最后 200/200 个子步均 strict 失败。不能按 case ID 选择策略。
- **Dev 024。** 8.7 s 首次干预时，两条实际加速度为 0.499 和 0.250 m/s²。D 用最后一条动作初始化未来 30 步，16.14 s 发生碰撞，采样间距 −0.014 mm。保留原碰撞阈值，照常计为碰撞。A 和 D_mean 到达，最小间距分别为 58.2 和 62.8 mm。C 在 dev 027 从到达变为超时。均值与清零也都没有在各组稳定胜出。

**决策。** 保留 D 为实验选项。后续可验证只对短前缀施加实际动作反馈，缩短单次执行动作对整条 horizon 的影响。保留 QBot 作为 4D 对照，用来检查执行反馈、表现一致性和过度干预。M0 只有一次碰撞，这批样本很难量化风险降低幅度。新 dynamics 或 safety-critical 场景应独立说明物理动机和冻结规则，避免按照期望排名设计。之前 adaptive cost 的 MPPI 使用另一套 planner 配置，不并入本轮固定 cost 对照。

## 复现

使用新的输出目录。输入为 [27](27_filter_benchmark.md)、[34](34_qbot_controller.md) 的完整轨迹，以及 [29](29_qbot_geometry.md) 中 4 cm 的 dev 配对轨迹。任意容差调整仍限制在 dev，专用 test 入口只接受固定配对配置。[Feedback 配置](../nav_core/benchmarks/qbot_feedback.yaml) 列出诊断案例和参数。报告核对 manifest、profile、V₀、地图、控制、动力学转移、首次终止、间距和 FIFO 记录。每次触发的重跑都必须复现第一次干预及之前的轨迹。没有反馈能影响后续动作时，直接复用相同策略的原始记录。并行 worker 的耗时不能代表真实在线延迟。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
d=outputs/qbot_feedback_repeat
base=outputs/all_filters_20261215/qbot
tight=outputs/qbot_controller_20261215/onecell
dev=outputs/geometry_dev/tight
mkdir -p "$d"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test \
  --methods M4 M5 --qbot-fit-study --short-face-support --workers 4 --out "$d/support"
python -m benchmarks.qbot_contact "$tight" "$d/support" > "$d/contact.json"
python -m benchmarks.qbot_feedback "$dev" "$d/dev" --split dev --workers 3
python -m benchmarks.qbot_feedback "$tight" "$d/focus" --split test --workers 3
for i in 4 5; do
  python -m benchmarks.qbot_feedback "$tight" "$d/last$i" --split test --full-last "M$i" --workers 4
done
python -m benchmarks.qbot_feedback "$d/support" "$d/combined" --split test --support-probe --workers 3
python -m benchmarks.qbot_feedback_regression "$tight" "$d/regression" > "$d/080.json"
python -m benchmarks.qbot_feedback_report "$d" "$base" "$tight" "$dev" > "$d/report.json"
python -m benchmarks.qbot_feedback_figure "$d/contact.json" "$tight" "$d/focus" "$d/figure.png"
```
