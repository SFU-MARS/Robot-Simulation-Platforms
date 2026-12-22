# 34 QBot 为什么会在 HJ-CBF 下停住

**保留现有 benchmark 默认值，暂缓 Gazebo 性能对比。** 目前改善最大的是 M4 和 M5 共有的障碍物拟合。更细的拟合也让原本唯一由 M5 避免的碰撞再次发生。这组探索性实验还不能证明 QBot 的 local update 有净收益。[逐例结果、触发时刻和对照实验](../nav_core/benchmarks/results/qbot_controller_20261215/report.json) 使用了已经检查过的 test cases。

## 同一张冻结地图上的两处边界

[离线打开全部四张图](figures/qbot_controller.html)

![Local PDE 求解域、padding 与可查询窗口](figures/padding_decisions.png)

在目标、动力学和 horizon 都相同时，如果相关的数值依赖都在域内，或者外加边界条件与全域解吻合，局部解可以和全域解一致。全域计算与物理世界是否一致，还取决于地图、模型和离散误差。[Padding](33_repair_regressions.md) 是 PDE 外边界与可查询区域之间的缓冲带，不能强制修正值在可查询区域边缘等于 primitive。原实现进入窗口时才把修正值加入最小值运算。只有新值更低时才会跳变。实验性的 window extension 把边缘值向外延拓，再交还给 primitive，没有扩大 PDE 求解域。

![冻结 Burger 002 场景，左图为 V₀ 查询切换，右图为进入窗口](figures/primitive_seam.png)

即使表内 V₀ 完全精确，表外也可能用另一个公式。[PrimitiveV0.local](../fast-brt/fast_brt/query.py) 在长边变换后检查每个 face 的局部 xy 坐标。默认先从表格每侧排除宽 v_max T 的边带。内部根据实际 heading 和 QBot 的速度插值，外部使用解析下界，允许 x 和 y 各自向目标靠近最多 v_max T。朝向墙外的车通常做不到这种运动。延长求解时间或细化网格，都不会自动让两套公式在切换处相等。这个位置与障碍物边缘、BRT 零水平集没有必然联系。Burger 同一截面上，相邻样本的差从 20.94 mm 降至 0.003 mm，只是[局部测量](32_primitive_feasibility.md)。以下 QBot 对照均未开启两种 extension。

## QBot 配对结果

固定 120 组完整起点、位置目标和随机种子，每类地图 40 组。上限 100 s，LiDAR 无噪声，inward placement，unknown occupied。M0 直接执行 MPPI，M4 使用 primitive HJ-CBF，M5 加入 delayed FIFO local update、active-set 初始化和 global CFL。延迟采用模型估算。4 cm 只把轮廓拟合容差从 1.5 cells 改为 1 cell，地图分辨率仍为 4 cm，半径仍为 28.5 cm。表内顺序为到达 / 碰撞 / 超时。

| 方法与拟合容差 | 固定 MPPI | 停滞后调整 MPPI |
|---|---:|---:|
| M0 | 116 / 1 / 3 | 119 / 1 / 0 |
| M4 · 6 cm | 95 / 1 / 24 | 98 / 1 / 21 |
| M5 · 6 cm | 96 / 0 / 24 | 96 / 0 / 24 |
| M4 · 4 cm | 110 / 1 / 9 | 113 / 1 / 6 |
| M5 · 4 cm | 110 / 1 / 9 | 113 / 1 / 6 |

6 cm 下 M4、M5 只有 058 的结果不同。4 cm 下两者都恢复相同的 15 个超时，其中 13 个来自 gaps，但 M5 在 058 发生碰撞。M5 全部轨迹合计 point updates 从 294.6 亿增至 309.6 亿（+5.1%），它衡量运算量，不能直接当成实际延迟。[080 的通道](29_qbot_geometry.md) 扣掉机器人直径还有 130 mm，但拟合墙端再膨胀后，所测截面的正 margin 宽度为 0 mm，改用 4 cm 后为 95 mm。

原 M0 到达、M5 超时的 21 例里，最后 10 s 合计 2,100 次决策全部被修改，strict failure 为零，速度绝对值中位数为 3.58 mm/s。固定这些状态后，限制 raw margin 的 primitive 始终在可靠表内。仅对 primitive-only 查询启用延拓或改用 unknown free，均未改变任何命令序列。去掉 local update 则改变了 966 次命令。这组数据不支持把末段停滞简单归因于查表边界，也不能排除更早的影响或改动后新观测的作用。

![两种停滞和 058 的首次控制分叉](figures/qbot_controller.png)

4 cm 下的 9 个超时分成两组。

- **100、104、112** 在 M0 也停滞。M5 最后共 300 次决策没有一次被修改。短暂调整 MPPI 后，M0 和两个 4 cm 组都救回了这三例。
- **022、037、065、095、101、107** 最后 10 s 的 600 次决策全部被修改，没有 strict failure。每例请求加速度中位数为 0.482–0.499 m/s²，两个 substeps 平均后的实际加速度中位数接近零。六例仍然超时。存在可行的刹车或停车动作，并不代表 planner 找到了绕行路径。

[Adaptive 试验](../nav_core/benchmarks/qbot_replan.py) 只使用过去决策和当前位置。在 10 Hz 下，若 5 s 内所有位置都在首个位置的 5 cm 内，接下来 30 次决策临时改变 MPPI 的软距离衰减尺度。之前 50 次至少 25 次被修改时从 8 cm 调为 12 cm，否则调为 4 cm。之后清空并重建历史。硬碰撞几何和 CBF 阈值不变。扫描全部 baseline 记录，每个触发样本从头重跑并验证到首次触发状态为止的前缀，未触发时策略完全相同。30 组 dev 上 M0 / 4 cm M4 / 4 cm M5 到达数从 28 / 28 / 28 变成 30 / 30 / 29，无碰撞。全程将 MPPI 衰减尺度设为 4 cm 则 M0 到达 30，4 cm M4 仅到达 21，不宜全局修改。

## 058 与 Burger controller 对照

4.60 s 两种拟合的 h 都是 27.339 mm。保持 nominal 转向、取 a = 0 时，raw 后继值都是 22.245 mm，加入已发布的修正后为 22.178 和 21.300 mm。目标为 21.871 mm，slack 从 +0.307 变成 −0.571 mm。两边都有 strict 可行控制，首次失败在 5.2 s 这个控制周期。只互换首次分叉的 50 ms 命令，第二个命令不变，原来能到达的版本变为 13.09 s 碰撞，反向互换仍在 12.75 s 碰撞。这说明轨迹敏感，无法仅凭这一步认定碰撞的唯一原因，也不能据此判定发生了边界突变。

对[两种 extension 都开启的 Burger M5](33_repair_regressions.md)，另测了默认关闭的 fallback。只有 strict 失败且 h ≥ 0、至少有一个非负后继时，才在非负候选中最小化归一化控制偏差平方加 ((0.8h − h_next)/(γ dt))²，使用模型单位。其他时候保留原策略，仍统计 strict failure。

- 002 的命令完全相同，8.975 s 碰撞。仍需研究更早发生的 strict 可行投影。
- 108 在 4.85 s 把 ω 从 +1 改为 +0.081 rad/s。只换一次于 31.125 s 到达，持续使用于 31.05 s 到达。
- 116 首次在 22.95 s 把 ω 从 −1 改为 −0.280。只换一次于 37.75 s 碰撞，持续使用于 64.15 s 到达。之前 6.95 s 的 M4/M5 分叉无法单独解释超时。

在 30 个 Burger dev cases 上，020 从超时变为碰撞，合计从 29/0/1 变成 29/1/0。保留为诊断选项。下一步应测试统一的 planner 能否在六个 QBot 冲突场景中提出可行绕行，同时保住 058 的间距。先冻结参数，再用新地图和种子独立验收。用 M5 对 M4 评估 repair 的贡献，与 M0 对比整套系统的任务表现。部署前分别核查碰撞、到达、超时与真实延迟。

## 复现

从 repo 根目录运行，输出目录使用新路径。复用 [27](27_filter_benchmark.md) 的全量轨迹和 [32](32_primitive_feasibility.md) 的 extended Burger M5 轨迹，也可把两个输入路径改为对应重跑结果。最后一条命令还会在输出目录生成内嵌四张图的中文 HTML。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
q=outputs/qbot_repeat
base=outputs/all_filters_20261215
ref=outputs/feasibility_20261215/test_cone
mkdir -p "$q"
run_qbot_study() {
  python -m benchmarks.run --robot qbot --config benchmarks/study.yaml --workers 3 "$@"
}
run_qbot_study --split test --methods M4 M5 --qbot-fit-study --out "$q/onecell"
run_qbot_study --split dev --methods M0 --out "$q/baseline_dev"
run_qbot_study --split dev --methods M4 M5 --face-tol-cells 1 --out "$q/tight_dev"
python -m benchmarks.controller_variants planner > "$q/planner.yaml"
python -m benchmarks.run --robot qbot --config "$q/planner.yaml" --split dev \
  --methods M0 M4 --face-tol-cells 1 --out "$q/planner_dev" --workers 3
python -m benchmarks.qbot_stall "$base" --focus > "$q/seam.json"
python -m benchmarks.qbot_fit_switch "$base/qbot" "$q/onecell" qbot_test_058 > "$q/switch_full.json"
python -m benchmarks.qbot_replan "$base/qbot" M0 > "$q/test_M0.jsonl"
python -m benchmarks.qbot_replan "$q/baseline_dev" M0 --split dev > "$q/dev_M0.jsonl"
for arm in M4 M5; do
  python -m benchmarks.qbot_replan "$base/qbot" "$arm" --original-fit > "$q/orig_$arm.jsonl"
  python -m benchmarks.qbot_replan "$q/onecell" "$arm" > "$q/test_$arm.jsonl"
  python -m benchmarks.qbot_replan "$q/tight_dev" "$arm" --split dev > "$q/dev_$arm.jsonl"
done
python -m benchmarks.controller_variants extended_slack > "$q/extended_slack.yaml"
python -m benchmarks.run --robot burger --split dev --methods M5 --config "$q/extended_slack.yaml" \
  --out "$q/slack_burger" --workers 3
python -m benchmarks.controller_variants probe --reference "$ref" > "$q/burger_swap.jsonl"
python -m benchmarks.qbot_controller_report "$q" "$base/qbot" "$q/tight_dev" > "$q/report.json"
python -m benchmarks.qbot_controller_figure "$q" ../docs/figures
```
