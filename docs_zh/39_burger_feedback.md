# 39 · 分开看 obstacle fitting 和 executed feedback

**Burger 的主对照建议保留 shifted MPPI。** 固定两种空间 extension 后，启用 short-face support 使 M5 的碰撞从 6 次降到 4 次，超时从 7 次降到 5 次。随后把 warm start 改成 last 或 mean，碰撞分别升到 5 和 7 次。这是已查看过的 [seed 43](37_replication.md) 配对结果，仿真和 ROS 默认值均未修改。

## Filter 介入后究竟改了什么？

每次 [MPPI](../nav_core/nav_core/nominal/mppi.py) 都从实际执行后的状态重新规划。它围绕保留的 30 步控制序列采样，把加权新计划的第一个控制作为 proposal。M4 对 proposal 做 strict HJ-CBF，M5 还会使用 local corner repair。[Executed feedback](../nav_core/benchmarks/executed_feedback.py) 只改变下一轮采样的中心序列，当前轮的安全判断和采样 cost 都不变。

| 模式 | 完整执行一个周期且 filter 改过控制后，下一轮使用的序列 |
|---|---|
| shifted | 丢掉 nominal 的第一步，剩下 29 步前移，末尾重复最后一步。 |
| P1-D（`last`） | 30 步全部填入最后一个实际执行的控制。 |
| P1-D_mean（`mean`） | 对等时长实际控制逐分量取平均，用均值填满 30 步。 |

例如 Burger 提出 ω = 0.4 rad/s，实际每 50 ms 依次执行 [0.4, 0.2, 0, −0.2]。下一轮 D 用 −0.2，D_mean 用 +0.1。机器人已经逐条执行了四个控制。QBot 每周期有两组 (a, ω)。没有干预时三种模式都保留 shifted。M0 无 filter，因此每台机器人只需要一个 M0 结果。

## 配对结果

表内为 100 s 内的到达 / 碰撞 / 超时。每种机器人各有固定的 120 组可行场景，三个地图系列各 40 组，只在同一机器人内配对。静态无噪声仿真中，两端共享累积的 LiDAR 观测，MPPI 对未知区域乐观处理，HJ 使用 unknown occupied。MPPI 用 256 条样本、30 × 0.1 s horizon。Filter 用 inward placement、γ = 0.2、零额外 margin。M5 使用 active-set 初始化、global CFL、带模拟发布延迟的 FIFO。

| 机器人与拟合 | Extensions | Warm start | M0 | M4 | M5 |
|---|---|---|---:|---:|---:|
| Burger standard | 开 | shifted | 103/17/0 | 106/14/0 | 107/6/7 |
| Burger support | 开 | shifted | 103/17/0 | 111/9/0 | 111/4/5 |
| Burger support | 开 | last | 103/17/0 | 111/9/0 | 108/5/7 |
| Burger support | 开 | mean | 103/17/0 | 111/8/1 | 107/7/6 |
| 可倒车 QBot support | 关 | shifted | 113/0/7 | 108/0/12 | 108/0/12 |
| 可倒车 QBot support | 关 | last | 113/0/7 | 113/0/7 | 113/0/7 |
| 可倒车 QBot support | 关 | mean | 113/0/7 | 113/0/7 | 113/0/7 |
| 可倒车 QBot support | 开 | mean | 113/0/7 | 113/0/7 | 113/0/7 |

打开 extensions 时，M4/M5 都用 primitive_extension，只有 M5 有窗口并用 window_extension。对比 [QBot feedback 实验](../nav_core/benchmarks/results/replication_43/support.json)和[开启 extensions 的 mean 实验](../nav_core/benchmarks/results/replication_43/qbot_common.json)，mean 的 240 对控制和状态序列完全一致。这个检查只覆盖 mean。两种 feedback 在 QBot 的 M4/M5 上各比 shifted 多到达 5 例。M0 本身已零碰撞。[Forward-only QBot](38_qbot_forward_v0.md) 需要独立的 primitive，未计入上表。

## Burger 逐例分析

[逐例结果和状态变化](../nav_core/benchmarks/results/replication_43/burger_support_shifted.json)包含本次新增的 shifted、last 共 480 次仿真。extension 基线和 mean 沿用第 37 节的原始轨迹。[报告程序](../nav_core/benchmarks/fit_feedback_report.py)配对前检查参数、场景、轨迹和 feedback 次数。

- **只改 fitting。** 表中前两行只切换 [short_face_support](../nav_core/nav_core/mapping/obstacles.py)，用邻近轮廓点辅助确定短边方向。容差始终为 1.5 cells（Burger 3 cm，QBot 6 cm）。M4 的 088、092、096、097、116 从碰撞变到达。M5 的 088、092 从碰撞变到达，042、096、104 从超时变到达，055 从到达变超时。所有碰撞改善都来自 gaps。碰撞的双侧配对精确检验 p 值分别为 0.0625 和 0.50，证据限于这批地图和场景。
- **只改 local update。** 固定 support 和 shifted，M5 挽回了 M4 的 020、023、038、098、105 五次碰撞，没有新增碰撞。055、062、066、068、073 从到达变超时。剩余四次碰撞（011、024、036、039）全部在 hj，五次超时全部在 occluded。到达总数仍是 111。
- **只改 feedback。** M5 的 shifted / last / mean 分别有 1,358 / 919 / 951 个周期受到干预，每千个子步的 strict failures 分别为 23.29 / 18.61 / 17.46。干预和不可行次数下降时，碰撞反而增多。相对 shifted，mean 挽回 036，却新增 004、019、102、104 四次碰撞。
- **计算量。** 固定 shifted，support 使 M5 的 PDE point updates 从 244.1 亿降到 218.3 亿（−10.6%），3,217 次求解全部收敛。路径和运行时长也发生变化，不能据此推断单次求解加速。PDE 收敛也不能推出闭环无碰撞保证。

## 复现

从仓库根目录启动，需要两个原始 V₀ 文件。使用第 37 节生成的目录，其中要有 configs/cone.yaml、burger_extended 和 burger_common。使用本机已有轨迹时设 rep=outputs/replication_43。每次复现选择新的输出目录。省略模式时 common study 默认使用 mean。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
rep=outputs/replication_43_repeat
for mode in shifted last; do
  python -m benchmarks.run --config benchmarks/study.yaml --robot burger --split test --replication \
    --methods M4 M5 --common-study --common-feedback "$mode" --workers 8 --out "outputs/support_${mode}_repeat"
done
python -m benchmarks.fit_feedback_report "$rep" outputs/support_shifted_repeat outputs/support_last_repeat > outputs/fit_feedback_repeat.json
```
