# 42 · Experiment A | Safety filter effectiveness

[计时后续实验](43_experiment_a_timing.md) 检查立即发布、编译队列加速和 Burger 的持续转向。

**两种 dynamics 的 local update 都修正了大部分数值漏判。闭环收益取决于 nominal controller 和修复结果可用的时机。** 采用模拟 FIFO 延迟后，相比 M4，M5 在 Burger 上把 14 次碰撞转为到达，在 forward-only QBot 上没有改变终局。两者均没有从到达变成碰撞或超时。本轮是定向压力测试。Experiment B 仍待讨论。

[实验设计](../nav_core/benchmarks/experiment_a.yaml) · [冻结场景和完整参数](../nav_core/benchmarks/scenarios/experiment_a.json) · [A1 计数](../nav_core/benchmarks/results/experiment_a/a1.json) · [A2 配对记录和求解时间](../nav_core/benchmarks/results/experiment_a/a2.json)

## 推荐展示方式

先用 `local_mppi` 的 A06 解释机制，再展示完整结果矩阵。A06 是接近直角的一组示例，两种机器人使用各自的几何和初始状态。所有场景都进入统计，包括数值偏保守和终局没有变化的情况。

![A06 的 local MPPI 轨迹与接触时的 footprint](figures/experiment_a_paths.png)

- **Burger** 在 0 s 识别到 corner，1.2 s 首次查询到附近的修复窗口，1.4 s 当前状态的 margin 开始低于 M4，2.4 s 首次改变控制。M4 在 4.4 s 已经能确认进入 joint trap，5.225 s 碰撞。M5 在 25.675 s 到达目标，但它在 2.4 s 也首次发生 strict CBF infeasibility。
- **Forward-only QBot** 在 0 s 提交任务，6.6 s 已经能确认进入 joint trap，7.4 s 首次 intervention，8.46 s 碰撞。模型预计窗口 8.683 s 才可用。M4、M5 的控制和轨迹完全相同。

## A1 · 固定几何

[32-case 四图图集](experiment_a1_gallery.md) 补充 detected-geometry 诊断：primitive-union 与 local-update fields 都来自 initial scan，并叠加同一份 physical-obstacle numerical reference。下文原始 ideal-geometry A1 arrays 和统计保留不变。

[数值比较](../nav_core/benchmarks/a_values.py) 使用考虑 footprint offset 的理想迎面边界，三种方法共用 inward placement 后的矩形。依次比较 primitive minimum、从头同步计算的 local update 和从 terminal field 出发、覆盖 primitive horizon 的 full-grid HJ。最后一项用同一数值 stencil，初始化不依赖 primitive。A1 不涉及 LiDAR、等待和 controller，用来验证修复已经可用时的数值效果。

![A06 数值切片，橙色表示负值，虚线表示数值参考解的零水平集](figures/experiment_a_values.png)

每组在膨胀后的目标中心附近取 61 × 61 个位置，排除已放置矩形内部，再取朝向顶点的三个 heading（偏移 −15°、0°、+15°）。图中取 0°。Burger 和 QBot 的物理半宽分别为 0.14 m 和 0.72 m。QBot 使用该场景的初始速度。Direct grid 取 30 个 heading，空间间隔分别为 0.1 和 0.05 model units，4D 另有 11 档速度。漏判指估计 ≥ 0、参考值 < 0。额外负值指估计 < 0、参考值 ≥ 0。箭头表示 primitive → repair。

**数字标注：离散 state samples 的符号不一致数量**，具体为 `miss = count(mask AND V_method >= 0 AND V_reference < 0)`。这里只统计 reference-negative 这一方向，不是碰撞次数，也不是双向符号差异总数。

| A01–A12 汇总 | 有效查询 | 参考值为负 | 离散 state samples 的符号不一致数量（`miss`） | 额外负值 |
|---|---:|---:|---:|---:|
| Burger | 95,970 | 29,180 | 13,954 → 16 | 0 → 519 |
| Forward-only QBot | 118,587 | 14,729 | 3,083 → 27 | 1,028 → 2,962 |

相邻位置和角度的样本存在相关性。有限时域的数值参考解和 stationary local correction 使用不同停止条件。离散化、插值都会影响残余误差。额外负值反映了更保守的代价。这些计数无法证明物理安全性。

**统计口径说明：** 上表只比较 ideal placed rectangles 上的离散 state samples，不是 physical-obstacle ground-truth 漏判率，也不是新 detected-geometry gallery 的计数。[四案例审计](45_a1_reference_audit.md) 已重算验证这些数字，并给出新图中的残余缺口与 reference resolution sensitivity。

## A2 · 配对导航

每种机器人 16 个场景 × 3 个 controller × 3 个方法，共 144 次。下表是 **12 个 L-shaped 场景中的碰撞次数**。其余均到达目标，全部 288 次均无 timeout。最后两列分别统计查询到目标窗口有限值、控制指令相对 M4 有变化的 episode 数。

| 机器人 | Nominal | M0 | M4 | M5 | 查询到目标窗口 | 控制发生改变 |
|---|---|---:|---:|---:|---:|---:|
| Burger | pursuit | 12 | 12 | 7 | 12 | 12 |
| Burger | local_mppi | 12 | 12 | 3 | 12 | 12 |
| Burger | mppi | 1 | 1 | 1 | 6 | 6 |
| Forward-only QBot | pursuit | 12 | 12 | 12 | 0 | 0 |
| Forward-only QBot | local_mppi | 10 | 10 | 10 | 8 | 6 |
| Forward-only QBot | mppi | 1 | 0 | 0 | 9 | 1 |

![所有 controller 和方法的配对结果，分隔线下为 4 个对照](figures/experiment_a_outcomes.png)

**时间。** L-shaped 场景中，Burger 的 821 次求解按模型计算的单次 service time 中位数 / p95 为 0.388 / 0.630 s，QBot 的 57 次为 6.977 / 17.628 s。所有求解都满足当前收敛停止条件。两者各有 36 次提交了目标区域的任务。首个目标结果在终局前到期的分别有 36 和 17 次，真正查询到有限值的分别有 30 和 17 次。窗口可能在终局后才算完，也可能错过有用的位置。这里采用按节点更新数和网格大小估算的确定性单 worker 模型。并行批处理时实测的 wall time 单独记录。硬件实时性仍待验证。

**QBot 失败原因。** 22 次 M5 碰撞中，12 次 pursuit 和 4 次 local MPPI 在任何窗口生效前已经结束。其余 6 次 local MPPI 都改变了动作。A08 在 6.0 s 已经能确认进入 joint trap，7.0 s 才改变动作。A01、A02、A03、A09、A10 在首次确认 trap 之前就改变动作，仍然碰撞。离线判据可能偏晚，现有轨迹无法确定消除延迟能救回多少。Geodesic MPPI 下 M4 已经 12/12 到达。

**Feasibility。** 同一批 L-shaped 场景中，按评估的 substep 统计，Burger 的 strict CBF 约束无解次数从 167/7,988 升到 928/14,612，QBot 从 363/5,396 升到 620/5,354。找不到满足条件的采样控制时，filter 选择下一步 margin 最大的候选。即使到达目标，过程中也可能出现 infeasible substeps。各组轨迹长短不同，需要把比例和碰撞数放在一起看。

**A13–A16 对照。** 每种机器人各有 12 个 controller–case 组合。M0 有两次碰撞（pursuit 撞单墙和凸角），M4 和 M5 均为零。它们是非 L 形对照。检测器也接受距离较近的平行边和凸角。在理想几何下，Burger 没有触发求解，QBot 在 A14、A15 各触发一次。仅 QBot 的平行通道就把漏判从 442 降至 1，同时额外负值从 23 升至 418。保留这 4 个对照，并与严格要求零触发的 negative control 区分。在线拟合还可能产生其他候选。

## 复现协议

[生成器](../nav_core/benchmarks/a_scenarios.py) 使用 seed 46，分别记录场景、MPPI 和 LiDAR 的子 seed。选样不使用导航结果。60° 到 120° 分为三档，每档随机排列四个 5° 子区间。四列分别按 QBot 初始速度 0.1–0.8 m/s 和 Burger 接近距离 0.49–1.09 m 分层。Burger 恒速 0.1 m/s，QBot 初始距离 1.3–2.4 m。交替采用直向（0–10°）与斜向（12–35°）的 heading 偏移。旋转角、臂长、起点和目标均有变化。A13–A16 依次为单墙、菱形凸障碍、平行通道和分离端点。

冻结完整初始状态和 XY goal。验证 reference 时使用各场景第四维速度覆盖继承的固定初速。依次检查净空、起终点连线是否应受阻、栅格连通性、动力学搜索和独立控制回放。规划与过滤不读取真实障碍地图。[Burger 图集](figures/experiment_a_burger.png) 和 [QBot 图集](figures/experiment_a_qbot_forward.png) 的蓝线是可行 reference。

- [Nominal](../nav_core/nav_core/nominal/mppi.py) 分为 pursuit、欧氏目标距离加采样轨迹障碍代价的 `local_mppi` 和使用 geodesic cost-to-go 的 `mppi`。两种 MPPI 都使用 256 samples、30 × 0.1 s、σ = 0.6、λ = 0.05、shifted plan，采样不使用 HJ。两者都把累积 LiDAR 地图中的未知区域视为可通行。量程分别为 0.8 / 2 m，控制周期 0.2 / 0.1 s，目标半径 0.1 / 0.2 m，噪声为零，时限 100 s。
- M0 直接执行 nominal。M4、M5 在规划后使用 strict HJ-CBF，γ = 0.2、margin 为零、unknown occupied、inward 且不裁切、容差 1.5 cells（3 / 6 cm）、short-face support 和 primitive extension。M5 增加 window extension 和 delayed repair。均不使用 backup 或 executed-action feedback。
- [修复细节](41_forward_leaks.md) 包含 0.3 model units 内的 face 配对、分组（Burger 为 cover、QBot 为 cost）、复用和 FIFO。M5 从当前 primitive 初始化，用上次 active set 排优先级，使用 global CFL。Frontier 不参与修复。等待期间可使用仍适用的旧窗口或仅使用 primitive。仿真器同步完成计算，再按模拟时钟延迟发布。
- [运行器](../nav_core/benchmarks/a_run.py) 和 [审计脚本](../nav_core/benchmarks/a_report.py) 记录初始、检测障碍、接近目标区域和首次干预的速度。目标 pair 需位于 focus 周围 0.5 × 场景比例米内，接近区域采用 0.75 × 比例。时间原点是 plant 的 t = 0。Ready 是预计完成，used 是当前状态或某个候选查到有限值。降低当前 margin 和控制变化只比较分叉前的共同轨迹，也可能由其他窗口引起。离线 physical trap 检查用最大转向制动弧约束前进轨迹。Joint witness 要求联合障碍封闭整个截面且各障碍单独存在时有避开路径。没有找到 witness 时不能判定安全。

## 本地复现

需要安装两张 primitive 表。修改代码后使用新的输出目录。同一目录内，运行器会复核并复用已有 smoke 或断点记录。归档的 A2 报告记录 manifest 和 primitive 哈希。在相同环境下重新生成场景，文件应逐字节相同。

```bash
# From the repository root
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
cd nav_core
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python scripts/forward_v0.py --verify
out=outputs/experiment_a_repeat
mkdir -p "$out"
python -m benchmarks.a_scenarios --out "$out/regenerated.json"
cmp benchmarks/scenarios/experiment_a.json "$out/regenerated.json"
python -m benchmarks.a_plots "$out/figures"
python -m benchmarks.a_values "$out" --workers 3
python -m benchmarks.a_run "$out" --workers 5 --smoke
python -m benchmarks.a_run "$out" --workers 7
python -m benchmarks.a_report "$out" --workers 4
python -m benchmarks.a_plots "$out/figures" --results "$out"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
