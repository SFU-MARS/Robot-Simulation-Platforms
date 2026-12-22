# 40 · Forward-only QBot benchmark

[动力学和 primitive](38_qbot_forward_v0.md) · [固定场景](../nav_core/benchmarks/scenarios/seed43/qbot_forward_test.json) · [配对结果](../nav_core/benchmarks/results/forward_43/report.json) · [报告校验代码](../nav_core/benchmarks/forward_report.py)

**结论。** 两种 filter 下，shifted MPPI 的实测碰撞次数都最少。每组内 M5 和 M4 的碰撞总数相同，具体案例不同。这批样本中，三组都没有显示 local update 带来净碰撞下降。建议保留 shifted 主对照，另报两种 feedback 消融。mean 仅多 1 次碰撞，不足以证明 dynamics 对 feedback 效果的普遍规律。

[后续实验 · 碰撞归因、窗口耗时和零延迟对照](41_forward_leaks.md)

## P0 · 如何确定 local update 的范围

[导航层](../nav_core/nav_core/safety/scene.py)仅对速度下界为正的 Dubins4D 单独设置窗口。原有估算假设可以刹停。使用归一化单位，最高速度 1，最大加速度 1.25，速度下界 0.125，horizon 1.6。最大制动时经过 0.7 个时间单位达到速度下界，之后继续行驶 0.9 个时间单位。

$$
t_b=\min(T,(v_{max}-v_{min})/a_{max}),\qquad
d=v_{max}t_b-\tfrac12 a_{max}t_b^2+v_{min}(T-t_b)=0.50625.
$$

- **网格尺寸。** 保留 1.5 倍系数，按 0.05 的网格间距向上取整得到 0.8。加上 extra 0.8，扣除 edge 0.6，最小半宽为 1.6，可查询半宽为 1.0。cost grouping 可能继续扩大窗口。一个长度单位为 1.6 m。
- **PDE 初始化。** 在该网格内，按完整 primitive 最大行驶距离 1.6，为各 corner 初始化符合条件的 leaking nodes，active set 后续仍可向外传播。使用 global CFL、active_set warm start、完整 padding、11 个速度格点、30 个朝向、容差 1e−4。这个平台的上限为 8,000 次 sweep。这里是 stationary solve 的数值启发式，有限时域的制动轨迹不能给出无限时域 BRT 的范围上界。

[扩大计算域检查](../nav_core/benchmarks/results/forward_43/windows_expanded.json)选取 dev 位姿 000、001、010、011、020、021，每类地图两个。在首次扫描中选择 corner pairs 最多的组，固定网格对齐、faces、pairs 和中心，在原可查询区的全部节点上配对比较，扩域时半宽增加 0.8。18 次求解全部收敛，其中两个大窗口分别需要 9,747 和 11,296 次 sweep。离线参考上限为 32,000 次。

| 共比较 6,493,740 个状态 | 符号不同 | 前者 ≥ 0 且后者 < 0 |
|---|---:|---:|
| 同一网格，初始化半径 0.8 对 1.6 | 205 | 86 |
| 半径 0.8 对大窗口半径 1.6 | 201 | 85 |
| 选用的半径 1.6 对大窗口半径 1.6 | 48 | 25 |

最后一行单独衡量剩余的计算域敏感性。六帧内的网格节点高度相关，不能据此计算碰撞概率或给出安全保证。这里还没考虑后续几何变化、排队和格点间插值。[探索性检查](../nav_core/benchmarks/results/forward_43/windows_screen.json)沿用旧的 grouping 和 2,000 次 sweep 上限，其中未收敛的结果仅供诊断。

30 组探索性对照中只有 6 组的四次求解都收敛了。在这 6 组中，取半宽 0.8 的公共核心区，半径 0.6、0.8 和 1.6 三档与大窗口分别有 94、91 和 20 个符号差异。1.6 档还可能扩大网格，区分半径和 padding 的作用时应使用上方六组受控比较。

## P1 · 配对场景

120 组 seed 43 的初态为 (x, y, θ, 0.1 m/s)，目标仅使用位置，容差 0.2 m。arena、occluded6、gaps 各 40 组，gaps 的 0.70、0.85、1.00 和 1.20 m 各 10 组。生成时淘汰了 354 个几何不合格样本，另有 25 次搜索未找到参考路径。入选场景全部通过连通性、有限预算的 kinodynamic search 和带速度间隙余量的独立回放。最长参考轨迹为 44.5 s。84 组起终点直线穿过膨胀障碍物，其中 36 组初始朝向与目标方向夹角至少为 90°。

只有 99 组与原 QBot 实验的位姿、目标、地图和随机种子一致。为了单独检查速度下界，在**全部 120 组新场景**上以相同正初速[重跑可倒车 M0](../nav_core/benchmarks/forward_control.py)。可倒车模型能在速度到达下界时松开制动，复现 forward-only 的运动。MPPI 和仿真动力学均使用各自的速度限制。可倒车 M0 为 113 到达、0 碰撞、7 超时。改为正速度下界后，12 次到达和 3 次超时变为碰撞，另有 4 次超时变为到达。这组对照排除了初速和场景选择差异。

## P2 · MPPI 与 strict HJ-CBF

Forward-only 共 7 组，包括一次 M0，以及 M4/M5 各自的 shifted、last、mean。840 次仿真独立运行，另外 120 次为可倒车对照。各组使用相同的场景与随机种子，M0 无干预可反馈。M4、M5 共用[相同的 MPPI 参数](39_burger_feedback.md)、1.5 cells（6 cm）的 short_face_support、inward placement、primitive extension、HJ 侧 unknown occupied、零额外 margin 和 γ = 0.2。只有 M5 额外启用 corner repair 和 window extension。任务上限 100 s，静态地图中使用无噪声累积 LiDAR。FIFO 模拟时钟沿用现有 4D 系数，并行负载下的 wall time 不能用于证明在线实时性。

表内为到达 / 碰撞 / 超时。干预周期和每千个子步的 strict failures 按 M4 / M5 排列。未出现初始化失败、filter error 或 unsupported。

| Warm start | M0 | M4 | M5 | 干预周期 | 每千子步 strict failures |
|---|---:|---:|---:|---:|---:|
| shifted | 105/15/0 | 108/12/0 | 108/12/0 | 679 / 999 | 28.45 / 44.88 |
| last | 105/15/0 | 105/15/0 | 105/15/0 | 657 / 891 | 31.49 / 49.97 |
| mean | 105/15/0 | 107/13/0 | 107/13/0 | 638 / 921 | 27.78 / 46.84 |

从 M4 切到 M5，last 挽回 011 和 082，新增 093 和 110 两次碰撞。mean 挽回 011，新增 110 一次碰撞。在 M5 内从 shifted 改为 mean，挽回 003，但损失 070 和 110。各组均未按 filter 单独挑选 controller。

### 窗口第一次改变控制时发生了什么？

使用 shifted MPPI 时，M4 和 M5 都是 108 次到达、12 次碰撞。两者都挽回了 M0 的 020、047、074 三次碰撞。120 组中净减少 3 次碰撞，配对双侧精确检验 p = 0.25。M5 还挽回了 011，同时损失了 003。[首次分歧回放](../nav_core/benchmarks/results/forward_43/snapshots.json)先复现原日志的 margin 和动作，再固定同一状态和 nominal input，使用当前扫描、不继承旧窗口、不计排队延迟，立即重算。

| Case | 时刻 (s) | 窗口年龄 (s) | M4 h (mm) | 延迟 M5 h (mm) | 即时重算 h (mm) | 首次不同的 ω，M4 → M5 → 即时重算 (rad/s) |
|---|---:|---:|---:|---:|---:|---|
| 003 | 5.1 | 5.1 | −31.19 | −77.84 | −38.66 | −0.5 → +0.5 → −0.5 |
| 011 | 6.5 | 6.5 | 92.08 | 6.67 | 1.93 | −0.0097 → +0.125 → +0.5 |

003 转向翻转时已经在两个估计安全集外，三种方案的 best slack 都为负。用当前观测重算改变了动作，仍未恢复可行性。011 的首次分歧出现在第二个子步。即时重算要求更强的转向，方向与延迟 M5 一致。这是按结局挑出的两个单次决策检查，无法由此推断全程同步求解的结局。

### Local update 何时能改变控制？

全部 1,016 次求解均收敛。回放 LiDAR 建图、窗口淘汰和 FIFO 发布后，有 480 个窗口至少进入过一次决策场景。窗口可用时也可能不改变最终动作。只看执行控制有差异的案例，在第一次分歧时，当前可用窗口中最新一个距提交时刻的年龄中位数分别为 6.95 / 7.25 / 7.20 s（shifted / last / mean）。

| 模式 | 求解次数 | 进入场景的窗口 | 有窗口的案例 | 动作变化¹ | 结局变化¹ | 模拟服务时间 p50 / p95 (s) | 模拟排队加服务 p50 / p95 (s) | 并行 wall time p50 / p95 (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| shifted | 329 | 154 | 99 | 26 | 2 | 5.43 / 11.75 | 6.15 / 34.50 | 8.81 / 21.52 |
| last | 345 | 163 | 100 | 32 | 4 | 5.43 / 12.18 | 6.34 / 35.50 | 9.25 / 21.60 |
| mean | 342 | 163 | 100 | 32 | 2 | 5.42 / 12.34 | 6.26 / 33.55 | 7.91 / 18.27 |

¹ 使用同一 feedback 模式时，M4 与 M5 至少有一次动作不同或最终结局不同的案例数。模拟延迟期间，控制仍以 100 ms 周期运行。求解可能因发布过晚或被淘汰而从未进入决策场景。建议下一步优先配对验证窗口时效，再判断在线更新的收益。PDE 收敛和 strict discrete filter 都不能保证闭环无碰撞。

### Local update 有实际收益吗？

[逐例配对结果](../nav_core/benchmarks/results/forward_43/repair_impact.json) · [复现代码](../nav_core/benchmarks/repair_impact.py)

只在 M4 和 M5 状态与 MPPI proposal 一致时比较，截止到首次动作不同的那一步。之后两条轨迹和 LiDAR 观测都可能分叉。每行分母为 120 例。h 降低指控制周期起点的差值超过 1e−6 mm，该容差只用于数值比较。变号指 h₄ ≥ 0 且 h₅ < 0。

| 模式 | 有窗口进入场景 | h 降低 | h 变号 | 动作改变 | 碰撞 → 到达 | 到达 → 碰撞 |
|---|---:|---:|---:|---:|---:|---:|
| shifted | 99 | 66 | 5 | 26 | 1 | 1 |
| last | 100 | 68 | 7 | 32 | 2 | 2 |
| mean | 100 | 69 | 7 | 32 | 1 | 1 |

在 shifted 组，40 例的 margin 降低但控制始终没变。M4 的 12 个碰撞中，1 例没有可用窗口，2 例有窗口但动作没变，9 例改变动作，最终只有 011 成功到达。另有 003 从到达变成碰撞。两者均到达的 107 例中，最小间隙和到达时间的配对差值中位数均为零，平均差值分别为 −0.44 mm 和 +0.24 s。当前 delayed M5 在这组 Forward-only QBot 上没有显示出碰撞或到达的净收益。样本内打平无法证明两种方法等效。

**当前观测复算。** 对 shifted 下全部 26 例动作不同的场景，在首次分歧点使用当时的扫描数据、清空旧窗口后重算 local update。先核验 M4 和 M5 原始控制及 h，再逐分量比较两个子步的控制，容差为 1e−9。即时重算后，12 例与 M4 一致，7 例与 delayed M5 一致，7 例两者都不同。只看 M4 碰撞且 M5 改变动作的 9 例，三项分别为 1、4、4。刷新窗口确实能改变部分决策。这次单步复算没有覆盖其余 94 例，也没有模拟即时重算之后的闭环轨迹。完整的零延迟比较仍需从 120 组初态开始闭环重规划。

## 复现

在已安装 forward 表的本地环境运行，使用新输出目录。存档实验中 M4 使用 7 个 workers，M5 使用 9 个。worker 数会影响 wall time，模拟时钟确定不变。原始轨迹保留在 git 忽略的本地输出目录。先运行报告校验，再查看汇总。

```bash
cd nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
unset ROBOT_SIM_V0
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python scripts/forward_v0.py --verify
out=outputs/forward_43_repeat
mkdir -p "$out"
python -m benchmarks.forward_windows > "$out/windows.json"
python -m benchmarks.forward_windows --expanded --workers 6 > "$out/expanded_ref.json"
python -m benchmarks.scenarios --robot qbot_forward --split test --validate
python -m benchmarks.scenarios --robot qbot_forward --split test --directory "$out/regenerated"
cmp benchmarks/scenarios/seed43/qbot_forward_test.json "$out/regenerated/qbot_forward_test.json"
python -m benchmarks.forward_control "$out/reversible" --workers 3
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot_forward --split test --replication \
  --methods M0 --workers 5 --out "$out/m0"
for method in M4 M5; do
  workers=9
  if [ "$method" = M4 ]; then workers=7; fi
  for mode in shifted last mean; do
    python -m benchmarks.run --config benchmarks/study.yaml --robot qbot_forward --split test --replication \
      --methods "$method" --common-study --common-feedback "$mode" --workers "$workers" --out "$out/${method}_$mode"
  done
done
python -m benchmarks.forward_report "$out" --workers 8 > "$out/report.json"
python -m benchmarks.repair_impact "$out" --workers 8 > "$out/repair_impact.json"
python -m benchmarks.forward_snapshot "$out" --ids 3 11 > "$out/snapshots.json"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
