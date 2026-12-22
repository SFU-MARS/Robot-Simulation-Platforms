# 20 导航 Benchmark v1

本次[完整 MPPI 对照实验](27_filter_benchmark.md)覆盖 M0–M7 和 B_hj，使用相同的 240 对场景，共 2,160 次运行。报告给出 12,773 次局部求解的统计、Global CFL、FIFO 排队示例和分地图结果。

见 [局部求解加速和 P2 结果](23_repair_and_cbf.md)。两台机器人各 30 个开发案例的配对实验支持继续使用严格 HJ-CBF，`--relax-rate` 仅作诊断。

启用局部更新时，导航默认使用 `active_set`，冻结的 benchmark v1 仍用 `value`。开发对照指定 `--corner-warm active_set` 或 `--corner-warm cold`。见 [P0.1 结果与复现命令](22_warm_start.md)。

[碰撞回放及历史实验](21_collision_and_guidance.md) 记录 Burger 028 和 QBot 的 soft cost 对照。[Warm start 诊断](22_warm_start.md) 记录 M5 的历史依赖与下一步计划。

## 研究问题和控制周期

一个离线 full-state BRT 能否适配在线检测到的不同长度和位姿的 face，并在组合泄漏处局部更新？需要跨动力学、几何和感知条件验证。初始地图全部 unknown。每周期先用真实场景模拟 LiDAR，再更新累积栅格。MPPI 在栅格上计算 nominal action，对未知区域乐观。外部 filter 从同一张图提取 face 和 frontier、放置 primitive、使用已就绪的修复窗口，再检查控制。延迟窗口不保证立即就绪。真实场景只用于离线验证、合成观测和评分。

## 步骤 1–2 · 实验 A、B、C

先用外部过滤 Option A，研究候选为 M5。单次仿真和 ROS 的历史默认值单独保留。配对比较共用场景与随机种子。

| ID | Filter | 修复 | 作用 |
| --- | --- | --- | --- |
| M0 | none | 关 | MPPI 单独运行 |
| M1 | backup | 关 | 几何 witness，use_hj=false |
| M2 / M3 | hj | 关 / 开 | 经典切换 |
| M4 / M5 | hj_cbf | 关 / 开 | 核心消融 |
| M6 / M7 | hj_backup | 关 / 开 | HJ 提议加 witness 验证 |

A 固定 MPPI 比较八组。B 分别配对 M2/M3、M4/M5、M6/M7。C 在相同案例上换 pursuit 测试选定方法。单独研究 HJ proposal 时，增加 use_hj=true 的 backup，使 witness 搜索与 M6 相同。M6 对 M1 同时改变 proposal 和搜索。witness 可能限制窄通道通行。保留全部失败记录。仅靠 HJ 的模式没有 backup certificate。

## 步骤 3–5 · 离线生成

每台机器人 30 个开发案例和 120 个独立测试案例。Arena、遮挡和窄通道各分配 10 个开发、40 个测试案例。窄通道测试按四种宽度平分。保存完整初态（Burger 的 x,y,heading，QBot 另含初速 0）、目标 xy、独立随机种子和参考控制序列。检查 footprint 间距、自由空间连通性和动力学轨迹能否在时限内进入目标圆盘。参考规划器可访问真实地图，独立于所有待测方法。搜索失败记作 unresolved。禁止用待测方法成功与否或初始 witness 可用性筛选。

## 步骤 6–8 · 参数

固定 inward、faces、不切分、unknown occupied、不修复 frontier、使用模型延迟。保留各车量程与 MPPI 代价尺度。只在开发集分别评估量程和 unknown policy。测试前冻结 YAML、场景、随机种子、代码与资源哈希。开发集与测试集结果分开保存。

## 步骤 9–10 · 证据和部署

先跑开发集 pilot，只用开发集调参，再在独立测试集上运行所有方法。报告配对到达与碰撞、间距、超时、初始化与 filter 错误、共同成功时的路径长度、控制偏差、干预、后路拒绝、CBF 无解子步和整个决策周期耗时。区分同步实测开销和模型可用时间。仿真后按 [桌面测试矩阵](14_ros2_desktop_test.md) 验证真实调度。

**冲突诊断**　若超时轨迹中持续无进展且 nominal command 反复被修改，则标为待复核。记录时间序列，对照轨迹、frontier、修复延迟和同案例的纯 MPPI 结果。绕行、感知不足和 CBF 无解也可能出现相似现象，标记本身不能证明因果关系。后续独立评估 DualGuard 的 sampling filter 和控制输出检查，并记录额外计算量。

## 实现和复现

[配置](../nav_core/benchmarks/v1.yaml) 和 [固定案例](../nav_core/benchmarks/scenarios/) 分开保存。每台车 dev 的 000–009、010–019、020–029 依次属于 Arena、遮挡和窄通道。开发集用 `--offset` 和 `--limit` 或显式列表 `--indices 10 20` 选子集。正式 test 必须运行完整案例列表。每次使用新的输出目录。

[生成器](../nav_core/benchmarks/scenarios.py) 先要求起点额外间距大于 0.12 m、目标整个圆盘无碰撞、起终点距离至少 0.8 m。窄通道起终点分居墙两侧。第二层在 footprint 膨胀后的四邻域栅格上运行 Dijkstra。第三层用宽度 32 的 kinodynamic beam search，每步尝试五个转向角速度，QBot 另有三个加速度选项。用位置、朝向和速度分箱保留不同状态。最多搜索 120 个动作，每步 Burger 0.6 s，QBot 0.5 s。回放保存的 action indices 时用精确动力学，额外留出最大速度乘以半个采样间隔的间距。`reference_chord_m` 是动作端点间弦长之和，不能当作最短路径。搜索可能偏向较容易求解的案例。首版拒绝了 5 个搜索未解候选，Burger 2 个，QBot 3 个。

用 `python -m benchmarks.scenarios --robot burger --split dev --directory outputs/regenerated` 生成新副本，已有文件不会被覆盖。场景和 MPPI、LiDAR 各自使用固定 seed。2026-12-15 在本机重生成全部四个 JSON，逐字节一致。

```bash
# Repository root, with dependencies and V0 installed as in chapter 19
conda activate hj_nav
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=3
python scripts/fetch_v0.py --check
for robot in burger qbot; do
  for split in dev test; do
    python -m benchmarks.scenarios --robot "$robot" --split "$split" --validate
  done
done

# A and B, one dev case per robot
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --limit 1 --out "outputs/pilot_$robot"
done

# Reproduce the occlusion and gap diagnostics
for offset in 10 20; do
  python -m benchmarks.run --robot qbot --offset "$offset" --limit 1 \
    --methods M0 M4 M5 --out "outputs/qbot_dev_$offset"
done
python -m benchmarks.plot_conflict outputs/qbot_dev_10 qbot_dev_010 M4

# C, controller sensitivity and matched backup search
python -m benchmarks.run --robot burger --nominal pursuit --methods M0 M1 B_hj M6 \
  --limit 1 --out outputs/pursuit_check

# Full development pass, then held-out evaluation ONLY after configuration freeze
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --split dev --out "outputs/dev_$robot"
done
```

```bash
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --split test --out "outputs/test_$robot"
done
```

### 输出与诊断

[Runner](../nav_core/benchmarks/run.py) 保存 YAML、profile、场景、代码及资源哈希、每个 episode 的轨迹、每周期 nominal 和所有子步控制、耗时和标记。决策计时从 scan integration 到控制限幅，包括内联求解，排除仿真 ray-cast 和动力学执行。模型延迟只控制窗口何时可用。不要用并行 pilot 耗时推断硬件实时性。用 `--config` 指定开发实验副本，例如只改 `safety.unknown` 或 `robots.qbot.sensing_range`。改变感知量程也会改变 MPPI 看到的地图。

`episodes.csv` 中的 `cbf_infeasible` 是没有任何候选满足条件的规划子步数，分母是 `cbf_substeps`（含最后一次完整决策）。其他 filter 留空。每周期逐子步计算控制偏差，按输入上限归一化，任一子步有变化即计为修改。连续 5 s 内相对窗口起点的最佳目标距离改善不足 0.05 m、至少一半周期改写控制且最终超时，标记 `conflict_review`。这是初始诊断阈值。轨迹 JSON 保存重叠窗口的起始下标，不能把它们当作独立事件。`paired.csv` 按 ID 匹配，分别对到达和碰撞的 discordant pairs 做双侧 exact sign test，时间和距离只比较双方都到达的案例。

### 开发集观察，2026-12-15

- 000 两车 M0–M7 全部到达。Burger 的 M4、M5 分别有 4/208、7/208 个无解子步。
- `qbot_dev_020` 的 0.70 m 通道有有效参考轨迹。M0、M4、M5 均在 100 s 超时，两组 CBF 均未修改控制。
- `qbot_dev_010` 中 M0 在 62.61 s 到达。M4、M5 均超时，分别改写 961、960 个周期（共 1000），均无 CBF 无解子步。M4 单改 unknown 为 free 仍超时。保留 occupied、单改量程从 2 m 到 3.5 m 后 32.16 s 到达，有 10/644 个无解子步。这些单例只用于定位问题，不能据此调整正式结论。

## 开发集选参 · 2026-12-15

外部过滤的配对 benchmark 保留 [v1.yaml](../nav_core/benchmarks/v1.yaml)。[输入校验和](../nav_core/benchmarks/v1.sha256) 固定两套 profile、两份 V0、YAML 和四份 manifest。每台车所有方法使用同一组参数，M4/M5 之间只切换修复。v1 的参数依据开发集选定。后续独立测试采用 study.yaml，源码、结果和复现命令见 [26](26_heldout_benchmark.md)。

| 机器人 | 感知量程 | MPPI horizon × dt | MPPI margin | CBF gamma | CBF margin |
| --- | ---: | ---: | ---: | ---: | ---: |
| Burger | 0.8 m | 30 × 0.1 s | 0.03 m | 0.2 | 0 m |
| QBot | 2.0 m | 30 × 0.1 s | 0.08 m | 0.2 | 0 m |

### QBot 为什么停住？

**020，0.70 m 窄通道。** 10 s 时累积地图有 255 个 occupied cells。按半径膨胀后，墙所在列还有 3 格可通行。车与通道中心的 cost-to-go 分别为 1.955 和 1.395 m，均可达。中心的 EDT 距离为 0.36 m，车体半径 0.285 m。真实几何下车居中时两侧各余 0.065 m。

[回放程序](../nav_core/benchmarks/diagnose.py) 从同一状态、同一地图出发，用 3 s horizon 对比两条构造的轨迹，一条刹停，另一条倒车加速并转向缺口中心。这是解释 cost 的受控对照，无法据此断定 MPPI 实际采到了它们。两者 hard penalty 均为 0，含 terminal cost 的 geodesic 项分别为 9.774 和 7.944。margin 为 0.08 m 时，soft penalty 分别为 0.329 和 3.211，停车总代价 10.103，倒车 11.156。改为 0.04 m 后排序翻转，分别为 9.781 和 8.963。倒车轨迹终点 x = −0.022 m，刚接近墙体中部。短 horizon 已计入靠近墙体的代价，只能看到穿过缺口的部分收益。

只改 MPPI margin 为 0.04 或 0.02 m，M0 分别在 18.19 或 15.63 s 到达。单改 horizon 为 20 或 45 步、单改量程到 3.5 m 都超时。0.04 m 下 M4 和 M5 分别改写 929、915 个周期并超时，失败机制已经改变。M4 有 925 个周期的第一子步因 obstacle face 拒绝 nominal control。

**010，遮挡。** 10 s 时第一子步的 h = 0.297 mm。MPPI 提出 (a, ω) = (0.3118, −0.2160)，单位为 m/s² 与 rad/s。gamma 0.2 对应阈值 0.238 mm，nominal h_next = −0.115 mm。保留 ω、将 a 改为 0 后可得 0.252 mm。主导 primitive 为已观测 obstacle face 8（从 0 计数）。这些数值是物理单位下的 HJ margin，与几何 clearance 含义不同。

回放按记录的状态重新融合扫描，核对每个 M4 周期的两条实际控制，并根据 nominal 后继状态的最小值 face 统计第一子步违规。1,000 个周期有 958 次此类违规，全部由 obstacle face 主导。第二子步也可能引起控制修改。整段都能找到可行候选。增加量程会同时改变两个控制模块的观测和后续轨迹。仅将 unknown 改为 free 没有解决此例。

### 配对实验依据

[筛选程序](../nav_core/benchmarks/tune.py) 对两车都使用 000、001、010、011、020、021。每个阶段相对该阶段基准只改一个参数。horizon 45 时两车 M0 都出现碰撞，20 步相对 30 步均未增加到达数。Burger 的 M0 在 margin 0.02、0.03、0.05 m 下均全部到达。量程增至 1.2 m 时 Burger M4 在 020 新增碰撞。QBot 的 M0 在 margin 0.02、0.04 m 下全部到达。0.04 m 下 M4 在两种量程都只有 2 例到达。将 CBF margin 增至 0.01 或 0.02 m 会让 Burger 新增一次碰撞，还让使用原 MPPI margin、3.5 m 量程的 QBot 到达数从 5 降为 3 或 2。

下表使用原 MPPI margin，每行覆盖全部 30 个开发案例。末列为无解子步数与候选子步总数。并行计时不能用于实时性结论。

| 机器人 | 方法 | 量程 (m) | gamma | 到达 | 碰撞 | 超时 | 无解子步 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Burger | M0 | 0.8 | — | 27 | 3 | 0 | — |
| Burger | M4 | 0.8 | 0.1 | 26 | 4 | 0 | 436/11136 |
| Burger | M4 | 0.8 | 0.2 | 29 | 1 | 0 | 255/12640 |
| Burger | M4 | 0.8 | 0.4 | 28 | 2 | 0 | 223/11620 |
| QBot | M0 | 2.0 | — | 28 | 0 | 2 | — |
| QBot | M0 | 3.5 | — | 28 | 0 | 2 | — |
| QBot | M4 | 2.0 | 0.2 | 24 | 0 | 6 | 24/17812 |
| QBot | M4 | 3.5 | 0.1 | 23 | 0 | 7 | 115/19640 |
| QBot | M4 | 3.5 | 0.2 | 25 | 0 | 5 | 36/16324 |
| QBot | M4 | 3.5 | 0.4 | 26 | 0 | 4 | 88/14264 |

Burger 保留 M4 碰撞最少的设置。028 的 M4 和 M5 均碰撞，分别发生在 4.025 和 60.05 s。M5 在 010、020 到达。部署前需排查 028。QBot 主实验保留 profile 量程和 gamma。3.5 m、gamma 0.2 时 M4 只多通过了 010，打开修复仍超时。gamma 0.4 时，M4 新到达的 010、027 分别出现 38、30 个无解子步。3.5 m、gamma 0.4 时 M5 也在这两例到达（21.91 和 7.97 s），但分别有 39/440、30/160 个子步没有可行候选。此时实现选择使 h_next 最大的控制，无法满足要求的不等式。保留此设置做敏感性实验。主配置优先减少这种 fallback，接受少到达两例的代价。

基准 QBot M4 的 020、028 无干预，复现了 M0 的停滞。另 4 个超时案例 010、024、025、027 的 M0 均到达，M4 第一子步违规数分别为 958、913、906、983，均由 obstacle face 主导。gamma 0.2 下，M5 在两种量程的 010、020、024、025、027 定向复查中都超时。这组样本集中在已知失败案例，不能据此估计修复的总体效果。主实验继续使用 Option A。

### 复现开发集选参

```bash
# From nav_core with hj_nav activated. Choose fresh output directories.
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256

# Six paired cases per robot. Each sweep writes screen.csv and one YAML per variant.
python -m benchmarks.tune planner --out outputs/plan_dev
soft=outputs/plan_dev/qbot_mppi_margin_0.04.yaml
wide=outputs/plan_dev/qbot_sensing_range_3.5.yaml
python -m benchmarks.tune range --config "$soft" --out outputs/range_dev
python -m benchmarks.tune filter --robots burger --out outputs/bcbf_dev
python -m benchmarks.tune filter --robots qbot --config "$soft" --out outputs/qcbf_dev
python -m benchmarks.tune filter --robots qbot --config "$wide" --out outputs/qrfilter_dev

# All 30 dev cases. QBot gamma sweeps use 3.5 m with the original 0.08 m MPPI margin.
for robot in burger qbot; do
  for m in M0 M4; do
    python -m benchmarks.run --robot "$robot" --methods "$m" --out "outputs/base30_${robot}_$m"
  done
done
for m in M0 M4; do
  python -m benchmarks.run --robot qbot --methods "$m" --config "$wide" --out "outputs/range30_qbot_$m"
done
for g in 0.1 0.4; do
  python -m benchmarks.run --robot burger --methods M4 --config "outputs/bcbf_dev/burger_gamma_$g.yaml" --out "outputs/burger_g_$g"
  python -m benchmarks.run --robot qbot --methods M4 --config "outputs/qrfilter_dev/qbot_gamma_$g.yaml" --out "outputs/qbot_g_$g"
done

# Cost probes and constraint replay. Decision index 100 is at 10 s.
python -m benchmarks.diagnose outputs/base30_qbot_M0 20 M0 --period 100
for i in 10 24 25 27; do
  python -m benchmarks.diagnose outputs/base30_qbot_M4 "$i" M4 --audit
done
python -m benchmarks.diagnose outputs/range_dev/qbot_base 20 M4 --audit

# Targeted delayed-repair checks on the same IDs.
python -m benchmarks.run --robot burger --indices 28 20 10 --methods M5 --out outputs/burgerM5
python -m benchmarks.run --robot qbot --indices 10 20 24 25 27 --methods M5 --out outputs/baseM5_check
python -m benchmarks.run --robot qbot --indices 10 20 24 25 27 --methods M5 --config "$wide" --out outputs/rangeM5_check
python -m benchmarks.run --robot qbot --indices 20 10 --methods M5 --config "$soft" --out outputs/softM5
python -m benchmarks.run --robot qbot --indices 10 27 --methods M5 --config outputs/qrfilter_dev/qbot_gamma_0.4.yaml --out outputs/looseM5_check
```
