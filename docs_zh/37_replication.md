# 37 · Seed 43 独立验证和 Burger 碰撞诊断

[第 39 节](39_burger_feedback.md)补充了 Burger 完整 fitting 消融，[第 38 节](38_qbot_forward_v0.md)给出了 forward-only profile 和离线计算命令。

## 各组设置差在哪里

[Seed 42](36_defaults_coverage.md) 已用于探索。这里沿用三个地图 family 和 40/40/40 配额，为每种机器人使用 [seed 43](../nav_core/benchmarks/scenarios/seed43) 的 120 组新起终点。只在同一个 seed 和机器人内配对。它检验已知布局上重采样的效果。环境仍静态、无噪声，FIFO publication delay 使用模型估计，未测量 ROS 实时性能。

原定对照保留历史差异。Burger 先跑原版，再开两种 extension。QBot 使用 support fitting，分别跑 shifted、D 和 D_mean。额外的 **common** 实验对两个平台采用同一规则，用于检验跨平台迁移，和第 36 节预定的实验分开报告。

| 设置 | Burger | QBot |
|---|---|---|
| 状态与控制 | x, y, θ，控制 ω | x, y, θ, v，控制 a, ω |
| 速度 (m/s) | 固定 0.1 | −0.2 到 0.8，静止起步 |
| 最大角速度 (rad/s) | 1 | 0.5 |
| Footprint radius / 到达半径 (m) | 0.124 / 0.10 | 0.285 / 0.20 |
| LiDAR 量程 / 纵向偏移 (m) | 0.8 / −0.032 | 2.0 / +0.221 |
| 扫描与控制频率 | 5 Hz | 10 Hz |
| 网格 / 1.5 格的拟合容差 | 2 / 3 cm | 4 / 6 cm |
| MPPI clearance cost 尺度 | 3 cm | 8 cm |
| 每周期子控制 | 4 × 50 ms | 2 × 50 ms |
| Local grouping / 归一化 xy 步长 | cover / 0.10 | cost / 0.05 |
| 归一化长度与时间对应的物理单位 | 0.1 m / 1 s | 1.6 m / 2 s |

两者 MPPI 都为 256 个样本、30 × 0.1 s = 3 s 预测。同一时间能覆盖的物理距离不同。共同设置包括累积 LiDAR、MPPI 对未知空间乐观、HJ 视未知为 occupied、inward faces、strict γ = 0.2、零额外 margin、global CFL、active-set 初始化和 delayed FIFO。见 [study](../nav_core/benchmarks/study.yaml) 和 [robot profiles](../robots)。数值表必须匹配各自的动力学和单位。

[统一对照](../nav_core/benchmarks/run.py) 在两者上都启用 short-face support，按地图网格缩放容差，M4、M5 均开启 primitive extension，有窗口的 M5 另开 window extension。P1-D_mean 在完整且被修改的控制周期结束后，用等时执行子步的算术平均值覆盖 MPPI 的未来控制序列。未干预时保留 shifted MPPI。平均值仅用于下一轮规划，plant 仍逐个执行子步。每组对照下 M4 和 M5 的 feedback 都相同，上一轮 seed 42 的 QBot 也如此。M0 没有 filter 干预。

## QBot 结果

[Support 对照](../nav_core/benchmarks/results/replication_43/support.json) 和[统一对照](../nav_core/benchmarks/results/replication_43/qbot_common.json)。计数为到达 / 碰撞 / 超时。M0 为 113/0/7。两种 feedback 在 M4、M5 下都与 M0 逐例同结果。480 个反馈结果中重跑 164 次，其余 316 次没有能影响后续决策的干预，复用已核验的轨迹。重跑均检查到首次干预当拍。固定 support 和 D_mean 后开启适用的 extension，240 组逐例比较中 nominal sequence、实际控制序列、plant 轨迹均无变化。

| MPPI | M4 | M5 | M4 / M5 修改周期数 | M4 / M5 每千子步 strict failures |
|---|---:|---:|---:|---:|
| shifted | 108/0/12 | 108/0/12 | 5,564 / 5,095 | 1.36 / 3.47 |
| D | 113/0/7 | 113/0/7 | 302 / 504 | 2.84 / 3.82 |
| D_mean | 113/0/7 | 113/0/7 | 578 / 1,389 | 2.28 / 4.27 |
| D_mean + extensions | 113/0/7 | 113/0/7 | 578 / 1,389 | 2.28 / 4.27 |

Seed 42 上更支持 D_mean 的结果在 M5 中没能复现。014 中 D 用时 18.35 s，修改 47 个周期，D_mean 用时 76.39 s，修改 466 个周期。023 对应数值为 30.51 s、84 个周期和 91.59 s、580 个周期。两例合计增加 915 个干预周期，其余案例总计减少 30 个。M5 的 D 有 9 次 local solve 未收敛，D_mean 有 11 次。这个 seed 的 M0 没有碰撞，无法用它展示绝对碰撞数进一步下降。

**建议**。跨平台比较保留统一的几何和数值查询规则，分开报告 shifted 与 feedback。保留 shifted MPPI 作为可复现基线，D 与 D_mean 作为 ablation。QBot 上执行动作反馈相对 shifted 增加到达的效果得到了复现，最后动作和均值之间的选择仍受个别案例影响。暂缓把完整组合设为部署默认值，避免给不同 filter 各挑一套 planner。

## Burger 结果

表中按 100 s 时的到达 / 碰撞 / 超时计数。共同基线 M0 为 103/17/0。

| 设置 | M4 | M5 | 碰撞 → 到达 / 超时 | 到达 → 碰撞 / 超时 |
|---|---:|---:|---:|---:|
| [原版](../nav_core/benchmarks/results/replication_43/burger_original.json) | 106/14/0 | 107/7/6 | 7 / 2 | 2 / 4 |
| [双 extension](../nav_core/benchmarks/results/replication_43/burger_extended.json) | 106/14/0 | 107/6/7 | 7 / 1 | 0 / 6 |
| [统一配置](../nav_core/benchmarks/results/replication_43/burger_common.json) | 111/8/1 | 107/7/6 | 5 / 0 | 4 / 6 |

箭头表示同一行内 M4 换成 M5。统一组另有一个 M4 超时变为 M5 到达。双 extension 对照有 8 个仅 M4 碰撞的案例，0 个仅 M5 碰撞的案例，净增 1 次到达。跨行看原版 M5 和双 extension M5，036 从到达变为碰撞，092 从超时变为碰撞。这两种比较回答不同问题。三组共 7 + 6 + 7 条碰撞轨迹都出现了从非负到负的跨零，且加密搜索后的最佳 successor 也为负。同编号轨迹是同场景配对数据。

### 两种机器人适合同一套 warm start 吗

[事后 2×2 回放](../nav_core/benchmarks/results/replication_43/interaction.json) 覆盖全部 4 个统一组 M4 到达、M5 碰撞的案例。固定 M5 和双 extension，只切换拟合和 feedback。原有两端的完整状态和控制轨迹都复现了。时间单位为秒。

| 案例 | 普通拟合 shifted | 普通拟合 mean | Support shifted | Support mean |
|---|---|---|---|---|
| 004 | 到达 25.48 | 碰撞 21.43 | 到达 25.48 | 碰撞 21.43 |
| 019 | 到达 25.10 | 到达 25.10 | 到达 25.25 | 碰撞 20.85 |
| 102 | 到达 11.10 | 到达 11.10 | 到达 11.10 | 碰撞 13.43 |
| 104 | 超时 100 | 碰撞 20.03 | 到达 18.03 | 碰撞 38.20 |

019、102 只有组合时失败。004、104 在两种拟合下使用 mean 都碰撞。覆盖整个 horizon 会改变后续采样、扫描和 filter 决策。对可刹停机器人有效的反馈，对固定速度模型可能产生副作用。这四组是按失败筛选的，不能用来给全部 120 组的 support 单因素效果排名。

## 时间预算

Seed 43 全部 reference 在 Burger 43.8 s、QBot 42.5 s 内到达。参考轨迹可见 ground truth，部分观测下的 planner 允许用更长时间。QBot M0 到达时间中位数 8.64 s、p95 37.46 s、最大值 59.23 s。七个超时案例最后 10 s 向目标的最大进展都小于 1.8 cm。[延长到 200 s](../nav_core/benchmarks/results/replication_43/deadline.json) 后，全部复现前 100 s 轨迹且仍超时。保留 100 s 作为统一任务预算。Burger 对时间上限更敏感。原版 M5 最慢到达用时 98.525 s。[将全部 6 个原版 M5 超时延至 200 s](../nav_core/benchmarks/results/replication_43/burger_deadline.json)，确认前 100 s 轨迹匹配后，055、116 分别在 110.3 s 和 127.8 s 到达，092 在 140.2 s 碰撞，三个仍超时。原版 M5 从 107/7/6 变为 109/8/3。原 M0、M4 没有超时，结果不变。此敏感性检查不能外推到其余策略。

## 只能向前的 4D pilot

[配对 dev 结果](../nav_core/benchmarks/results/replication_43/forward.json)。两组起步均为 0.10 m/s，保持 pose、goal、车体、MPPI 和 LiDAR seeds 完全相同。只把速度下界从 −0.20 改为 +0.10 m/s。后者可以减速，无法停车或倒车。最低速度的最小转弯半径为 0.20 m。有限搜索和回放分别验证了原可倒车模型 29/30 组、只能向前的模型 23/30 组。共同验证通过的 23 组中，M0 依次为 22/0/1 和 21/2/0。后者在 003、004 碰撞，020 恢复到达。未解出的起终点在两个组中同时排除。这是小规模的动力学试验。

[原型](../nav_core/benchmarks/forward_qbot.py) 已去掉原 V₀ 引用。新表需要归一化 vMin = 0.125、vMax = 1、aMax = 1.25、wMax = 1，并匹配速度网格。现有 4D window 的尺寸依赖刹停距离，在此模型测试 local update 之前，需要通过更大计算域的参考解重新验证空间范围。

## 为什么 Burger 仍会碰撞

对于固定且能代表安全集合的 h，从非负 h₀ 出发，如果每步都满足 h(xₖ₊₁) ≥ 0.8 h(xₖ)，采样时刻的 h 就保持非负。当前[离散 filter](../nav_core/nav_core/safety/cbf_filter.py) 在没有采样控制能满足不等式时，改选下一步 margin 最大的动作，这个最大值仍可能为负。新扫描或窗口发布也可能在两次决策之间改变场。即使每个采样时刻都满足拟合模型上的约束，仍需验证障碍物覆盖和采样间运动。因此不声称有闭环无碰撞保证。

[原版 M5 回放](../nav_core/benchmarks/results/replication_43/burger_original.json)。逐一重建全部碰撞最后决策前四秒的扫描与 FIFO 发布过程。下表每次跨零时 h 仍非负，但把转速加密到 201 个并纳入 nominal command 后，50 ms 后最好的 successor 仍为负。这些跨零都发生在同一份场上的一个控制子步内，更早的地图变化仍可能影响轨迹。Raw 为相同拟合场景的 primitive-only margin。所有 margin 和 gap 单位为 mm。

| 案例 | 跨零子步起始 (s) | Raw | h | 最佳 h_next | 碰撞 (s) | 真实地图上最佳 2 s 采样间隙 |
|---|---:|---:|---:|---:|---:|---:|
| 011 | 2.85 | 32.15 | 0.050 | −0.753 | 4.200 | −9.27 |
| 024 | 4.20 | 14.65 | 0.00045 | −0.707 | 5.425 | −2.69 |
| 039 | 2.90 | 30.08 | 0.361 | −0.287 | 4.200 | −2.02 |
| 068 | 73.75 | 0.76 | 0.756 | −9.112 | 74.900 | 1.27 |
| 084 | 20.10 | 31.78 | 0.470 | −0.407 | 21.550 | 1.33 |
| 088 | 59.35 | 46.87 | 1.115 | −0.198 | 61.325 | 10.68 |
| 096 | 18.45 | 55.86 | 0.295 | −0.261 | 20.475 | 12.71 |

[离线诊断](../nav_core/benchmarks/loss_probe.py) 在 2 s 内用 {−1, 0, 1} rad/s、至多一次换向的 237 条轨迹，每 50 ms 采样。在 0.1 m/s 下，采样间隙超过 2.5 mm 可以覆盖最近采样点的距离。因此 088 和 096 虽然在测试的控制里不能让下一步 h 保持非负，物理上却存在短时无碰撞轨迹。更小的正值还不能下结论，搜不到也无法证明碰撞不可避免。在线控制没有使用未来地图或 ground truth 控制。对时变估计集合证明 recursive feasibility 属于独立课题。

## 复现命令

从仓库根目录进入仿真环境，使用新的输出目录。前述结果小文件保存在 [replication_43](../nav_core/benchmarks/results/replication_43)。原始轨迹在本地 nav_core/outputs/replication_43 下。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
rep=outputs/replication_43_repeat
mkdir -p "$rep"
python -m benchmarks.scenario_coverage > "$rep/coverage.json"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
    --methods M0 --workers 2 --out "$rep/m0"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
    --methods M4 M5 --qbot-fit-study --short-face-support --workers 5 --out "$rep/support"
for i in 5 4; do
  python -m benchmarks.qbot_feedback "$rep/support" "$rep/support$i" --split test --replication \
      --full-support "M$i" --workers 5
done
python -m benchmarks.support_report "$rep/m0" "$rep/support" "$rep" --replication > "$rep/support.json"
python -m benchmarks.feasibility_comparison "$rep/configs" --prepare
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --split test --replication \
    --methods M0 M4 M5 --workers 5 --out "$rep/burger_original"
python -m benchmarks.run --config "$rep/configs/cone.yaml" --robot burger --split test --replication \
    --methods M4 M5 --workers 5 --out "$rep/burger_extended"
for robot in qbot burger; do
  python -m benchmarks.run --config benchmarks/study.yaml --robot "$robot" --split test --replication \
      --methods M4 M5 --common-study --workers 3 --out "$rep/${robot}_common"
  for variant in original common; do
    python -m benchmarks.replication_report "$rep" "$robot" "$variant" > "$rep/${robot}_$variant.json"
  done
done
python -m benchmarks.replication_report "$rep" burger extended > "$rep/burger_extended.json"
python -m benchmarks.burger_interaction "$rep" --workers 4 > "$rep/interaction.json"
python -m benchmarks.deadline_probe "$rep/m0" > "$rep/deadline.json"
python -m benchmarks.deadline_probe "$rep/burger_original" --burger > "$rep/burger_deadline.json"
python -m benchmarks.forward_qbot --simulate > "$rep/forward.json"
NAV_CORE_REQUIRE_V0=1 python -m pytest -q tests
```
