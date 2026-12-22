# 36 · 如何选仿真参数，现有场景覆盖了什么

[第 37 节](37_replication.md) 已完成 seed 43 验证。下文保留验证前的设置和决策。

冻结的 [study](../nav_core/benchmarks/study.yaml) 和 ROS 默认值都保持原样。下文导航结果来自已经看过的 seed 42。三项计数按到达 / 碰撞 / 超时排列。seed 43 只做了离线验证。

## 下一轮对照的选择

- **QBot obstacle fitting**。建议把 `short_face_support: true` 配合原有 1.5 cell 容差作为首选候选。4 cm 网格对应 6 cm。用 shifted MPPI 时，原 M5 为 96/0/24。4 cm 和 support 都是 110/1/9，逐例结果相同。与 4 cm 相比，support 的 PDE point updates 少 8.2%，strict failures 从 531 降到 173。两者在 058 都碰撞。[带噪声的 dev 024](30_qbot_fit.md) 在三种拟合下都超时。Burger 网格是 2 cm，相同的 1.5 cell 对应 3 cm。
- **Burger 查询**。建议下一组 paired comparison 让 M4/M5 都开 `primitive_extension`，有 local update 的 M5 另开 `window_extension`，额外 reserve 设为零。两者针对可测量的空间切换误差，不增加 PDE 求解。原 M5 是 110/8/2，只开 window 后 112/7/1，两个都开后 112/6/2。相对原版，030、111、112 恢复到达，096 转超时，100 和 108 新增碰撞。最后一步测到的是已开 window 时再开 primitive 的影响。保留原对照方便复现。[边界公式与局限](35_qbot_feedback.md) 仍然适用，局部切片平滑无法证明全局连续。QBot 的组合效果另验。
- **MPPI**。保留 shifted nominal sequence 作为对照。P1-D 与 P1-D_mean 在被修改的完整控制周期结束后，分别用最后一个 executed command 或两个等时子步的均值覆盖未来 30 个控制量，影响下一轮 MPPI proposal。每组都从真实执行后的状态重规划。

## QBot · 分离 fitting 与 feedback

[10 次闭环诊断](../nav_core/benchmarks/results/coverage_20261215/isolate.jsonl) 保持原 seeds、无噪声、固定 planner cost、delayed FIFO，两种 extension 都关闭。4 cm 下额外测试 D 仅在第一次干预后生效，或跳过第一次、仅后续生效。与[之前的全程反馈](35_qbot_feedback.md)对照。表中时间单位为秒，未标明的均到达。

| 案例 | 4 cm D | 4 cm D_mean | D 仅首次 | D 仅后续 | Support shifted | Support D | Support D_mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| dev 024 | 碰撞 16.14 | 11.99 | 11.70 | 12.59 | 11.56 | 14.87 | 11.64 |
| test 080 | 超时 100 | 超时 100 | 14.66 | 15.84 | 10.58 | 14.37 | 13.87 |

**024**。8.7 s 时，同一个 nominal acceleration 经 4 cm 与 support 过滤后，两个子步分别为 [0.499, 0.250] 和 [0.250, 0.250] m/s²。4 cm + D 在 11.6 s 的决策状态离目标最近，为 0.291 m，没进入 0.20 m 到达半径。最后决策时已离开到 1.341 m。全程 42 次 strict failure。即使终止时采样穿透很小也仍按碰撞计。

**080**。5 s 时对应的加速度分别为 [0.250, 0] 和 [0, 0]。4 cm 下，D 最后 10 s 反向四次，期间 strict failure 为零。D_mean 则停滞，同一时间段 200/200 子步失败。表中六次 support 测试均为零次 strict failure。4 cm 下去掉首次或后续的 D 反馈，两个失败都消失了。之后的状态、观测和干预也都会变，无法把结果唯一归因于某个加速度。

### 完整 120 组对照

[逐组核验结果](../nav_core/benchmarks/results/coverage_20261215/support.json)。所有 M4/M5 均用 6 cm + support。每个反馈模式在 M4 重跑 44 组，在 M5 重跑 45 组。其余组没有能影响下一决策的干预，复用已核查的 shifted 轨迹。共 480 个反馈结果，其中 178 次重跑，302 次复用。检查了首次干预前及当拍的状态、proposal 和实际命令，并核查 plant transitions、终止事件与 FIFO。

| QBot · seed 42 | R/C/T | 修改周期数 | 每千子步 strict failures | 最小采样间隙 (mm) |
|---|---:|---:|---:|---:|
| M0 | 116/1/3 | 0 | — | −2.84 |
| M4 shifted | 110/1/9 | 6,262 | 2.52 | −0.69 |
| M4 D | 116/1/3 | 391 | 3.62 | −0.69 |
| M4 D_mean | 116/1/3 | 372 | 3.62 | −0.71 |
| M5 shifted | 110/1/9 | 6,343 | 3.57 | −0.63 |
| M5 D | 117/0/3 | 507 | 4.03 | 35.92 |
| M5 D_mean | 117/0/3 | 408 | 3.61 | 41.61 |

两种反馈下，M4 与 M0 逐例同结果。M5 仅在 058 将碰撞变为到达，D 用时 68.05 s，D_mean 用时 64.02 s。100、104、112 在各组都超时，未修改过 nominal command。两种 M5 feedback 各有 7 次 local solve 未收敛。D_mean 修改周期较少，strict failure rate 也更低，建议优先作为下一轮候选。它的总 PDE 更新较少，但每个 tick 的平均更新量稍高。一次配对差异无法证明风险下降，零观测碰撞也不代表有安全保证。

## Burger · 哪五次碰撞

原版 M5 在 `hj` 地图的 40 组中有五次碰撞（002、007、012、022、030），另三次是 096、111 和 112。按完整 120 组统计，也有两个[干预实验](33_repair_regressions.md)同为 113/5/2。

| M5 配置 | 碰撞案例 |
|---|---|
| 原版 + rolling | 007、012、030、096、111 |
| 仅开两种 extension | 002、007、012、022、100、108 |
| 双 extension + fixed end | 007、012、022、100、108 |
| 双 extension + rolling | 007、012、100、108 |

Fixed end 从 200 ms 计划终点再看 1.8 s。六个碰撞中只有 002 触发。Rolling 从终点再看 2 s，替换轨迹总长 2.2 s，六例都触发，救回两例。剩下四例在预警时都有能通过前 200 ms strict CBF 的动作，但在当时的拟合矩形上，即使将恒定转向从 9 个加密到 201 个，仍无一个通过 2.2 s 几何检查。原版 rolling 剩下的五例也有相同限制。短时 CBF 检查仍通过时，较长的候选轨迹可能已经用尽。

[原版 8 次与双 extension 6 次碰撞回放](../nav_core/benchmarks/results/coverage_20261215/burger.json)。下表为双 extension。取 −1 到 +1 rad/s 的 9 个转速，允许在 200 ms 的整数倍处换一次。整段 2.2 s 检查冻结的 fitted faces，前四个 50 ms 子步都要满足 strict CBF。表中计入的轨迹在离线 world 检查中扣除 2.5 mm 采样误差后也都有正间隙。Ground truth 只用于离线标注，两拍之间的几何可能改变。

| 案例 | Rolling 预警 → 碰撞 (s) | 提前一拍 → 预警时的可行换向数 | 观察 |
|---|---:|---:|---|
| 007 | 21.0 → 23.075 | 7 → 0 | 预警时已无通过检查的候选，第一次采到的穿透很小。 |
| 012 | 0.2 → 2.575 | 33 → 5 | 换向能找到短时出路。1.15 s 时 h 已负，2.30 s 出现两端点都在矩形外、弧线中间穿过矩形的情况。 |
| 022 | 1.4 → 3.50 | 60 → 20 | 恒定转向也有解。Rolling 修改两个周期后到达，fixed end 没触发。 |
| 100 | 56.6 → 58.95 | 90 → 3 | 0.35 m 窄缝。双 extension 对应的 M4 也碰撞。同步 repair 未救回 M5。 |
| 108 | 16.2 → 18.475 | 47 → 0 | 同样是窄缝。更早的 4.85 s，fallback 仅多得到 0.013 mm successor margin，转向却大变。[第 33 节](33_repair_regressions.md)只换当时一个子步就到达。 |

对双 extension 下 rolling 仍失败的四例，从通过的换向轨迹中取首段最接近 nominal 的转速，只执行 200 ms 就恢复普通 M5。在预警时有解就试一次，提前一拍另试一次。共六次全部碰撞。原版对应的六次回放也都碰撞。提前一拍的时机使用了事后信息。这些结果不能证明按换向轨迹执行到底安全，也不能证明所有控制都无解。下一步应检查跨多次 replan 能否保留一条可行的后续轨迹。

## 场景覆盖

[Seed 43 manifests](../nav_core/benchmarks/scenarios/seed43) 和[含 seed 42 原始结果的审计](../nav_core/benchmarks/results/coverage_20261215/coverage.json)。每种机器人每个 family 40 组。Burger 为 hj、occluded、gaps（0.35/0.45/0.55/0.65 m），QBot 为 arena、occluded6、gaps（0.70/0.85/1.00/1.20 m）。每种宽度各 10 组从左往右。起点为完整状态，heading 均匀采样，QBot 初速度为 0，目标只约束 xy。验证端点几何、网格连通性、有限搜索下的动力学参考轨迹，再带 clearance 余量回放。搜索未解出不代表不可行。新位置对以及各 seed stream 都已和原 dev/test 查重。索引会重复，配对键要包含 (seed, robot, split, id)。

| 机器人 / seed | 直线有余量且朝向目标 | 直线受阻且背向 | 直线受阻其余朝向 | 其他 | 参考时间最小 / 中位 / 最大 (s) |
|---|---:|---:|---:|---:|---:|
| Burger 42 | 11 | 36 | 57 | 16 | 7.2 / 15.6 / 37.8 |
| Burger 43 | 2 | 46 | 51 | 21 | 7.8 / 16.8 / 43.8 |
| QBot 42 | 7 | 49 | 41 | 23 | 2 / 9 / 33.5 |
| QBot 43 | 8 | 33 | 49 | 30 | 2 / 7.5 / 42.5 |

沿起终点直线每隔最多 5 mm 采样。扣除 footprint 和半个采样间距后仍留至少一格，且起始朝向误差 ≤45°，计为有余量且朝向目标。任一采样点碰到膨胀后的障碍物就算受阻。背向指误差 ≥90°。这些 proxy 与控制结果无关。QBot 可以倒车，参考时间也受搜索策略影响。seed 42 的原 M0 和 M5 都通过了 11 个 Burger 和 7 个 QBot 直线有余量且朝向目标的案例。受阻且背向组，Burger 的 M0 和 M5 分别到达 30/36 和 31/36，QBot 分别为 47/49 和 42/49。确实有难有易，难度配额并不均衡。

建议冻结参数后对 seed 43 做一次独立对照。它改变了起终点和随机流，仍使用相同静态布局，不能验证未见过的地图或噪声部署。每个 seed 内配对，分别报告碰撞、超时、到达、strict failure 和计算量。若要单独检验 planner 随机性，需要固定位置对只换 MPPI seed。另建独立压力集覆盖新几何、反向穿越、非零初速和带噪扫描。

## 复现

从仓库根目录启动，使用[仿真环境](19_simulation_runs.md)和新的输出目录。输入来自第 [27](27_filter_benchmark.md)、[32](32_primitive_feasibility.md)、[33](33_repair_regressions.md)、[35](35_qbot_feedback.md) 节保存的完整 traces，可改成同配置重跑的路径。第一组命令只读取 seed 43 做离线验证，不评估其控制器。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=outputs/coverage_repeat
base=outputs/all_filters_20261215
support=outputs/qbot_feedback_20261215/support
mkdir -p "$out"
python -m benchmarks.scenario_coverage --original "$base" > "$out/coverage.json"
python -m benchmarks.scenario_coverage --generate --directory "$out/seed43" > "$out/regenerated.json"
python -m benchmarks.qbot_feedback_isolate outputs/geometry_dev/tight \
  outputs/qbot_controller_20261215/onecell "$out/isolate" > "$out/isolate.jsonl"
python -m benchmarks.burger_warning_probe "$base/burger" outputs/feasibility_20261215/test_cone \
  outputs/paired_20261215 > "$out/burger.json"
for i in 4 5; do
  python -m benchmarks.qbot_feedback "$support" "$out/support$i" --split test --full-support "M$i" --workers 4
done
python -m benchmarks.support_report "$base/qbot" "$support" "$out" > "$out/support.json"
```

**后续独立验证命令，尚未执行**。参数冻结后在同一个 nav_core shell 运行。默认命令仍读取 seed 42。使用独立目录，不将新结果喂给旧版 seed 42 报表。Burger 的 cone 配置对 M4、M5 都启用 primitive extension，M5 另启用 window extension。

```bash
rep=outputs/replication_43
mkdir -p "$rep"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
  --methods M0 --workers 4 --out "$rep/m0"
python -m benchmarks.run --config benchmarks/study.yaml --robot qbot --split test --replication \
  --methods M4 M5 --qbot-fit-study --short-face-support --workers 4 --out "$rep/support"
for i in 4 5; do
  python -m benchmarks.qbot_feedback "$rep/support" "$rep/support$i" --split test \
    --replication --full-support "M$i" --workers 4
done
python -m benchmarks.support_report "$rep/m0" "$rep/support" "$rep" --replication > "$rep/report.json"
python -m benchmarks.feasibility_comparison "$rep/configs" --prepare
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --split test --replication \
  --methods M0 M4 M5 --workers 4 --out "$rep/burger_original"
python -m benchmarks.run --config "$rep/configs/cone.yaml" --robot burger --split test --replication \
  --methods M4 M5 --workers 4 --out "$rep/burger_extended"
```
