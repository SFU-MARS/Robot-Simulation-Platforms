# 23 局部求解耗时与 CBF 可行性

**决定**　保留优化后的 kernel 和严格 HJ-CBF 的 fallback。`--relax-rate` 仅用于实验。两台机器人各使用 30 个开发场景，沿用 [v1](20_benchmark.md) 的种子和配置，包括原延迟模型。M4 在 MPPI 之后执行外部 HJ-CBF，M5 在此基础上增加延迟局部更新，指定 `--corner-warm active_set`。未添加 epsilon，未使用独立测试集或 ROS 硬件。

## 同窗口计时

[Numba kernel](../fast-brt/fast_brt/corner_numba.py) 在相同 XY 位置复用障碍物坐标变换，预计算角度、速度的插值索引和权重。邻居入队时始终标记冻结节点，XY 边界均冻结时使用简化路径。通用路径仍检查所有边界。Jacobi 更新规则、容差、当前种子和按更新点数计算的模拟延迟不变。

重放 QBot 001、017、021 的 [22 个原始窗口](22_warm_start.md)，逐个固定 faces 和网格，每种模式继承自己的历史。轮换各组计时顺序，排除编译。下表是并发负载下的完整窗口累计 wall time 和其中 stationary sweeps 耗时。数据用于开发阶段配对比较，不能当成硬件时限保证。

| 初始化 | 总耗时 (s) | Sweeps (s) | 更新点数 |
| --- | ---: | ---: | ---: |
| Previous active_set | 98.070 | 67.095 | 751,742,392 |
| Optimized active_set | 66.635 | 62.416 | 751,742,392 |
| Optimized cold | 64.085 | 60.257 | 751,742,392 |
| Optimized value | 59.415 | 28.293 | 352,887,810 |

优化后 active 总耗时减少 32%（1.47×），主要节约发生在 sweeps 之前。旧的 value 上限使更新点数减少 53%，但转移 4D 场开销大，总耗时只比新版 active 少 11%，还可能改变解。cold 和 active 的更新工作量相同，未测出仅靠种子排序的收益。45,990,780 个节点全部与原 active kernel 及 cold 相同。优化后的 value 模式也复现了自己的历史场。其他批次结束后，单线程单独复测每个案例的最后一个窗口。按 001、017、021 排列，新 active 分别为 1.55、2.52、1.54 s，旧 active 为 2.52、4.09、2.26 s，cold 为 1.50、2.74、1.43 s，value 为 1.76、1.33、1.03 s。每种仅测一次，都超过 0.1 s 的 QBot 控制周期。

## P2 · 配对闭环

[诊断](../nav_core/benchmarks/cbf_audit.py) 在控制计时结束后执行。两组都记录原始收缩率条件失败次数，即使随后启用放松也计入。分母包括最后一个决策的全部计划子步。严格模式在收缩率条件无解时选择后继 h 最大的候选。[放松模式](../nav_core/nav_core/safety/cbf_filter.py) 只在当前 h 非负且严格候选集为空时，从后继 h 非负的候选中选择最接近 nominal 的控制。如果无法保持非负，或当前 h 已负，仍保留严格模式的 fallback。

| 机器人 | 方法 | 严格 到达 / 碰撞 / 超时 | 放松 到达 / 碰撞 / 超时 | 严格 无解 / 子步 | 放松 无解 / 子步 |
| --- | --- | --- | --- | ---: | ---: |
| Burger | M4 | 29 / 1 / 0 | 28 / 2 / 0 | 255 / 12,640 | 222 / 11,952 |
| Burger | M5 | 28 / 0 / 2 | 29 / 1 / 0 | 351 / 16,460 | 405 / 14,524 |
| QBot | M4 | 24 / 0 / 6 | 24 / 0 / 6 | 24 / 17,812 | 32 / 17,798 |
| QBot | M5 | 24 / 0 / 6 | 23 / 0 / 7 | 98 / 17,974 | 69 / 19,622 |

严格策略下 Burger M5 避免了 028 的碰撞，却把 013、020 从到达变成超时。QBot 两组超时的是同样六个场景。严格 M5 中，QBot 的 199 个窗口有 6 个达到迭代上限，Burger 的 819 个窗口均收敛。优化前后分别跑完 120 次严格闭环，全部轨迹和 25,168 个决策的控制、状态、诊断和窗口统计一致。

放松策略让 Burger M5 的 013 从超时变成到达，但 020 从超时变成碰撞。Burger M4 新增 003 碰撞，QBot M5 的 021 从到达变成超时。单独优化无解子步数可能掩盖更差的任务结果。

### 为什么严格条件会失败

`rate_only` 表示当前 h 和最大后继 h 均非负，但收缩率要求无法满足。`negative_next` 表示当前非负、所有候选后继均负。`already_negative` 表示本子步开始时 h 已负。另外在每个决策起点的同一状态比较旧、新 scene，记录非负到负的跳变。若当前 primitive margin 已负，归入 primitive。若必须叠加 window 才变负，归入 window。跳变与严格条件无解分别统计。

| 严格组 | Rate only | Negative next | Already negative | 涉及案例数 | Scene 跳变 primitive / window |
| --- | ---: | ---: | ---: | ---: | ---: |
| Burger M4 | 172 | 3 | 80 | 28 | 2 / 0 |
| Burger M5 | 223 | 7 | 121 | 28 | 2 / 2 |
| QBot M4 | 10 | 1 | 13 | 4 | 2 / 0 |
| QBot M5 | 8 | 0 | 90 | 5 | 3 / 3 |

在每个无解子步上加密一步控制搜索，728 次中仅 1 次恢复严格可行（Burger M4 013，21.2 s，子步编号 2，从零计数）。Burger 使用 201 个转向率，QBot 使用 33 个加速度 × 65 个转向率，另保留原网格和 nominal 各控制分量。有限搜索不能证明连续控制空间无解，也不能证明物理碰撞不可避免。

### QBot 021

严格 M5 出现 3 次 rate-only 和 82 次 already-negative。6.3 s 时，同一状态下旧 scene 给出 +1.948 mm，新 primitives 给出 +2.265 mm，叠加新窗口后降到 −2.813 mm。在[离线回放](../nav_core/benchmarks/transition.py)中，用新 scene 回看历史轨迹，6.0 s 为 +0.182 mm，6.1 s 已变负。在 6.2 s 的 3,600 组两子步候选序列中，1,093 组满足旧收缩率条件，没有一组在新 scene 下以非负 margin 结束，最好的也只有 −1.914 mm。未来几何只在离线分析中可见，控制变化还可能改变之后的扫描。

仅调整模拟延迟倍率，1.0 时 16.77 s 到达、85 次无解，0.75 时 14.33 s 到达、9 次无解，0.5 时超时、3 次无解。提前发布可能改善闭环，也可能恶化。下一项对照应在跳变前考虑未完成求解的耗时和可行的后续动作。在线控制器不能提前读取未完成的窗口。

## 复现

使用[仿真环境](19_simulation_runs.md)、Numba 和两份 V0，输出到新目录。汇总命令还支持同一机器人、同一设置下互不重复的多个分片。计时程序测当前三个模式，表中旧 kernel 为历史记录。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for robot in burger qbot; do
  python -m benchmarks.run --robot "$robot" --methods M4 M5 --audit-cbf \
    --corner-warm active_set --out "outputs/strict_$robot"
  python -m benchmarks.run --robot "$robot" --methods M4 M5 --relax-rate \
    --corner-warm active_set --out "outputs/relaxed_$robot"
  for arm in strict relaxed; do
    python -m benchmarks.cbf_report "outputs/${arm}_$robot" --out "outputs/${arm}_$robot/report.json"
  done
done
python -m benchmarks.transition --run outputs/strict_qbot --index 21 --period 63
python -m benchmarks.run --robot qbot --methods M5 --indices 1 17 21 \
  --corner-warm value --out outputs/timing_value
python -m benchmarks.repair_timing --run outputs/timing_value --out outputs/timing.json
```

延迟对照时复制 `benchmarks/v1.yaml`，将 `repair.corner_delay_scale` 设为 0.75 或 0.5，运行 `python -m benchmarks.run --config COPY.yaml --robot qbot --methods M5 --indices 21 --audit-cbf --corner-warm active_set --out outputs/scale_test`。每种倍率使用不同输出目录。
