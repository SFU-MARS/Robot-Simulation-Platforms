# 22 局部 HJ 的 warm start 与数值误差

见 [局部求解加速和 P2 结果](23_repair_and_cbf.md)。两台机器人各 30 个开发案例的配对实验支持继续使用严格 HJ-CBF，`--relax-rate` 仅作诊断。

**开发集决定**　P0.1 已实现并验证 `active_set`。冻结 v1 仍保留 `value` 基线，以下 P0 研究中的 warm 均指旧模式。保留零余量和 `epsilon=adaptive` 备选。

## P0 · warm start 在什么条件下能恢复同一个解？

取正值表示位于 backward reachable tube 外。固定问题的状态域、动力学、控制集合、时间范围和边界条件，考虑

$$
V_\ell(x)=\sup_{u(\cdot)}\inf_{t\in[0,T]}\ell(x^u(t)).
$$

若处处满足 $\ell_{new}(x)\leq\ell_{old}(x)$，每条轨迹上也满足同样的顺序。两次取极值后仍有 $V_{new}\leq V_{old}$。只有零下水平集嵌套，不能推出任意两个隐式函数逐点有序。[Herbert 等的 Theorem 2](https://arxiv.org/pdf/1903.07715#page=4) 给出了收敛时恢复相同解的充分条件，即所有状态满足 $k(x)\ge V^*_{new}(x)$。代入 $k=\min(U_{new},I V_{old})$ 时，**两项都要满足上界条件**才能引用该定理。[局部 HJ patching 的 Theorem 1](https://arxiv.org/pdf/2304.09850#page=5) 在其算法和收敛假设下讨论初始候选集的 viability kernel。两项结果都不能直接为当前的移动窗口离散实现提供证明。

当前实现需要分清三个环节。

1. [Mapping](../nav_core/nav_core/mapping/occupancy.py) 累积观测证据，阈值化后的 occupancy 可以双向变化。即便 occupied cells 只增不减，拟合线段仍会旋转、分裂或合并，窗口选中的矩形也可能变化。`corner_frontier=false` 时局部更新排除 frontier，但完整 scene 仍包含 frontier。
2. [SceneFilter](../nav_core/nav_core/safety/scene.py) 先按中心位置匹配 slot，再按裁剪线段的双向采样距离判断是否复用。即使复用条件不成立，重算时仍可能继承旧值。延迟求解期间，旧窗口还可能继续对控制生效。三者是不同的决策。
3. [solve_window](../fast-brt/fast_brt/corner.py) 在整个重叠区取新 primitive 场和插值后旧解的最小值，包括旧边缘带。active set 从疑似泄漏处开始，障碍内部和网格最外层被冻结。更新只允许数值下降。4D 初始化结果还用于确定速度方向的导数界。过低的节点值无法通过增加迭代恢复。active set 清空也无法保证等于新求解的结果。

## 固定状态实验

重放 QBot M5 日志中的位姿和 nominal controls 至第 500 个决策（50 s），重建累积地图，每个案例核对 **501 个周期的全部控制序列**。沿实际 parent 关系回溯生效窗口。在每一代窗口上都查询同一个 50 s 状态，即使当时机器人在别处。最终窗口分别来自第 457、99、81 个决策。每对 warm/cold 固定求解当时的 faces、pairs 和 grid。cold 从该代 primitive 场出发，使用相同的局部算法。它只提供数值对照，不能代表真实解。

下表是窗口 margin，单位为 mm，本资产的换算为 $1000 L V/\sqrt{\alpha}$。控制器在 primitives 与有效窗口间取最小值，所以 001 的 cold scene margin 是 20.112 mm。

| 案例 | 实际 warm | Cold | 仅继承上一代 cold | 最终 cold 重启一次 | 固定最终网格 | 固定最终几何 | 两者全程固定 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 001 | 0.097 | 20.485 | 20.454 | 20.376 | −6.718 | 8.539 | 20.344 |
| 017 | 0.638 | 103.847 | 89.423 | 103.765 | 0.449 | 72.225 | 103.559 |
| 021 | 0.648 | 1.587 | 0.654 | 1.587 | 1.125 | −1.383 | 1.587 |

最后三列保持求解次数相同，把一个或两个输入固定为最终设置。这些对照使用未来信息，仅用于诊断。改变网格会同时改变采样位置、范围、边界和 active set。各因素相互作用，不能相加。017 的第 82、99 代 cold 触及默认的 2,000 次迭代上限。上限提高至 12,000 后，分别在 2,298 和 2,385 次收敛，探针值不变。017 两者固定的第一轮也触及默认上限，后续重启均收敛，见 `crossed_convergence`。

| 案例 | 决策周期 | 减少 / 新增 occupied cells | 离开拟合目标的 XY 节点 / 重叠区节点 | 当次 cold − warm | 旧值已强制产生的差距 | 重采样偏移 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 001 | 17 → 33 | 0 / 26 | 35 / 5,184 | 26.818 | 26.801 | −1.263 |
| 017 | 64 → 82 | 0 / 38 | 17 / 7,656 | 90.042 | 90.042 | +0.053 |
| 021 | 65 → 81 | 0 / 4 | 1 / 6,084 | 0.939 | 0.939 | −0.152 |

前两个案例展示明显偏差初次出现的时刻，第三个展示第 65 步几乎重合后的最后一次继承。对旧网格内**相同的新 XY 采样点**计算 $\ell_{old}\le0<\ell_{new}$ 的数量。19 次转移都存在 $\ell$ 增加超过 $10^{-6}$ 的节点，其中两次还有 occupied cells 消失。这推翻了普遍单调的假设，无法单独归因到某条 face。

在探针的插值邻域内，记权重为 $w_i$，当前 cold 和 warm 解分别为 $C_i$、$W_i$，在新节点采样的旧解为 $P_i$。按原始值有

$$
\sum_i w_i(C_i-W_i)=\underbrace{\sum_i w_i[C_i-P_i]_+}_{\text{forced deficit}}+\sum_i w_i(\min(C_i,P_i)-W_i).
$$

第一项是旧值上限造成的不可恢复的正向节点差距，忽略舍入误差。第二项有符号，也包含求解差异。重采样偏移是取 min 和求解之前，$\sum_i w_iP_i$ 相对直接在上一代查询的差值，正负皆有。上述探针的插值邻域都未直接使用旧边缘带，仍可能有其他区域传来的间接影响。

在 50 s 仅将窗口换成 cold，第一子步加速度分别从 0 变为 −0.462、0 变为 −0.426、−0.250 变为 −0.443 m/s²。这是单次决策的反事实。此前独立的 delayed 闭环实验保留容差复用、设置 `corner_warm=False`，三个案例均到达，但 021 的 336 个子步中有 85 个 infeasible。改变初始化也会改变模拟完成时间。三个定向选取的失败案例无法估计安全率或到达率。

## P0.1 · Active-set warm start

启用修复时，[SceneFilter](../nav_core/nav_core/safety/scene.py) 默认使用 `corner_warm="active_set"`。修复开关、按容差复用和延迟发布的规则不变。冻结的 [v1](20_benchmark.md) 显式保留历史 `value` 模式，除非指定覆盖参数。Python 显式传布尔值仍兼容旧语义（`True` → `value`，`False` → `cold`）。底层 [solve_window](../fast-brt/fast_brt/corner.py) 为兼容直接调用者保留旧的关键字默认值。

- `active_set` 从当前输入重建 U、terminal field、4D 速度方向的导数界和 leak seeds。每次求解结束后，用布尔 mask 保存 U − V 大于求解容差的位置。下一次按重叠区域的最近 XY 节点转移 mask，要求朝向和速度轴一致。缺少 mask 或不匹配时使用 cold 顺序。这个过程不读取旧 HJ 值。
- `cold` 使用相同的新场和种子，按自然顺序计算。两个模式都计算全部未冻结的 leak seeds。匹配历史活动的种子优先，只改变第一轮 Jacobi 队列顺序。每轮从同一个快照读完再写入，因此可逐轮推出数值和下一轮 active set 一致，即使遇到迭代上限也一样。cold 离散解本身的局限仍然存在。
- `value` 将插值后的旧值作为上限，用于复现 P0 的失败案例。拟合几何变化可能只是新观测对局部信息的正常修正。这些结果无法单独证明 detection 有缺陷。

### 开发集验证

在三条 QBot 原始历史上，`--check-active` 分别重放 501 个决策，按原始求解几何核对 22 个完整窗口（45,990,780 个节点），包括 19 次历史转移。active-set 与 cold 的所有节点值、初始区域大小、迭代次数、更新点数和收敛标记完全一致。共有 1,919,656 个种子被优先处理。两组均更新 751,742,392 个点。并行负载下累计 stationary sweep 用时分别为 active 44.63 s、cold 44.39 s，尚未观察到加速。所有模式的 Numba 路径都改为复用队列空间并预计算 strides。

独立的 M5 闭环使用相同的扫描模型、随机种子、MPPI 设置和模拟延迟规则。active 与 cold 在全部 753 个决策的控制序列、轨迹、模拟延迟和过期计数上完全一致。表格后三列对应这两组。

| Case | v1 `value` | `active_set` = `cold` | min clearance | CBF infeasible | solves / unconverged |
| --- | --- | --- | ---: | ---: | ---: |
| QBot 001 | timeout 100 s | reached 11.75 s | 234.1 mm | 0 / 236 | 6 / 0 |
| QBot 017 | timeout 100 s | reached 35.59 s | 205.3 mm | 0 / 712 | 28 / 3 |
| QBot 021 | timeout 100 s | reached 16.77 s | 119.5 mm | 85 / 336 | 9 / 0 |
| Burger 028 | collision 60.05 s | reached 22.05 s | 17.1 mm | 13 / 444 | 16 / 0 |

这里只选取了四个开发集失败案例，无法由此得出安全保证或总体成功率。尤其是 017 有三次新求解达到迭代上限，021 仍有 85 个 infeasible 子步。相对 `value`，更新次数不同会影响窗口生效时间。离线固定窗口对照将继承误差与调度影响分开。`episodes.csv` 记录 `corner_prioritized`、`corner_point_updates` 和 `corner_unconverged`。`resolved_config.yaml` 的 `selected` 记录生效模式。

从仓库根目录运行，使用新的输出目录。因为新方法在 50 s 前已经到达，离线审计读取原来的 `value` 轨迹。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for init in value cold active_set; do
  python -m benchmarks.run --robot qbot --indices 1 17 21 --methods M5 \
    --corner-warm "$init" --out "outputs/p01_qbot_$init"
  python -m benchmarks.run --robot burger --indices 28 --methods M5 \
    --corner-warm "$init" --out "outputs/p01_burger_$init"
done
for i in 1 17 21; do
  python -m benchmarks.warm_start --run outputs/p01_qbot_value --index "$i" \
    --period 500 --check-active --out "outputs/p01_compare/$i.json"
done
```

## P1 · 先测误差，再决定 margin

取最终窗口有效区域内 $|h_{cold}|\le5$ mm 的所有网格节点，覆盖全部速度和朝向。此带宽仅用于分析。

| 案例 | 节点数 | Warm ≤ 0 < cold | Cold ≤ 0 < warm | 绝对差 p95（mm） |
| --- | ---: | ---: | ---: | ---: |
| 001 | 30,450 | 4,894 | 21 | 41.328 |
| 017 | 26,875 | 4,938 | 3 | 24.651 |
| 021 | 16,564 | 2,977 | 0 | 63.585 |

相邻节点相关，任一符号都不能单独说明物理安全性。即使在离散网格上也存在 warm 比 cold 更乐观的节点。这里的 p95 含历史影响，不能据此标定 epsilon。

## 后续实验顺序

- **P0 下一步**　问题改变时从新的 `U` 出发，保留原来的泄漏种子，只用旧 active set 辅助安排计算顺序。先匹配窗口生效时间核对 cold 结果，再比较真实耗时与过期周期。精确缓存要求几何、网格、求解参数和边界数据一致。现有距离容差只是近似，仅检查矩形顺序也无法验证转移后的值。
- **P1**　关闭历史继承，在相同物理探针上分别加密空间、角度和速度网格，移动网格原点，收紧求解容差。尽可能引入独立的动力学判据。记录高估误差、符号翻转和控制干预结果，再考虑以物理单位按分辨率、插值和新鲜度设置 `epsilon=adaptive`。QBot 的 raw 0.1 相当于减去 35.8 mm。经验分位数不能保证最坏情况。
- **P2 · Relaxed CBF**　检查当前和已经可用的待生效 scene 的最小后继 margin。窗口切换时在同一状态记录 $h$ 跳变。如果只有收缩率条件失败，先放松 rate，同时要求后继 margin 非负。若候选控制都过不了底线，单独记录可行性丢失，在更早的状态寻找可验证的后续轨迹。有限候选集无解不能证明碰撞不可避免。参见 [Burger 的独立墙面动力学判据](21_collision_and_guidance.md)。
- **P3 · Deadline-aware scheduling**　按预估 slack 排序等待中的窗口。用到修复影响区外包集合的距离除以最大绝对速度，作为最早接触时间下界。减去 worker 剩余时间、预计求解时间和扫描及生效延迟。按网格形状与任务量估计耗时高分位数，再统计错过 deadline 的频率。模拟延迟模型使用求解完成后才知道的更新次数，派发时无法直接使用。负 slack 提示需要提前干预。单个任务已经来不及时，重排队列无济于事。
- **P4**　主实验保持外部过滤。后续独立的 [DualGuard](https://arxiv.org/pdf/2502.01924#page=4) 对照在每个采样步过滤控制，传播修正后的控制，用修正后的扰动更新，再检查加权输出。[已归档的 soft cost](21_collision_and_guidance.md) 只改变权重。

## 复现

从仓库根目录开始，确保子模块和 QBot V0 可用。使用新的输出路径。可选的 `--crossed` 运行最后三组对照。探针时刻应只有一个生效窗口。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m benchmarks.run --robot qbot --indices 1 17 21 --methods M5 --out outputs/p0_m5
for i in 1 17 21; do
  python -m benchmarks.warm_start --run outputs/p0_m5 --index "$i" --period 500 \
    --crossed --out "outputs/p0_audit/case_$i.json"
done
python -m pytest -q tests/test_warm_start.py
```
