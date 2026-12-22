# 31　窗口空间切换与严格 HJ-CBF

后续[第二处空间边界与未来可行性实验](32_primitive_feasibility.md)继续追踪 021、108 和 dev 020 的回退。

**Burger 002 和 030 首次与 M4 产生控制分歧时，候选下一状态刚好进入已发布窗口。** 在[冻结实验](26_heldout_benchmark.md)中，两例都是 M4 到达、M5 碰撞。此时 nominal 的下一步 HJ margin 仍为正，所有候选控制却都无法满足严格的下降速率约束。

![同一条 50 ms nominal arc 上，计入和移除新进入窗口的余量](figures/window_entry.png)

绿色实线是沿假设的 nominal arc 在同一帧 scene 上查询的结果，浅绿色表示已进入有效区。蓝灰虚线只移除新进入的窗口，橙色是子步终点的 CBF 下限。纵轴为折算成 mm 的 HJ margin，与实测 footprint 净距含义不同。

| Burger | 子步起点 | 经过多久进入 | 同一边界位置外侧 → 内侧 (mm) | 严格下限 (mm) | 候选下一步范围 (mm) | nominal → 执行 ω (rad/s) |
|---|---:|---:|---:|---:|---:|---:|
| 002 | 4.80 s | 6.25 ms | 144.65 → 53.04 | 116.12 | 51.10–52.98 | +0.200 → +1 |
| 030 | 1.90 s | 8.90 ms | 100.05 → 32.24 | 79.98 | 31.23–32.02 | −0.250 → −1 |

[CornerWindow.values](../fast-brt/fast_brt/corner.py) 在缩进后的有效矩形外返回无穷大。[Scene.hj_margin](../nav_core/nav_core/safety/scene.py) 对 primitive 和可用窗口的 margin 取最小值。PDE 外围留有 padding，但没有要求两套值在有效区边缘相等。沿精确 nominal arc 二分定位边界后，在同一状态分别求两侧的值。002 整个子步下降 92.92 mm，其中 **91.62 mm** 来自边界切换。030 的边界跳变为 **67.81 mm**。两侧求值之间没有新扫描、窗口发布或机器人位移。

[严格 HJ-CBF](../nav_core/nav_core/safety/cbf_filter.py) 要求 h(next) ≥ 0.8 h(now)。无解时选择下一步 h 最大的动作，即使所有候选的下一步 h 都为正，也可能直接打满角速度。逐点降低 value 无法保证每条闭环轨迹都改善。

## 固定状态回放

使用[九种方法对照](27_filter_benchmark.md)中全部 M5 轨迹，保留原有 inward 几何、active-set warm start、global CFL 和 delayed FIFO。重建扫描和窗口匹配，核对每次提交，按日志中的 ready time 发布，按需重算相关窗口及其依赖的历史窗口。每个可能跨界的子步都要求控制与原记录误差 ≤ 1e-9。全量回放中 Burger 使用 NumPy，QBot 使用 Numba。闭环反事实与剖面图使用 Numba。

只要一个候选在预测子步内由外到内，就计一次 entry，反向为 exit。实际选中的动作未必跨界。固定状态、nominal、地图和其他窗口，只移除新进入的窗口，对比控制和可行性。exit 则在首尾同时移除正在离开的窗口，检查敏感度。Burger 有 3 个子步同时包含两种方向。统计覆盖最后一个周期内所有已规划的子步，即使仿真提前终止。

| 子步数 / 涉及案例数 | Burger（120） | QBot（120） |
|---|---:|---:|
| 严格无解数 / 规划子步总数 | 1,633 / 61,460 | 285 / 74,720 |
| 候选进入 | 282 / 102 | 3 / 3 |
| 进入改变控制 | 137 / 76 | 0 / 0 |
| 进入使严格约束从有解变为无解 | 132 / 74 | 0 / 0 |
| 既失去可行性又改变控制 | 130 / 74 | 0 / 0 |
| 候选离开 | 454 / 114 | 11 / 8 |
| 移除离开窗口后动作改变 | 9 / 8 | 0 / 0 |

这 130 个 Burger 子步中，124 个的候选下一步 h 全为正，2 个有正有负，4 个全为负。按此定义，1,633 次严格无解中只有 132 次可直接归因于进入窗口。QBot 还需单独检查跨帧地图变化和异步发布。

## 只改一个动作的闭环对照

选出所有因进入窗口而失去可行性、改变控制且最终失败的 Burger M5 案例。先逐项复现原始状态、nominal 和控制。然后仅在第一次符合条件时，用移除进入窗口后的 shadow action 替换一个 50 ms 动作，八例中该动作均为 nominal。当前周期后续命令保持原样，从下一帧按原 seeds 恢复 M5 闭环，重新感知和规划。

| 案例 | 替换时刻 (s) | 原结果 | 替换一次后 | 新轨迹最小采样净距 (mm) |
|---|---:|---|---|---:|
| 002 | 4.80 | 碰撞 | 到达 | 8.03 |
| 007 | 8.75 | 碰撞 | 到达 | 25.50 |
| 030 | 1.90 | 碰撞 | 到达 | 24.05 |
| 096 | 20.55 | 碰撞 | 碰撞 | −0.28 |
| 100 | 5.35 | 超时 | 到达 | 17.36 |
| 111 | 4.30 | 碰撞 | 到达 | 14.03 |
| 112 | 18.60 | 碰撞 | 到达 | 7.29 |
| 116 | 23.25 | 超时 | 超时 | 15.51 |

另两例碰撞 012、022 没有符合条件的干预。这 8 例根据失败结果事后筛选，只能说明轨迹对这个动作敏感，尚不能估计原成功案例可能出现的退化。原 benchmark 统计保留。

## 下一步实验

作为诊断，在当前状态也通过 padding 查询即将进入的窗口，下一步查询保持原样。130 个子步中有 127 个恢复了严格可行性。padding 位于原定有效区外。上线前应先用更大参考窗口验证当前状态与下一状态使用共同查询域的误差，检查跳变是否只被移到了另一个边缘。保留下一步的符号检查，单列全负事件，并在原成功案例上检查退化。全局放宽速率已有[退化记录](23_repair_and_cbf.md)。本次没有修改控制器或 Gazebo 默认值。

## 复现

使用[仿真环境](19_simulation_runs.md)、两张 V0 和含 FIFO 记录的完整原始轨迹。诊断输出在本次运行的 boundary 目录。汇总数组依次为子步数和涉及案例数。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
d=outputs/all_filters_20261215
for robot in burger qbot; do
  python -m benchmarks.window_boundary "$d" --robot "$robot" --workers 4
done
python -m benchmarks.window_summary "$d"
python -m benchmarks.window_section "$d" "$d/boundary/section.png"
python -m benchmarks.window_counterfactual "$d" burger_test_{002,007,030,096,100,111,112,116}
```

## 闭环验证 · 两种可选方案

**保留原 M5 作为对照基线。** 两种方案都出现了新增碰撞，均未设为默认或选作 Gazebo 配置。上面的单步反事实只改一个动作。这里每个子步都运行新策略，同一控制周期内的后续预测也会随之改变。

### 修改内容

1. **`entry`** 只在严格约束无解后替换原来最大化下一步 h 的 fallback。要求当前 h 为正，候选下一状态进入至少一个新窗口，且完整下一步 h 至少为一个子步的最大行程（Burger 为 5 mm）。原 primitive 与原已生效窗口组合仍须通过原速率约束。对每个新进入的窗口，把当前 xy 投影到有效矩形，保持朝向和速度。投影处 margin 必须非负，下一步该窗口的 margin 至少为投影余量与投影距离之和的 0.8 倍。取合格动作中最接近 nominal 的一个。原始严格无解仍计数，实际替换记入 `entry_events`。该方案只改 fallback，原值场仍有跳变。
2. **`extension`** 在严格 CBF 的当前和下一状态使用同一种余量查询。令 P 为上述投影，d 为欧氏投影距离，b 为有效区缩进宽度。当 d < b 时，每个窗口按下式参与合成，再扣除配置的 CBF margin。当 d ≥ b 时该窗口不参与计算。

   ```text
   m_ext(z) = m_window(Pz) + d b / (b − d)
   m_scene  = min(m_primitive, m_ext,1, ..., m_ext,N)
   ```

   在有效区内 d = 0，每个窗口保留原值。向外时附加距离从零趋向无穷大，有限的 primitive 分支会在外侧截断前接管。固定 scene 下，这消除了有效区边界的跳变，合成余量不会高于原值。但当前余量降低也可能降低速率约束下限，改变控制。外部延拓仅作为 CBF 的近似量，没有 PDE 精度保证。两种方案均复用已有解，每次查询无需新增 PDE 求解。轨迹改变仍可能影响后续求解数量。

![固定朝向沿有效窗口法向比较](figures/window_extension.png)

横轴为固定朝向下相对窗口边界的位移，正值表示进入有效区。沿原 nominal 子步，002 的延拓余量从 53.69 降至 52.23 mm，030 从 33.04 降至 31.73 mm。严格 nominal slack 分别为 +9.28 和 +5.30 mm。002 左侧约 −121 mm 处的跳变在两条曲线上都存在，来自 [query.py](../fast-brt/fast_brt/query.py) 中 V₀ 插值与网格可靠范围外保守下界之间的切换。两种方案均未处理这处切换和跨帧地图变化。

### Burger 配对结果

| 数据集 / 方案 | 到达 | 碰撞 | 超时 | 严格无解 / 规划子步 |
|---|---:|---:|---:|---:|
| Test · 原版 | 110 | 8 | 2 | 1,633 / 61,460 |
| Test · entry | 113 | 6 | 1 | 1,585 / 62,100 |
| Test · extension | 112 | 7 | 1 | 1,705 / 62,120 |
| Dev · 原版 | 28 | 0 | 2 | 351 / 16,460 |
| Dev · entry | 28 | 1 | 1 | 370 / 16,156 |
| Dev · extension | 28 | 1 | 1 | 430 / 15,332 |

- Entry 在 40 个测试案例中替换 54 个动作。002、030、096、111、112 从碰撞变到达。原成功的 021、108 和原超时的 100 变为碰撞。
- Extension 让 007、030、096、111 和原超时的 100 到达。021、108 从到达变碰撞，070 从到达变超时，116 从超时变碰撞。002 在 4.8 s 的异常干预消失，但在 5.6 s 的周期内再次与 entry 选择不同的动作，最终在 8.975 s 碰撞。
- 两版在 021 的首次控制分歧均为 18.55 s（+1 变成 +0.146 rad/s），在 108 均为 14.95 s（−1 变成 −0.357 rad/s）。两版都让 dev 020 从超时变为碰撞。调整部署配置前，应优先检查这些转向后的后续可行性。

本次在已查看的案例上做探索性对照。沿用原 test 基线，新增 240 次 test 和 90 次 dev 闭环仿真，固定 seeds、profile、MPPI、几何、PDE 和模拟延迟参数。未重跑 QBot。详见已核验的 [test 变化](../nav_core/benchmarks/results/window_entry_20261215/test.json) 和 [dev 变化](../nav_core/benchmarks/results/window_entry_20261215/dev.json)。

### 从仓库根目录复现

请使用新的输出目录。省略 `--window-policy` 保留原 M5。配置保存在 resolved YAML 的 `methods.M5` 和 `selected.M5` 中。单次仿真脚本在 `--filter hj_cbf` 下也接受同一参数。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=outputs/all_filters_20261215
d=outputs/window_policy_repeat
for split in dev test; do
  for mode in entry extension; do
    python -m benchmarks.run --config benchmarks/study.yaml --robot burger --methods M5 \
      --split "$split" --window-policy "$mode" --workers 4 --out "$d/${split}_$mode"
  done
done
python -m benchmarks.run --config benchmarks/study.yaml --robot burger --methods M5 \
  --split dev --workers 4 --out "$d/dev_original"
python -m benchmarks.window_comparison "$d/dev_original" "$d/dev_entry" "$d/dev_extension"
python -m benchmarks.window_comparison "$base/burger" "$d/test_entry" "$d/test_extension"
python -m benchmarks.window_section "$base" "$d/window_extension.png" --compare
```
