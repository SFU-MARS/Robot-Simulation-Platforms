# 32 Primitive 查询边界与 CBF feasibility 丢失

[配对回退与连续轨迹检查](33_repair_regressions.md) 解释 padding、两处空间切换、早期预警和 480 条 Burger 轨迹的干预对照。

Burger M5 有两处独立的空间切换。相邻 scan 之间发布新 scene 还会引入时间上的变化。本轮实验分开检查这些变化、物理净距和采样控制能否满足 CBF。[正式 study 配置](../nav_core/benchmarks/study.yaml)保持不变。

## 同一帧 scene 的两处空间边界

![Burger 002 在 4.8 s 的截面。左图为 V₀ 查询边界，右图为 local window 的有效边界。](figures/primitive_seam.png)

[Window extension](31_window_boundary.md) 消除了有效窗口边缘原有的 91.62 mm 跳变。保持 heading 沿同一条线继续检查，在 primitive 查表范围的边缘发现另一处切换。相对窗口边缘 −121.08 和 −120.96 mm 的两个采样点，只开 window extension 时分别得到 155.284 和 176.225 mm。两处 extension 都开时分别为 176.228 和 176.225 mm。这是单一截面上的相邻点差值，不能用作全域误差上界。

[Scene.primitive_margin](../nav_core/nav_core/safety/scene.py) 在每条 face 完成长边变换后的局部坐标系里查询。可靠矩形内部保持原值。外部把 xy 投影到矩形上最近的点 P，保持 speed 和 heading。对 linear V₀，用 model length units 计算

```text
L = max(1, sqrt(alpha))
m(P) = (V0(P) − shift) / L
b = (analytic_lower_bound(z) − shift) / L
m(z) = b                          当 b < 0
       max(b, m(P) − ||xy − P||)  其余情况
```

相同控制下，初始位置相差一个平移的 Dubins 轨迹始终保持这个平移关系，因此理想归一化 value 对位置满足 1-Lipschitz。第二个下界来自这个性质。数值边界样本还包含插值和 PDE 误差，且 extension 会提高部分正的 primitive margin，所以当前只作为实验选项。CBF 取所有 faces 和 windows 的最小值。离线 V₀、PDE 初始化、HJ policy、MPPI sampling 和原始 value 查询保持不变。每次查询多做投影和插值，无需额外解 PDE。

## 什么时候采样控制已无法满足 CBF

选取只开 **window extension、reserve 为零** 的 6 个碰撞案例，回放末次决策前 4 s 和最后一个周期内计划执行的子步。复用记录的发布时间，核对 FIFO 提交、所需 solver 工作量，并以 1e−9 容差核对控制。下表记录该区间首次出现 h ≥ 0 但加密到 201 个角速度并保留原候选和 nominal 后，最佳后继 h 仍为负的子步。严格下降速率约束可能更早失效。

| 案例 | 时刻 (s) | h → 加密后最佳后继 h (mm) | 当前 footprint 净距 (mm) | 最后通过的转向起点 (s) | 2 s 最佳净距，真实地图 / scene (mm) |
|---|---:|---:|---:|---:|---:|
| 002 | 8.05 | 1.121 → −0.055 | 41.69 | 8.05 | 6.48 / −3.27 |
| 012 | 1.10 | 0.003 → −0.233 | 62.76 | 0.65 | −13.36 / 0.37 |
| 021 | 21.40 | 0.642 → −0.135 | 26.74 | 21.20 | 1.40 / 0.61 |
| 022 | 2.45 | 0.656 → −1.054 | 74.63 | 1.70 | −4.30 / −7.30 |
| 108 | 16.65 | 0.019 → −0.483 | 117.72 | 16.55 | −2.22 / −0.52 |
| dev 020 | 43.15 | 0.139 → −0.881 | 125.55 | 43.05 | 1.67 / 0.88 |

[离线转向搜索](../nav_core/benchmarks/loss_probe.py) 在 2 s 内检查 237 条轨迹。ω 取 {−1, 0, +1} rad/s，最多在 50 ms 子步边界切换一次。采样包含起点和每段圆弧的两个端点。每条轨迹取最小采样净距，再分别在扣除 footprint 的 ground-truth world 和冻结的在线几何 `Scene.margin` 上取最大值。两边最优轨迹可以不同。本次 HJ-CBF 设置为 `uses_region=False`，所以该 scene 指标使用 obstacle 和 frontier 矩形，不含 polygon ring 或 backup buffer。这是独立于 HJ 查表的几何诊断。速度为 0.1 m/s 时，净距大于 2.5 mm 能覆盖连续轨迹到最近样本的距离。表中最后通过的转向起点指截至该事件，在真实地图上能通过这个检查的最后一个采样时刻。有限搜索不能证明碰撞不可避免，也不保证 2 s 后的安全。在线控制器不读取 ground truth。

- 在 002，这组轨迹中有物理可行的转向，在线几何却排除了全部候选。012 的模型最优净距比真实最优净距高 13.73 mm，且低于采样余量。应分别检查 obstacle coverage 和 contour placement 的双向偏差，再考虑是否需要统一膨胀。
- 012 和 022 在事件前最大的同状态 scene 下降量为 0.60 s 时的 30.26 mm 和 1.20 s 时的 15.49 mm。另四个回放区间没有观察到这一查询值的下降。比较时固定每次 scan 的状态，并不代表全程几何未变。
- [即时发布实验](../nav_core/benchmarks/publication_probe.py) 先复现 delayed 状态、nominal 和执行命令，再用同步 repair 重跑闭环。只有 108 到达，最小采样净距 24.63 mm。002、012、021 和 022 仍然碰撞。同步发布会改变后续任务和观测，这里仅作为离线 timing 对照。

详见[丢失事件](../nav_core/benchmarks/results/feasibility_20261215/loss.json)和[发布对照](../nav_core/benchmarks/results/feasibility_20261215/publication.json)。

## 配对实验

保持 Burger seeds、地图、MPPI、inward faces、unknown occupied、active-set 初始化、global CFL、delayed FIFO 和 100 s 时限不变。原版和只开 window 的两行复用原始日志。其余实验新增 120 个 dev 和 360 个 test episodes。已查看过这些 cases，本轮属于探索性对照。未重跑 QBot 闭环、Gazebo 或实机。

将 reserve 记为 r，未平移的 margin 记为 m，严格约束为 `m(next) ≥ 0.8 m(now) + 0.2 r`。10 mm reserve 会把每次比较收紧 2 mm，PDE 零水平集保持不变。严格失败计数包含已触发 fallback、后继仍为正的情况。

| 数据集 / 策略 | 到达 | 碰撞 | 超时 | 严格失败 / 计划子步 |
|---|---:|---:|---:|---:|
| dev · M5 | 28 | 0 | 2 | 351 / 16,460 |
| dev · Window | 28 | 1 | 1 | 430 / 15,332 |
| dev · Window + V₀ | 29 | 0 | 1 | 274 / 15,144 |
| dev · Window + 10 mm | 23 | 0 | 7 | 3,845 / 26,008 |
| dev · Window + V₀ + 10 mm | 27 | 0 | 3 | 2,561 / 24,524 |
| dev · Window + V₀ + 5 mm | 25 | 0 | 5 | 1,506 / 23,868 |
| test · M5 | 110 | 8 | 2 | 1,633 / 61,460 |
| test · Window | 112 | 7 | 1 | 1,705 / 62,120 |
| test · Window + V₀ | 112 | 6 | 2 | 1,354 / 63,700 |
| test · Window + 10 mm | 99 | 3 | 18 | 13,750 / 100,288 |
| test · Window + V₀ + 10 mm | 102 | 3 | 15 | 11,227 / 94,508 |

**决定保留双边界修正和零 reserve 作为研究选项，benchmark 和 Gazebo 默认设置不变。** 5 mm 只跑了 dev。两种固定 reserve 都明显损失到达率。两组 10 mm test 分别让原本成功的 075 和 027 变成碰撞。

- 相比原版 M5，零 reserve 双边界修正让 030、111、112 从碰撞变为到达。096 从碰撞变为超时，100 从超时变为碰撞，108 从到达变为碰撞。相比只开 window，021 恢复到达，dev 020 恢复为超时。002 的截面变平滑后仍然碰撞。
- 两个新增碰撞中，100 在 57.65 s 出现 negative-next 时，2 s 最佳采样净距为真实地图 −18.39 mm、scene +1.41 mm。108 在 16.75 s 对应为 −6.09 和 +0.46 mm。最后能在真实地图上超过 2.5 mm 的转向起点分别早了 0.60 和 0.20 s。改为[同步 repair](../nav_core/benchmarks/results/feasibility_20261215/cone_publication.json) 后两例仍碰撞。前文 108 的 sync 改善只出现在仅开 window 的版本。
- 下一步沿这两条轨迹回到最后一个通过检查的转向起点之前，将 occupancy cells、footprint 膨胀、face 端点和 primitive union 逐层对照同一真实 footprint。保留严格失败记录。单步 h 为正、空间截面平滑，都不足以证明 recursive feasibility。

[Dev](../nav_core/benchmarks/results/feasibility_20261215/dev.json) 和 [test](../nav_core/benchmarks/results/feasibility_20261215/test.json) 的变化均以原版 M5 为参照。文件名中 `cone` 表示双边界零 reserve，`reserve` 表示 window 加 10 mm，`both` 表示双边界加 10 mm，`step` 表示双边界加 5 mm。

### 几何偏差出现在什么位置

对零 reserve 双边界修正，在每个丢失事件处选取矩形采样净距最大的转向。取该转向第一次采样到物理碰撞的**同一位置**，对比真实地图、最近非 free 栅格中心扣除 footprint 后的净距，以及 primitive 矩形余量。轨迹穿过薄矩形后距离可能重新变正，所以最后一列记录到接触为止的最小矩形余量。这里用的是从记录状态出发的假设转向。

| 案例 | 真实地图 (mm) | 栅格中心 (mm) | 矩形 (mm) | 到接触为止的最小矩形余量 (mm) |
|---|---:|---:|---:|---:|
| 100 | −2.35 | −2.03 | +11.45 | +1.41 |
| 108 | −2.20 | −1.83 | +12.06 | +0.46 |

两例的栅格都已指示重叠。正的最小采样余量低于 2.5 mm 离散误差余量。每段弦细分为 100 个区间后，矩形余量分别低至 −0.141 和 −0.779 mm。给定本次速度、曲率和步长，弧线相对弦的最大偏差为 0.03125 mm，最近弦采样误差最多再加 0.025 mm。因此两条假设转向都在采样间穿过了矩形。单看上表会高估几何漏覆盖。

另外对每条**实际记录的命令**沿精确圆弧取 101 个点，在包含真实碰撞的圆弧之前停止。8 段回放中有两段圆弧的几何余量两端为正、内部为负。只开 window 的 012 在 2.30 s 低至 −1.14 mm。双边界的 108 在 18.30 s 从 +1.36 经 −0.16 变为 +1.82 mm。两段圆弧起点的 HJ margin 都已为负。8 段回放中首次观测到的矩形接触均晚于 negative-next 事件。建议在更早的 feasibility 监测之外补充 swept checks。现有证据还不能确定唯一根因。

栅格指标使用地图内 occupied 和 unknown 单元中心。[事件文件](../nav_core/benchmarks/results/feasibility_20261215/loss.json)还记录了到这些栅格方块并集的距离。

## 复现

从仓库根目录进入[仿真环境](19_simulation_runs.md)。需要[原始实验](27_filter_benchmark.md)和[窗口实验](31_window_boundary.md)的完整轨迹。如果使用第 31 节复跑命令，将归档目录 `$prev/extension` 替换为对应的 `$prev/test_extension`。使用新的输出目录。最后一条命令是单次同步仿真示例。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base=outputs/all_filters_20261215
prev=outputs/window_entry_20261215
d=outputs/feasibility_repeat
python -m benchmarks.feasibility_comparison "$d/configs" --prepare
for split in dev test; do
  for variant in cone reserve both step; do
    if [ "$split" = test ] && [ "$variant" = step ]; then continue; fi
    python -m benchmarks.run --config "$d/configs/$variant.yaml" --robot burger --methods M5 \
      --split "$split" --workers 4 --out "$d/${split}_$variant"
  done
done
python -m benchmarks.feasibility_comparison "$d" --split dev \
  --original "$prev/dev_original" --window "$prev/dev_extension" > "$d/dev.json"
python -m benchmarks.feasibility_comparison "$d" --split test \
  --original "$base/burger" --window "$prev/extension" > "$d/test.json"
python -m benchmarks.primitive_section "$base" "$d/seams.png"
python -m benchmarks.loss_summary "$prev/extension" "$prev/dev_extension" --cone "$d/test_cone" > "$d/loss.json"
python -m benchmarks.loss_probe "$prev/extension" burger_test_021 --out "$d/021.json"
python -m benchmarks.publication_probe "$prev/extension" burger_test_{012,022,002,021,108} > "$d/publication.json"
python -m benchmarks.publication_probe "$d/test_cone" burger_test_{100,108} > "$d/cone_publication.json"
for i in 100 108; do
  python -m benchmarks.loss_probe "$d/test_cone" "burger_test_$i" --out "$d/cone_test_$i.json"
done
python scripts/run_sim.py --robot burger --filter hj_cbf --window-policy extension \
  --primitive-extension --cbf-margin 0 --out "$d/single.png"
```
