# 21 Burger 碰撞回放与已归档的 soft cost 对照

本轮 [benchmark v1](20_benchmark.md) 实验只使用 Development Set。主实验保留 Option A。下面两项排查涉及不同机器人和失败机制。

## Burger 028 · 剩余空间是否足以转开

在 0.35 m 缺口地图中，M4 于 4.025 s 撞到房间左下角附近的左墙。启用延迟修复后，M5 避开该处，于 60.050 s 撞到上方中央隔墙的左侧面。两次碰撞都发生在穿越缺口的过程之外。

[回放程序](../nav_core/benchmarks/collision.py) 在记录的位姿上模拟扫描、重建累积地图，按顺序运行原 filter，核对每个实际控制和无解计数。记录真实 clearance、最近 occupied cell 中心扣除车体半径后的距离、primitive 矩形 margin、primitive HJ margin、修复后的 h、窗口覆盖和 CBF residual。真实地图只用于离线分析和模拟传感器。负 residual 表示控制未满足离散 CBF 条件。加密检查针对第一子步，使用 201 个转向率以及 nominal 和实际控制，仍属于有限搜索。

**独立动力学检查。** 固定速度 0.1 m/s、最大转向率 1 rad/s，转弯半径 R 为 0.1 m。车头朝向竖直墙面时，到车头与墙平行前，沿法向至少前进 R × (1 − |sin θ|)。以最大转向率朝最近的切线方向转动，对法向速度积分就得到这个下界。任何更慢的转向在同样时间内至少会前进这么远。只在墙面覆盖这段时间内所有可能的 y 位置时应用，房间边界也计入碰撞。墙距扣除 0.124 m 车体半径。下表给出每 25 ms 采样时首次满足该不可避免碰撞条件的时刻。距离有余量也无法单独证明可行。

| 方法 | 首次越界 | 可用距离 | 至少需要 | 当时 HJ h | 碰撞时刻 |
| --- | ---: | ---: | ---: | ---: | ---: |
| M4 | 3.100 s | 90.378 mm | 92.452 mm | +4.013 mm | 4.025 s |
| M5 | 59.075 s | 92.369 mm | 96.675 mm | −0.090 mm | 60.050 s |

**M4。** 3.0 s 时两面相邻墙都已被检测到。primitive 最小值为 +3.752 mm。在同一观测上重新局部求解得到 −1.776 mm。3.1 s 时车辆已经来不及转开，primitive margin 仍然为正。首次碰撞采样点上，真实 clearance 为 −1.819 mm，放置的矩形 margin 为 +0.923 mm，HJ margin 为 +0.178 mm。这与 corner leakage 和有限 primitive 的几何表示一致。此时正的 primitive value 无法保证安全。

**M5。** 59.0 s 时有修复窗口覆盖机器人，未报告 stale。它把 primitive margin 从 +12.818 mm 降到 +0.650 mm。以相同分辨率重新求解仍得到 +0.650 mm。加密检查第一子步的最佳 residual 也只有 −0.339 mm。58.8 至 59.8 s 开始的 6 个决策中，24 个子步有 20 个找不到可行候选。filter 此时选择最大化下一步 margin 的控制。车辆不能停车，这个 fallback 无法保证恢复。59.0 s 决策后仅 75 ms，转弯空间就已不足。

### 受控对照

| 相对 v1 的改动 | 028 结果 |
| --- | --- |
| 81 个转向率，M4 | 4.050 s 碰撞，无解子步为零 |
| 81 个转向率，M5 | 81.100 s 碰撞 |
| 同步修复，M5 | 45.225 s 碰撞 |
| 60 个 heading，M5 | 100 s 超时，最小 clearance 3.56 mm |
| 60 个 heading 且空间步长 0.05 model units，M5 | 4.025 s 碰撞 |

冻结 59.0 s 的场景，使用（空间步长，heading 数）= (0.1, 30)、(0.1, 60)、(0.05, 60) 重新求解，分别得到 +0.650、+0.020、−0.154 mm。零附近的符号对分辨率敏感。最后一组闭环实验中，3.0 和 3.2 s 时都没有覆盖机器人的窗口。3.4 s 时窗口可用，已晚于 3.1 s 转弯边界。这里使用模型延迟。改变分辨率同时改变数值与可用时间，不能用这一组闭环结果单独评价数值精度。单独加密控制或即时修复都未阻止碰撞。部署前应保留该例做回归。后续可测试加入明确的不确定性余量、提前干预并验证后续轨迹，同时记录窄通道通过率损失。

## QBot · 已归档的 Option C

下文的 `--option-c` 仅用于复现历史数据。它只调整权重。后续的 [DualGuard 计划](22_warm_start.md) 在 rollout 内逐步过滤控制。

[Option C 参数](../nav_core/benchmarks/option_c.yaml) 是本轮探索设置。两组都使用 256 条采样序列、30 步 horizon、0.1 s rollout 间隔、相同随机种子和外部 HJ-CBF 设置。后续 warm start 可能不同。Option A 使用原 occupancy cost。[Option C](../nav_core/benchmarks/guided.py) 在归一化 MPPI 权重之前加入 soft cost。

```text
h_k = length × Scene.hj_margin(x_k in model units) − cbf_margin_m
J_C = J_A + 0.5 × sum(max(0, 1 − h_k / 0.015 m)^2 for k in {3, 6, 9})
```

检查时刻为当前决策后 0.3、0.6、0.9 s。使用当前同一份 Scene 评价预测状态，不预测未来扫描或修复。MPPI 仍返回加权后的第一步控制。[外部 filter](../nav_core/nav_core/safety/cbf_filter.py) 使用相同 Scene、原候选网格、阈值和 fallback 检查提议。M4 使用 primitive union，M5 包含已可用的修复。每周期只准备一次 Scene，避免修复时钟前进两次。C 的 Scene 准备耗时计入 planning，A 则计入 filtering。比较时使用总耗时，另看 hj_cost_s 区分 rollout 评分开销。

### QBot 全部 30 个开发案例的配对结果

120 次仿真均以到达或超时结束，碰撞为零。控制改写以周期为分母，无解次数以子步为分母。

| Filter | MPPI | 到达 | 超时 | 冲突标记 | 控制改写周期 | 无解子步 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| M4 | A | 24 | 6 | 4 | 3798/8906 | 24/17812 |
| M4 | C | 23 | 7 | 2 | 1937/9770 | 11/19540 |
| M5 | A | 21 | 9 | 7 | 6576/11313 | 21/22626 |
| M5 | C | 22 | 8 | 2 | 1849/10655 | 3/21310 |

- C 在 M4 上少通过了 021，在 M5 上多通过了 017，后者 34.41 s 到达。两组比较各只有 1 个到达结果不同的配对（双侧 exact sign test p = 1）。到达率没有一致改善。
- 使用 C 时，M4 的 024、025 虽然没有任何外部干预，仍然超时。M5 的 001、021、024、025 也如此。加入额外代价后 planner 自身也会停滞，冲突标记减少可能掩盖持续的导航失败。
- 使用 A 时，打开修复让 001、017、021 从到达变为超时。使用 C 时仅 001 出现这种变化。两组都没有因打开修复而从超时转为到达的案例。结果只适用于当前开发集和控制器。
- HJ 额外评分在 M4 上耗时 3.04/5.88 ms，在 M5 上耗时 4.25/7.68 ms（并行运行，汇总每个决策的 median/p95）。计时不含 Scene 准备，不能证明实时性。重新运行的 M4 baseline 与此前的结果、路径长度、仿真时间、间距、改写和无解计数一致。

### 复现

[配对比较程序](../nav_core/benchmarks/compare_guidance.py) 也支持两侧分别传入多个案例不重叠的运行目录。程序检查方法参数、场景内容、代码与资源指纹，拒绝重复或未匹配的案例。快速验证时可在两侧都指定相同开发子集，例如 `--indices 10 17 21 24 25 27`。Option C 只用于开发集的 MPPI 与 M4/M5。

```bash
# From the repository root with the V0 assets installed. Use fresh output directories.
conda activate hj_nav
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256

python -m benchmarks.run --robot burger --indices 28 --methods M4 M5 --out outputs/b028_replay
for m in M4 M5; do
  python -m benchmarks.collision outputs/b028_replay "$m" --probe
done

# Controlled variants in separate YAML files. Keep the v1 configuration intact.
python - <<'PY'
from pathlib import Path
import yaml
for name, patch in {
    'dense': {'cbf': {'n_w': 81}},
    'sync': {'repair': {'corner_mode': 'sync', 'corner_delay': 'measured'}},
    'theta60': {'repair': {'corner_theta': 60}},
    'fine': {'repair': {'corner_theta': 60, 'corner_dx': 0.05}},
}.items():
    cfg = yaml.safe_load(Path('benchmarks/v1.yaml').read_text())
    for key, values in patch.items():
        cfg[key].update(values)
    with Path(f'outputs/replay_{name}.yaml').open('x') as f:
        yaml.safe_dump(cfg, f)
PY
python -m benchmarks.run --robot burger --indices 28 --methods M4 M5 \
  --config outputs/replay_dense.yaml --out outputs/replay_dense
for variant in sync theta60 fine; do
  python -m benchmarks.run --robot burger --indices 28 --methods M5 \
    --config "outputs/replay_$variant.yaml" --out "outputs/replay_$variant"
done
python -m benchmarks.collision outputs/replay_fine M5

# The same 30 dev cases, two external filters, two nominal cost functions.
python -m benchmarks.run --robot qbot --methods M4 M5 --out outputs/qbot_A
python -m benchmarks.run --robot qbot --methods M4 M5 --option-c --out outputs/qbot_C
for m in M4 M5; do
  python -m benchmarks.compare_guidance --method "$m" \
    --baseline outputs/qbot_A --guided outputs/qbot_C
done
```
