# QBot 墙面拟合与地图更新的取舍

2026-12-15 · [几何误差定位](29_qbot_geometry.md)的后续。dev 候选包括 1.5 cells 配合短边连续轮廓支持，以及全局 1 cell。[后续配对实验](34_qbot_controller.md) 发现后者新增碰撞，暂缓 Gazebo 对比。保留原默认和冻结 test。

## P0　怎么修正短边

QBot 每格 4 cm，半径 28.5 cm。若短墙背面只多观测到一小段，Douglas–Peucker 的端点弦会旋转，平移支撑线再求交会放大这个误差。`short_face_support` 在 `mapping/obstacles.py` 的 `_run_faces` 里处理这个问题。

1. 沿用原分段和最近线段归属。仅检查长度在 2 格与一个车体直径之间的弦。共享端点可为相邻两段提供方向依据。
2. 在该弦对应的有序轮廓上，找与弦方向夹角不超过 20° 的最长连续同向直线段。要求至少 2 格且覆盖弦长一半。不足则保留原拟合。方向来自观测，未指定世界坐标轴。
3. 保留朝向自由区的法向。将两个端点和归属点投影到新方向，取切向范围和最外侧法向支撑，再加完整半径。若改变转向符号，或新交角接近平行（绝对正弦小于 0.5），放弃这次调整。继续沿用原交点、自由端延长和 inward placement。
4. 不新增分段，不跨帧冻结旧墙。运动改变后，后续观测、最终面数和 PDE 任务量仍可能变化。网格斜墙可能缺乏连续支持。支撑线包住归属点并不能保证有限矩形覆盖整个圆盘膨胀区域。

## P1　如何识别 geometry update 突变

固定当拍状态 xₖ，对旧、新两帧分别查询。raw 包含 obstacle 与 frontier，full 还包含已发布的 local update。四个量均以 mm 记录，已扣掉 CBF margin。

|  | 上一张地图，在 xₖ 查 | 当前地图，在 xₖ 查 |
|---|---|---|
| 原始 primitives | prior_raw_mm | raw_mm |
| 含 local update | prior_full_mm | h_mm |

`raw_loss` 计数 prior_raw_mm ≥ 0 且 raw_mm < 0，`full_loss` 同理。若 full 变负而 raw 仍非负，说明窗口参与了该次约束，不能单凭此归因为当拍发布。符号变化与严格 CBF 候选无解是两项独立指标。每个 episode 首拍没有前值。

![QBot 配对实验](figures/qbot_fit_trade.png)

## P2　配对闭环结果

QBot M5，MPPI 后接 HJ-CBF，`unknown=occupied`、inward、FIFO、Global CFL、active-set、cost 分组、100 s。原开发集 30 对 × 3 种拟合 × 两档 Gaussian range noise，共 180 次。另用 seed 314159 生成 12 对新场景，三类地图各 4 对，均通过原 reference 检查，1 cm 噪声下复核 36 次。两批的编号各自从 000 开始。同一批内初态、目标、LiDAR 与 MPPI seeds 配对。216 次均未观察到碰撞，未到达的均为超时。

| 样本 / σ | 拟合 | 到达 | 严格无解 / 千子步 | raw / full 变负次数 | 最小真实间距 mm | PDE 总点更新 10⁹ | 发布延迟 p95 s |
|---|---|---:|---:|---:|---:|---:|---:|
| 开发 / 0 | 6 cm | 24/30 | 5.45 | 3 / 6 | 98.2 | 6.64 | 10.00 |
| | 4 cm | 28/30 | 3.05 | 4 / 4 | 58.2 | 8.08 | 9.03 |
| | 6 cm + support | 27/30 | 0.37 | 0 / 1 | 57.3 | 7.31 | 5.18 |
| 开发 / 1 cm | 6 cm | 22/30 | 5.31 | 13 / 15 | 61.4 | 8.96 | 4.74 |
| | 4 cm | 24/30 | 8.57 | 11 / 12 | 46.9 | 8.92 | 4.97 |
| | 6 cm + support | 24/30 | 4.98 | 9 / 12 | 97.6 | 8.87 | 4.58 |
| 新场景 / 1 cm | 6 cm | 10/12 | 4.20 | 2 / 4 | 103.1 | 3.73 | 5.23 |
| | 4 cm | 10/12 | 0.44 | 1 / 1 | 128.6 | 3.59 | 9.28 |
| | 6 cm + support | 10/12 | 2.04 | 1 / 1 | 111.0 | 3.51 | 6.43 |

- **024** 在无噪声时，4 cm 方案 12.36 s 到达，有 17 个无解子步。support 11.56 s 到达，无无解子步。加 1 cm 噪声后三种拟合都超时，4 cm 与 support 分别有 67、10 个无解子步。单靠拟合尚未解决带噪窄通道。
- **计算量** 随路径与停留时间变化。无噪声时 support 相对 4 cm 总点更新少 9.5%，每拍少 21.8%。1 cm 开发集两者总量只差约 0.6%。相比原 6 cm，support 在两档噪声下每拍点更新均更多。发布延迟是模型时钟的排队加求解，不能当作控制线程耗时或真实 ROS 延迟。
- **适用范围** 新场景三组都只在 008 和 009 超时，4 cm 无解率最低。小样本不足以定出普遍最优参数。各行最小间距取自各自轨迹，停在入口也会留下大间距。全部轨迹通过动力学、首次终止事件、间距和 FIFO 账目检查。原无噪声两组的 60 条轨迹与控制逐项复现。

## 独立几何检查

两种通道宽度 0.70、0.85 m × 5 个角度 0、7.5、15、30、45° × 8 组栅格平移和噪声 seeds 310–317 × 3 档 σ = 0、1、2 cm，共 240 张累积地图。沿中心线从 −1.12 到 −0.36 m 给定 20 个观测位姿。在墙面局部 x = 0、车头朝向通道、v = 0 处每张图检查 25 个真实可行点和两侧各一个侵入 10 mm 的点。使用 raw 含 frontier，无 local update。这里统计静态状态，非闭环碰撞率。

| 拟合 | 侵入仍 h > 0 / 480 | 真实可行却 h ≤ 0 / 6,000 | 额外要求与 occupied 格不接触后误拒 / 6,000 |
|---|---:|---:|---:|
| 6 cm | 12 | 4,229 | 4,301 |
| 4 cm | 4 | 3,700 | 3,784 |
| 6 cm + support | 7 | 3,697 | 3,860 |

三组都出现漏判。把 footprint 到 occupied 方格集合的精确距离作为额外离线条件后，这批侵入样本均被识别，代价是额外误拒。尚未将该条件接入控制或声称安全保证。下一步优先复查旋转墙端覆盖和 024 的带噪扫描。

## 复现和 Gazebo 对照

从仓库根目录进入导航环境，使用新的输出目录。原数据在 nav_core/outputs/fit_trade，fit_summary.csv 和 fit_cases.csv 保存汇总与逐例结果，fresh 子目录另存新样本。并行度会影响真实耗时。图需要 Matplotlib。
```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out=outputs/fit_repeat
mkdir -p "$out"
run_fit() {
  dest=$1
  shift
  python -m benchmarks.run --robot qbot --split dev --methods M5 \
    --geometry-audit --workers 4 --out "$dest" "$@"
}
run_three() {
  dir=$1
  level=$2
  shift 2
  run_fit "$dir/base$level" "$@"
  run_fit "$dir/tight$level" --face-tol-cells 1 "$@"
  run_fit "$dir/support$level" --short-face-support "$@"
}
run_three "$out" 0 --config benchmarks/study.yaml
run_three "$out" 1 --config benchmarks/study.yaml --noise-std 0.01
python -m benchmarks.fit_trade "$out" --plot "$out/fit.png"
python -m benchmarks.fit_probe "$out/probes.csv"
python -m benchmarks.fit_trade "$out/fresh" --fresh
run_three "$out/fresh" 1 --config "$out/fresh/study.yaml" \
  --dev-manifest "$out/fresh/qbot_dev.json"
python -m benchmarks.fit_trade "$out/fresh" --validation
```

按[桌面测试指南](14_ros2_desktop_test.md)准备 ROS 2 与 Gazebo Classic。在已加载工作区的终端用以下命令测试主候选。
```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_cbf unknown:=occupied primitives:=faces \
  corners:=true corner_grouping:=cost corner_queue:=fifo corner_mode:=thread \
  cbf_monitor:=true face_tol_cells:=1.5 short_face_support:=true \
  log_path:=$HOME/qbot_support.csv
```

对照改为 `face_tol_cells:=1.0 short_face_support:=false`，另存日志。默认 `face_tol_cells:=0.0` 表示沿用 mapping 默认。此命令启动 qbot_arena，无需另开同一世界。CSV 的 cbf_infeasible 是每拍无解子步数。诊断在首个控制发布后执行，decide_s 未包含它，应同时检查实际周期、scan_age 和窗口首次生效时间。模拟接口测试不能替代桌面验证。
