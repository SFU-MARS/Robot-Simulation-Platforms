# 19 运行导航仿真与设计对照实验

启用局部更新时，导航默认使用 `active_set`，冻结的 benchmark v1 仍用 `value`。开发对照指定 `--corner-warm active_set` 或 `--corner-warm cold`。见 [P0.1 结果与复现命令](22_warm_start.md)。

## 19.1 环境和控制入口

在仓库根目录激活 Python 3.10+ 环境。新 checkout 先初始化子模块。下载脚本会校验 profile 对应的 release 文件，已有文件可只运行带 `--check` 的校验命令。后续 Python 命令均在 `nav_core/` 执行。

```bash
git submodule update --init --recursive
cd nav_core
python -m pip install -e . matplotlib pytest
export PYTHONPATH=".:../fast-brt:${PYTHONPATH:-}"
python scripts/fetch_v0.py
python scripts/fetch_v0.py --check
mkdir -p outputs/runs
python -m pytest -q tests
(cd ../ros2/fastbrt_nav && PYTHONPATH=.:../../nav_core python -m pytest -q test)
python scripts/run_sim.py --help
python experiments/filter_batch.py --help
```

[make_nominal](../nav_core/nav_core/nominal/__init__.py) 选择 `mppi` 或 `pursuit`。[make_filter](../nav_core/nav_core/safety/__init__.py) 选择 `none`、`backup`、`hj`、`hj_backup` 或 `hj_cbf`。机器人 YAML 提供动力学、传感器、地图、world 和离线值。默认组合为 `mppi`、`hj_backup`、`occupied`。

| Entry | Controller / filter / unknown | Corner repair | Time limit / goal radius |
| --- | --- | --- | --- |
| [Single](../nav_core/scripts/run_sim.py) | `--nominal`, `--filter`, `--unknown` | Burger `hj` + `hj_cbf` only, sync | 30 s / 0.10 m (both robots) |
| [Batch](../nav_core/experiments/filter_batch.py) | `--nominals`, `--filters`, `--unknowns` | off unless `--corners` | 100 s / Burger 0.10 m, QBot 0.20 m |
| [ROS 2 launch](../ros2/fastbrt_nav/launch/fastbrt_nav.launch.py) | `nominal:=`, `filter:=`, `unknown:=` | `corners:=auto` as single, `corner_mode:=thread` | no CLI episode limit / Burger 0.10 m, QBot 0.20 m |

直接调用 [run_episode](../nav_core/nav_core/sim/loop.py) 默认 60 s、0.10 m。命令行 `--t-max` 修改仿真时长。只有 batch 提供 `--goal-radius` 和 `--placements`。每次指定不同输出路径，避免覆盖默认的 `outputs/sim_burger.png`。

## 19.2 单次仿真

两个循环可以单独执行。第一个使用 Burger 的 `hj_reach_target`，第二个使用 QBot Arena 的指定起终点。每个循环都比较 MPPI 单独运行和配合四种 filter 的结果。

```bash
for f in none backup hj hj_backup hj_cbf; do
  python scripts/run_sim.py --robot burger --nominal mppi --filter "$f" \
    --unknown occupied --t-max 30 --out "outputs/runs/burger_$f.png"
done

for f in none backup hj hj_backup hj_cbf; do
  python scripts/run_sim.py --robot qbot --x0 -1.2 0 0 --goal 1.2 -1.2 \
    --nominal mppi --filter "$f" --unknown occupied --t-max 30 \
    --out "outputs/runs/qbot_$f.png"
done
```

以下 Burger 示例分别测试无 filter 的 pursuit、带追踪的噪声扫描、遮挡场景和乐观的未知空间策略。几何检测示例见 [18](18_obstacle_detection.md)。

```bash
python scripts/run_sim.py --nominal pursuit --filter none --out outputs/runs/pursuit.png
python scripts/run_sim.py --noise 0.01 --events --out outputs/runs/noise.png
python scripts/run_sim.py --world ../turtlebot3/turtlebot3_controls/worlds/occluded_4x4.world \
  --x0 -0.9 -1.4 0 --goal 0.9 -0.3 --t-max 100 --out outputs/runs/occluded.png
python scripts/run_sim.py --unknown free --out outputs/runs/free.png
```

## 19.3 如何读 QBot 仿真图

绿十字是 LiDAR 原点，绿点线圆以该点为圆心，表示未考虑遮挡的配置量程。QBot 的 LiDAR 在底盘中心前方 0.221 m，量程为 2 m。旧图以底盘为圆心。蓝菱形是起点，绿星是目标。黑线和黑圈为轨迹与 footprint，红虚线是真实障碍，蓝线是检测边界，橙线是 frontier，紫线是按 footprint 收缩后的自由区域。白、灰、黑格分别为 free、unknown、occupied。

2026-12-15 本地用上面的 QBot 循环检查，每组一条轨迹，容差 0.10 m。这里直接运行 ROS-free 仿真。[15 §15.9](15_qbot_dubins4d.md) 的节点模拟使用速度指令和 0.20 m 容差。

| MPPI + filter | Status | Time (s) | Min clearance (m) |
| --- | --- | ---: | ---: |
| `none` | reached | 5.49 | 0.068 |
| `backup` | reached | 6.12 | 0.080 |
| `hj` | reached | 7.14 | 0.095 |
| `hj_backup` | reached | 7.14 | 0.095 |
| `hj_cbf` | reached | 7.11 | 0.091 |

**不可达目标诊断。** 只传 `--robot qbot` 会沿用 Burger 起点 (−0.8, −0.8, 0.2) 和目标 (0.7, 0.2)。L 形竖墙右侧为 x = 0.60 m。整个目标圆盘内，机器人中心离墙最多 0.10 + 0.10 = 0.20 m，但 QBot 需要大于 0.285 m。即使在最有利的位置也至少重叠 0.085 m。延长时间无法解决，评估可达任务时应把此例单列。

延长到 120 s 后，MPPI 单独运行和四种 filter 全部超时。`hj_backup` 的最小间距为 0.129 m，最近距目标 0.481 m，干预 28 次，backup 拒绝 0 次。用下面的命令对比两个时限。

```bash
for t in 30 120; do
  python scripts/run_sim.py --robot qbot --nominal mppi --filter hj_backup \
    --t-max "$t" --out "outputs/runs/unreachable_$t.png"
done
```

## 19.4 配对实验

1. 固定 MPPI，对比各 filter 和 `none`。固定 filter，把 MPPI 换成 pursuit，单独研究 nominal planner 的作用。Pursuit 忽略地图，换 nominal 会改变访问到的状态。
2. 研究 primitive 时，固定 `hj_cbf` 只开关 repair，再固定 `hj_backup` 重复对比，检查相同 witness 要求下的收益。保持机器人、release、地图、episode ID、seed、目标容差、量程、horizon 和时限一致。batch 起点用 seed 1，MPPI 用 episode index。记录 commit。单次成功不能证明安全。
3. 同时报告碰撞、最小间距、到达、超时、`init_failed`、其他错误、干预率和拒绝率。只在双方都到达的样本中比较耗时与路径。分开记录求解时间、过期窗口和超过控制周期的次数。batch filter 计时扣除了内联求解时间。模型延迟用于复现，实机时延须另测。

前两条命令生成汇总表。Burger 可加 `pillar`，`gaps` 对每台机器人展开为四种缝宽。全量实验耗时较长，检查命令时可只选一个 world 并设 `--t-max 0.2`。

```bash
python experiments/filter_batch.py --robot burger --worlds hj occluded gaps \
  --nominals mppi pursuit --filters none backup hj hj_backup hj_cbf \
  --t-max 100 --goal-radius 0.1 --out outputs/runs/burger.csv
python experiments/filter_batch.py --robot qbot --worlds arena occluded6 gaps \
  --nominals mppi pursuit --filters none backup hj hj_backup hj_cbf \
  --t-max 100 --goal-radius 0.2 --out outputs/runs/qbot.csv
```

在 Bash 中运行下面的循环。每组单独命名文件和 label。[paired_compare.py](../nav_core/experiments/paired_compare.py) 按 world、episode 配对，按 `robot_filter_mode` 拆分标签。输出表中的 sign test 检验到达率。历史碰撞统计见 [16](16_safety_conditions.md)。

```bash
for f in hj_cbf hj_backup; do
  for mode in off delayed; do
    label="burger_${f}_${mode}"
    extra=()
    if [ "$mode" = delayed ]; then
      extra=(--corners --corner-mode delayed --corner-delay model)
    fi
    python experiments/filter_batch.py --robot burger --worlds hj occluded gaps \
      --nominals mppi --filters "$f" --unknowns occupied --placements inward \
      --t-max 100 --goal-radius 0.1 "${extra[@]}" --label "$label" \
      --out "outputs/runs/$label.csv" --episodes-out "outputs/runs/ep_$label.csv"
  done
done
python experiments/paired_compare.py outputs/runs/ep_burger_hj_*.csv --base off
```

## 19.5 几何和调度

未知环境导航默认选 `occupied`，用 frontier 限制已知自由空间。`free` 只考虑已检测的障碍，隐藏障碍出现后可能使已保存计划失效，适合做 sensing ablation。两者下 MPPI 都乐观对待未知区域。`none` 不受 filter 的 unknown 参数影响。

[Placement](../nav_core/nav_core/safety/scene.py) 决定 primitive 矩形相对 footprint 膨胀后边界的位置。`inward` 让朝向自由空间的边与 face 重合，厚度向障碍物内部延伸。`centered` 将中线放在 face 上，一半厚度占用自由空间。若 L = 0.40 m、α = 20，在切分和尺寸限制前会伸出 4.47 cm。batch 的 `centered+cut` 同时切分长边，改变了两个设置。只比较 placement 时用 Python factory，双方都固定 `cut=False`。

第一条命令扫描感知和放置设置。第二条请求 QBot 4D repair 并按成本合并窗口。立即生效选 `sync`，模拟可用时间选 `delayed`，测试后台计算资源竞争选 `thread`。

```bash
python experiments/filter_batch.py --robot burger --worlds occluded --filters hj_backup \
  --unknowns occupied free --placements inward centered+cut --ranges 0.8 1.5 \
  --out outputs/runs/geometry.csv
python experiments/filter_batch.py --robot qbot --worlds arena --filters hj_backup \
  --corners --corner-mode delayed --corner-delay model --corner-grouping cost \
  --out outputs/runs/qbot_repair.csv
```

## 19.6 Gazebo Classic

先按 [14](14_ros2_desktop_test.md) 编译并加载环境，每次只运行一个 launch。以下是仿真命令，桌面环境仍待实测。

```bash
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=burger gazebo:=classic \
  nominal:=mppi filter:=hj_backup unknown:=occupied log_path:=/tmp/burger.csv
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=burger gazebo:=classic \
  nominal:=mppi filter:=hj_cbf corners:=true corner_mode:=thread log_path:=/tmp/cbf.csv
ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=qbot gazebo:=classic \
  nominal:=mppi filter:=hj_backup unknown:=occupied log_path:=/tmp/qbot.csv
```
