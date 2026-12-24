# 07 Reproduction 与 ROS 2 deployment

更新：2026-12-24。

本章串起当前本地环境、static A1、navigation benchmark 和 desktop adapter；这轮没有新增 Gazebo 实测。[旧 desktop guide](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/14_ros2_desktop_test.md) 保留原 T1–T7/Q1–Q5 checklist、安装说明和 emulation 结果；其中数值是历史预期，不是当前 desktop measurement。

## 1. 本地环境与 assets

Mac 统一使用已有 `/opt` environment。用绝对路径 activate，可避免不同 Conda installation 的 registry 导致 `EnvironmentNameNotFound`；不要为解决名称问题另建或删除 environment。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate /opt/miniconda3/envs/hj_nav
export PYTHONPATH="$PWD/nav_core:$PWD/fast-brt${PYTHONPATH:+:$PYTHONPATH}"
python -c "import sys, numpy, scipy, contourpy, yaml; print(sys.executable)"
git submodule status --recursive
cd nav_core
python scripts/fetch_v0.py --check
python scripts/forward_v0.py --verify
```

若 activate 失败，检查 `conda info --envs` 和上述绝对路径。新 checkout 还需 `git submodule update --init --recursive`。`fetch_v0.py --check` 只检查标准 release assets；缺失时运行 `python scripts/fetch_v0.py`。Forward-only QBot 使用独立 asset 和 `forward_v0.py --verify`，不能复用可倒车 normal-QBot 的表。打包、mars-14 计算、SHA256 和本地 install 的完整命令在 [forward-only asset reference](07_reproduction_and_deployment.md#forward-v0)。

| 任务 | 命令与证据入口 |
|---|---|
| Primitive metadata、length/pose reuse | [Primitive](01_primitive.md) |
| LiDAR detection demos | [Detection](02_online_detection.md) |
| Frozen-scan A1、max certificate、complete min update | [A1 protocol 与 reproduction](04_experiment_a1.md) |
| A2 smoke/full study、B paired runs | [Navigation experiments](06_navigation_experiments.md) |
| Batch options、旧单项实验 | [Simulation command reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/19_simulation_runs.md) |

<a id="forward-v0"></a>
### 1.1 Forward-only QBot：mars-14 计算与本地安装

当前已安装 asset 可直接 `--verify`，无需重新计算。需要生成新表时，以下三步依次在本地、remote、再回本地运行。假设已有 SSH alias `mars-14`，remote `odp` environment 已配置 optimized_dp/HeteroCL。使用 fresh remote job directory，避免覆盖已有结果。

对应 [profile](../robots/qbot_forward.yaml) 与 [ODP config](../robots/v0_dubins_4d_forward.json)：速度范围 `[0.1, 0.8]` m/s；model length/time units 为 1.6 m / 2 s；array `(x,y,v,theta)` 为 `385 × 385 × 11 × 36`，periodic theta，BRT horizon 1.6 model units（3.2 s），linear encoding、alpha 20、low accuracy。不能用 normal-QBot asset 替代。

**本地打包、传输：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate /opt/miniconda3/envs/hj_nav
export PYTHONPATH=.:../fast-brt
job=outputs/qbot_forward
python scripts/forward_v0.py --bundle "$job/v0-job.tar.gz"
scp "$job/v0-job.tar.gz" mars-14:qbot-forward-v0-job.tar.gz
ssh mars-14
```

**Remote shell 中计算、检查 SHA256，再退出：**

```bash
conda activate odp
mkdir -p "$HOME/qbot-forward-v0"
cd "$HOME/qbot-forward-v0"
tar -xzf "$HOME/qbot-forward-v0-job.tar.gz"
bash compute_forward_v0.sh
sha256sum -c v0_dubins_4d_forward_linear_alpha20_low.npz.sha256
exit
```

**回到本地下载、安装、验证：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate /opt/miniconda3/envs/hj_nav
export PYTHONPATH=.:../fast-brt
unset ROBOT_SIM_V0
job=outputs/qbot_forward
table=v0_dubins_4d_forward_linear_alpha20_low.npz
mkdir -p "$job"
scp "mars-14:qbot-forward-v0/$table" "mars-14:qbot-forward-v0/$table.sha256" "$job/"
python scripts/forward_v0.py --install "$job"
python scripts/forward_v0.py --verify
```

Installer 检查 checksum、metadata、grid/dynamics 和有限数值，不覆盖已存在的 destination。最终文件放在 `fast-brt/results/v0/v0_dubins_4d_forward_linear_alpha20_low.npz`。

## 2. 单次 episode smoke commands

以下命令检查当前 executable，使用独立输出路径；不代表复现 frozen A2/B benchmark，也不执行 A1 certified max stage。

```bash
# Working directory: nav_core/
mkdir -p outputs/navigation_review
python scripts/run_sim.py --robot burger --nominal mppi --filter none \
  --unknown free --t-max 100 --out outputs/navigation_review/burger_nominal.png
python scripts/run_sim.py --robot burger --nominal mppi --filter hj_cbf \
  --unknown free --window-policy extension --primitive-extension \
  --corner-warm active_set --t-max 100 --events \
  --out outputs/navigation_review/burger_window_smoke.png
python scripts/run_sim.py --robot qbot_forward --x0 -1.2 0 0 0.1 --goal 1.2 -1.2 \
  --nominal mppi --filter hj_cbf --unknown free --window-policy extension \
  --primitive-extension --corner-warm active_set --t-max 100 \
  --out outputs/navigation_review/forward_window_smoke.png
```

`run_sim.py` 默认是 `mppi + hj_backup`、`unknown=free`、30 s simulated time；上面显式设为 100 s。`--window-policy extension` 强制开启 local windows。这个 CLI **没有 `--corners` switch**：单写 `hj_cbf` 时 Burger 默认开启 windows，4D 默认关闭，因此不能用它直接代表 M4/M5 toggle。成对比较请使用 [06](06_navigation_experiments.md) 的 benchmark runner，它会显式设置 `corners`；或在 filter API 中指定 `corners=False/True`。上述命令应标为 smoke tests，不是受控的 M0/M4/M5 实验。

`qbot_forward` 要给完整 `(x,y,theta,v)` initial state，并配套 forward-only asset。示例状态只是 adapter smoke input，不是新增的 feasibility-certified benchmark case。`--t-max` 是 simulation time，PDE wall time 可能长得多；thread、sync 和 measured-delay 的区别见 [local update](03_local_update.md)。

## 3. Desktop ROS build 与 launch

已有 desktop recipe 面向 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic。这里使用 desktop 的 ROS/system Python，不使用 Mac Conda 路径。Build 前检查安装版本和 dependencies，旧安装清单保存在 archive。以下假设 dependencies、repo 和 submodules 已准备好。

```bash
# Ubuntu desktop; start in the repository root, outside Conda.
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/nav_core:$PWD/fast-brt${PYTHONPATH:+:$PYTHONPATH}"
/usr/bin/python3 nav_core/scripts/fetch_v0.py --check
cd turtlebot3
colcon build --base-paths . ../ros2 --packages-select turtlebot3_controls fastbrt_nav
source install/setup.bash
export TURTLEBOT3_MODEL=burger
mkdir -p "$HOME/geobrt_logs"
```

此 recipe 只 build `turtlebot3_controls` 和 `fastbrt_nav`，避免误编译其他 ROS distribution 的 bundled TurtleBot3 packages。参数以 [fastbrt_nav.launch.py](../ros2/fastbrt_nav/launch/fastbrt_nav.launch.py) 为准。

```bash
# Run separately; stop the preceding launch before starting the next.
ros2 launch fastbrt_nav fastbrt_nav.launch.py gazebo:=classic robot:=burger \
  nominal:=mppi filter:=none unknown:=free corners:=false \
  log_path:="$HOME/geobrt_logs/burger_nominal.csv"
ros2 launch fastbrt_nav fastbrt_nav.launch.py gazebo:=classic robot:=burger \
  nominal:=mppi filter:=hj_cbf unknown:=free corners:=false \
  log_path:="$HOME/geobrt_logs/burger_primitive.csv"
ros2 launch fastbrt_nav fastbrt_nav.launch.py gazebo:=classic robot:=burger \
  nominal:=mppi filter:=hj_cbf unknown:=free corners:=true corner_mode:=thread \
  log_path:="$HOME/geobrt_logs/burger_window.csv"
```

这是显式切换 local update 的 interface pilots，不是 paper 的 frozen study settings。Launch 没有暴露全部 experimental extension/certificate options，以上也没有接入新的 complete max/min pipeline。比较前需固定 sensing、fitting、controller 和 initial/goal settings。

当前 launch 支持 `robot:=burger` 和 `robot:=qbot`（normal-QBot，简化的 Classic model），**没有 forward-only QBot Gazebo profile**。ROS-free `qbot_forward` 与 asset 已 ready，不代表 Gazebo plant/adapter 已匹配；这一项仍需单独集成，不能用 `robot:=qbot` 的结果代称 forward-only QBot。

## 4. 先验证接口，再讨论 navigation 结果

在另一个 source 好的 terminal 检查 topics，并记录证据：

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 topic info /cmd_vel -v
ros2 bag record -o "$HOME/geobrt_logs/burger_topics" /scan /odom /cmd_vel /tf /tf_static
```

1. 检查 scan timestamp、sensor offset、TF；对照 detected C-space geometry 与 physical scene。
2. 检查 odometry convention。Classic adapter 预期从 spawn pose 起算 displacement；初始 `/odom` 应接近零，spawn transform 只加一次。World pose 重复计入会造成地图偏移。
3. 检查 control rate 与 sensor age。`sensor_timeout` 默认 0.5 s；stale-sensor stop 是 adapter safeguard，不是 positive-speed model 下已证明可行的避障动作。
4. 保存 commit/submodule SHAs、asset hashes、完整 launch 参数、CSV、outcome、minimum clearance、interventions、`cbf_infeasible`、decision latency 和可用的 update timing。ROS log 尚未暴露的字段不能当作零次。
5. 在相同 settings 下比较 nominal-only、primitive-filtered、windowed pilots。一次成功的 simulator run 只验证该次运行，不证明任意 sensing coverage 或 continuous-time safety。

[ROS interface reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/06_simulation_and_ros.md) 和 [code review reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/17_code_review_guide.md) 解释 adapter 与 data flow；数学结论集中在 [03](03_local_update.md)，不放在 deployment checklist 中另作承诺。

## 5. Troubleshooting

| 症状 | 检查内容 |
|---|---|
| Conda 名称不存在 | 用 `/opt/miniconda3/envs/hj_nav` activate，检查当前 registry |
| V₀ 缺失/不匹配 | 检查 profile 路径与 hash；forward-only、normal-QBot dynamics 不同 |
| `fast_brt.query` 无法 import | 将 repo `fast-brt` 加到 `PYTHONPATH`，排除本 session 中旧同名 package |
| ROS import / Python ABI error | 使用已 source 的 desktop ROS environment，避免 Mac/Conda Python |
| Map 偏移或旋转 | Spawn transform、odom origin、sensor offset、timestamp alignment |
| QBot 在新 Gazebo launch 失败 | 当前简化 normal-QBot adapter 只支持 Classic |
| Local update 很慢 | 分开 compilation、node evaluations、wall time、simulated delay、publication time，见 [03](03_local_update.md) |
| 结果与 archive 不同 | 先对照 commit、asset、unknown policy、fitting、controller feedback、execution mode，再讨论 tolerance |
