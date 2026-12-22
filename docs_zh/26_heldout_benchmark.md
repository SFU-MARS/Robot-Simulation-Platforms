# 26 独立测试集导航实验 · 2026-12-15

本次[完整 MPPI 对照实验](27_filter_benchmark.md)覆盖 M0–M7 和 B_hj，使用相同的 240 对场景，共 2,160 次运行。报告给出 12,773 次局部求解的统计、Global CFL、FIFO 排队示例和分地图结果。

**启用 local update 后，Burger 少了 9 次碰撞，多了 7 次到达。** 其中有 2 个原本成功的案例变为碰撞，另有 2 个案例超时。QBot 只有 058 的终局改变，由碰撞变为到达。 建议 desktop 对照实验沿用冻结配置，后续调参使用开发集或新场景。

完整保留 480 次运行。每格依次为**到达 / 碰撞 / 超时**，没有初始化失败、filter 报错或不支持的运行。

| Robot | 地图族 | M4 | M5 |
| --- | --- | ---: | ---: |
| Burger | hj | 30 / 10 / 0 | 35 / 5 / 0 |
| Burger | occluded | 40 / 0 / 0 | 40 / 0 / 0 |
| Burger | gaps | 33 / 7 / 0 | 35 / 3 / 2 |
| **Burger** | **all** | **103 / 17 / 0** | **110 / 8 / 2** |
| QBot | arena | 38 / 0 / 2 | 38 / 0 / 2 |
| QBot | occluded6 | 36 / 1 / 3 | 37 / 0 / 3 |
| QBot | gaps | 21 / 0 / 19 | 21 / 0 / 19 |
| **QBot** | **all** | **95 / 1 / 24** | **96 / 0 / 24** |

### 配对结果

**Burger**。10 个碰撞变成到达（009、011、015、016、017、021、038、088、101、114），1 个变成超时（116）。2 个到达变为碰撞（002、030），1 个变为超时（100）。6 个案例仍然碰撞（007、012、022、096、111、112）。两组均到达的 100 对中，用时变化中位数为 0 s，路径长度变化中位数的绝对值小于 0.001 m。

仅 M4 碰撞 11 对，仅 M5 碰撞 2 对（双侧 exact McNemar p = 0.0225）。仅 M4 到达 3 对，仅 M5 到达 10 对（p = 0.0923）。这些检验只描述本组地图，未做多重比较校正。到达率改善的统计证据弱于碰撞减少的证据。

**QBot**。95 对均到达，时间和路径长度的配对差中位数均为 0。只有 058 从碰撞变为到达，两个检验均为 p = 1.0。两组均有相同的 24 对超时，其中 19 对来自 `gaps`。宽度依次为 0.70、0.85、1.00、1.20 m 时，两组分别到达 0、5、10、6 对（每种 10 对）。各宽度的起终点不同，不能据此推断宽度的独立作用。

**超时检查**。QBot 的 24 对超时中，两组在最后 10 s 相对该段起点的最大目标距离缩减都不足 5 cm。其中 21 对在最后 10 s 至少一半的控制周期被修改，值得复查 planner–filter conflict。另 3 对（100、104、112）在此期间均未改动控制。这里的 `tail10_*` 为事后诊断。预设的 `conflict_review` 检查任意 5 s 窗口，同样标出这 21 对。不能单凭标记断定因果，也没有证据说明单纯延长时限能解决问题。

**求解收敛**。Burger 的 3,117 次修复均报告收敛。QBot 的 770 次修复中 9 次未收敛，分布在 `occluded6` 的 044、053、055、060、066、068、072。这 7 对都到达了目标，未收敛记录与本轮超时没有重合。

### CBF 和时序诊断

| Robot | Method | 无解子步 / 总子步 | % | 有无解的案例 | 每次运行 p95 的中位数 (ms) |
| --- | --- | ---: | ---: | ---: | ---: |
| Burger | M4 | 879 / 50036 | 1.76 | 113 | 28.9 |
| Burger | M5 | 1633 / 61460 | 2.66 | 113 | 538.8 |
| QBot | M4 | 201 / 74222 | 0.27 | 35 | 36.9 |
| QBot | M5 | 285 / 74720 | 0.38 | 40 | 187.0 |

无解表示该子步中没有候选控制通过离散检查。次数受子步数和 episode 何时结束影响。Burger 在开启修复后无解比例上升，同时碰撞减少。p95 统计 mapping、planning、filtering 的实际耗时，其中包含为模拟延迟发布所做的求解工作。真实线程的控制周期需在 Gazebo 中单独测量。

[summary_by_map.csv](../nav_core/benchmarks/results/heldout_20261215/summary_by_map.csv) · [paired_by_map.csv](../nav_core/benchmarks/results/heldout_20261215/paired_by_map.csv) · [case_pairs.csv](../nav_core/benchmarks/results/heldout_20261215/case_pairs.csv) · [provenance.json](../nav_core/benchmarks/results/heldout_20261215/provenance.json)

## M4 和 M5 相差什么？

两组都让 MPPI 在 LiDAR 累积地图上生成 nominal control，再由基于 inward face primitives 的 strict HJ-CBF 过滤。只有 M5 启用 local corner repair。[主实验配置](../nav_core/benchmarks/study.yaml)固定 `unknown=occupied`、`gamma=0.2`、额外 CBF margin 为零、传感器噪声为零。预警只记录。M5 使用 fresh `active_set`、global CFL、完整 padding、30 个朝向和 FIFO。Burger 按 `cover` 分组，QBot 按 `cost` 分组。选型依据见 [25](25_solver_decision.md)。

每台机器人有 120 个[已冻结的测试案例](20_benchmark.md)，每个地图族 40 对。`gaps` 每种宽度各 10 对，Burger 为 0.35/0.45/0.55/0.65 m，QBot 为 0.70/0.85/1.00/1.20 m。每对使用相同的完整初态、xy 目标、LiDAR seed 和 MPPI seed。主 seed 为 42。仅离线可行性检查和评分使用 ground truth。Burger 和 QBot 的目标半径分别为 0.10 m 和 0.20 m。在首次采样到碰撞、到达或仿真满 100 s 时终止。

## 建议回放的案例

![Burger 009 和 002 开关局部更新的对比](figures/heldout_burger_pairs.png)

- **Burger 009**。M4 在 2.775 s 碰撞。M5 虽有 34 个 CBF infeasible substeps，仍在 26.925 s 到达。M4 在最后一次决策开始时（2.6 s）仍有 `h=+0.75 mm`，这个采样值无法排除该周期内的碰撞。
- **Burger 002**。M4 在 32.65 s 到达。M5 首次无解发生于 4.8 s 开始的控制周期，在 8.95 s 碰撞。首次预警在 5.4 s，晚于首次无解。
- **QBot 058**。M4 在 11.08 s 碰撞。M5 在 26.29 s 到达，最小采样间距为 0.125 m。两组都出现过 CBF 无解。

这些配对说明开关修复会怎样改变闭环结果。仅凭配对结果无法认定哪个 PDE 窗口导致变化，也无法证明普遍的安全保证。负的最小间距只反映首次检测到接触时的重叠深度，不能衡量碰撞严重程度。

## 复现与核验

使用新的输出目录、两份 V0 和 [19](19_simulation_runs.md) 的环境。原始运行使用 Python 3.10.21，Burger 用 4 个 worker，QBot 用 8 个，两台机器人同时运行。每个进程独立运行 episode。设 `--workers 1` 可串行执行。窗口发布时间由确定性的工作量延迟模型决定。并行 wall time 受 CPU 竞争影响，不能据此判断实时性能。

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
shasum -a 256 -c benchmarks/v1.sha256
shasum -a 256 benchmarks/study.yaml
out=outputs/heldout_reproduction
python -m benchmarks.run --robot burger --split test --config benchmarks/study.yaml \
  --methods M4 M5 --workers 4 --out "$out/burger"
python -m benchmarks.run --robot qbot --split test --config benchmarks/study.yaml \
  --methods M4 M5 --workers 8 --out "$out/qbot"
python -m benchmarks.study_report "$out"
python -m benchmarks.study_plot "$out/burger" --out "$out/burger_pairs.png"
```

运行时工作区在 `19d3ff7` 和 fast-brt `be51247` 基础上包含未提交的改动。本地目录 `nav_core/outputs/heldout_20261215/` 保留源码快照、`pinned.sha256`、各机器人 metadata、解析后的 YAML、manifest、episode 和全部轨迹。study YAML 的 SHA-256 为 `78f50c691eb6e9d9bbc04d47045fd1edb4f9520e039398aba855fe3ab0b9b37c`。仅 checkout 两个 commit 会缺少本次使用的改动。

报告程序核对配对 ID 和输入，逐步回放控制指令并与记录的状态转移比对，重新计算间距、首次终止事件、路径长度、时间和冲突标记。碰撞检测的采样间隔为 Burger 25 ms、QBot 10 ms。

## Desktop 交接

完成 [ROS 2 配置](14_ros2_desktop_test.md) 后，每次只运行一个 launch，停止 Gazebo 后再运行下一个。将每条命令的 `true` 改为 `false` 即可对照 M4。命令复用地图、起始位姿和目标。ROS 节点采用真实线程时序，未开放场景对应的 MPPI seed，因此用于检查几何与时序。本轮没有运行 Gazebo。

```bash
run_burger_pair() {
  ros2 launch fastbrt_nav fastbrt_nav.launch.py robot:=burger gazebo:=classic \
    nominal:=mppi filter:=hj_cbf unknown:=occupied corners:="$2" corner_mode:=thread \
    corner_grouping:=cover corner_queue:=fifo cbf_monitor:=true \
    x_pose:="$3" y_pose:="$4" yaw_pose:="$5" goal:="$6" \
    log_path:="$HOME/burger_${1}_corners_${2}.csv"
}
run_burger_pair 009 true 0.15131884275980878 -0.2664453826238745 2.078768297054527 '[-0.7000867223324756, 0.46253988657882583]'
run_burger_pair 002 true -0.14288231905885307 -0.6033984860237804 3.1071407288352813 '[0.48272602534064746, 0.7478290353534404]'
```
