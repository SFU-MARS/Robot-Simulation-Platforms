# 07 Reproduction and ROS 2 deployment

Updated: 2026-12-24.

This chapter connects the current local environment, static A1, navigation benchmarks and the desktop adapter. It does not report a new Gazebo run. The [archived desktop guide](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/14_ros2_desktop_test.md) retains the earlier T1–T7/Q1–Q5 checklists, installation notes and emulation outcomes; those numbers are historical expectations, not current desktop measurements.

## 1. Local environment and assets

Use the existing `/opt` environment on this Mac. Activating by absolute path avoids `EnvironmentNameNotFound` caused by a different Conda installation's environment registry. Do not create or remove another environment merely to resolve that name.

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

If activation fails, inspect `conda info --envs` and the absolute path. A fresh checkout also needs `git submodule update --init --recursive`. `fetch_v0.py --check` verifies the standard release assets without downloading; `python scripts/fetch_v0.py` fetches missing standard assets. Forward-only QBot uses its own asset and `forward_v0.py --verify`; it must not reuse the reversible normal-QBot table. Remote bundle, mars-14 solve, SHA256 and local install commands are in [the forward-only asset reference](07_reproduction_and_deployment.md#forward-v0).

| Task | Authoritative commands / evidence |
|---|---|
| Primitive metadata, length/pose reuse | [Primitive](01_primitive.md) |
| LiDAR detection demos | [Detection](02_online_detection.md) |
| Frozen-scan A1, max certificate, complete min update | [A1 protocol and reproduction](04_experiment_a1.md) |
| A2 smoke/full study and B paired runs | [Navigation experiments](06_navigation_experiments.md) |
| Batch options, older individual studies | [Simulation command reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/19_simulation_runs.md) |

<a id="forward-v0"></a>
### 1.1 Forward-only QBot: mars-14 computation and local installation

Use `--verify` for the already installed asset; recomputation is not required. To generate a new table, run the following steps locally, remotely, then locally again. They assume the SSH alias `mars-14` and a remote `odp` environment with optimized_dp/HeteroCL. Use a fresh remote job directory to avoid overwriting existing results.

The matching [profile](../robots/qbot_forward.yaml) and [ODP config](../robots/v0_dubins_4d_forward.json) use speed `[0.1, 0.8]` m/s, length/time units 1.6 m / 2 s, a `385 × 385 × 11 × 36` array ordered `(x,y,v,theta)`, periodic theta, BRT horizon 1.6 model units (3.2 s), linear encoding, alpha 20 and low accuracy. The normal-QBot asset is not a substitute.

**Package and transfer locally:**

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

**Compute and verify SHA256 in the remote shell, then exit:**

```bash
conda activate odp
mkdir -p "$HOME/qbot-forward-v0"
cd "$HOME/qbot-forward-v0"
tar -xzf "$HOME/qbot-forward-v0-job.tar.gz"
bash compute_forward_v0.sh
sha256sum -c v0_dubins_4d_forward_linear_alpha20_low.npz.sha256
exit
```

**Download, install and verify locally:**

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

The installer checks checksum, metadata, grid/dynamics and finite values, and does not overwrite an existing destination. The installed table is `fast-brt/results/v0/v0_dubins_4d_forward_linear_alpha20_low.npz`.

## 2. Single-episode smoke commands

These smoke commands exercise the current executable, with separate output paths. They do not reproduce the frozen A2/B benchmark or execute A1's certified max stage.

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

`run_sim.py` defaults to `mppi + hj_backup`, `unknown=free` and 30 s simulated time; the commands above explicitly request 100 s. `--window-policy extension` forces local windows on. There is no `--corners` switch in this CLI: `hj_cbf` alone automatically enables windows for Burger and disables them for 4D. Therefore it is **not a reliable M4/M5 toggle**. Use the paired benchmark runner in [06](06_navigation_experiments.md), which explicitly sets `corners`, or the filter API with `corners=False/True`. In particular, label the commands above as smoke tests, not a controlled M0/M4/M5 experiment.

For `qbot_forward`, supply the full `(x,y,theta,v)` initial state and use the matching forward-only asset. The example state is an adapter smoke input, not a new feasibility-certified benchmark case. `--t-max` is simulation time; PDE wall time may be much longer. Threaded, synchronous and measured-delay execution are explained in [local update](03_local_update.md).

## 3. Desktop ROS build and launch

The existing desktop recipe targets Ubuntu 22.04, ROS 2 Humble and Gazebo Classic. Use the desktop's ROS/system Python rather than the Mac Conda path. Confirm installed versions and dependencies before building; the original dependency checklist is preserved in the archived guide. The following commands assume those dependencies and the repository/submodules are present.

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

Only build `turtlebot3_controls` and `fastbrt_nav` in this recipe; do not accidentally rebuild an unrelated distribution's bundled TurtleBot3 packages. Launch arguments come from [fastbrt_nav.launch.py](../ros2/fastbrt_nav/launch/fastbrt_nav.launch.py).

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

These are interface pilots with an explicit local-update toggle, not the paper's frozen study configuration. The launch file does not expose every experimental extension/certificate option. No pilot above implements the new complete max/min pipeline. Keep sensing, fitting, controller and initial/goal settings fixed before comparing outcomes.

The current launch supports `robot:=burger` and `robot:=qbot` (normal-QBot, simplified Classic model). It does **not** provide a forward-only QBot Gazebo profile: the ready ROS-free `qbot_forward` profile and cached asset do not establish a matching Gazebo plant/adapter. That integration remains separate work; do not substitute `robot:=qbot` and report it as forward-only QBot.

## 4. Validate interfaces before navigation claims

In another sourced terminal, inspect topics and record evidence:

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 topic info /cmd_vel -v
ros2 bag record -o "$HOME/geobrt_logs/burger_topics" /scan /odom /cmd_vel /tf /tf_static
```

1. Verify scan timestamps, sensor offset and TF; compare detected C-space geometry with the simulated physical scene.
2. Verify the odometry convention. The Classic adapter expects displacement from the spawn pose; initial `/odom` should be near zero, with spawn transform applied once. A world-frame pose counted twice creates a map offset.
3. Verify control rate and sensor age. The node's `sensor_timeout` default is 0.5 s; stale-sensor stopping is an adapter safeguard, not the positive-speed model's guaranteed avoidance action.
4. Save commit/submodule SHAs, asset hashes, all launch arguments, CSV, outcome, minimum clearance, interventions, `cbf_infeasible`, decision latency and local-update timing where available. Distinguish fields not yet exposed by the ROS log from zero counts.
5. Compare nominal-only, primitive-filtered and windowed pilots under identical settings. A successful simulator run validates that run, not arbitrary sensing coverage or continuous-time safety.

The [ROS interface reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/06_simulation_and_ros.md) and [code review reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/17_code_review_guide.md) explain adapters and data flow. Detailed theoretical claims belong in [03](03_local_update.md), not in deployment checklists.

## 5. Troubleshooting

| Symptom | Check |
|---|---|
| Conda name missing | Activate `/opt/miniconda3/envs/hj_nav`; inspect the active Conda registry |
| Missing/wrong V₀ | Verify profile path and hash; forward-only and normal-QBot are different dynamics |
| `fast_brt.query` import failure | Set repository `fast-brt` on `PYTHONPATH`; remove conflicting retired packages from this session |
| ROS import / Python ABI failure | Use the sourced ROS desktop environment, not Mac/Conda Python |
| Map offset/rotation | Spawn transform, odometry origin, sensor offset and timestamp alignment |
| QBot launch fails with new Gazebo | The existing simplified normal-QBot adapter supports Classic only |
| Local update is slow | Separate compilation, node evaluations, wall time, simulated delay and publication time; see [03](03_local_update.md) |
| Results differ from an archive | Compare commit, asset, unknown policy, fitting, controller feedback and execution mode before changing tolerances |
