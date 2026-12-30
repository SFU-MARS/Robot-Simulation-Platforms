# 07 Reproduction 与 ROS 2 deployment

A1.0 和 A1.1 各 32/32 strict PASS。A1.2 的历史 blocking replay 见 [08 §2](08_roadmap.md#a12-step1)，mars-13 的 native、CUDA 和 asynchronous replay 见[下方命令](#a12-native)。Production 实时闭环仍未验收。

更新：2026-12-29。

本章串起当前本地环境、static A1、navigation benchmark 和 desktop adapter；下文包含 2026-12-29 的 forward-only QBot 短程接口测试。[旧 desktop guide](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/14_ros2_desktop_test.md) 保留原 T1–T7/Q1–Q5 checklist、安装说明和 emulation 结果；其中数值是历史预期，不是当前 desktop measurement。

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
| Ideal-geometry A1：cached V₀、max certificate、complete min update | [A1 protocol 与 reproduction](04.0_experiment_a1.0.md) |
| A2 smoke/full study、B paired runs | [Navigation experiments](06_navigation_experiments.md) |
| Batch options、旧单项实验 | [Simulation command reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/19_simulation_runs.md) |

<a id="a12-reproduction"></a>
### 1.1 A1.1 / A1.2：记录、重算与本地重画

**按顺序运行。** JSON、protocol 和 PNG 随 Git 发布；大型 `.npz` 和 V₀ assets 不随这次 commit 上传。

**① 查看冻结记录：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY - <<'CHECK'
import json
from pathlib import Path
base = Path('benchmarks/results/experiment_a')
a = json.loads((base/'a11_observed_cells_full/acceptance.json').read_text())
print('A1.1 completed / passed:', a['completed'], a['passed'])
print(a['groups'])
r = json.loads((base/'a11_observed_sequence/summary.json').read_text())
print('Scan replay:', [(c['case']['id'], len(c['events']), c['all_passed']) for c in r['cases']])
CHECK
```

**② 新目录重算完整 A1.1：** 32 cases；可能耗时较长。输入由已跟踪的 baseline JSON 重建，实际 V₀ 需先安装。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 4 \
  --out outputs/a11_observed_cells_repro
```

**③ 重跑已有 scan pilot：** 固定路径、固定 grid、blocking complete solve；不是 asynchronous navigation。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
mkdir -p outputs/a12_scan_replay
cp benchmarks/results/experiment_a/a11_observed_sequence/protocol.json outputs/a12_scan_replay/protocol.json
$PY -m benchmarks.a_observed_sequence --out outputs/a12_scan_replay
```

**④ 本地 artifacts 的审计/重画：** 仅当 `a11_observed_cells_full/` 与 `a1_detection_free/` 的原 `.npz` 都在本地时运行。Fresh clone 缺少这些数组时，先读已发布 PNG/JSON，并使用②生成新的 solver 结果；不要对只有 JSON 的冻结目录执行 resume。下面不是新目录结果的通用 plot 命令。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY -m benchmarks.a_observed_acceptance
$PY -m benchmarks.a_observed_collision \
  --out benchmarks/results/experiment_a/a11_observed_cells_full
```

**④ A1.2 连续 scan：** Burger A09/A15 与 forward-only QBot A04/A15 的固定 grid、完整 max/min runner 已实现；设置、复现命令、逐帧检查和图统一放在 [08 §2](08_roadmap.md#a12-step1)。它包括 robot query coverage 检查，同一 snapshot 不重新积分 scan。这条路径采用 blocking replay。独立的[异步实验](#a12-native)继续使用固定网格。

Rectangle sparse 对照的独立 commands 在 [03 §10](03_local_update.md#sparse-validation)；这是先前 rectangle `ell` 的结果，不代替当前 occupied-cell 配置的 sparse 验收。

<a id="a12-native"></a>
### 1.1a mars-13 个人 workspace 的 A1.2 实验

下面是 [08 §2.7](08_roadmap.md#a12-mars13) 的 Linux native 路径。运行目录从个人 clone 开始。需要本地实际 V₀、Git 跟踪的历史 JSON、已检出的 fast-brt 实验源码、RTX 3080 和 CUDA 12.6。仅加载自己从对应源码构建的共享库。每次选择全新目录，保留其中的 coefficients、native fields、timings 和验收记录。CPU 6 用于单进程计时，6、7 用于异步实验，显式关闭 FMA contraction 与 FTZ。CPU baseline 的八个进程仅用于批量生成数值对照。

```bash
source /srv/legobrt/setup.bash personal
cd "$LEGOBRT_ROOT/nav_core"
export PYTHONPATH=.:../fast-brt OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLBACKEND=Agg PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
mkdir -p outputs
A=$(mktemp -d "$PWD/outputs/a12-mars13-XXXXXXXX") || exit 1
export NUMBA_CACHE_DIR="$A/jit" MPLCONFIGDIR="$A/mpl" A12_CUDA_LIB="$A/a12.so"
python -m benchmarks.a12_native --workers 8 --out "$A/native" \
  --cases burger_A09 qbot_forward_A04 qbot_forward_A15 burger_A15
/usr/local/cuda/bin/nvcc -O3 --fmad=false --ftz=false -arch=sm_86 -Xcompiler=-fPIC \
  -shared ../fast-brt/fast_brt/a12_cuda.cu -o "$A12_CUDA_LIB"
(cd ../fast-brt && PYTHONPATH=. python -m pytest --noconftest -p no:nose -p no:cacheprovider \
  -q tests/test_a12_cuda.py tests/test_a12_shifted.py tests/test_certificate_reuse.py \
  tests/test_initializer_certificate.py tests/test_rounding.py tests/test_sparse_update.py tests/test_upper_envelope.py)
python -m pytest -p no:cacheprovider -q tests/test_a12_async.py tests/test_a12_observation.py tests/test_a12_warm_update.py
common=(--native "$A/native" --library "$A12_CUDA_LIB")
taskset -c 6 python -m benchmarks.a12_acceleration "${common[@]}" --out "$A/paired"
taskset -c 6,7 python -m benchmarks.a12_async "${common[@]}" --out "$A/async_warm"
taskset -c 6 python -m benchmarks.a12_timing "${common[@]}" --paired "$A/paired" \
  --out "$A/timing_full" --cases burger_A09 burger_A15 qbot_forward_A04
taskset -c 6 python -m benchmarks.a12_timing "${common[@]}" --paired "$A/paired" \
  --out "$A/timing_a15" --cases qbot_forward_A15 --repeats 1
python -m benchmarks.a12_mars_report --run "$A" --out "$A/report"
```

实验与报告均从 nav_core 运行，保持 Python assertions 开启。旧 Mac 记录使用交接中的源码快照和只读路径映射单独校验。不要用 native 输出恢复 Mac checkpoint。GPU 调度参数 `--fraction` 是切换 dense sweep 的上一轮 changed fraction 阈值，不是 residual 激活阈值。使用 `--cold-thread` 可对照未显式预热只读签名的原检查路径，首次编译开销随本机 Numba cache 而变。必须给每次运行独立的 `--out`。异步测试只消费冻结的 scan snapshots，不连接机器人。

<a id="a12-resident"></a>
### 1.1b GPU 常驻的 local update

在 §1.1a 的同一 shell 中继续，沿用已验收的 native、paired 输出和原 GPU 动态库。计时实验在空闲 GPU 上顺序运行。可选实现限定 30 个 heading、固定正速度 operator、仅依赖 XY 并沿速度和 heading 广播的 `ell`，每个 session 由一个线程独占。新的 CUDA 源文件已经包含原 kernel，单独编译即可。

```bash
R=$(mktemp -d "$PWD/outputs/a12-resident-XXXXXXXX") || exit 1
export NUMBA_CACHE_DIR="$R/jit" MPLCONFIGDIR="$R/mpl" A12_RESIDENT_LIB="$R/res.so"
/usr/local/cuda/bin/nvcc -O3 --fmad=false --ftz=false -arch=sm_86 -Xcompiler=-fPIC \
  -shared ../fast-brt/fast_brt/a12_resident.cu -o "$A12_RESIDENT_LIB"
(cd ../fast-brt && PYTHONPATH=. python -m pytest --noconftest -p no:nose -p no:cacheprovider \
  -q tests/test_a12_resident.py)
resident=(--native "$A/native" --library "$A12_RESIDENT_LIB")
taskset -c 6 python -m benchmarks.a12_resident "${resident[@]}" --paired "$A/paired" \
  --baseline "$A12_CUDA_LIB" --out "$R/paired" --repeats 3
taskset -c 6,7 python -m benchmarks.a12_resident_async "${resident[@]}" --out "$R/async" --repeats 3
python -m benchmarks.a12_resident_report --run "$R" --out "$R/report"
```

对照结果见 [08 §2.8](08_roadmap.md#a12-resident)。三个输出目录必须各自独立。报告会核验本机输入和结果的哈希，需保留对应的源文件和动态库。GPU audit 失败后 session 失效，调用者必须丢弃未完成的更新。该实现未接入 production。

<a id="a12-open"></a>
### 1.1c 候选诊断和预设运动的 open-loop simulation

在 §1.1b 的同一 shell 内继续，沿用已验收的 native 和 resident 结果、匹配源码编译的 resident 动态库与本机 cached primitives。无需新增 ROS 或模拟器依赖。沿用固定实验配置，native reference 用于事后检查。运行时重新生成位姿、scan、地图、terminal plane 和首帧 primitive union。

```bash
D=$(mktemp -d "$PWD/outputs/a12-open-XXXXXXXX") || exit 1
export NUMBA_CACHE_DIR="$D/jit" MPLCONFIGDIR="$D/mpl"
taskset -c 6 python -m benchmarks.a12_candidate --native "$A/native" \
  --paired "$R/paired" --library "$A12_RESIDENT_LIB" --out "$D/candidate"
taskset -c 6,7,8 python -m benchmarks.a12_open_loop --native "$A/native" \
  --library "$A12_RESIDENT_LIB" --out "$D/open" --repeats 3
python -m benchmarks.a12_open_report --run "$D" --native "$A/native" --out "$D/report"
python -m pytest -p no:cacheprovider -q tests/test_a12_open_loop.py \
  tests/test_a12_async.py tests/test_a12_observation.py tests/test_a12_warm_update.py
```

open-loop 命令使用 `--repeats 0` 时只跑确定性检查。计时模式追加两个 query 相位，交替运行顺序，启动阶段暂停模拟时钟。样本数及适用范围见 [08 §2.9](08_roadmap.md#a12-open)。

<a id="a12-motion"></a>
### 1.1d 首帧、后续 local update 与短时 ROS-free 反馈

沿用 §1.1b 的 native 结果和原 resident 动态库。由对应的本机源文件在独立新目录内分别构建 successor 与 full-F 变体。所有计时阶段在同一 GPU 上串行运行，保持 assertions 开启。

```bash
M=$(mktemp -d "$PWD/outputs/a12-motion-XXXXXXXX") || exit 1
export NUMBA_CACHE_DIR="$M/jit" MPLCONFIGDIR="$M/mpl"
python ../fast-brt/benchmarks/a12_successor.py --out "$M/ru"
python ../fast-brt/benchmarks/a12_full.py --out "$M/full"
taskset -c 6 python -m benchmarks.a12_ablate --native "$A/native" \
  --library "$A12_RESIDENT_LIB" --variant "$M/ru/variant.so" --out "$M/ablate"
motion=(--native "$A/native" --library "$M/ru/variant.so" --reference "$M/full/full.so")
taskset -c 6,7,8 python -m benchmarks.a12_motion "${motion[@]}" --out "$M/coast"
taskset -c 6 python -m benchmarks.a12_restart --native "$A/native" \
  --library "$M/ru/variant.so" --out "$M/restart"
taskset -c 6,7,8 python -m benchmarks.a12_approach "${motion[@]}" --out "$M/approach"
python -m benchmarks.a12_motion_report --run "$M" --out "$M/report"
python -m pytest -q -p no:cacheprovider tests/test_a12_motion.py tests/test_a12_open_loop.py \
  tests/test_a12_async.py tests/test_a12_observation.py tests/test_a12_warm_update.py
```

计时范围与停止原因见 [08 §2.10](08_roadmap.md#a12-motion)。报告检查源码和结果哈希。若 A09 反馈出现不可行决策，报告对首次失败的时刻做密集控制采样复核。计时与停止时刻可能变化。数值验收文件只表示完成相应审计，控制可用性另行统计。

<a id="odp13"></a>
### 1.1e mars-13 个人 ODP 环境与单面验证

ODP 在个人输出目录的独立 Python 3.8.18 环境中使用 CPU 求解，保留共享 Python 3.10 环境。新 shell 中执行以下命令。第一条实验命令重算 6 个表和 2 个直接矩形对照。只需要复核时跳过第一条。完整输出约 220 MB，脚本拒绝覆盖已有目录。

```bash
(
  source ~/projects/Robot-Simulation-Platforms/nav_core/outputs/odp13-lI8lkMCC/activate.bash
  cd "$LEGOBRT_ROOT/nav_core" || exit 1
  run=$(mktemp -d "$PWD/outputs/odp-check-XXXXXXXX") || exit 1
  taskset -c 6-9 python -m benchmarks.primitive_odp_native --out "$run/full"
  # Recheck the original tables without solving again
  python -m benchmarks.primitive_odp_native --inputs "$ODP13/initial" --out "$run/audit"
)
```

[记录](01_primitive.md#odp13-native)使用 optimized_dp 的 9bf3238b2cc2eee5af93762770f560471b60cbab、NumPy 1.24.4、conda 包 HeteroCL 0.3 和 LLVM 6.0.0。个人目录中的 explicit.txt 固定 conda 包，另用 pip 安装 pandas 2.0.3、future 1.0.0、decorator 5.1.1，并以 editable 模式安装 ODP。旧包的 pip metadata 仍报告未安装 sodac 和 hlib 的 Keras、TensorFlow、TVM，已验证的 ODP 路径未使用这些模块。与历史 mars-14 A1 记录相比，[源码哈希](../nav_core/benchmarks/results/experiment_a/primitive_odp_native/provenance.json)有四项差异，涉及 trajectory 与 dynamics 文件。本次 Burger 使用项目 HJ_local_update 中的 3D dynamics。Grid、solver、3D graph 和导数源码哈希一致。未替换发布表。

<a id="burger-pair"></a>
### 1.1f Burger 解析参考与两种矩形的配对实验

复用 §1.1e 的原始 linear 表和 audit 数组。CUDA 版本限于这里的 Burger 配置与 RTX 3080 编译参数。先核对六张 medium 表，再运行大网格。最后两条命令在 ODP 子 shell 外用个人 Python 3.10 环境运行。[结果与适用范围](01_primitive.md#burger-arcs)。

```bash
source /srv/legobrt/setup.bash personal
cd "$LEGOBRT_ROOT/nav_core" || exit 1
b="$PWD/benchmarks"
study=$(mktemp -d "$PWD/outputs/primitive-pair-XXXXXXXX") || exit 1
(
  set -e
  source "$LEGOBRT_ROOT/nav_core/outputs/odp13-lI8lkMCC/activate.bash"
  cd "$study"
  taskset -c 6-9 python "$b/primitive_pair.py" quadratic
  python "$b/primitive_pair.py" probe
  /usr/local/cuda/bin/nvcc -arch=sm_86 -O3 --fmad=false --ftz=false -shared -Xcompiler=-fPIC "$b/primitive_medium.cu" -o medium.so
  python "$b/primitive_pair.py" gpu --previous "$ODP13"
  python "$b/primitive_encoding.py" --previous "$ODP13" --work . --out audit
)
PYTHONPATH="$LEGOBRT_ROOT/fast-brt:$PWD" python "$b/primitive_stencil.py" "$study/stencil.json"
python -m pytest -q tests/test_burger_analytic.py
```

<a id="m0m4-run"></a>
### 1.1g M0–M4 固定网格求解和控制消融

在 mars-13 使用 §1.1a 的 native 数据与两种机器人 V0。留出约 12 GB，原始数组放在新目录。本次运行在 CPU 10 上逐份审计已完成的场，CPU 6 同时调度其余 GPU 求解。下面按顺序重跑，计时可能变化。[结果及计时范围](08_roadmap.md#m0m4)。

```bash
source /srv/legobrt/setup.bash personal
cd "$LEGOBRT_ROOT/nav_core" || exit 1
export PYTHONPATH="$PWD:$LEGOBRT_ROOT/fast-brt" NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
study=$(mktemp -d "$PWD/outputs/a12-m0m4-XXXXXXXX") || exit 1
export NUMBA_CACHE_DIR="$study/jit" MPLCONFIGDIR="$study/mpl" MPLBACKEND=Agg
native="$PWD/outputs/a12-mars13-mHxQmlVe/native"
python ../fast-brt/benchmarks/a12_full.py --out "$study/gpu" || exit 1
for part in replay frozen; do
  stage=A12
  if [ "$part" = frozen ]; then stage=frozen; fi
  taskset -c 6 python -u -m benchmarks.a12_methods --stage "$stage" --native "$native" \
    --library "$study/gpu/full.so" --repeats 3 --out "$study/$part" || exit 1
  taskset -c 10 python -u -m benchmarks.a12_methods_audit --native "$native" \
    --inputs "$study/$part" --out "$study/check_$part" || exit 1
done
python -m benchmarks.a12_methods_report --run "$study" --out "$study/report" || exit 1
python -m benchmarks.a12_methods_plot "$study/report"
M04_CUDA="$study/gpu/full.so" python -m pytest -q tests/test_a12_methods.py
```

<a id="forward-v0"></a>
A1.2 的 exact geometry reuse、full warm/cold 与 sparse 对照命令见 [08 §2.5](08_roadmap.md#a12-step2)。当前所有这些步骤仍是 **blocking replay，尚未实现 online real-time**；0.1 s 为模拟 scan 间隔。

### 1.2 Forward-only QBot：mars-14 计算与本地安装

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

<a id="odp-physical-reference"></a>
### 1.3 Burger A01/A09：mars-14 上的 independent ODP physical-reference jobs

这是独立 reference-accuracy 对照，**不重算 primitive、不替换当前 local-update operator、不把 ODP 输出直接称为 ground truth**。历史 Mac 环境无 ODP/HeteroCL。已验证 target geometry/units、Python 3.8 syntax、旧/新 Grid API adapter、export/resume/checksum 逻辑，真实 HeteroCL execution 仍需在 mars-14 preflight。

Frozen [job manifest](../nav_core/benchmarks/odp_reference_job.json) 包含完整 physical boxes（含 room walls）、robot radius、dynamics、safe-circle witnesses 和每个 job 的设置。主 target 为 `(min_box SDF - robot_radius) / length_unit`，不经过 detection 或 primitive。另保留同一 detected rectangles 的 linear-target control。

| Stage | 每个 case 的设置 | 两个 cases 的 jobs |
|---|---|---:|
| `pilot` | T=4 s：1 cm/30 theta/low；1 cm/30/medium；1 cm/60/medium；0.5 cm/60/medium | 8 |
| `horizon` | 0.5 cm/60/medium：T=2、8 s | 4 |
| `boundary` | 0.5 cm/60/medium，T=4 s，padding 从 0.85 m 增至 1.05 m | 2 |
| `geometry` | 0.5 cm/60/medium，T=4 s，target 换成 frozen detected rectangles 的 linear encoding | 2 |
| `all` | 上述全部，顺序运行 | 16 |

- Dynamics 与 Burger 一致：physical `v=0.1 m/s`、`|omega|<=1 rad/s`、radius `0.124 m`；model units 为 `v=1`、length unit `0.1 m`、time unit `1 s`，无 disturbance，`uMode=max`，BRT `minVWithV0`。
- 每个 horizon 都从原始 terminal 重新求解；不把上一次 evolved field 当作新的 `l0`，也不以 per-step tolerance 宣称 stationary convergence。
- Theta periodic、endpoint excluded；读取实际安装 ODP 的 Grid/solver signatures，记录所有 ODP Python sources 的 hashes 和 Git commit（若可用）。不升级或 patch mars-14 环境。
- **Boundary contract 与原 stationary reference 不同：** 使用 ODP native nonperiodic XY derivative boundary。将原 A1 domain 向外扩 0.85 m，并单独检查 1.05 m；padding 是 finite-horizon buffer，不是 discrete boundary-error proof。
- 最大计算 grid 为 A09 的 `601×601×60`；单个 float32 field 约 83 MiB，solver 同时有多张工作数组，不能当作总 RAM 需求。只导出原 A1 XY domain 内的完整 theta field，保留全域 grid/provenance；最大 exported ROI 为 `181×181×60`。
- ODP `medium` 使用二阶 ENO / TVD-RK，`low` 使用一阶方案；以远端实际 source/signature 与 preflight 为准。[ODP solver source](https://github.com/SFU-MARS/optimized_dp/blob/master/odp/solver.py)

**Namespace-package 兼容修正：** mars-14 的 `odp.__file__` 为 `None`。Runner 现在根据 `odp.__path__` 和实际加载的 `odp.solver` source 定位 package，并记录全部 namespace portions；不要求安装 `__init__.py` 或重装 ODP。旧包在 source-provenance 阶段报 `Path(None)` 时尚未开始 PDE solve，重新上传当前 bundle 后可在原 job directory 解压重试。启动后用 `tail -F`，使 log 尚未创建时能够重试。

**当前已生成本地 bundle：** `nav_core/outputs/a1_odp_reference/a1-odp-job.tar.gz`。它包含 runner、已有 Burger dynamics source 和 frozen manifest，不需要先 commit/push 整个 repo。若将来重新生成，使用一个新的目录，避免覆盖既有 contract：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt /opt/miniconda3/envs/hj_nav/bin/python \
  -m benchmarks.a1_odp --bundle outputs/a1_odp_reference_new
```

**本地上传当前 bundle：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
scp outputs/a1_odp_reference/a1-odp-job.tar.gz mars-14:a1-odp-job-20261224.tar.gz
ssh mars-14
```

**mars-14 上计算：** 继续使用已有 `odp` conda environment。

```bash
conda activate odp
mkdir -p "$HOME/a1-odp-reference-20261224"
cd "$HOME/a1-odp-reference-20261224"
tar -xzf "$HOME/a1-odp-job-20261224.tar.gz"
bash compute.sh all
```

`compute.sh` 先校验 bundle，再运行 low/medium tiny-grid preflight；任一步失败即停止。之后按顺序求解并逐 job 保存 `.npz`、metadata 和 log，最后生成 `a1-odp-results.tar.gz` 及 `.sha256`。若担心 SSH 中断，可用 `nohup bash compute.sh all > run.log 2>&1 &` 替换最后一行，再用 `tail -F run.log` 观察；此时 Ctrl-C 只退出 tail。也可先 `bash compute.sh pilot`，检查首批 8 jobs 后再 `bash compute.sh all`。相同 contract 的已完成 jobs 会验证 checksum 后 resume；有 source/config/output mismatch 则明确报错。

**回传后本地核查与生成图：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
mkdir -p outputs/a1_odp_reference/returned
scp mars-14:a1-odp-reference-20261224/a1-odp-results.tar.gz \
    mars-14:a1-odp-reference-20261224/a1-odp-results.tar.gz.sha256 \
    outputs/a1_odp_reference/returned/
cd outputs/a1_odp_reference/returned
shasum -a 256 -c a1-odp-results.tar.gz.sha256
tar -xzf a1-odp-results.tar.gz
(cd results && shasum -a 256 -c SHA256SUMS)
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_odp \
  --manifest outputs/a1_odp_reference/manifest.json \
  --compare outputs/a1_odp_reference/returned/results \
  --out outputs/a1_odp_reference/comparison
```

Importer 验证 contract、checksum、shape、axes；输出各 case 的 T=4 s scheme/grid comparison 图、已证安全 states 的 false-unsafe counts，以及 matched-grid scheme/theta/XY/horizon/domain sensitivities。不会覆盖旧图或原 A1 solver acceptance。**有限-horizon ODP 与 stationary M5 不能直接做 value-error/pass 比较**；先核查 safe witnesses 和 refinement/domain/horizon sensitivity。零 counterexamples 也不等于 global safety certificate。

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
mkdir -p "$HOME/legobrt_logs"
```

此 recipe 只 build `turtlebot3_controls` 和 `fastbrt_nav`，避免误编译其他 ROS distribution 的 bundled TurtleBot3 packages。参数以 [fastbrt_nav.launch.py](../ros2/fastbrt_nav/launch/fastbrt_nav.launch.py) 为准。

```bash
# Run separately; stop the preceding launch before starting the next.
ros2 launch fastbrt_nav fastbrt_nav.launch.py gazebo:=classic robot:=burger \
  nominal:=mppi filter:=none unknown:=free corners:=false \
  log_path:="$HOME/legobrt_logs/burger_nominal.csv"
ros2 launch fastbrt_nav fastbrt_nav.launch.py gazebo:=classic robot:=burger \
  nominal:=mppi filter:=hj_cbf unknown:=free corners:=false \
  log_path:="$HOME/legobrt_logs/burger_primitive.csv"
ros2 launch fastbrt_nav fastbrt_nav.launch.py gazebo:=classic robot:=burger \
  nominal:=mppi filter:=hj_cbf unknown:=free corners:=true corner_mode:=thread \
  log_path:="$HOME/legobrt_logs/burger_window.csv"
```

这是显式切换 local update 的 interface pilots，不是 paper 的 frozen study settings。Launch 没有暴露全部 experimental extension/certificate options，以上也没有接入新的 complete max/min pipeline。比较前需固定 sensing、fitting、controller 和 initial/goal settings。

<a id="classic-forward"></a>

**Gazebo Classic 的 forward-only QBot 接口。** 使用 `robot:=qbot_forward`，与普通 `qbot` 共用简化车体和雷达模型，控制器使用独立的 forward-only V₀、正速度下限 0.1 m/s 和 50 ms 控制周期。历史 YAML 的 100 ms 保持不变。launch 的 `filter:=auto` 在此 profile 下选择 `hj_cbf`，Burger 和普通 QBot 保持 `hj_backup`。这个模拟专用 profile 必须使用模拟时钟，禁用依赖刹停至零的 backup 模式。

在 mars-13 已加载的个人 overlay 中选一个空闲的本机 ROS domain。脚本会创建独立的 Gazebo master，使用真值做外部观测并在退出时停止自己的 launch。

```bash
source /srv/legobrt/setup.bash personal
cd "$LEGOBRT_ROOT" || exit 1
H=$(mktemp -d "$PWD/nav_core/outputs/a14-classic-XXXXXXXX") || exit 1
export TMPDIR="$H" MPLCONFIGDIR="$H/mpl" NUMBA_CACHE_DIR="$H/jit"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GAZEBO_MODEL_DATABASE_URI=""
xvfb-run -a python ros2/fastbrt_nav/scripts/check_classic.py qbot_forward --domain 181 --output "$H"
```

2026-12-29 一次短程检查从 (−1.2, 0) 驶向 (−0.7, 0)，目标半径 0.2 m。27 个控制周期，最小采样净距 0.315 m，最终目标误差 0.155 m。使用 pursuit、已有 CPU primitive HJ-CBF、关闭 corner correction，未发生干预。启动和结束时允许零速，行驶中验证发布的速度范围。模型里程计在输入端按速度域截断，并不证明底盘动力学始终满足正速度下限。本次只验证接口，尚未接入 [固定时钟 GPU worker](04.4_experiment_a1.4.md#policy)。

### Classic 模型与启动检查

Classic Burger 启动时使用已安装的 `turtlebot3_gazebo` Burger URDF 中的底盘和车轮惯量张量，写入临时 SDF。模型保留轮编码器里程计，显式设置空坐标系 link 的惯量，并把被动脚轮近似成无切向摩擦的固定球形支撑。比较新旧轨迹时需注明模型版本。应独立核对实际位姿与编码器报告的到达结果。

简化 QBot 底盘碰撞体相对模型原点的高度范围为 0.030 至 0.1875 m，低于 0.207 m 的扫描平面。独立雷达外壳位于射线最小量程内。平面半径保持 0.285 m。该近似会改变与悬空障碍物的接触，适用范围为这里使用的落地静态箱形障碍物场景。

QBot 的被动脚轮比驱动轮接触平面高 2 mm，以便制动时保持抓地力。两个 Classic 启动文件都请求 200 Hz 仿真时钟。修改启动文件、模型或参数后，请重新构建并加载个人工作区的环境。

Classic 的 `hj_backup` 启动配置会开启 `classic_feedback`，独立节点默认关闭。以下设置适用于静态仿真场景。

- 两种机器人都将扫描与近期 LiDAR 关键帧配准，在控制器中修正轮编码器里程计。原始 `/odom` 仍可能漂移。控制器不读取 Gazebo 真值。内部停车阈值在配置的目标半径内最多预留 2.5 cm。
- 启动时计算超时会保持零速并等待新观测。行驶时决策超时会停车。可检查 CSV 的 `control_s`、`scan_age`、`backup_interventions` 和 `braking_checks`。计时覆盖指令发送及日志记录，不含可视化。
- QBot 的 MPPI 在障碍代价中计入占用栅格外接圆和 witness 净距。候选控制需在周期结束时和额外滑行一个周期后均能找到制动 witness。若候选被拒绝，会根据实测状态及新地图重新验证停车方案。找不到时发零速并报错。减速时提前发送周期末目标速度。这些离散延迟检查无法保证任意跟踪误差或车轮打滑下的安全。
- Burger 静止采集七帧，逐束平均一致的测距，有丢帧或不一致时保留最近有效回波。仅首次缺少 witness 时允许最多七次重试，每次使用新扫描和已累积的栅格。设置 `initial_witness_retries:=0` 可在融合后只尝试一次。找不到自由区域或行驶中滤波失败仍会停车。
- witness 还检查每个占用单元中心半径为 `footprint + resolution / sqrt(2) + 0.01 m` 的圆盘。最后一项为观测余量。高斯噪声没有有限的绝对上界。

在个人工作区加载 ROS 环境和 V₀ 资产后，从仓库根目录运行。选择空闲的本机 ROS domain。无界面运行需要 Xvfb 和 Gazebo ROS state 插件。

```bash
python nav_core/scripts/audit_classic_start.py --seeds 100 --attempts 8
python nav_core/scripts/audit_classic_start.py --seeds 100 --attempts 8 --legacy --frames 1
xvfb-run -a python ros2/fastbrt_nav/scripts/check_classic.py burger --domain 88
xvfb-run -a python ros2/fastbrt_nav/scripts/check_classic.py qbot --domain 89
```

启动审计用成对的含噪序列比较首次尝试与有限次重试，分别测试原场景及增加 3 mm 立柱的场景。同时检查 witness 通过数和物理表面、向内 1 cm、相切位置的漏判数。启用栅格圆盘检查时，还验证径向闭线段和相邻回波或相切探针之间的短线段。计入 witness 净距后，将每个排除圆盘按 footprint 半径向内收缩，检查可见回波及其相邻短线段的完整 footprint 覆盖。无法确定的区间按失败统计。遮挡、光束间隙、任意噪声和动态场景超出这一检查范围。

闭环验收在临时世界中加入 50 Hz 被动观察器，将数据保存到 `~/legobrt_logs`。运行时限为 65 秒墙钟时间，结束后额外观察 1.2 秒。要求节点报告到达、最后一条指令为零、停车后真值在默认目标半径内，且末尾 20 帧各轴极差不超过 3 mm。净距下界适用于相邻采样点连接成的直线段，无法约束两次观测之间所有可能的运动。

## 4. 先验证接口，再讨论 navigation 结果

在另一个 source 好的 terminal 检查 topics，并记录证据：

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 topic info /cmd_vel -v
ros2 bag record -o "$HOME/legobrt_logs/burger_topics" /scan /odom /cmd_vel /tf /tf_static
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
