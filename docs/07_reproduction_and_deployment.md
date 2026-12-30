# 07 Reproduction and ROS 2 deployment

A1.0 and A1.1 each passed 32/32 strict checks. See [08 §2](08_roadmap.md#a12-step1) for historical A1.2 blocking replay and [the commands below](#a12-native) for mars-13 native, CUDA and asynchronous replay. Real-time closed-loop acceptance remains open.

Updated: 2026-12-29.

This chapter connects the current local environment, static A1, navigation benchmarks and the desktop adapter. The forward-only Classic interface check below was run on 2026-12-29. The [archived desktop guide](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/14_ros2_desktop_test.md) retains the earlier T1–T7/Q1–Q5 checklists, installation notes and emulation outcomes; those numbers are historical expectations, not current desktop measurements.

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
| Ideal-geometry A1: cached V₀, max certificate, complete min update | [A1 protocol and reproduction](04.0_experiment_a1.0.md) |
| A2 smoke/full study and B paired runs | [Navigation experiments](06_navigation_experiments.md) |
| Batch options, older individual studies | [Simulation command reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/19_simulation_runs.md) |

<a id="a12-reproduction"></a>
### 1.1 A1.1 / A1.2: records, fresh solves and local replots

**Run in this order.** Git contains JSON, protocols and PNGs; large `.npz` arrays and V₀ assets are not uploaded in this commit.

**1. Inspect frozen records:**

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

**2. Recompute complete A1.1 into a new directory:** 32 cases; potentially slow. Inputs are reconstructed from tracked baseline JSON; install actual V₀ first.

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

**3. Rerun the existing scan pilot:** fixed path/grid and blocking complete solves, not asynchronous navigation.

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

**4. Audit/replot local artifacts:** requires original `.npz` in both `a11_observed_cells_full/` and `a1_detection_free/`. A fresh clone without them can read published PNG/JSON and use step 2 for new solver results; do not resume a frozen directory containing only JSON. These are not generic plot commands for the new output directory.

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

**4. A1.2 successive scans:** a fixed-grid, complete max/min runner now covers Burger A09/A15 and forward-only QBot A04/A15. Settings, commands, per-event checks and figures are in [08 §2](08_roadmap.md#a12-step1). Robot queries must remain inside the grid; repeated snapshots do not reintegrate scans. This runner uses blocking replay. The separate [asynchronous experiments](#a12-native) keep a fixed grid.

Independent rectangle sparse commands are in [03 §10](03_local_update.md#sparse-validation); those rectangle-`ell` results do not validate sparse execution for the current occupied-cell configuration.

<a id="a12-native"></a>
### 1.1a A1.2 in a personal mars-13 workspace

Use this Linux native path for [08 §2.7](08_roadmap.md#a12-mars13). Start in the personal clone with the actual cached V₀ assets, Git-tracked historical JSON, experimental fast-brt sources, RTX 3080 and CUDA 12.6. Load only a library built locally from the corresponding source. Keep each fresh output directory, including coefficients, native fields, timings and acceptance records. Use CPU 6 for single-process timing and CPUs 6 and 7 for asynchronous replay. Disable FMA contraction and FTZ. The eight CPU processes only generate numerical controls.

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

Run the experiments and report from nav_core with Python assertions enabled. Verify the Mac records separately against the handoff source export with read-only path mapping. Keep native outputs separate from Mac checkpoints. GPU scheduling uses `--fraction` to select dense sweeps based on the previous changed fraction. Every changed value activates its dependents. The optional `--cold-thread` control uses the original check without explicit warmup of the read-only signature. First-call overhead depends on the Numba cache. Give every run a distinct `--out`. Asynchronous replay consumes frozen scan snapshots without a robot connection.

<a id="a12-resident"></a>
### 1.1b GPU-resident local update

Continue in the same shell from §1.1a with the accepted native and paired outputs and the original GPU library. Run the timing studies sequentially on an idle GPU. This optional implementation requires 30 headings, a fixed positive-speed operator, an XY-only terminal field broadcast along speed and heading, and one owner per session. The new CUDA translation unit includes the original kernels. Compile it alone.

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

See [08 §2.8](08_roadmap.md#a12-resident) for the comparison. Keep all three output folders distinct. The report verifies local input and artifact hashes, so retain the exact source files and libraries. A failed device audit invalidates the session. The caller must discard the partial update. No session is shared with production.

<a id="a12-open"></a>
### 1.1c Candidate diagnostics and prescribed-motion open loop

Continue after §1.1b in the same shell with accepted native and resident results. Use the original resident library built from the matching sources and local cached primitives. No new ROS or simulator dependency. The native directory provides the fixed historical experiment configuration and post-run references. The simulation generates fresh poses, scans, maps, terminal planes and startup unions.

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

Run with `--repeats 0` on the open-loop command for deterministic checks only. The timed mode adds both query phases, alternating their order. It runs with a paused simulation clock during startup. See [08 §2.9](08_roadmap.md#a12-open) for sample counts and scope.

<a id="a12-motion"></a>
### 1.1d Startup, subsequent local updates and short ROS-free feedback

Continue after §1.1b using the matching native outputs and original resident library. Build the successor and full-F variants from the local sources in separate fresh directories. All timed stages run sequentially on one GPU. Keep assertions enabled.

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

[08 §2.10](08_roadmap.md#a12-motion) gives timing scopes and stop reasons. The report checks source and result digests. It repeats the first infeasible A09 feedback decision on a dense control grid if encountered. Timings and the point of termination may vary. A numerical acceptance file records completion of the audits, without certifying control availability.

<a id="odp13"></a>
### 1.1e Private ODP environment and single-face checks on mars-13

The CPU solver runs in a private Python 3.8.18 environment under personal outputs. Shared Python 3.10 remains unchanged. Run in a fresh shell. The first experiment computes six tables and two direct rectangle controls. Skip it for a recheck only. A full run takes about 220 MB. Existing output directories are rejected.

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

[Results](01_primitive.md#odp13-native) use optimized_dp at 9bf3238b2cc2eee5af93762770f560471b60cbab, NumPy 1.24.4, conda HeteroCL 0.3 and LLVM 6.0.0. The local explicit.txt pins conda packages. Separate pip installs include pandas 2.0.3, future 1.0.0, decorator 5.1.1 and editable ODP. Legacy pip metadata still flags missing sodac and hlib dependencies Keras, TensorFlow and TVM. The tested ODP path does not use those modules. Four trajectory and dynamics entries differ from the historical mars-14 A1 [source hashes](../nav_core/benchmarks/results/experiment_a/primitive_odp_native/provenance.json). Burger uses the 3D dynamics in the project HJ_local_update checkout. Grid, solver, 3D graph and derivative sources match. The release table remains unchanged.

<a id="burger-pair"></a>
### 1.1f Analytic Burger reference and paired encodings

Reuse §1.1e's original linear tables and audit arrays. The CUDA port is specific to the Burger configuration and RTX 3080 build below. It checks all six medium controls before running the larger grid. The last two commands use the personal Python 3.10 environment outside the ODP subshell. [Results and scope](01_primitive.md#burger-arcs).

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
### 1.1g M0–M4 fixed-grid solve and action ablation

Use the native data from §1.1a and both robot V0 assets on mars-13. Allow about 12 GB for new arrays. This run audited completed fields on CPU 10 while CPU 6 scheduled the remaining GPU solves. The commands below run the stages sequentially. Timings can vary. [Results and timing scope](08_roadmap.md#m0m4).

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
Commands for A1.2 exact geometry reuse, full warm/cold and sparse comparisons are in [08 §2.5](08_roadmap.md#a12-step2). All these steps remain **blocking replay, not online real-time**; 0.1 s is simulated scan spacing.

### 1.2 Forward-only QBot: mars-14 computation and local installation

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

<a id="odp-physical-reference"></a>
### 1.3 Burger A01/A09: independent ODP physical-reference jobs on mars-14

This is a reference-accuracy control, **not a primitive recomputation or local-operator replacement, and ODP output is not automatically ground truth**. The historical Mac environment lacked ODP/HeteroCL. Geometry/units, Python 3.8 syntax, old/new Grid adapters and export/resume/checksum logic were tested; actual HeteroCL execution still requires remote preflight.

The frozen [job manifest](../nav_core/benchmarks/odp_reference_job.json) contains full physical boxes including room walls, robot radius, dynamics, safe-circle witnesses and every job setting. The primary target is `(min_box SDF - robot_radius) / length_unit`, without detection or primitives. A separate linear-target control uses frozen detected rectangles.

| Stage | Settings per case | Jobs across both cases |
|---|---|---:|
| `pilot` | T=4 s: 1 cm/30 theta/low; 1 cm/30/medium; 1 cm/60/medium; 0.5 cm/60/medium | 8 |
| `horizon` | 0.5 cm/60/medium at T=2 and 8 s | 4 |
| `boundary` | 0.5 cm/60/medium, T=4 s, padding increased from 0.85 to 1.05 m | 2 |
| `geometry` | 0.5 cm/60/medium, T=4 s, frozen detected rectangles with linear encoding | 2 |
| `all` | All of the above, sequentially | 16 |

- Burger physical dynamics: `v=0.1 m/s`, `|omega|<=1 rad/s`, radius `0.124 m`. Model `v=1`, length unit `0.1 m`, time unit `1 s`; no disturbance, `uMode=max`, BRT `minVWithV0`.
- Each horizon starts from the original terminal. No evolved field replaces `l0`, and no per-step tolerance is used to claim stationarity.
- Periodic theta excludes the duplicate endpoint. Record installed ODP Grid/solver signatures, hashes of all ODP Python sources and Git commit when available. Do not upgrade or patch the remote environment.
- **Boundary differs from the earlier stationary reference:** native ODP nonperiodic XY derivative boundary, with 0.85 m padding beyond the archived A1 domain and a separate 1.05 m control. Padding is a finite-horizon buffer, not a discrete boundary-error proof.
- Largest computational grid: A09 `601×601×60`, about 83 MiB per float32 field. Multiple solver work arrays coexist, so this is not total RAM. Export the full theta field only on the original A1 XY domain, retaining full-domain metadata; largest exported ROI is `181×181×60`.
- ODP `medium` uses second-order ENO/TVD-RK and `low` first-order schemes; the installed source/signature and preflight remain authoritative. [ODP solver source](https://github.com/SFU-MARS/optimized_dp/blob/master/odp/solver.py)

**Namespace-package compatibility fix:** mars-14 has `odp.__file__ = None`. The runner now locates sources through `odp.__path__` and the actually loaded `odp.solver`, retaining all namespace portions. No `__init__.py` installation or ODP reinstall is required. The old bundle failed at `Path(None)` before any PDE solve; re-upload the current bundle and extract it in the existing job directory to retry. Use `tail -F` so a not-yet-created log is retried.

**Prepared local bundle:** `nav_core/outputs/a1_odp_reference/a1-odp-job.tar.gz`. It includes the runner, existing Burger dynamics source and frozen manifest; no repo commit/push is required. To regenerate later, use a fresh directory:

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt /opt/miniconda3/envs/hj_nav/bin/python \
  -m benchmarks.a1_odp --bundle outputs/a1_odp_reference_new
```

**Upload the existing bundle locally:**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
scp outputs/a1_odp_reference/a1-odp-job.tar.gz mars-14:a1-odp-job-20261224.tar.gz
ssh mars-14
```

**Compute remotely using the existing `odp` environment:**

```bash
conda activate odp
mkdir -p "$HOME/a1-odp-reference-20261224"
cd "$HOME/a1-odp-reference-20261224"
tar -xzf "$HOME/a1-odp-job-20261224.tar.gz"
bash compute.sh all
```

The script verifies the bundle, runs low/medium tiny-grid preflight, stops on failure, solves sequentially and saves each job's arrays/metadata/log. It then packages `a1-odp-results.tar.gz` and its `.sha256`. To survive SSH disconnects, replace the last command with `nohup bash compute.sh all > run.log 2>&1 &`, then monitor with `tail -F run.log`; Ctrl-C stops only tail. Alternatively run `bash compute.sh pilot` first, then `bash compute.sh all`. Completed jobs resume only after contract/checksum verification; changed sources/configuration/output cause an explicit error.

**Download, verify and plot locally:**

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

The importer verifies contracts, checksums, shapes and axes. It produces per-case T=4 s scheme/grid figures, false-unsafe counts at proven-safe states, and matched-grid scheme/theta/XY/horizon/domain sensitivities. Existing gallery/solver acceptance remains unchanged. **Finite-horizon ODP is not a direct value-error/pass reference for stationary M5.** Check witnesses and refinement/domain/horizon sensitivity first; zero observed counterexamples is not a global safety certificate.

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
mkdir -p "$HOME/legobrt_logs"
```

Only build `turtlebot3_controls` and `fastbrt_nav` in this recipe; do not accidentally rebuild an unrelated distribution's bundled TurtleBot3 packages. Launch arguments come from [fastbrt_nav.launch.py](../ros2/fastbrt_nav/launch/fastbrt_nav.launch.py).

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

These are interface pilots with an explicit local-update toggle, not the paper's frozen study configuration. The launch file does not expose every experimental extension/certificate option. No pilot above implements the new complete max/min pipeline. Keep sensing, fitting, controller and initial/goal settings fixed before comparing outcomes.

<a id="classic-forward"></a>

**Forward-only QBot in Gazebo Classic.** Select `robot:=qbot_forward`. It shares the simplified chassis and LiDAR with `qbot`. The controller uses the distinct forward-only V₀, a 0.1 m/s speed floor and a 50 ms control period. The historical YAML retains 100 ms. Launch option `filter:=auto` chooses `hj_cbf` for this profile and keeps `hj_backup` for Burger and reversible QBot. The forward-only profile requires simulation time and rejects backup modes that brake to zero.

Select a free local ROS domain in the personal mars-13 overlay. The script creates a dedicated Gazebo master, observes true poses externally and terminates its own launch on exit.

```bash
source /srv/legobrt/setup.bash personal
cd "$LEGOBRT_ROOT" || exit 1
H=$(mktemp -d "$PWD/nav_core/outputs/a14-classic-XXXXXXXX") || exit 1
export TMPDIR="$H" MPLCONFIGDIR="$H/mpl" NUMBA_CACHE_DIR="$H/jit"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GAZEBO_MODEL_DATABASE_URI=""
xvfb-run -a python ros2/fastbrt_nav/scripts/check_classic.py qbot_forward --domain 181 --output "$H"
```

On 2026-12-29 one short check from (−1.2, 0) toward (−0.7, 0) with goal radius 0.2 m logged 27 control periods. Minimum sampled clearance was 0.315 m and final goal error was 0.155 m. Pursuit and the existing CPU primitive HJ-CBF ran without corner correction or interventions. Zero speed is allowed before and after driving. The test checks commanded speeds while moving. Clipping odometry at the controller input does not establish that the chassis always respects the speed floor. This interface check has yet to incorporate the [fixed-clock GPU worker](04.4_experiment_a1.4.md#policy).

### Classic model and startup checks

The Classic Burger launch uses the installed `turtlebot3_gazebo` Burger URDF for the base and wheel inertia tensors in the temporary SDF. It keeps wheel-encoder odometry, sets explicit inertias for empty frame links and approximates the passive caster as a frictionless fixed spherical support. Do not compare old and new trajectories without identifying the model revision. Check the achieved pose independently of the encoder goal message.

The simplified QBot collision deck spans 0.030 to 0.1875 m above the model origin. The scan plane at 0.207 m clears the deck. The separate housing fits inside the ray sensor's minimum range. The planar radius stays 0.285 m. This approximation changes contact with elevated, overhanging objects. It represents the static ground-connected box worlds used here.

The QBot passive casters sit 2 mm above the drive wheel contact plane. This helps maintain traction under braking. Both Classic launches request a 200 Hz simulation clock. Rebuild the packages and source the new overlay after changing launch files, models or parameters.

The Classic `hj_backup` launch enables `classic_feedback`. The standalone node defaults to off. These settings apply to the static simulation worlds.

- Both robots register scans against recent LiDAR keyframes to correct wheel odometry in the controller. The raw `/odom` topic can still drift. Neither controller reads Gazebo poses. The internal stop threshold reserves up to 2.5 cm inside the configured goal radius.
- The node holds zero on cold startup overruns and requires fresh evidence. A late decision while driving stops the run. Check `control_s`, `scan_age`, `backup_interventions` and `braking_checks` in the CSV. Timing measures the work through command dispatch and logging, excluding visualization.
- On QBot, MPPI includes the occupied-cell disk and witness clearance in its obstacle cost. A proposed control needs a braking witness immediately after the period and another with one extra period of coasting. Rejection triggers a fresh stop check from the measured state on the new map. A missing stop witness triggers zero command and an error. During deceleration the velocity servo receives the end speed early. These are discrete delay checks, with no guarantee for arbitrary tracking errors or slipping wheels.
- Burger holds still for seven scans. Consistent returns on a beam are averaged. Dropouts or inconsistent ranges retain the nearest valid hit. Only a missing initial witness permits up to seven retries with fresh scans and the accumulated map. Set `initial_witness_retries:=0` for one attempt after fusion. A missing free region or a filter failure in motion still stops the run.
- The witness margin also includes a disk around every occupied cell with radius `footprint + resolution / sqrt(2) + 0.01 m`. The last term is an observation allowance. Gaussian noise has unbounded tails.

Run from the repository root with the personal overlay and V₀ assets loaded. Pick unused local ROS domains. Headless runs use Xvfb and the Gazebo ROS state plugin.

```bash
python nav_core/scripts/audit_classic_start.py --seeds 100 --attempts 8
python nav_core/scripts/audit_classic_start.py --seeds 100 --attempts 8 --legacy --frames 1
xvfb-run -a python ros2/fastbrt_nav/scripts/check_classic.py burger --domain 88
xvfb-run -a python ros2/fastbrt_nav/scripts/check_classic.py qbot --domain 89
```

The startup audit compares the first attempt and bounded retries on paired noisy sequences, with and without a 3 mm post. Check physical surface, 1 cm penetration and tangency misses alongside witness acceptance. The disk guard also checks closed radial segments and short spans between adjacent returns or tangent probes. At witness clearance, the audit erodes each exclusion disk by the footprint radius and tests the visible hits and short hit spans for full footprint coverage. Unresolved intervals count as failures. Occlusions, gaps between beams, arbitrary noise and moving scenes remain outside this check.

The closed-loop check adds a passive 50 Hz observer to a temporary world and saves telemetry under `~/legobrt_logs`. Allow 65 seconds of wall time plus 1.2 seconds of observation after termination. It requires a reported arrival, zero final command, settled position within the default goal radius and at most 3 mm spread per axis in the last 20 pose samples. The lower bound on footprint clearance applies to straight chords between samples. It does not bound all possible motion between observations.

## 4. Validate interfaces before navigation claims

In another sourced terminal, inspect topics and record evidence:

```bash
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic echo /odom --once
ros2 topic info /cmd_vel -v
ros2 bag record -o "$HOME/legobrt_logs/burger_topics" /scan /odom /cmd_vel /tf /tf_static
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
