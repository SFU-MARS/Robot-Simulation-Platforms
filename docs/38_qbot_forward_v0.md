# 38 · Forward-only QBot and the mars-14 V₀ job

The [robot profile](../robots/qbot_forward.yaml) uses the existing bounded Dubins4D plant with a **positive** speed floor. Physical state order is (x, y, θ, v), input order is (a, ω). Speed stays in [0.1, 0.8] m/s. At the lower limit braking saturates, and the robot continues forward. The limits are |a| ≤ 0.5 m/s² and |ω| ≤ 0.5 rad/s. The minimum turning radius is 0.20 m. The LiDAR, footprint, world and map match QBot. With no explicit fourth state the simulator uses the admissible speed closest to zero.

The [solver config](../robots/v0_dubins_4d_forward.json) uses length unit 1.6 m, time unit 2 s and speed unit 0.8 m/s. The grid and solver order is (x, y, v, θ). Set vMin = 0.125 in both the grid and dynamics, vMax = wMax = 1, aMax = 1.25, uMode = max. Keep the 385 × 385 × 11 × 36 grid, periodic θ, BRT horizon 1.6 model units (3.2 s), linear encoding, α = 20 and low accuracy. The tighter speed spacing puts the CFL bound near 0.00799878. The config uses 0.0064 to pass validation and divide the horizon exactly. The ODP export selects its own integration steps.

## 1. Package on the Mac and transfer

Assume the SSH alias `mars-14` and existing remote `odp` Conda environment with optimized_dp and HeteroCL. The [packager](../nav_core/scripts/forward_v0.py) copies the local fast_brt and HJ_local_update Python sources, config and compute script. No remote checkout path is required. The local environment is `hj_nav`.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
export PYTHONPATH=.:../fast-brt
job=outputs/qbot_forward
python scripts/forward_v0.py --bundle "$job/v0-job.tar.gz"
scp "$job/v0-job.tar.gz" mars-14:qbot-forward-v0-job.tar.gz
ssh mars-14
```

## 2. Compute in the remote shell

The [job](../nav_core/scripts/compute_forward_v0.sh) checks the normalized dynamics, runs the solver and writes SHA-256. Use a fresh directory. Existing results are protected. Wait for the checksum to say OK before leaving the remote shell.

```bash
conda activate odp
mkdir -p "$HOME/qbot-forward-v0"
cd "$HOME/qbot-forward-v0"
tar -xzf "$HOME/qbot-forward-v0-job.tar.gz"
bash compute_forward_v0.sh
sha256sum -c v0_dubins_4d_forward_linear_alpha20_low.npz.sha256
exit
```

The underlying export command is shown for reference. Run the job above only once. This manual alternative runs inside the extracted remote directory with `odp` activated.

```bash
export HJ_LOCAL_UPDATE_PATH="$PWD/HJ_local_update"
python -m fast_brt export-v0 --config "$PWD/v0_dubins_4d_forward.json" \
  --solver odp --alpha 20 --encoding linear --accuracy low \
  --out "$PWD/v0_dubins_4d_forward_linear_alpha20_low.npz"
sha256sum v0_dubins_4d_forward_linear_alpha20_low.npz > v0_dubins_4d_forward_linear_alpha20_low.npz.sha256
```

## 3. Download and install on the Mac

The installer checks the transferred bytes against SHA-256, then verifies the grid, dynamics, solver, horizon, encoding, finite values and filter construction. It will not replace a file at the destination. If already installed, use only `--verify`. The table belongs at `fast-brt/results/v0/v0_dubins_4d_forward_linear_alpha20_low.npz`. This file is separate from the reversible release asset.

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
source /opt/miniconda3/etc/profile.d/conda.sh
conda activate hj_nav
export PYTHONPATH=.:../fast-brt
unset ROBOT_SIM_V0
job=outputs/qbot_forward
table=v0_dubins_4d_forward_linear_alpha20_low.npz
mkdir -p "$job"
scp "mars-14:qbot-forward-v0/$table" "mars-14:qbot-forward-v0/$table.sha256" "$job/"
python scripts/forward_v0.py --install "$job"
python scripts/forward_v0.py --verify
```

## 4. Local smoke tests

```bash
python scripts/run_sim.py --robot qbot_forward --x0 -1.2 0 0 0.1 --goal 1.2 -1.2 \
  --nominal mppi --filter none --t-max 30 --out outputs/qbot_forward/m0.png
python scripts/run_sim.py --robot qbot_forward --x0 -1.2 0 0 0.1 --goal 1.2 -1.2 \
  --nominal mppi --filter hj_cbf --unknown occupied --primitive-extension \
  --t-max 30 --out outputs/qbot_forward/m4_smoke.png
```

The 224 MiB table from mars-14 passed SHA-256, metadata and profile checks locally. ODP used 201 steps in 147.795 s. The M0 smoke test reached the goal in 6.37 s with 76 mm minimum sampled clearance. M4 reached it in 11.04 s with 119 mm minimum sampled clearance and 23 interventions. These single runs validate loading. See the [full forward benchmark](40_forward_benchmark.md) for the updated window sizing, paired scenarios and M5 results. The [earlier 23-pair pilot](37_replication.md) remains separate.
