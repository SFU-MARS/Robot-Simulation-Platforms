# 38 · Forward-only QBot 和 mars-14 的 V₀ 计算

[机器人 profile](../robots/qbot_forward.yaml) 使用已有的有界 Dubins4D 方程，速度下界为正。物理状态顺序为 (x, y, θ, v)，控制为 (a, ω)。速度限制在 [0.1, 0.8] m/s。减速到下界后仍继续向前，无法停车或倒车。|a| ≤ 0.5 m/s²，|ω| ≤ 0.5 rad/s，最小转弯半径为 0.20 m。LiDAR、footprint、world 和地图均与 QBot 一致。仿真省略第四个初始状态时使用最接近零的合法速度。

[求解配置](../robots/v0_dubins_4d_forward.json) 使用 1.6 m 长度单位、2 s 时间单位和 0.8 m/s 速度单位。网格及求解器顺序为 (x, y, v, θ)。网格下界和动力学参数都使用 vMin = 0.125，vMax = wMax = 1，aMax = 1.25，uMode = max。保留 385 × 385 × 11 × 36 网格、周期 θ、BRT horizon 1.6 个模型时间单位（3.2 s）、linear encoding、α = 20、low accuracy。速度网格变密后 CFL 上限约为 0.00799878。配置中的 0.0064 满足验证条件，且可以整除 horizon。ODP 导出时自行选取积分步长。

## 1. 在 Mac 打包和上传

假设 SSH 别名为 `mars-14`，远端已有装好 optimized_dp 和 HeteroCL 的 `odp` Conda 环境。[打包脚本](../nav_core/scripts/forward_v0.py) 会复制本地 fast_brt 和 HJ_local_update 的 Python 源码、配置与计算脚本，无需知道服务器上的仓库目录。本地使用 `hj_nav` 环境。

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

## 2. 在远端 shell 计算

[计算脚本](../nav_core/scripts/compute_forward_v0.sh) 检查归一化后的动力学，调用求解器并写出 SHA-256。使用新目录，已有结果不会被覆盖。看到校验结果为 OK 再退出服务器。

```bash
conda activate odp
mkdir -p "$HOME/qbot-forward-v0"
cd "$HOME/qbot-forward-v0"
tar -xzf "$HOME/qbot-forward-v0-job.tar.gz"
bash compute_forward_v0.sh
sha256sum -c v0_dubins_4d_forward_linear_alpha20_low.npz.sha256
exit
```

下面是实际的导出命令，便于核对。上面的脚本运行一次即可。如果选择手动导出，在远端解压目录中激活 `odp` 后执行以下命令。

```bash
export HJ_LOCAL_UPDATE_PATH="$PWD/HJ_local_update"
python -m fast_brt export-v0 --config "$PWD/v0_dubins_4d_forward.json" \
  --solver odp --alpha 20 --encoding linear --accuracy low \
  --out "$PWD/v0_dubins_4d_forward_linear_alpha20_low.npz"
sha256sum v0_dubins_4d_forward_linear_alpha20_low.npz > v0_dubins_4d_forward_linear_alpha20_low.npz.sha256
```

## 3. 回到 Mac 下载并安装

安装器先校验回传的 SHA-256，再核对网格、动力学、solver、horizon、encoding、数值有限性并构造 filter。不会覆盖目标文件，已安装时只需执行 `--verify`。新文件路径为 `fast-brt/results/v0/v0_dubins_4d_forward_linear_alpha20_low.npz`，与原可倒车版本的 release asset 分开。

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

## 4. 本地 smoke tests

```bash
python scripts/run_sim.py --robot qbot_forward --x0 -1.2 0 0 0.1 --goal 1.2 -1.2 \
  --nominal mppi --filter none --t-max 30 --out outputs/qbot_forward/m0.png
python scripts/run_sim.py --robot qbot_forward --x0 -1.2 0 0 0.1 --goal 1.2 -1.2 \
  --nominal mppi --filter hj_cbf --unknown occupied --primitive-extension \
  --t-max 30 --out outputs/qbot_forward/m4_smoke.png
```

mars-14 导出的 224 MiB 新表已在本地通过 SHA-256、metadata 和 profile 检查。ODP 用时 147.795 s，共 201 步。单例 smoke test 中，M0 在 6.37 s 到达，最小采样间隙 76 mm。M4 在 11.04 s 到达，最小采样间隙 119 mm，干预 23 次。单例用于验证加载。[完整 forward benchmark](40_forward_benchmark.md)记录了更新后的窗口设置、配对场景和 M5 结果。[之前的 23 组 pilot](37_replication.md) 单独统计。
