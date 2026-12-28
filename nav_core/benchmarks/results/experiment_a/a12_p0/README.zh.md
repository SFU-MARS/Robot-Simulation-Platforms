<a id="p0"></a>
# P0 · 相同的更新节点，哪种 GPU 调度更快？

2026-12-27 · mars-13 · [04.2 实验报告](../../../../../docs_zh/04.2_experimenta_1.2.md#next) · [English](README.md)

**结论**　保留 spatial 作为下一轮 Previous 的速度基准。固定网格的 11 次新增中，它每次都比同一 GPU 常驻条件下的 gather 快，逐次加速比中位数为 **1.18×**。QBot 两例仍需 314 和 347 ms 左右，尚未达到 100 ms scan 周期。这里仅测量求解和取回场，§8 的闭环结果没有用新 kernel 重跑。

**共同输入**　沿用 §3 的 A1.2 固定网格、binary64、global CFL、边界和 full $F$。首帧从 $\ell$ 启动，后续每个 session 将自己的上一帧裁剪到新 $\ell$，重设边界。首轮 dense，上一轮改变比例低于 50% 时切到 sparse。用逐值变化标记调度，$10^{-11}$ 只用于全轮停止。9 次完全复用没有进入计时。最后从末帧回到首帧几何，强制重算以测试删除。

**为什么可以跳过节点**　同一次求解内，若某节点及其所有 stencil 输入上一轮都没有变化，本轮重复计算将得到原值。由于自身也在依赖中，两个 Jacobi buffer 在该位置已相等，可以省去写回。每次换图后首轮重新计算所有内部节点，避免遗漏边界变化。这里沿依赖传播到任意距离，没有设置空间截断半径。

| GPU 调度 | 每轮做什么 |
|---|---|
| gather | 每个状态查询输入变化标记，未激活的状态也复制中心值到下一份 buffer。 |
| compact | 每个 $(x,y,v)$ 用 30 个 bit 表示 heading，先生成非空 tile 列表，再启动更新 kernel。 |
| fused | 在 warp 内用 ballot 枚举非空 heading tile，合并列表构造和求解。 |
| spatial | 转置为固定速度和朝向的 XY 平面，每个 warp 覆盖连续 32 个空间位置。用移位和相邻平面掩码合并依赖。包含前后转置成本。 |
| grouped | 沿用 spatial，8 个 warp 先在 block 内合并统计量，再更新全局计数器。 |

每个场景预热一次，再独立重放 5 次。对每份几何轮换顺序，使每个方法各占一次第 1 至 5 位。表中先取每份几何的中位数，再取同一场景各次新增的中位数。单位 ms。计入上传、裁剪、设备检查、同步、转置和下载，排除 session 建立、数据加载、计时外的 CPU 复核、感知、发布和控制。双方均使用相同检查，不能用 §6 的纯求解时间直接相除。

| Additions | N | gather | compact | fused | spatial | grouped |
|---|---:|---:|---:|---:|---:|---:|
| Burger A09 | 3 | 10.18 | 12.72 | 11.83 | 9.89 | 9.88 |
| Burger A15 | 4 | 38.85 | 44.34 | 36.84 | 30.88 | 32.33 |
| QBot A04 | 2 | 368.60 | 410.02 | 343.37 | 313.91 | 333.71 |
| QBot A15 | 2 | 407.30 | 452.24 | 381.59 | 347.24 | 375.57 |

单独构造全局列表的 compact 在 11 次新增里都慢于 gather。fused 在 8 次更新中更快。grouped 在最小的 Burger A09 与 spatial 接近，较大的三例均慢于 spatial。各方法每轮的求值数、改变数和 sparse 标记完全一致，所以这张表反映的是执行相同数值工作的成本差异。

| Case | Session setup, spatial | First solve, gather / spatial | Deletion, gather / spatial |
|---|---:|---:|---:|
| Burger A09 | 0.8 | 11.9 / 11.7 | 11.5 / 11.2 |
| Burger A15 | 1.6 | 52.5 / 42.5 | 42.2 / 34.1 |
| QBot A04 | 5.2 | 488.4 / 432.7 | 396.8 / 345.8 |
| QBot A15 | 5.0 | 554.4 / 493.0 | 416.9 / 354.4 |

## 少算 58.6% 的节点，为什么只快了 1.23 倍？

第二组配对实验固定 spatial 布局，独立预热后轮换三次。阈值 0 强制 dense，50% 和 100% 都在 11 次新增的首轮后进入 sparse。共 5,888 轮，后两组的求值数完全相同。全量计算需要 140.08 亿次求值，实际求值 58.05 亿次，其中 28.66 亿次改变了值。**1.23× 比较同一布局的 dense 和 sparse，1.18× 比较不同布局的 sparse，二者不能相乘。**

| Case | Dense (ms) | 50% (ms) | 100% (ms) | Evaluations / dense | Nonempty warps / dense |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 10.71 | 9.32 | 9.31 | 39.7% | 82.0% |
| Burger A15 | 38.39 | 30.29 | 30.33 | 42.5% | 72.2% |
| QBot A04 | 406.53 | 327.22 | 332.17 | 39.1% | 78.3% |
| QBot A15 | 449.18 | 365.92 | 370.79 | 43.4% | 78.4% |

![GPU work and wall time](frontier.png)

- **线程利用**　另编译只计数的 kernel。11 次新增中，仍有 78.0% 的原非空 warp 至少有一个状态要求值。这些 warp 的 32 个 lane 平均只用到 51.9%。还需读取标记、归约与同步。该计数解释了部分开销，并未把全部时间差归因于 warp 利用率。
- **访存估算**　只计算中心值读取与结果写回，每次各 8 bytes。11 次新增的 gather 约 224.13 GB，spatial 约 92.88 GB，后者另有两次转置。这里未计邻居、标记、缓存和实际内存事务。硬件计数器限管理员使用，不能把这两个数当作 DRAM 实测值。
- **时间分解**　以 QBot A04 的 spatial 为例，主实验上传与准备 2.01 ms，求解 307.70 ms，设备复核 1.79 ms，下载 2.38 ms。另一次带 CUDA events 的诊断中，逐轮准备累计 2.63 ms，更新 kernel 区间累计 309.40 ms，主机同步读统计的时间累计 315.43 ms。主机等待包含 GPU 执行，不能把两者相加。各项单独取中位数，插桩也改变耗时。即便省去上传和下载，计算仍超过 100 ms。

**验收**　4 个首帧、11 次新增、4 个删除对照均与同初值、同停止准则的独立 dense 调度逐位相同。相对归档 M0 的最大绝对误差低于 $5.66\times10^{-10}$，CPU full residual 低于 $9.74\times10^{-12}$，上下参考差小于 $8.31\times10^{-11}$。边界、cap 和两种符号口径均零差异。24 个事件与 960 个压力点决策均匹配 M0。dense 对照共享 stencil 算术，CPU 独立复算 residual。这里验收的是 Previous 的数值解，没有把它升级为 M5 的严格证书。

## 后续优先级

下一次 GPU 实验聚焦 QBot。优先测量能否把稀疏状态组织成利用率更高的 warp，并分别统计新增的索引和访存成本。保留 spatial、dense 和 M5 各自的对照。仅调节 50% 切换阈值在这组新增事件上没有减少求值量。

## 数据和复现

[Summary](summary.json) · [Trials](frontier.json) · [Dense vs sparse](density.json) · [Active warps](warps.json)

代码见 [CUDA 调度](../../../../../fast-brt/fast_brt/a12_frontier.cu)、[常驻场接口](../../../../../fast-brt/fast_brt/a12_frontier.py)和[配对实验](../../../a12_p0_compare.py)。使用 RTX 3080、CUDA 12.6、CPU 6。原始记录在 `nav_core/outputs/a12-p0-TK2uqvp1/main/`，每份 NPZ 包含逐轮求值数、改变数、稀疏标记和独立插桩时间。旧 M0 归档只读。以下命令使用新的目录。5 个独立 GPU 测试跳过依赖 ODP 的公共 conftest，另有 28 个 A1.2 测试通过。Memcheck 抽检 2 例，报告 0 个错误。

```bash
source /srv/legobrt/setup.bash personal
cd "$LEGOBRT_ROOT/nav_core" || exit 1
export PYTHONPATH="$PWD:$LEGOBRT_ROOT/fast-brt" NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
W="$PWD/outputs/a12-m0m4-HdLoF4vc"
Z=$(mktemp -d "$PWD/outputs/a12-p0-XXXXXXXX") || exit 1
export NUMBA_CACHE_DIR="$Z/jit" MPLCONFIGDIR="$Z/mpl" MPLBACKEND=Agg
python ../fast-brt/benchmarks/a12_frontier.py --out "$Z/gpu3" || exit 1
export A12_FRONTIER_LIB="$Z/gpu3/frontier.so" M04_CUDA="$W/gpu/full.so"
taskset -c 6 python -m benchmarks.a12_p0_compare --run "$W" --library "$A12_FRONTIER_LIB" --out "$Z/main" || exit 1
taskset -c 6 python -m benchmarks.a12_p0_density --run "$W" --library "$A12_FRONTIER_LIB" --main "$Z/main" --out "$Z/density.json" || exit 1
python ../fast-brt/benchmarks/a12_warp_probe.py --src "$Z/gpu3" --out "$Z/probe" || exit 1
taskset -c 6 python -m benchmarks.a12_p0_warps --run "$W" --library "$Z/probe/probe.so" --main "$Z/main" --out "$Z/warps.json" || exit 1
python -m benchmarks.a12_p0_report --work "$Z" --out "$Z/report" || exit 1
python -m pytest --noconftest -q ../fast-brt/tests/test_a12_frontier.py || exit 1
python -m pytest -q tests/test_a12_*.py || exit 1
/usr/local/cuda/bin/compute-sanitizer --tool memcheck --error-exitcode 95 python -m pytest -q --noconftest ../fast-brt/tests/test_a12_frontier.py -k 'limits or 11-35'
```
