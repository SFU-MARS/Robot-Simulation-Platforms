<a id="p0"></a>
# P0 · Which GPU schedule is faster on the same active nodes?

2026-12-27 · mars-13 · [Experiment 04.2](../../../../../docs/04.2_experimenta_1.2.md#next) · [中文](README.zh.md)

**Result**　Use spatial as the next speed baseline for Previous. It beats resident gather in all 11 additions, with a **1.18×** median paired speedup. The two QBot cases still need about 314 and 347 ms, exceeding the 100 ms scan period. This measures field computation and retrieval only. The feedback runs in §8 predate these kernels.

**Common inputs**　Use §3’s A1.2 grid, binary64, global CFL, boundaries and full $F$. Start each session from $\ell$, then clamp its own predecessor to the next $\ell$ and reset boundaries. Start dense, switching to sparse when less than 50% changed in the preceding sweep. Flags use exact differences. The $10^{-11}$ threshold stops entire sweeps only. Timing excludes nine exact reuses. Finally force a solve on the first geometry from the last field to test deletion.

**Why skipping is valid**　Within one solve, if a node and every stencil input were unchanged in the previous sweep, reevaluation returns the same value. The dependency includes the node itself, so both Jacobi buffers already agree there and its write can be omitted. Every geometry change restarts with a full sweep, including the effects of updated boundaries. Dependencies can propagate arbitrarily far without a radius cutoff.

| GPU schedule | Work per sweep |
|---|---|
| gather | Gather change flags per state and copy the center value even for skipped states. |
| compact | Use 30 heading bits per $(x,y,v)$, build a global list of nonempty tiles, then launch an update kernel. |
| fused | Use a warp ballot to enumerate nonempty heading tiles without a separate global list. |
| spatial | Transpose to XY planes at fixed speed and heading. One warp covers 32 consecutive spatial positions. Shift words and combine adjacent plane masks. Both transposes are timed. |
| grouped | Use spatial with eight warps reducing statistics within a block before updating global counters. |

Warm up once and replay each case independently five times. Rotate order per geometry so each schedule occupies every position once. Take the median per geometry and then the median across additions in each case. Times in ms include upload, clamping, device checks, synchronization, transposes and download. Session creation, data loading, independent CPU checks, sensing, publication and control are excluded. These timings are not directly comparable to solver-only times in §6.

| Additions | N | gather | compact | fused | spatial | grouped |
|---|---:|---:|---:|---:|---:|---:|
| Burger A09 | 3 | 10.18 | 12.72 | 11.83 | 9.89 | 9.88 |
| Burger A15 | 4 | 38.85 | 44.34 | 36.84 | 30.88 | 32.33 |
| QBot A04 | 2 | 368.60 | 410.02 | 343.37 | 313.91 | 333.71 |
| QBot A15 | 2 | 407.30 | 452.24 | 381.59 | 347.24 | 375.57 |

Global compact loses to gather on all 11 additions. Fused wins eight. Grouped nearly ties spatial on Burger A09 and loses to it in the three larger cases. Every schedule has identical per-sweep evaluations, changes and sparse flags. The table compares the cost of executing the same numerical work.

| Case | Session setup, spatial | First solve, gather / spatial | Deletion, gather / spatial |
|---|---:|---:|---:|
| Burger A09 | 0.8 | 11.9 / 11.7 | 11.5 / 11.2 |
| Burger A15 | 1.6 | 52.5 / 42.5 | 42.2 / 34.1 |
| QBot A04 | 5.2 | 488.4 / 432.7 | 396.8 / 345.8 |
| QBot A15 | 5.0 | 554.4 / 493.0 | 416.9 / 354.4 |

## Why does skipping 58.6% of node evaluations yield only 1.23×?

A second experiment fixes spatial layout and rotates three configurations after a separate warm-up. Threshold 0 forces dense. With 50% and 100%, all 11 additions go sparse after their first sweep. Across 5,888 sweeps both sparse settings perform the same number of evaluations. Dense requires 14.008 billion evaluations. Sparse evaluates 5.805 billion, of which 2.866 billion change value. **1.23× compares dense and sparse on the same layout. 1.18× compares two sparse schedules. The ratios cannot be multiplied.**

| Case | Dense (ms) | 50% (ms) | 100% (ms) | Evaluations / dense | Nonempty warps / dense |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 10.71 | 9.32 | 9.31 | 39.7% | 82.0% |
| Burger A15 | 38.39 | 30.29 | 30.33 | 42.5% | 72.2% |
| QBot A04 | 406.53 | 327.22 | 332.17 | 39.1% | 78.3% |
| QBot A15 | 449.18 | 365.92 | 370.79 | 43.4% | 78.4% |

![GPU work and wall time](frontier.png)

- **Lane use**　A separately instrumented kernel finds that 78.0% of the dense nonempty warps still have work. Within them only 51.9% of the 32 lanes evaluate a state on average. Mask loads, reductions and synchronization remain. This explains part of the cost without attributing the entire timing difference to lane use.
- **Memory estimate**　Counting only an 8-byte center read and an 8-byte output write gives about 224.13 GB for gather and 92.88 GB for spatial over 11 additions. Spatial also transposes twice. Neighbors, flags, cache and actual transactions are excluded. Hardware counters require administrator access, so these are logical byte estimates only.
- **Timing breakdown**　On QBot A04, spatial takes 2.01 ms for upload and preparation, 307.70 ms to solve, 1.79 ms for device audit and 2.38 ms for download. In a separate CUDA event run, cumulative sweep preparation is 2.63 ms and update intervals total 309.40 ms. Host waits reading statistics total 315.43 ms and overlap GPU execution. Do not add them. Components use separate medians and instrumentation affects timings. The solve alone still exceeds 100 ms.

**Acceptance**　Four starts, 11 additions and four deletions match the separate dense schedule bitwise at the same seed and tolerance. Against archived M0, maximum error is below $5.66\times10^{-10}$, CPU full residual below $9.74\times10^{-12}$ and reference bracket width below $8.31\times10^{-11}$. Boundary, cap and both sign conventions show zero discrepancies. Decisions match M0 at 24 events and 960 stress probes. The dense comparison shares stencil arithmetic, with an independent CPU residual. This validates Previous numerically without establishing M5’s strict certificate.

## Next priorities

Focus the next GPU experiment on QBot. Test whether regrouping sparse states can improve lane use after accounting for indexing and memory costs. Retain separate spatial, dense and M5 controls. Changing the 50% switch threshold alone did not reduce evaluations on these additions.

## Data and reproduction

[Summary](summary.json) · [Trials](frontier.json) · [Dense vs sparse](density.json) · [Active warps](warps.json)

See the [CUDA schedules](../../../../../fast-brt/fast_brt/a12_frontier.cu), [resident interface](../../../../../fast-brt/fast_brt/a12_frontier.py) and [paired runner](../../../a12_p0_compare.py). RTX 3080, CUDA 12.6, CPU 6. Raw logs are in `nav_core/outputs/a12-p0-TK2uqvp1/main/`. Each NPZ contains per-sweep evaluations, changes, sparse flags and separately instrumented timings. These commands read the prior M0 archive and create fresh outputs. Five standalone GPU tests ran without the ODP-dependent shared conftest. All 28 A1.2 tests also passed. Memcheck reported zero errors on two selected cases.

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
