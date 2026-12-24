# 04 Experiment A1：Frozen detection 与 complete max/min verification

更新：2026-12-24。

**阶段结论：32/32 practical agreement，31/32 strict acceptance。** 所有 cases 都保留实际 cached $V_0$，并通过 max certificate；尚未严格通过的是 forward-only QBot A11。本文集中维护当前协议和证据，[03](03_local_update.md) 集中维护 operator 与证明。

- [研究问题与流程](#pipeline)
- [冻结的 problem contract](#contract)
- [Stopping 与验收](#acceptance)
- [当前结果](#results)
- [图片与 physical references](#figures)
- [复现](#reproduction)
- [调查历史与下一步](#history)

<a id="pipeline"></a>
## 1. 研究问题与流程

实际 detection → cached $V_0$ → reference-free initializer certificate → complete descending updates，能否匹配 **同一 represented geometry、grid、operator、terminal 和 boundary** 下的 numerical solution？

```text
Physical scene + full initial state
    → 一次 LiDAR scan → 当前 detection → detected C-space boundaries
    → inward rectangle placement → 冻结这份 geometry
    → actual cached V0 placement / length reuse → raw union
    → terminal cap + common XY boundary → U_c
    → max iteration → full supersolution certificate → B
    → complete min iteration → W

仅用于独立评估：
    同一 terminal ell → upper iteration；lower initial field → lower iteration
    → convergence / bracket checks → 与 W 比较
```

Method initializer 和 certificate 都不读取 reference values 或 reference-error masks。完整 solve 包含所有 represented rectangles 和 interior states；不使用 candidate-corner gate、restricted seeds、obstacle-interior freezing、active queue 或 online publication deadline。仍保留有限 computational domain；“complete”不是无限空间。

<a id="contract"></a>
## 2. 冻结的 problem contract

原始 scenario manifest 使用 seed 46，每种 dynamics 16 个 cases：12 个 L-shaped scenes，外加 wall、convex obstacle、corridor、separated endpoints 四个 negative controls。Physical feasibility 已 offline 检查。Initial state 包含 heading、QBot speed，goal 只用 position。生成方法见 [06](06_navigation_experiments.md)，全部 cases 见 [gallery](05_experiment_a1_gallery.md)。

| Setting | Burger | forward-only QBot |
|---|---|---|
| Dynamics | Constant speed 0.1 m/s；turn bound 1 rad/s | Speed 0.1–0.8 m/s；acceleration bound 0.5 m/s²；turn bound 0.5 rad/s |
| Footprint radius | 0.124 m | 0.285 m |
| LiDAR / occupancy spacing | 0.8 m / 0.02 m | 2 m / 0.04 m |
| Complete-update XY spacing | 0.01 m | 0.08 m |
| Heading / speed nodes | 30 / singleton | 30 / 11 |
| Arithmetic / CFL factor | float64 / 0.8 | float64 / 0.8 |
| XY domain | 归档的逐 case theory domain | 归档的逐 case theory domain |

当前 runner 将 frozen study 的 unknown policy 显式覆盖为 **free**，仅保留 detected obstacle faces。Occupancy 仍保留 UNKNOWN，图中仍可画 observed frontier。移除 frontier primitive 会改变 terminal 和 boundary values；method 与其 matched reference 始终共享同一份数值，跨 unknown policy 的两次 solve 则不是同一 terminal。

Initializer 使用实际 production `grid_min_value`，包含既有 interpolation、fallback 和 long-face collapse，不替换成重新计算的 single-face fields。`primitive_extension` / `window_extension` 这些 CBF margin surrogates 不混入 raw PDE values。XY boundary 固定为 detected terminal，heading periodic，speed 使用 constrained self-neighbors。部分 Burger initial positions 在 archived PDE domain 外，只在 scene panel 完整显示，不声称已得到这些起点的 updated value。

<a id="acceptance"></a>
## 3. Stopping 与验收

Method 使用 [certified max/min construction](03_local_update.md#certificate)。Max 必须通过完整 outward-rounded check：**positive residual=0、violating nodes=0**。这个条件没有放松。

| Check | 冻结的 strict setting |
|---|---|
| Method descending stopping tolerance | $10^{-11}$ |
| Independent upper/lower reference tolerance | $10^{-12}$ |
| 每次 solve 最大 sweeps | 30,000；failure guard，不是 realtime deadline |
| Accepted full-$F$ residual | ≤ $10^{-10}$ |
| Reference bracket 与 final max discrepancy | ≤ $10^{-8}$ |
| 额外 bound check | $\max(J_{\rm lower}-B,0)\leq10^{-12}$ |

实现同时保留每个 solve 的 convergence flags。耗尽 budget 而未通过检查不算 strict convergence；准确的条件组合见 [runner](../nav_core/benchmarks/a_detection_certificate.py) 和 case JSON。

Stage closure 采用额外的 **post-hoc practical agreement**：model-value units 下 max discrepancy ≤ $10^{-3}$、零 sign disagreement、max certificate 通过。这是观察本轮结果后确定的独立汇总指标；原 strict `passed` 标志不改。

对 full interior mask $\mathcal I$：

$$
N_{\rm miss}=\#\{j\in\mathcal I:W_j\geq0,\ J_{{\rm ref},j}<0\},
\qquad
N_{\rm extra}=\#\{j\in\mathcal I:W_j<0,\ J_{{\rm ref},j}\geq0\}.
$$

这是 **离散 state samples 的符号不一致数量**，不是 collision counts，也不是几何面积。Reference 是当前 terminal-start numerical iterate；未收敛时不能称为 fixed $J_h$。小 residual、小 iterate difference、零符号差异和窄 upper/lower bracket 是不同的观测。

<a id="results"></a>
## 4. 当前结果

<!-- DETECTION_FREE_RESULTS_START -->
**进度：32/32 已完成，31 个通过 solver 验收，0 个待完成。** Practical agreement：32/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。 A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。 未通过（不能声称收敛）：qbot_forward_A11.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

统计全部 interior state samples，使用相同 detected rectangles / grid / operator / terminal / boundary。Physical diagnostics 不计入 solver 验收。

32/32 geometry/scan replays 已审计；独立 numpy query 最大差异 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).

[32-case gallery](05_experiment_a1_gallery.md) · [All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)
<!-- DETECTION_FREE_RESULTS_END -->

### A11：Practical agreement，但尚未 strict convergence

Forward-only QBot A11 的 max certificate 在 927 sweeps 后通过。Method 和 upper reference 都用完 30,000 descending sweeps；3,104,970 个 interior state samples 上：

| Metric | Value |
|---|---:|
| 最大 method / upper-iterate difference | $4.51056\times10^{-4}$ |
| Mean difference magnitude | $1.54262\times10^{-5}$ |
| Miss / extra | 0 / 0 |
| Method / upper full-$F$ residual | $9.51257\times10^{-6}$ / $9.52786\times10^{-6}$ |
| Upper/lower reference bracket | 0.754608 |

因此 practical criterion 通过，但 discrepancy 不是到 fixed $J_h$ 的误差界。定理仍要求 certified initialization 和完整极限迭代；这次有限计算没有证明该 case 已 strict completion。

A11 记录的 whole-case time 约 53.2 分钟，包含 certification、method 和 references。QBot A14 / A16 分别约 15.9 / 27.3 分钟。这些是多 cases 并发下的完整 offline 时间，不是 online latency，也不是独立配对 speedup；分阶段数据见 [published summary](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json)。

<a id="figures"></a>
## 5. 图片与 physical references

[32-case gallery](05_experiment_a1_gallery.md) 保留四图布局和逐 case 大图链接：

| Panel | 含义 |
|---|---|
| A | Physical scene 与完整 initial state；虚线框选择 Detail view |
| B | Physical C-space boundary、detected C-space boundary 与 placed rectangles |
| C | Terminal-capped actual cached union |
| D | Complete max/min result |

Orange 是 detected boundaries，purple 是 method zero contour，gray 是不进入默认 BRT 的 observed frontier。B–D 使用相同 world coordinates 和 scale，heading/speed 为图中标注的 nearest grid nodes。若显示 teal/blue physical-reference overlay，它是独立诊断；same-geometry 数值一致性要看指标，不能仅凭是否覆盖该 overlay 判断。

![Burger A09 当前 complete update](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

![Forward-only QBot A04 当前 complete update](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png)

Physical reference 使用完整 physical obstacles 和 footprint clearance，geometry、terminal encoding 和 boundary values 都不同。未通过独立 convergence/bracket 的 overlay 不绘制；通过也不代表 continuum accuracy。A16 的独立 safe straight-trajectory witness 发现 coarse grid 的 false-unsafe region；XY refinement 减少了它，但未清除所有 discrepancy。准确的 witness 和 pilot 见 [45](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。

主 runner 现在完成 method / matched references 就保存，不再等待 stationary physical PDE。独立 finite-horizon physical diagnostics 使用 [physical_reference.yaml](../nav_core/benchmarks/physical_reference.yaml)，horizon 与 stationary target 不同。Geometry coverage、physical-BRT accuracy 不能混进 solver-consistency pass count。

<a id="reproduction"></a>
## 6. 复现与保留的 artifacts

JSON/PNG evidence 已跟踪；大型 NPZ fields 和 running checkpoints 被忽略。因此 fresh clone 可以读结果，但不包含全部重画/续算所需数组。重算请用 **新的 `outputs/` directory**，不要删除 strict failure records 或放松 provenance checks 来强行续算。以下命令使用本机 `/opt/miniconda3/envs/hj_nav` 和所示 repo 路径；其他机器替换为其兼容 Python 与 checkout 路径。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python

# Fetch the configured cached V0 assets if absent.
$PY scripts/fetch_v0.py
$PY scripts/forward_v0.py --verify

# Small fresh run; never overwrite archived case records.
$PY -m benchmarks.a_detection_certificate --unknown free --workers 1 \
  --cases burger_A09 qbot_forward_A04 --out outputs/a1_detection_review
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_detection_review
$PY -m benchmarks.a_detection_audit --allow-partial --out outputs/a1_detection_review

# All 32 cases, fresh output directory.
$PY -m benchmarks.a_detection_certificate --unknown free --workers 2 \
  --out outputs/a1_detection_full
$PY -m benchmarks.plot_a_detection_certificate --out outputs/a1_detection_full
$PY -m benchmarks.a_detection_audit --out outputs/a1_detection_full

# Separate historical-policy comparison, with separate output.
$PY -m benchmarks.a_detection_certificate --unknown occupied --workers 2 \
  --out outputs/a1_detection_occupied_review

```

如果 forward-only asset verify 失败，按 [asset reference](07_reproduction_and_deployment.md#forward-v0) 单独安装。Physical diagnostics 的命令与输入依赖保留在 [Git 历史版本](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md)。现有 `a_physical_reference` script 使用固定的 tracked output directory，没有 `--out` 参数；它不属于 fresh primary A1 run。

Completed cases 仅在 settings/source/assets/baselines 相容、所需 arrays 存在时 resume。Source archives 只允许已经记录的 runner-only pipeline split，不允许任意 scientific changes。Plotting 需要 NPZ slices；geometry audit 也需要 cached V0 assets。

`benchmarks.a_detection_publish` 更新已跟踪 baseline 的 generated documentation blocks，不是任意 `--out` 的通用 publisher。其完整 CLI 还会 audit/resume baseline，需要对应本地 arrays。Fresh run 不会自动覆盖已发布 baseline evidence。

| Evidence | Location |
|---|---|
| 当前 free-policy records | [a1_detection_free](../nav_core/benchmarks/results/experiment_a/a1_detection_free) |
| 独立 scan/geometry/query audit | [geometry_parity.json](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json) |
| Ideal-geometry max/min controls | [a1_initializer_certificate](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate) |
| 历史 occupied-policy records | [a1_detection_certificate](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate) |
| Physical finite-horizon pilot | [a1_physical_finite](../nav_core/benchmarks/results/experiment_a/a1_physical_finite) |

<a id="history"></a>
## 7. 调查历史与下一步

[完整调查归档](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md) 保留原 section numbers 下的图片、numerical controls、proofs 和 commands：

| 历史章节 | 目的 / 结论 |
|---|---|
| T0–T2，§§1–9.1 | 建立共同 monotone operator、compatible initializer 和 active-set controls |
| §9.2–9.5 | 暴露 actual-cache ordering violations；隔离 length/rotation/grid 与 speed boundary |
| §9.6–9.7 | Primitive-aligned actual-V0 continuation；验证 diagnostic ordering correction 后的 convergence |
| §9.8 | Reference-free cold envelope 与 warm upward supersolution certificate |
| §9.9 | Ideal placed rectangles + actual cache + complete max/min：32 strict passes |
| §9.10–9.12 | 接入 frozen detection、比较 unknown policy、拆分 physical diagnostics |

Ideal geometry 的 32/32 strict 与当前 detection 的 31/32 strict 不混并。历史 occupied batch 已停止：26/32 complete、16 strict passes、10 strict failures、6 unfinished，不是正在等待的新一轮计算。

当前证据支持 matched discrete pipeline 的 practical stage closure。下一步逐项恢复 sparse execution、finite-window coverage/boundary、geometry revisions、publication timing，然后重跑 A2、冻结 B。现有结果不认证任意 physical geometry coverage、continuous-time safety 或 realtime operation。
