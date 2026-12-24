# 04 Experiment A1：Primitive reuse 与 certified complete-update theory validation

更新：2026-12-24。

<!-- A1_THEORY_STATUS_START -->
**A1 — 理论流程的严格数值验证：32/32 strict passes。** 冻结 ideal represented geometry → 实际 cached V₀ 的 length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h。数学证明见 [03](03_local_update.md)，实验不替代证明，也不直接证明 physical coverage。[A1 协议与结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- A1_THEORY_STATUS_END -->

**A1 主实验不使用 LiDAR detection。** 它验证给定 represented geometry 的求解流程。加入真实 detection 后的测试保留为 [后续 detection / geometry-coverage validation](experiment_a1_1_detection.md#detection-followup)，其失败、A11 未严格收敛以及 physical counterexamples 不删除，也不计入主 A1 的 32/32。

- [研究问题与流程](#pipeline)
- [固定 problem contract](#contract)
- [Stopping 与严格验收](#acceptance)
- [A1 主结果](#results)
- [后续 detection 与 physical coverage](experiment_a1_1_detection.md#detection-followup)
- [复现](#reproduction)
- [调查历史](#history)

<a id="experiment-stages"></a>
## 实验路线：A1 → A1.1 → A1.2 → A2

| 阶段 | 改变什么 | 验证目标与当前状态 |
|---|---|---|
| A1 | Ideal represented geometry；actual cached V₀ → max certificate → complete min | 核心理论流程的严格数值验证；32/32 strict passes |
| A1.1 | 加入实际 LiDAR detection，冻结得到的 geometry；继续完整 max/min | 分开验证 matched solver 与 physical geometry coverage；已有结果和 A01/A09 反例，coverage 尚未通过 |
| A1.2 | 逐项接回 sparse/batched execution、local windows、geometry revisions、asynchronous publication 和实时预算 | 与 complete baseline 配对；已有 sparse execution 对照，不等于 online 阶段已走通 |
| A2 | 上述流程走通后，general online navigation tests | 每 dynamics 120 feasible pairs、3 maps，配对 M0/M4/M5；新 baseline 尚未运行 |

`length reuse` 统一指 **对应长度的 value shift + placement 坐标转换**，不是空间或 dynamics 的等比例缩放。A1.2 可以继续独立 profiling，但在 A1.1 coverage 尚未通过时不能把它当作完整 online 方法验收。旧文档/records 中的 A2（targeted closed-loop）和 B（general navigation）保留为 **legacy A2 / legacy B**；不重命名 artifact paths、旧配置或历史成绩，也不计入新 A2。


<a id="pipeline"></a>
## 1. 研究问题与流程

固定 ideal faces placement 得到的 **represented rectangles**，验证实际 cached $V_0$ 能否经过 certified initializer construction 与完整迭代，得到该问题的 discrete $J_h$。

```text
固定 ideal represented rectangles、grid、terminal ell、operator 与 boundary
    → 实际 cached V0 的 length/pose reuse
    → primitive union U_raw
    → terminal cap + prescribed XY boundary → U_c
    → max iteration → full supersolution certificate → B
    → complete min iteration → W
    → 匹配同一 represented geometry 的 discrete J_h

独立 evaluator（不供给 method initializer）：
    terminal ell → upper iteration
    constant lower field + prescribed boundary → lower iteration
    → residual / upper-lower bracket / W-reference comparison
```

这里的 $V_0$ 始终是实际 offline canonical primitive，**不是**重新计算的 single-face field。Method 和 max certificate 不读取 reference values。A1 不包含 detection、candidate-corner gate、restricted active seeds、online spatial windows 或实时 deadline；complete 表示更新固定有限 domain 的全部 interior nodes，不是无限空间。

**数学证明与实验各自负责什么：** [03](03_local_update.md#certificate) 给出所列 assumptions 下的 initializer bound 与 complete-update convergence 论证；A1 检查实现是否满足 certificate、是否在冻结 cases 上与独立离散 reference 一致。32 个数值实验不是对任意 geometry 的数学证明，也不声称是 continuous physical BRT 的精确解。

<a id="contract"></a>
## 2. 固定的 problem contract

沿用已有 seed-46 manifest：每种 dynamics 16 cases，12 个 L-shaped configurations，加 wall、convex obstacle、corridor、separated endpoints 四个 negative controls。使用 scenario 的 ideal C-space faces，经实际 inward placement 得到 rectangles，冻结这份 geometry。**Ideal faces 不等于将完整 physical C-space obstacle 直接用作 terminal。**

| Setting | Burger | forward-only QBot |
|---|---|---|
| Dynamics | Constant speed 0.1 m/s；turn bound 1 rad/s | Speed 0.1–0.8 m/s；acceleration 0.5 m/s²；turn bound 0.5 rad/s |
| Complete-update XY spacing | 0.01 m | 0.08 m |
| Heading / speed nodes | 30 / singleton | 30 / 11 |
| Arithmetic / CFL factor | float64 / 0.8 | float64 / 0.8 |
| Geometry | 固定 ideal-face placed rectangles | 固定 ideal-face placed rectangles |
| Terminal | Rectangle encodings 的 pointwise min | 同左 |
| Boundary | 固定 prescribed XY values；periodic heading | 同左；constrained speed self-neighbors |
| Detection / unknown policy | 不属于主 A1 | 不属于主 A1 |

逐 case domain、actual V₀ asset hashes、source hashes 与 parameters 见 [原始 summary](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/summary.json)。Initializer 使用 production `grid_min_value`，保留记录中的 interpolation / fallback / long-face handling；CBF 的 `primitive_extension` / `window_extension` 不混入 raw PDE value。不同 represented geometry、terminal 或 boundary 对应不同 $J_h$。

<a id="acceptance"></a>
## 3. Stopping 与严格验收

Max stage 必须通过完整 outward-rounded supersolution check：**positive residual=0、violating nodes=0**，不采用 epsilon 放宽。

| Check | Frozen strict setting |
|---|---|
| Method min-iteration tolerance | $10^{-11}$ |
| Independent upper/lower reference tolerance | $10^{-12}$ |
| 每次 solve 最大 sweeps | 30,000，failure guard |
| Accepted method full-$F$ residual | ≤ $10^{-10}$ |
| Reference upper/lower bracket | ≤ $10^{-8}$ |
| Final full-interior max discrepancy | ≤ $10^{-8}$ |
| Lower-reference bound check | $\max(J_{\rm lower}-B,0)\leq10^{-12}$ |
| Convergence flags | Method、upper、lower 都必须通过 |

全部 interior states 另外记录符号不一致数量：

$$
N_{\rm miss}=\#\{j:W_j\geq0,\ J_{{\rm ref},j}<0\},\qquad
N_{\rm extra}=\#\{j:W_j<0,\ J_{{\rm ref},j}\geq0\}.
$$

这些是离散 state samples 数量，不是 navigation collision counts 或面积。主 A1 使用 strict checks，**不使用 detection follow-up 的 post-hoc $10^{-3}$ practical criterion**。精确条件以 [a_initializer_certificate.py](../nav_core/benchmarks/a_initializer_certificate.py) 和保存的 case records 为准。

<a id="results"></a>
## 4. A1 主结果：32/32 strict passes

| Dynamics | Strict passes | Max certificates | Max discrepancy | Max full-F residual | Max reference bracket | Miss / extra |
|---|---:|---:|---:|---:|---:|---:|
| Burger | 16/16 | 16/16 | 5.76e-11 | 8.27e-12 | 9.17e-12 | 0 / 0 |
| forward-only QBot | 16/16 | 16/16 | 3.59e-10 | 9.71e-12 | 7.68e-11 | 0 / 0 |


这是已存在的 ideal-geometry batch，重新明确其作为 A1 主实验的角色；没有重算、修改 tolerances、替换 asset 或把 detection 的失败改成成功。32 个 actual cached-union hashes 均匹配原记录。

[全部 32 case 图与读图方法](05_experiment_a1_gallery.md#theory-gallery)。图中 reference 是 **同一 rectangle target 的 discrete $J_h$**，不叠加另一个 physical-reference problem。

![A1 ideal geometry aggregate](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate/all_cases.png)

<a id="reproduction"></a>
## 5. 复现与保留的 artifacts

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

# Primary A1: fixed ideal represented geometry; no detection.
$PY -m benchmarks.a_initializer_certificate --workers 1 \
  --cases burger_A09 qbot_forward_A04 --out outputs/a1_theory_review
$PY -m benchmarks.a_initializer_certificate --workers 2 --out outputs/a1_theory_full

```

[A1 artifacts](../nav_core/benchmarks/results/experiment_a/a1_initializer_certificate) · [A1 图集](05_experiment_a1_gallery.md) · [A1.1 detection 命令与结果](experiment_a1_1_detection.md#reproduction)。

<a id="history"></a>
## 6. 调查历史与下一步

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

主 A1 在 ideal represented geometry 上通过 32/32 strict checks；detection follow-up 的 practical agreement 不解决 physical coverage。先定位 geometry coverage loss，再逐项恢复 sparse execution、finite-window coverage/boundary、geometry revisions、publication timing，然后冻结并运行新 A2 general online navigation。现有结果不认证任意 physical geometry coverage、continuous-time safety 或 realtime operation。
