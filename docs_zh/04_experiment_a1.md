# 04 Experiment A1：Primitive reuse 与 certified complete-update theory validation

更新：2026-12-24。

<!-- A1_THEORY_STATUS_START -->
**A1 — 理论流程的严格数值验证：32/32 strict passes。** 冻结 ideal represented geometry → 实际 cached V₀ 的 length/pose reuse → primitive union → strict max certificate → complete min update → matched discrete J_h。数学证明见 [03](03_local_update.md)，实验不替代证明，也不直接证明 physical coverage。[A1 协议与结果](04_experiment_a1.md) · [图集](05_experiment_a1_gallery.md)。
<!-- A1_THEORY_STATUS_END -->

**A1 主实验不使用 LiDAR detection。** 它验证给定 represented geometry 的求解流程。加入真实 detection 后的测试保留为 [后续 detection / geometry-coverage validation](#detection-followup)，其失败、A11 未严格收敛以及 physical counterexamples 不删除，也不计入主 A1 的 32/32。

- [研究问题与流程](#pipeline)
- [固定 problem contract](#contract)
- [Stopping 与严格验收](#acceptance)
- [A1 主结果](#results)
- [后续 detection 与 physical coverage](#detection-followup)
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

<a id="figures"></a>
## 5. A1.1：Detection / geometry-coverage validation

<a id="detection-followup"></a>

**以下内容属于加入 detection 后的独立验证，不是主 A1 的通过条件。** Pipeline：一次 LiDAR scan → 当前 detection → inward rectangles → 冻结 geometry → actual cached V₀ → max certificate → complete min update。使用 unknown=free；Burger/QBot sensor ranges 为 0.8/2 m，occupancy spacing 为 0.02/0.04 m。Matched solver agreement 与 physical coverage 分别验收。

### 5.0 保留的 frozen-detection 结果

<!-- DETECTION_FREE_RESULTS_START -->
**进度：32/32 已完成，31 个通过 solver 验收，0 个待完成。** Practical agreement：32/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。 A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。 未通过（不能声称收敛）：qbot_forward_A11.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

统计全部 interior state samples，使用相同 detected rectangles / grid / operator / terminal / boundary。Physical diagnostics 不计入 solver 验收。

32/32 geometry/scan replays 已审计；独立 numpy query 最大差异 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).

[32-case detection gallery](05_experiment_a1_gallery.md#detection-gallery) · [All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)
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



**2026-12-24 coverage audit：** 当前 Burger A01/A09 的 same-geometry miss/extra 均为零，但相对于 physical numerical reference，在 nearest initial heading/speed 的 collision-free XY slice 上仍分别有 **46 / 58** 个 miss；16 个 Burger cases 中 13 个有此类差异。因而本章的 practical agreement 是 solver-consistency 结论，不是 physical-scene coverage 已通过。见 [逐 case 统计与并排诊断图](05_experiment_a1_gallery.md#reference-scope-audit)。

[32-case detection gallery](05_experiment_a1_gallery.md#detection-gallery) 保留四图布局和逐 case 大图链接：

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

<a id="physical-reference-controls"></a>
### 5.1 Physical numerical reference 不等于真实 BRT：A01/A09 的进一步对照

**2026-12-24：已经找到 physical reference 的 false-unsafe counterexamples。** 因而 gallery 的蓝色-only samples 目前只能叫做 cross-problem numerical sign discrepancies，不能全部统计成我们方法的真实 unsafe misses。

#### 之前做过的 single-face 对照是什么？

原 T1 在 ideal placed rectangles 上，用同一 grid/operator 和共同 joint-terminal XY boundary，从每个 $\ell_i$ 开始求 $V_i=F_i^{N_i}(\ell_i)$，然后 $U=\min_iV_i$，再做完整 joint update。Burger 的单面 construction 是 62 sweeps，model horizon 约 2.002 s；它不是解析解，也没有要求单面 stationary convergence。T1 验证的是 rectangle-union problem 的 ordering 和完整迭代，不是 physical obstacle coverage。

即使换成**精确的** single-obstacle BRT，直接 union 也一般不能覆盖 joint BRT。相同控制问题下，若 $J$ 是 joint safety value，有

$$
J=\sup_u\min_i\inf_t\ell_i(x^u(t))
\;\leq\;\min_i\sup_u\inf_t\ell_i(x^u(t))=\min_iV_i.
$$

因此 $\{\min_iV_i<0\}\subseteq\{J<0\}$。分别能绕过每个 obstacle，不等于存在同一条 control trajectory 能同时绕过全部 obstacles；这正是需要 joint update 的原因。即使 joint update 精确，也仍需 represented geometry 覆盖 physical geometry、并有可接受的 numerical accuracy，才能将结论转移到 physical scene。

#### 本轮只替换 initializer，结果怎样？

冻结**当前 detection** 的 rectangles，重新用 T1 的同算子 single-face terminal-start construction 取 min，再完整迭代；没有更改 cached $V_0$ 或 production 配置。

| Case | Fresh single-face union → complete update，与 joint reference 的 full-state max difference | 与 cached 路径最终 XY slice 的 max difference | 相对 physical reference 的 physical-free miss |
|---|---:|---:|---:|
| Burger A01 | 6.07e-13 | 7.01e-11 | 46（与 cached 路径相同） |
| Burger A09 | 3.01e-12 | 5.74e-12 | 58（与 cached 路径相同） |

因此 A01/A09 当前这些 residual discrepancies 不能归因于“cached primitive 不够准，换成 direct single-face initializer 就好了”。这不是宣称 raw reuse 没有误差：raw initializer 的误差与 max certificate 仍然是独立问题。

#### 最关键的检查：蓝色点真的必然碰撞吗？

对每个 physical-free discrepancy state，搜索合法 constant-turn controls，$v=0.1$ m/s，$0.25\leq|\omega|\leq1$ rad/s。解析轨迹为完整圆，周期 $2\pi/|\omega|$，可无限重复。每圈采样 $N=2048$ 点，检查完整 physical scene（包括 room walls），并使用连续时间下界

$$
d_{\rm lower}=\min_k\bigl[d_{\rm obstacle}(p_k)-r_{\rm robot}\bigr]
-\frac{|v/\omega|\pi}{N}.
$$

Distance 为 1-Lipschitz，任意轨迹点到最近采样点的 arc length 不超过最后一项，因此 $d_{\rm lower}>0$ 证明整圈安全。另用 circle-to-oriented-box 的径向区间距离做了独立几何核查，所有报告的 positive witnesses 都通过。

| Case | Physical-free discrepancy states | 已找到可无限重复的安全圆轨迹 | 其中整圈位于 PDE domain 内 |
|---|---:|---:|---:|
| Burger A01 | 46 | 11 | 11 |
| Burger A09 | 58 | 23 | 20 |

两条代表 witness：

- A01：$(x,y)=(-0.305491,-0.310254)$ m，$\theta=60^\circ$，$\omega=-1$ rad/s。Reference 为 `-0.00459647`，但 continuous clearance lower bound 为 **12.773 mm**；独立 circle-to-box clearance 为 12.926 mm。
- A09：$(x,y)=(0.074232,0.312796)$ m，$\theta=-132^\circ$，$\omega=+1$ rad/s。Reference 为 `-0.00224761`，但 clearance lower bound 为 **24.058 mm**；独立 circle-to-box clearance 为 24.212 mm。

这两条圆轨迹都完全位于 PDE domain 内。因此不能用“逃离 domain”解释这些反例。它们针对静态、无 disturbance 的本项目 Burger dynamics；不是控制器一定能找到轨迹、能到达 goal 或硬件安全性的证明。未找到这种简单 witness 的另外 35/35 个 states，状态仍未判定，不能反过来称为必然 unsafe。

![Initializer / encoding controls and safe-circle counterexamples](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/controls.png)

#### Geometry、encoding 和 boundary 的控制实验

Same rectangles 从 linear encoding 换成 Euclidean signed distance，terminal 的 negative set 完全不变；native boundary 随 terminal 变化。随后把 linear rectangles、SDF rectangles 和 physical SDF 三者的 outer XY values 都固定为共同的 `min(ell_linear, ell_physical)`，分离 boundary 影响。全部 joint controls 都做 upper/lower solve 和 bracket 检查。

| Physical-free XY slice 检查 | A01 miss | A09 miss |
|---|---:|---:|
| 原 linear rectangle result vs 原 physical reference | 46 | 58 |
| SDF rectangle result vs 原 physical reference | 56 | 24 |
| 共同 boundary：linear rectangles vs SDF rectangles | 5 | 49 |
| 共同 boundary、SDF encoding：rectangles vs physical obstacles | 56 | 24 |

共同 boundary 前后，linear-rectangle result 的该 slice 符号差异为 0/0；physical reference 的差异为 A01 6 个、A09 0 个。因而这两个 cases 的现象不能主要归咎于 primitive initializer 或仅仅 outer boundary。**Finite-grid encoding sensitivity 和不同 geometry 都确实需要考虑，且 physical reference 自身存在 false-unsafe。** 上述行比较对象不同，数字不能相加作误差分解。SDF 在 A01/A09 的表现也不一致，不据此改默认 encoding。

Current stencil 用非负权重混合相邻 nodes；这保证 monotonicity，却不保证 continuous BRT 的 zero contour 准确。它在有限 spacing 下存在 numerical diffusion。继续把 residual 从 `1e-10` 降到 `1e-12` 只是更准确地求同一个 discrete problem，不会自动消除 spatial/angular discretization error。下一步应先验证 reference accuracy、再评价 physical coverage，不能以“让紫色覆盖所有蓝色”为唯一优化目标。

#### 固定 witness states 的 nested-grid refinement

固定 geometry、domain、terminal function、boundary function 与 query states；只加密 XY 或 theta。粗网格节点嵌套在细网格中，query 无需 interpolation。本检查只用完整圆轨迹位于 domain 内的 11/20 个已证安全 states。下表表示这些**相同的已证安全 states** 中，physical reference 仍给出负值的数量，不是重新选择的样本。

| XY spacing | Theta nodes / spacing | A01 false-unsafe / 11 | A09 false-unsafe / 20 |
|---|---|---:|---:|
| 1 cm | 30 / 12° | 11 | 20 |
| 1 cm | 60 / 6° | 5 | 9 |
| 0.5 cm | 30 / 12° | 10 | 18 |
| 0.5 cm | 60 / 6° | 4 | 8 |

新增 upper terminal-start solves 全部达到 `1e-12` residual criterion；本次 refinement 未重复 lower-bracket certification，也没有建立全局 accuracy bound。在这组固定 witnesses 上，theta refinement 的改善大于单独 XY refinement，支持 **angular/spatial discretization 是 reference false-unsafe 的来源之一**；加密后仍有反例，因此较细 reference 也不能叫 exact ground truth。这里加密的是本地 physical-reference grid，不是 offline primitive asset，不需要 mars-14 重算。

[Refinement A01](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A01_refinement.json) · [A09](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A09_refinement.json)。

[完整控制实验 A01](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A01.json) · [A09](../nav_core/benchmarks/results/experiment_a/a1_coverage_controls/burger_A09.json)。不改 production、不重算 primitive：

```bash
cd nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_coverage_controls
# 同位置、同 heading，无 interpolation；只检查整圈在 PDE domain 内的 witnesses。
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_coverage_controls --refine-only
```

<a id="odp-reference-controls"></a>
### 5.2 Independent optimized_dp control：16/16 完成（2026-12-24）

Burger A01/A09 的 16 个 sequential jobs 已在 mars-14 完成并回传，archive 与逐文件 checksum 均通过。主 target 直接来自完整 **physical obstacles + robot radius**，从 terminal 初始化，不使用 cached primitive。使用 `uMode=max`、无 disturbance、`minVWithV0`、periodic theta，以及 ODP native XY derivative boundary；它与原 fixed-Dirichlet stationary reference 的离散问题不同。ODP commit 和实际 source hashes 保存在 [comparison summary](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/summary.json)。

这是 **finite-horizon numerical BRT**，不是解析 ground truth，也不是 stationary M5 的直接误差验收。所有 horizon 都从原始 terminal 独立求解。图集与 legend 见 [05 ODP visualization](05_experiment_a1_gallery.md#odp-visualization)；原始 job 与回传命令见 [07 §1.2](07_reproduction_and_deployment.md#odp-physical-reference)。

**已证安全 states 的 false-unsafe 数量**（这些 states 有可无限重复的 collision-free 圆轨迹）：

| ODP setting | Burger A01：11 witnesses | Burger A09：23 witnesses |
|---|---:|---:|
| low, XY 10 mm, theta 12°, T=4 s | 10 | 23 |
| medium, XY 10 mm, theta 12°, T=4 s | 2 | 2 |
| medium, XY 10 mm, theta 6°, T=4 s | 0 | 1 |
| medium, XY 5 mm, theta 6°, T=4 s | 0 | 1 |
| 同上，T=2 s | 0 | 0 |
| 同上，T=8 s | 0 | 1 |
| 同上，T=4 s，padding 0.85 → 1.05 m | 0 | 1 |

这里是 `count(known_safe_witness AND V_ODP < 0)`，不是所有 states 的误判总数。A09 包含此前 3 个离开旧小窗口、但在完整 physical scene 内安全的 witnesses；因此分母是 23，不是上节 refinement 的 20。少量反例消失不能证明全域 accuracy。

**A09 剩余 witness #10**：`(x,y)=(0.144232,0.272796) m`、`theta=-132°`、`v=0.1 m/s`。保持 `omega=-1 rad/s` 的完整圆轨迹可安全重复；解析 circle-to-box distance 扣除 robot footprint 后最小 clearance 为 **0.163429 mm**，采样 + Lipschitz 下界仍为 **0.010044 mm > 0**。ODP fine/medium 的 `V(T=4)=-0.002733866`，`V(T=8)=-0.002725599`，因此该点仍是 numerical false-unsafe。Value 是 model value，不是边界位移；不能把 `-0.00273` 直接当作米。该轨迹 clearance 远小于 5 mm grid，属于接近零水平集的敏感反例，而不是深处的大块误判。图中的蓝色背景固定初始 heading，沿绿色圆轨迹 heading 会改变，不能按 XY 投影穿过蓝色来判 collision。

**Horizon / domain sensitivity**：下表比较导出 ROI 的全部 XY/theta samples（A01 1,713,660 个；A09 1,965,660 个），不是只比较图中的 heading slice。Nested grid 比较直接取共同 nodes，不插值。

| 对比 | A01 max absolute value difference / sign differences | A09 max absolute value difference / sign differences |
|---|---:|---:|
| T=2 → 4 s | 0.601625 / 4216 | 0.122727 / 236 |
| T=4 → 8 s | 0.005905 / 1 | 0.141217 / 0 |
| T=4 s，padding 0.85 → 1.05 m | 0 / 0 | 0 / 0 |

`T=4/8` 的负值区域接近，但 value 不一定接近，尤其 A09；不能宣布 stationary convergence。扩大 domain 在该 ROI 内未改变结果，但不构成任意 domain 的边界无影响证明。

**Geometry control**：同一 fine/medium、T=4 s、grid 与 ODP boundary，分别求 physical signed-distance target 和 frozen detected-rectangle linear target。后者仍从 terminal 直接求解，**紫色不是 cached primitive 或 max/min update 的结果**。差异同时包括 geometry representation 与 terminal encoding，不能只归因于 detection。Physical-safe witnesses 对 rectangle target 不一定安全，因而该 control 不按 physical witnesses 统计 false-unsafe。

**当前判断**：独立 ODP 结果支持先前 physical reference 的部分蓝色缺口来自 numerical false-unsafe，而不是自动证明 local update 错误。`medium` 和 theta refinement 明显改善这组反例；余下 geometry 差异与其他 states 仍需分别检查。暂时保留旧图并将本轮结果单独标注，不把 finite-horizon ODP 直接替换为“真实 ground truth”。

本地重新生成 5 张图与 summary（不运行 PDE）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_odp \
  --manifest outputs/a1_odp_reference/manifest.json \
  --compare outputs/a1_odp_reference/returned/results \
  --out benchmarks/results/experiment_a/a1_odp_reference
```

<a id="independent-safety-audit"></a>
### 5.3 用独立 safety knowledge 检查两套 reference

**扩大到整个初始-heading slice 后，两套 reference 都有 false-unsafe；旧 physical-reference 的问题更明显。** 本轮不重算 PDE，也不使用 M4/M5 的符号选择测试点。对 A01/A09 原始 XY grid 的所有内部 nodes，用完整 physical scene（包括 room walls）独立搜索安全 control，再读取同 state 上两套 reference。所有 ODP 数据从嵌套网格直接抽取共同 nodes，无 interpolation。图中的 5 mm 是 ODP 求解 spacing，实际共同评价 nodes 为 10 mm。

**安全判据是什么？** Burger 的 `v=0.1 m/s`，测试 182 个恒定转向 controls：`omega=±[0.10,0.11,...,1.00] rad/s`，每个都满足 dynamics。对应圆轨迹为

$$
p(t)=p_0+\frac{v}{\omega}
\begin{pmatrix}
\sin(\theta_0+\omega t)-\sin\theta_0\\
-\cos(\theta_0+\omega t)+\cos\theta_0
\end{pmatrix}.
$$

对每个 oriented box，圆心到该 filled box 的所有可能半径构成区间 $[r_{\min},r_{\max}]$；圆与 box 的精确最小距离就是圆半径 $r=|v/\omega|$ 到该区间的距离。再对所有 boxes 取最小值，并减去 robot radius，得到整圈 clearance $\delta$。只有 $\delta>10^{-9}\,\mathrm m$ 才接受；找不到正值不能推断危险。每个 case 另对 representative 与固定 seed `20261224` 抽样的 32 个 states，以 8192 点采样及 Lipschitz 下界交叉检查，全部通过。

本轮主统计还要求**机器人中心的整条圆轨迹位于旧 PDE XY domain 内**，避免将离开旧窗口的安全轨迹当作其直接反例。圆轨迹可无限重复，所以已证安全同时适用于 stationary 和任意 finite horizon；这里没有把有限时间安全误当作永久安全。

| Reference | A01：653 个已证安全 states 的 false-unsafe | A09：1703 个已证安全 states 的 false-unsafe |
|---|---:|---:|
| 原 physical-reference，stationary | 62 | 84 |
| ODP low，10 mm / 12°，T=4 s | 61 | 84 |
| ODP medium，10 mm / 12°，T=4 s | 18 | 21 |
| ODP medium，10 mm / 6°，T=4 s | 7 | 9 |
| ODP medium，5 mm / 6°，T=4 s | 4 | 8 |
| ODP medium，5 mm / 6°，T=8 s | 4 | 8 |

**与 §5.2 的 0/1 不矛盾**：那里只检查 11/23 个原先选定的 witnesses；这里先按 geometry 独立搜索整个 slice，controls 也更密。新发现的 4/8 个 fine-ODP 反例同时被旧 reference 误判；旧 reference 额外误判 58/76 个。所有数字仍只是该证实安全集合的测试结果，不是全域 error rate。

**不是只有贴边才出问题。** 当要求整圈 clearance $>5$ mm 时，A01/A09 分别还有 614/1639 个安全 states；旧 reference 误判 **32/41** 个，而 fine ODP 为 **0/0**。要求 clearance $>10$ mm，旧 reference 仍误判 **17/13** 个。Fine ODP 剩余误判的最大可证 clearance 分别为 **1.439 / 4.130 mm**。

两个直观反例：

| Case | `(x,y)` m；heading；control | 整圈最小 clearance | 原 physical-reference value | ODP fine/medium T=4 value |
|---|---|---:|---:|---:|
| A01 | `(-0.145491,-0.390254)`；`60°`；`omega=+1` | 23.401 mm | -0.006154 | +0.174510 |
| A09 | `(0.074232,0.312796)`；`-132°`；`omega=+1` | 24.212 mm | -0.002248 | +0.183254 |

这些不只是孤立的安全点：保持 heading/control，将初始位置平移 $\Delta p$，整条圆轨迹会同样平移。距离函数是 1-Lipschitz，因此新 clearance 至少为 $\delta-\|\Delta p\|$；只要 $\|\Delta p\|<\delta$，整个初始位置邻域也安全。图中小绿圆显示这个可证安全 neighborhood，而大绿圆是机器人中心实际轨迹。此区域论证与 PDE grid 无关。

还检查了两个必要条件：A01/A09 当前已经 physical collision 的 **3111/3042** 个内部 states，所有 reference 均判负；terminal-cap 的最大正偏差约 $1.14\times10^{-7}$，出现在 ODP float32 export。它们不能排除 free-space 中的 false-safe。安全轨迹也给出连续 physical value 的下界 $J_T\ge\delta/\text{length unit}$；两套数值结果都有违反此下界的 states，说明**符号正确也不代表 value 已精确**。完整 lower-bound diagnostics 保留在 [JSON](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/independent_witness_audit.json)。

**判断与下一步**：原 reference 不能作为严格的 physical ground truth；ODP low 与它在这些反例上接近，medium/refinement 明显改善，支持数值格式与 resolution 是重要因素，而不是简单地选一个软件库作真值。Fine ODP 仍有反例，也不能升级为 certified ground truth。已证安全集合是 continuum safe set 的一个子集，其余 states 暂不判定；下一步若要验证 false-safe，需要独立的 unavoidable-collision upper bound 或可验证 reachability enclosure，不能以“没找到安全圆轨迹”代替。当前不改 cached primitive、max/min theory、navigation 默认值或历史验收结果。

[独立安全区域与两套 reference 的配图](05_experiment_a1_gallery.md#independent-safety-visualization)。复现（无 PDE 求解）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reference_witnesses
```

<a id="gap-certificates"></a>
### 5.4 A1 未覆盖区域：独立 safe / unsafe certificates

**本轮不能宣布 physical coverage 通过。** 未覆盖区域既有 reference false-unsafe，也有真实的 physical unsafe states。对 A01/A09 各一个 corner state，已经找到更强的反例：同一个 state 在 physical obstacles 下不可避免碰撞，但在 represented rectangles 下存在可无限重复的安全路径。因而这两个缺口包含 **geometry representation error**，并非增加 PDE iterations 或提高 reference resolution 就能消除。

**范围与 mask。** 清点全部 32 cases。16 个 Burger 均有保存的 physical reference；forward-only QBot 只有 11 个保存了 physical field，而且它们尚未通过 stationary-reference 验收，只作为诊断候选集。QBot A11/A13/A14/A15/A16 缺少该数组，本轮标为 unavailable，不能算作零缺口或通过。对每个 case 使用 nearest initial heading/speed 的 XY slice，排除 outer XY nodes：

`gap = (W >= 0) AND (physical_reference < 0) AND (physical_clearance >= 0)`。

不是完整 3D/4D state space，也不是 navigation failure rate。所有证据使用 full physical scene，包括 room walls。unknown=free 的单次 observation 不提供完整地图知识，因此全域结果中有很多未观测区域；另行统计 `observed_center` 和 rotated corner ROI。中心已观测也不保证整个 footprint / future path 已观测。

**三个互斥类别：**

1. `safe_witness`：完整圆轨迹，或一段恒定 turn / QBot braking arc 后接安全圆轨迹。前段使用解析 dynamics，采样 clearance 减去 Lipschitz 时间间隔误差；后段使用解析 circle-to-box clearance。整条路径安全并可无限持续，证明 reference 在这个 state 上是 physical false-unsafe。没有要求所有新 witnesses 留在旧 PDE domain 内，是否留在 domain 单独记录；离开 domain 的 witness 仍证明 physical 安全，但不能直接否定旧人工边界问题。
2. `unavoidable_collision`：对**所有 admissible controls**构造位置外包络。由 heading-rate 和 acceleration bounds 得到每个时间区间的速度分量区间，积分得到每个 physical box 坐标系下的可达位置 rectangle。如果四个 corners 都在同一个 disk-inflated box 内，由凸性整个 rectangle 都在 collision set 内，所有 controls 在该时间都已发生或正在发生碰撞。搜索 0–2 s、时间分块 0.01 s；每个时间块使用覆盖整块的界，**不是只检查离散 controls 或只看一个 rollout 碰撞**。
3. `unresolved`：两种 sufficient certificates 都未成功。不按危险计数，也不按安全计数。

安全搜索使用 182 个 circle controls；prefix 搜索使用 9 个 turn rates、24 个 durations，QBot 另加最大制动到 `v_min=0.1 m/s` 的 9 个 turning prefixes。未使用 reverse、零速度停车或超限 control。整个流程不读取 PDE value 来决定轨迹安全性，也不改变原始 fields、max/min tolerances 或 navigation defaults。

#### 全部可用 cases 的结果

| Dynamics / mask | Gap samples | 已证安全 | 已证 unavoidable collision | 未判定 |
|---|---:|---:|---:|---:|
| Burger，16 cases，全部 physical-free gaps | 3302 | 430 | 2187 | 685 |
| Burger，observed center | 1480 | 295 | 623 | 562 |
| Burger，observed center + corner ROI | 470 | 32 | 208 | 230 |
| forward-only QBot，11 个未验收 reference fields，全部 gaps | 6037 | 697 | 4711 | 629 |
| forward-only QBot，observed center | 127 | 31 | 35 | 61 |
| forward-only QBot，observed center + corner ROI | 50 | 17 | 4 | 29 |

QBot 数字只是对现有未收敛 field 所选候选点的诊断，不能与 Burger 合并作 reference accuracy 或 method success rate。独立 safe/unsafe 证据本身不依赖该 field 是否收敛。详细每个 state 的 control、clearance、collision enclosure、mask 和 source hashes 保存于 [results directory](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates)。逐 case 数字见下表。

| Case | Gap | Safe | Unsafe | Unresolved | Observed corner ROI: safe / unsafe / unresolved |
|---|---:|---:|---:|---:|---|
| burger_A01 | 46 | 11 | 5 | 30 | 0 / 5 / 0 |
| burger_A02 | 7 | 0 | 7 | 0 | 0 / 7 / 0 |
| burger_A03 | 0 | 0 | 0 | 0 | 0 / 0 / 0 |
| burger_A04 | 131 | 22 | 56 | 53 | 4 / 55 / 31 |
| burger_A05 | 18 | 7 | 11 | 0 | 5 / 8 / 0 |
| burger_A06 | 39 | 11 | 8 | 20 | 0 / 6 / 0 |
| burger_A07 | 0 | 0 | 0 | 0 | 0 / 0 / 0 |
| burger_A08 | 531 | 72 | 253 | 206 | 2 / 58 / 87 |
| burger_A09 | 58 | 23 | 12 | 23 | 7 / 4 / 6 |
| burger_A10 | 71 | 24 | 39 | 8 | 9 / 3 / 8 |
| burger_A11 | 278 | 41 | 89 | 148 | 5 / 62 / 92 |
| burger_A12 | 747 | 104 | 460 | 183 | 0 / 0 / 6 |
| burger_A13 | 1 | 0 | 1 | 0 | 0 / 0 / 0 |
| burger_A14 | 0 | 0 | 0 | 0 | 0 / 0 / 0 |
| burger_A15 | 9 | 6 | 0 | 3 | 0 / 0 / 0 |
| burger_A16 | 1366 | 109 | 1246 | 11 | 0 / 0 / 0 |
| qbot_forward_A01 | 227 | 26 | 187 | 14 | 0 / 0 / 4 |
| qbot_forward_A02 | 414 | 72 | 285 | 57 | 0 / 0 / 0 |
| qbot_forward_A03 | 578 | 170 | 320 | 88 | 1 / 2 / 0 |
| qbot_forward_A04 | 925 | 94 | 800 | 31 | 3 / 0 / 3 |
| qbot_forward_A05 | 204 | 4 | 179 | 21 | 2 / 0 / 2 |
| qbot_forward_A06 | 415 | 7 | 317 | 91 | 0 / 0 / 0 |
| qbot_forward_A07 | 769 | 148 | 588 | 33 | 3 / 1 / 1 |
| qbot_forward_A08 | 755 | 22 | 694 | 39 | 2 / 0 / 8 |
| qbot_forward_A09 | 313 | 11 | 181 | 121 | 3 / 1 / 4 |
| qbot_forward_A10 | 558 | 77 | 461 | 20 | 0 / 0 / 0 |
| qbot_forward_A11 | unavailable | — | — | — | — |
| qbot_forward_A12 | 879 | 66 | 699 | 114 | 3 / 0 / 7 |
| qbot_forward_A13 | unavailable | — | — | — | — |
| qbot_forward_A14 | unavailable | — | — | — | — |
| qbot_forward_A15 | unavailable | — | — | — | — |
| qbot_forward_A16 | unavailable | — | — | — | — |


#### 两个已经定位到 geometry representation 的反例

| Case / nearest slice state | 当前 W | ODP physical target | ODP detected-rectangle target |
|---|---:|---:|---:|
| Burger A01，`(-0.115491,-0.170254,60°)` | +0.214022508 | -1.250690222 | +0.214022502 |
| Burger A09，`(0.074232,0.132796,-132°)` | +0.059601660 | -1.218522906 | +0.059601661 |

ODP 两列都是同一 fine/medium、T=4 s。两点都在 observed-center corner ROI 内，不是仅从未观测地图背面挑出的反例。

**独立的 physical-unsafe 证明。** 对 Burger，任意允许 control 都满足

$$
\|p(t)-[p_0+vt\,e(\theta_0)]\|\le\tfrac12 v\omega_{\max}t^2.
$$

所以全部可达位置都在这个解析圆盘内。利用 physical signed-distance 的 1-Lipschitz 性：

$$
\ell_{\mathrm{phys}}(p(t))
\le\ell_{\mathrm{phys}}(p_0+vt\,e(\theta_0))
+\tfrac12 v\omega_{\max}t^2.
$$

这里 $\ell_{\mathrm{phys}}$ 以米表示，已经减去 robot radius。A01 在 `t=0.659 s` 的右侧上界为 **−21.708 mm**；A09 在 `t=0.943 s` 为 **−39.710 mm**。这是所有 controls 的 collision certificate，而不是数值 reference 的断言。它还独立复核了 A01 的全部 5 个、A09 的全部 12 个 interval-certified unsafe points。全部 cases 中，解析圆盘界另外确认了 Burger 1517 个、QBot 2399 个 interval 反例；QBot 使用更保守的半径 $\tfrac12(a_{\max}+v_0\omega_{\max})t^2$。其余不是被推翻，而是这个较粗界未能证实。所有 6898 个 interval certificates 的四角都用独立 world-distance API 复核；相关 4 个 tests 通过。

**独立的 rectangle-safe 证明。** 从相同 state 出发，A01 先 `omega=-1 rad/s` 持续 0.5 s，再 `omega=+1 rad/s` 永久绕圈；A09 相应 prefix 为 0.85 s，速度均为 0.1 m/s。它们与所有 represented rectangles 的最小距离下界分别为 **3.606 / 3.152 mm > 0**。Rectangles 已是 C-space target，这里不能再次膨胀 robot radius。这些轨迹对 rectangles 安全，对 physical scene 不安全，恰好说明两种 geometry 的 BRT 符号本来就不同。

因此，这不是“theorem 与结果矛盾”：现有 theorem 的 $J_h$ 对应 **给定 terminal/geometry/operator/boundary**。它不自动证明 represented rectangles 的 target 等价于或保守覆盖 physical C-space collision set。上述例子中，rectangle problem 的正值甚至被独立安全路径支持；ODP 对同一 rectangle target 也得到几乎相同的正值。**已定位到 target representation 的问题，但尚未把全部 cases 的根因都归到 detection、face fitting、端点连接或 inward rectangle depth 中某一项。**

[分类图与 geometry 反例图](05_experiment_a1_gallery.md#gap-certificate-visualization)。现在应优先对这两个反例做 `physical C-space → detected boundaries → rectangle union` 的 containment / gap audit，并在保持 cached $V_0$ 与 max/min 流程的前提下修正 represented target。之后重跑同一批 certificates。不能用扩大 PDE horizon、更多 iterations 或一个统一 epsilon 掩盖这一 target 差异。

复现（不求解 PDE）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_certificates
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_diagnostics
/opt/miniconda3/envs/hj_nav/bin/python -m pytest -q tests/test_a1_gap_certificates.py
```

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

# Primary A1: fixed ideal represented geometry; no detection.
$PY -m benchmarks.a_initializer_certificate --workers 1 \
  --cases burger_A09 qbot_forward_A04 --out outputs/a1_theory_review
$PY -m benchmarks.a_initializer_certificate --workers 2 --out outputs/a1_theory_full

# Separate detection follow-up; never overwrite archived case records.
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

主 A1 在 ideal represented geometry 上通过 32/32 strict checks；detection follow-up 的 practical agreement 不解决 physical coverage。先定位 geometry coverage loss，再逐项恢复 sparse execution、finite-window coverage/boundary、geometry revisions、publication timing，然后冻结并运行新 A2 general online navigation。现有结果不认证任意 physical geometry coverage、continuous-time safety 或 realtime operation。

<a id="sparse-validation"></a>
## 8. A1.2：Frozen-detection problem 上的 sparse-execution validation

这一轮重新生成 detection 与 actual cached V₀，并要求 raw/terminal-capped union、terminal、observed map 的 hashes 与原记录相同。在**全部 interior states** 上比较 full/sparse max/min fields，不重新求解 physical/reference PDE。原 detection baseline artifacts 和 strict/practical acceptance flags 不改。

Scheduling 验收要求 max/min fields 逐元素相等（`max_abs=0`、零符号差异）、严格 max certificate、相同 descending sweep count，以及同一 budget 下相同 convergence flags。A11 可以与 30,000-sweep baseline 完全一致，但两者仍未收敛：这通过的是 execution 对照，不是新增的 fixed-point 理论验收。

Runner 分别记录 setup、kernel、queue、final audit 的 wall time，以及 stencil evaluations、dense sweeps、batching。计时前预热 Numba，保存 source/asset/input signatures 和 baseline arrays，只有匹配时才 resume。Full-budget cases 保留原 1e-11 descending tolerance 与 30,000-sweep cap；timings 是记录的 worker concurrency 下的探索性成对测量。

<!-- SPARSE_EXECUTION_STATUS_START -->
**Sparse scheduling：32/32 完成，32/32 通过 execution-equivalence 对照。** Pending 不计入通过数；这一项不改变detection baseline 的 fixed-point convergence flags。

| Dynamics | Completed / 16 | Median max speedup | Median min speedup | Median total speedup | Median max / min work ratio |
|---|---:|---:|---:|---:|---:|
| Burger | 16 | 1.72× | 0.98× | 1.47× | 0.335 / 0.924 |
| forward-only QBot | 16 | 1.71× | 1.03× | 1.29× | 0.202 / 0.716 |

Speedup > 1 表示更快；work ratio < 1 表示更少 stencil evaluations。计时排除 JIT，包含 setup/queue/final audit；是记录的 concurrency 下的探索性结果，不是 isolated-core latency guarantee。

[Execution summary](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/summary.json)

![Sparse execution comparison](../nav_core/benchmarks/results/experiment_a/a1_sparse_update/scheduling.png)
<!-- SPARSE_EXECUTION_STATUS_END -->

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
export NUMBA_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
PY=/opt/miniconda3/envs/hj_nav/bin/python

# All 32 frozen cases; a separate output directory, no original A1 overwrite.
$PY -m benchmarks.a_sparse_update --workers 4 --batches 1 \
  --dense-fraction 0.5 --min-dense-fraction 0.1 \
  --out outputs/a1_sparse_full32
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32
# In a separate terminal while the run is active: publish completed cases and update EN/ZH status.
$PY -m benchmarks.plot_a_sparse_update --source outputs/a1_sparse_full32 --watch

# Separate batching comparison; settings/source signatures prevent mixed resumes.
$PY -m benchmarks.a_sparse_update --cases burger_A09 burger_A15 qbot_forward_A04 \
  --workers 1 --batches 1 2 4 --dense-fraction 0.5 --min-dense-fraction 0.5 \
  --out outputs/a1_sparse_batching
```
