# Experiment A1.1：Detection 与 geometry coverage

更新：2026-12-24。

本页记录 A1.1 的实验结果与图；原始 JSON/PNG、unknown policy 和验收状态保持原样。A1 的理想 represented-geometry 验证见 [04](04_experiment_a1.md) 与 [05 图集](05_experiment_a1_gallery.md)。

**阶段结论：可以收束 A1.1 的“冻结观测 geometry + complete update”正确性阶段。** 当前流程是一次 LiDAR scan → occupancy map；detected C-space boundaries 经实际 cached `V₀` reuse 生成 `U_raw`，occupied cells + robot footprint 生成 `ell`；冻结 `ell`，执行 cap、严格 max certificate、complete min。对指定 positive-speed monotone operator、共同 grid/boundary，certificate 成功后有 `J_h <= B <= ell`，complete min 的极限是同一 `ell` 的 discrete `J_h`。不保证 max 阶段在有限 online budget 内通过，也不保证这份观测 geometry 等于完整 physical obstacles。

**完整 batch 已补齐：32/32 strict PASS。** Burger 与 forward-only QBot 各 16/16，最大 matched value discrepancy 分别为 `8.45e-11` / `1.53e-09`，全部 interior full-state `miss/extra=0/0`。包括每个 dynamics 的 A13–A16 negative controls；六个 pilot 通过原始输入/源码 hash 检查后复用，新增 26 个求解。验收阈值没有改变。[完整结果与 32 张图](#observed-full32)。另有 Burger A09/A15 累计 scan replay 14/14 events 通过，但它不是实时闭环验收。Normal-QBot 不属于当前 positive-speed certificate 范围。

**建议阅读顺序：** 先看“完整 32-case 结果与读图”；需要理解 `ell` 时看 Burger A09 的四图 walkthrough；连续更新的先导结果见“Forward-only QBot 对照与连续 scan/update”；暂不需要从后面的 triangle/joint 调查重新读起。新四联图中的蓝线是 physical C-space boundary，不是 BRT reference。求解一致性看 matched discrepancy、strict certificate、full-state sign counts；几何保守性另看 physical-safe witnesses 和 passage clearance。加速收益、保守性优化及 online deployment 留给后续阶段，尚未验收。

## 复现 commands（先读记录，再选择重算）

查看已有 JSON 不要求本地 `.npz`；完整重算写入新目录，不覆盖冻结结果。先完成 [07 的环境/assets 检查](07_reproduction_and_deployment.md)。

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

$PY -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 4 \
  --out outputs/a11_observed_cells_repro
```

本地数组齐全时可执行下方 replot/audit commands；fresh clone 的 raw-array 前提见 [07](07_reproduction_and_deployment.md#a12-reproduction)。

- [完整 32-case 验收与图集](#observed-full32)
- [从已观测障碍物计算 ell](#observed-collision-target)
- [QBot 对照与连续 scan/update](#observed-qbot-sequence)
- [Triangle terminal：统一规则与 generality 检查](#triangle-terminal-ablation)
- [Joint-aware placement 原型与结果](#joint-placement-prototype)
- [完整 sensing 筛选条件](#sensing-scope-gate)
- [当前 geometry diagnosis](#endpoint-diagnosis)
- [Frozen-detection baseline 与验收](#detection-followup)
- [四图图集与 historical controls](#detection-gallery)
- [独立 safe / unsafe gap audit](#gap-certificates)
- [复现与 artifacts](#reproduction)


<a id="observed-full32"></a>
## A1.1 完整 32-case 结果与读图（2026-12-24）

本轮只扩展 case 范围，保持一次 scan、unknown=free、actual cached `V₀`、occupied-cell `ell`、原各 case grid/operator/boundary 和完整 max/min。A1.1 的**冻结观测 geometry 下的求解正确性阶段可以收束**；没有宣称完整 physical coverage、任意连续状态 safety 或实时性。

| Dynamics | Strict PASS | Max value discrepancy | Max reference bracket | Max full-F residual | Full-state miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16/16 | 8.45e-11 | 9.99e-12 | 8.40e-12 | 0 / 0 |
| forward-only QBot | 16/16 | 1.53e-09 | 3.40e-10 | 9.93e-12 | 0 / 0 |

`miss=count(interior AND W>=0 AND J_h<0)`，`extra=count(interior AND W<0 AND J_h>=0)`。这些是完整离散 state samples 的符号不一致数量，不是碰撞次数。Strict 验收同时要求 max certificate、三条完整求解 convergence flags、method residual ≤1e-10、reference bracket/value discrepancy ≤1e-8、initializer lower-bound check 和零符号差异。另核对 saved initial slices 的 `W<=ell` 与已观测障碍物节点无正值。

[Protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/protocol.json) · [Acceptance](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/acceptance.json) · [Solver summary](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/summary.json) · [Geometry/witness analysis](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/analysis.json)

**读图：** 每个链接均为四联图：A 原 rectangles 障碍物区域；B 本轮 occupied cells + footprint 的障碍物区域；C 同一 cached primitive union 经新 `ell` cap 的 initializer；D complete max/min 后的 BRT。蓝线是 physical C-space boundary，不是 BRT；浅橙是 `ell<=0`，紫色是 BRT slice。图中 heading/speed slice 不等于全部状态；full-state 验收看上表和 JSON。

| Case | Burger figure / max discrepancy | forward-only QBot figure / max discrepancy |
|---|---|---|
| A01 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A01_observed.png) / 4.12e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A01_observed.png) / 3.76e-10 |
| A02 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A02_observed.png) / 3.81e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A02_observed.png) / 1.38e-09 |
| A03 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A03_observed.png) / 5.77e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A03_observed.png) / 3.69e-10 |
| A04 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A04_observed.png) / 3.93e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A04_observed.png) / 3.75e-10 |
| A05 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A05_observed.png) / 4.62e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A05_observed.png) / 4.05e-10 |
| A06 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A06_observed.png) / 3.98e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A06_observed.png) / 8.70e-10 |
| A07 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A07_observed.png) / 3.88e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A07_observed.png) / 3.61e-10 |
| A08 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A08_observed.png) / 3.85e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A08_observed.png) / 4.32e-10 |
| A09 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A09_observed.png) / 4.15e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A09_observed.png) / 3.61e-10 |
| A10 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A10_observed.png) / 4.29e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A10_observed.png) / 4.67e-10 |
| A11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A11_observed.png) / 3.91e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A11_observed.png) / 1.15e-09 |
| A12 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A12_observed.png) / 5.12e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A12_observed.png) / 3.07e-10 |
| A13 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A13_observed.png) / 3.96e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A13_observed.png) / 3.87e-10 |
| A14 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A14_observed.png) / 8.45e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A14_observed.png) / 4.04e-10 |
| A15 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A15_observed.png) / 4.74e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A15_observed.png) / 3.73e-10 |
| A16 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/burger_A16_observed.png) / 7.05e-11 | [PASS](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_full/qbot_forward_A16_observed.png) / 1.53e-09 |

**符号足够吗？** 若目标只是同一可信 reference 下的 sampled safe/unsafe 分类，零 `miss/extra` 可以作为 practical set-agreement。它不自动证明 fixed-point convergence、grid 节点之外的分类或 physical safety；HJ-CBF 还依赖 value 和 gradients，需要单独验收控制行为。当前 occupied-cell A11 已 strict 通过，无需降低标准；rectangle A11 原有 practical 记录保留。

**如何接到 A1.2：** 先放开一次 scan 后冻结地图的条件，连续 scan 生成 `ell` revisions；固定 grid、complete max/min 与逐帧 matched reference 暂时保留。然后再逐项评估 sparse/warm start、asynchronous publication、moving windows。完整讨论方案见 [roadmap](08_roadmap.md#a12-online-order)。旧 rectangle 配置的 31/32 strict 和 A11 结果仍保留，它们不是本轮新 `ell` 的结果。

**本地完整 artifacts 的 resume / replot：** 以下要求冻结目录及 rectangle baseline 的 `.npz` 已存在；fresh clone 请用上方新目录重算命令。相同输入/源码才 resume。原六例单独目录不覆盖。Mixed imported/new parallel timings 不用于声称加速。

```bash
PYTHONPATH=.:../fast-brt OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 4 \
  --out benchmarks/results/experiment_a/a11_observed_cells_full
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_collision \
  --out benchmarks/results/experiment_a/a11_observed_cells_full
PYTHONPATH=.:../fast-brt \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_acceptance
```

<a id="observed-collision-target"></a>
## 从已观测障碍物直接计算 `ell`：pilot（2026-12-24）

**三个预选 Burger pilots 均通过 matched-target strict 求解；A01 的遗漏被包含，A15 的通道保持畅通。但 A09 的 7 个已存 physical-safe samples 全部变为负值，所以当前是 correctness baseline，不是已通过 physical-safety 验收的 online default。** 实验不要求一次 scan 重建完整障碍物，不再用新的 triangle 尺寸逐例补洞。

### 这里的“分开”具体指什么？

以后直接使用已有的“障碍物区域”和 `ell`；英文 `collision target` 只是同一对象的另一种叫法，不是新增算法。`ell` 是障碍物的 **level-set function**：内部负、边界零、外部正。它可以由距离构造，但原来的 `max(|x′|, sqrt(alpha)|y′|)-L/2` 不是精确 Euclidean signed distance。

| 量 | 以前：都由 detected faces 的 rectangles 得到 | 当前对照：`ell` 从 occupancy map 得到 |
|---|---|---|
| Raw initializer `U_raw` | detected C-space faces → 长度/pose → 实际 cached `V₀` → `min_i V_i` | **完全保留同一条路径** |
| 障碍物函数 `ell` | 同一批 rectangles → 各自 `ell_i` → `min_i ell_i` | 当前 `OCCUPIED` 方格 → 单格 signed distance → 减 robot radius → 取 min |
| Update | terminal cap、max certificate、min update | 同样的步骤，但使用新的 `ell` 与对应 boundary |

因此这是**改变 PDE 表示的障碍物区域，同时保留 cached primitive 初值**，不是把 primitive 换成 occupancy-grid BRT，也不是只换变量名。`U_raw` 的 hash 保持不变，不代表 `U=min(U_raw,ell)` 不变：新 `ell` 会在原 rectangle 缺口处把 `U` 压到非正，并设置对应的共同 XY boundary。之后 max certificate 为这个新问题重新建立 initializer 条件，再做 complete min。

`ell` 本身只依赖 XY geometry；BRT `V` 仍依赖完整 dynamics state。即使初始化使用的 rectangles 留有 endcap gap，只要相应 occupied-cell geometry 已存在，新的 `ell` 就不会继承这个 rectangle gap。Unknown 没有观测到的部分仍不凭空补齐。

**与原 online 做法的区别：** 此处还在验证 complete update，不是“仅检测到 leaking corner 才更新一个窗口”。`ell` 的变化可能出现在 corner 之外；以后恢复 sparse/windowed update 时，需要覆盖 `ell` 改变及传播到的 nodes，不能原封不动沿用只按 corner 触发的条件。它是否省时、是否过保守，应分别测量。

### Burger A09：同一个点，为什么 update 的答案变了？

这里比较原 rectangles 版本与 occupied cells + footprint 版本，使用相同 scan、detected C-space boundaries、raw cached `V₀`、grid 和 operator。不是比较 triangle patch 与 rectangle patch。

![Burger A09 ell walkthrough](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A09_ell_walkthrough.png)

四图使用相同 world-coordinate 范围。上排浅橙是 PDE 使用的障碍物区域 `ell<=0`，实橙线是 detected C-space boundary，点橙线是 `ell=0`；下排紫色是 complete update 后的 BRT。蓝线始终是 physical C-space boundary，不是 physical BRT。

红点 `P=(0.06423,0.11280) m` 的 physical clearance 为 **−13.57 mm**：robot center 在这里时，robot footprint 已与 physical obstacle 相交。这个点用于说明当前碰撞区域的遗漏，不是只由未来 dynamics 造成的 leaking corner。

| P 处的量（model units） | 原 rectangles | occupied cells + footprint |
|---|---:|---:|
| `ell` | +0.184178 | −0.336084 |
| `U=min(U_raw,ell)` | +0.184178 | −0.336084 |
| complete update 后 `W`，heading −132° | +0.176915 | −1.220363 |

原 rectangles 在 P 留白，所以原 `ell` 把它放在障碍物区域外。PDE 不会主动读取 physical obstacles 去纠正这个定义。新 `ell` 在同一点为负，因此初始 cap 已使它变负，之后 max iteration 也不能突破 `ell` 这个上界。数值大小不是可直接互相比的距离，关键是这里的符号。

**`ell` 一直在哪里用？** 原 online kernel [solve_window](../fast-brt/fast_brt/corner.py) 把它命名为 `l`，由 `rectangles_terminal(...)` 构造。当前 complete runner [a_detection_certificate.py](../nav_core/benchmarks/a_detection_certificate.py) 使用 `ell`：先执行 `U=min(U_raw,ell)`，然后 max iteration 每步都用 `ell` 作上界，最后 complete min 每步执行 `W_next=min(W,ell,S_h(W))`。`S_h` 负责 dynamics propagation；`ell` 负责把障碍物区域约束保留在每一步中。XY boundary 也按本次协议使用 `ell`。

因此新版本分开的只是 `U_raw` 与 `ell` 的来源。Primitive 继续产生初值；改变的是 PDE 必须保留的障碍物区域。此比较属于 complete-update pilot，尚未替换 production online defaults。

复现图：从 `nav_core` 执行 `PYTHONPATH=.:../fast-brt /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a09_ell_walkthrough`；只读取已有结果，不重跑 PDE。[逐点数值](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A09_ell_walkthrough.json)。

### 当前 `ell` 的具体计算

`Q_c` 是当前 occupancy map 中一个 `state == OCCUPIED` 的**完整闭合方格**，`r` 是 robot footprint radius；`d_Q` 为单个方格的 signed Euclidean distance：

$$
K_{\mathrm{obs}}=\left(\bigcup_{c:\,\mathrm{state}(c)=\mathrm{OCCUPIED}}Q_c\right)\oplus B_r,
\qquad
\ell_{\mathrm{obs}}(p)=\min_c d_{Q_c}(p)-r.
$$

对 XY query 直接计算上述函数，再除以 `profile.units.length` 转入 model units。其 nonpositive set 在实数运算下恰好是所有 occupied cells 的 disk inflation union，因此相对于这份明确的 observed target，不再经历有损的 face → rectangle conversion。`min` 后的 level set 在 overlaps 内不一定是整个 union 的精确 signed distance，但符号集合正确。Unknown/free cells 不产生 target；没有 convex hull、闭合未知背面、cell-center-only inflation 或再次 footprint offset。

Detected faces 与实际 cached `V₀` 的 placement / length reuse 保留不变，作为 raw initializer；三例均核对其 `raw_sha256` 与 baseline 相同，scan/map-state hash 也相同。随后执行 `U=min(raw,ell)`、统一 XY boundary、strict max certificate、complete min 与同 target 的上下 numerical references。没有使用 physical obstacles 或 reference 来构造 target；这些只用于事后诊断。

**Coverage 范围：** 这保留的是当前 occupancy classification，不证明 occupancy 已包含所有真实障碍物；finite LiDAR、map resolution/noise、PDE grid / interpolation、在线地图变化仍是独立问题。连续 target 的集合恒等式，也不意味着 finite-grid 查询已获得 continuous safety guarantee。

### 预选 cases 与结果

运行前固定 [protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/protocol.json)：A01 为残留缺口，A09 为 connected-face endcap gap，A15 为 passage control。沿用原 grid/operator/CFL、tolerance 与 30,000-sweep 上限，单 worker；没有因为结果修改阈值。

| Case | Strict solver | 与同 target `J_h` 最大 discrepancy | Full-state miss / extra | max + min 实测时间 |
|---|---|---:|---:|---:|
| Burger A01 | PASS | 4.12e-11 | 0 / 0 | 1.439 + 0.692 s |
| Burger A09 | PASS | 4.15e-11 | 0 / 0 | 2.110 + 0.741 s |
| Burger A15 | PASS | 4.74e-11 | 0 / 0 | 3.621 + 1.113 s |

`miss = count(mask AND V_method >= 0 AND J_h < 0)`；这些数字只比较同一 observed target 的 discrete fields。三例均无 `ell<=0 AND W>0` 的 interior initial-slice nodes。Inflated-cell boundaries 的独立几何采样检查也无遗漏；连续 coverage 的依据是上面的 target 定义，不是有限采样。

- **A01：** 原先 triangle 漏掉的 physical C-space boundary 点现在 `ell=-23.368 mm`，已在 target 内；已存 observed-corner unsafe samples **5/5** 变负。
- **A09：** 已存 unsafe **4/4** 变负，但 safe **7/7** 也变负。逐一用 exact circle-to-cell distance 重查原有安全圆轨迹：相对 physical obstacles 的 clearance 为 **+1.7～+18.5 mm**，相对 observed target 为 **−21.7～−4.9 mm**。因此这份 2 cm occupancy-cell representation 已排除了这些 physical-safe witnesses。它不证明这些 states 对 observed target 必然 unsafe，也不排除额外 PDE numerical conservatism；只是不能再用这 7 条圆轨迹证明它们对新 target 安全。
- **A15：** 整条 start–goal 线段的 observed-target clearance 下界为 **+26.3 mm**，physical clearance 下界为 **+35.2 mm**，原 rectangle target 则为 **−14.2 mm**。使用 5,001 点及 1-Lipschitz 半步长扣除，是整段 geometry clearance 检查；不是 closed-loop dynamics feasibility 证明。
- Detection + target construction 本次为 **18～31 ms**；总 wall time（包括 references）为 **4.43 / 4.82 / 7.85 s**。这是单次完整-grid pilot，包含首次编译/缓存差异，不是 online latency 或受控加速比较。
- 旧 rectangles 漏掉的 observed-target interior XY nodes 分别为 **2383 / 2134 / 1538**，统计整个窗口，包括 obstacle 内部与背侧的 target，不能称为 leaking-corner collision 数量。新 target 的 physical-free 占据 nodes 为 **161 / 163 / 166**，baseline 为 **249 / 214 / 374**；全域面积改善不排除关键安全轨迹被挡住。

### 四联图与下一步

这里四图是 **A 原 rectangle target；B observed-cell target；C 同一 cached `V₀` 经新 terminal cap；D complete update**。蓝线只表示 physical C-space geometry，**不是 physical BRT**；浅橙是 `ell<=0` 的障碍物区域，紫色是 computed BRT，橙色点线是 observed-target boundary。A15 绿色线是接受检查的 start–goal segment。

![Burger A09 observed collision target](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A09_observed.png)

[查看 A01](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A01_observed.png) · [查看 A15](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/burger_A15_observed.png) · [逐项 analysis](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/analysis.json) · [solver summary](../nav_core/benchmarks/results/experiment_a/a11_observed_cells/summary.json)

**进度：** QBot 对照和第一轮固定短路径的逐帧 scan → map revision → update 已完成，见[下方结果](#observed-qbot-sequence)；尚未接 MPPI。检查 unchanged target 复用、changed target 失效/重算、发布延迟与新旧 field 的查询。当前 counts occupancy 随观测可能改变分类，不能假设 occupied set 只增不减。A09 提示后续应明确 map resolution / observation uncertainty 的保守性预算；不退回逐 corner 调 triangle，也不要求通过任意删减 occupied cells 来恢复 physical-safe 圆轨迹。

实现：[observed collision level](../nav_core/nav_core/mapping/collision.py)、[runner](../nav_core/benchmarks/a_detection_certificate.py)、[audit / plots](../nav_core/benchmarks/a_observed_collision.py)。只增加 opt-in `--collision-target observed_cells`，未接入 production navigation defaults；新结果保存于独立目录。Triangle runner 已归档，之前的数值结果不覆盖。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 1 \
  --cases burger_A01 burger_A09 burger_A15
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_collision
```

<a id="observed-qbot-sequence"></a>
### Forward-only QBot 对照与连续 scan/update（2026-12-24）

使用同一条 `ell` 计算规则，保留各 robot 原有 map resolution：Burger 2 cm，forward-only QBot 4 cm，均未逐 case 调参。QBot 运行前固定 A04（connected-face gap）、A09（已有 safe witness）、A15（通道）；原始 scan 和 raw cached `V₀` hash 均与各自 baseline 相同。

| Forward-only QBot | Strict solver | 同 `ell` 的最大 discrepancy | Full-state miss / extra | max + min 时间 |
|---|---|---:|---:|---:|
| A04 | PASS | 3.75e-10 | 0 / 0 | 92.93 + 48.87 s |
| A09 | PASS | 3.61e-10 | 0 / 0 | 75.73 + 65.79 s |
| A15 | PASS | 3.73e-10 | 0 / 0 | 99.46 + 55.97 s |

三例没有 `ell<=0 AND W>0` 的已检查 interior XY nodes，完整 max certificate 全部通过。A09 的 1 个 archived unsafe sample 变负；A04 没有该类 unsafe certificate，不能说修复了已证 collision。A04/A09 各自 3 个 archived physical-safe samples 都变负，重查同一圆轨迹或 prefix-circle 后，六条轨迹均与 occupied-cell 障碍物区域相交。这证明这些轨迹不再适用于新 `ell`，不证明所有其他 controls 都不可行。A15 整段 start–goal geometry clearance 下界为 **28.65 mm**，physical 为 **49.32 mm**；原 rectangles 为 **−12.74 mm**。

这是完整-grid correctness 对照，**不是实时 local-window timing**。QBot 单例总时间（包括上下 references）为 255～286 s，两个 workers，后段可能与 Burger replay 同时运行；不能作为隔离条件下的加速比较。当前也没有证据说明 full-grid max+min 比 cold solve 更快。固定 `ell`、operator、boundary 并收敛到同一 `J_h` 后，face fitting/initializer 的改变主要影响初始化与计算量；障碍物表示的保守性需要从 `ell` 的来源处理。

[QBot protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/protocol.json) · [solver summary](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/summary.json) · [geometry/witness analysis](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/analysis.json) · [A04 图](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/qbot_forward_A04_observed.png) · [A09 图](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/qbot_forward_A09_observed.png) · [A15 图](../nav_core/benchmarks/results/experiment_a/a11_observed_cells_qbot/qbot_forward_A15_observed.png)

**连续扫描：** Burger A09/A15，累计同一 occupancy map；预先固定零 turn rate，使用 robot dynamics 的 exact step，从原 initial state 前进 0.4 s。每例 observations 为 `t=[0,0,0.1,0.2,0.3,0.4,0.4] s`；重复 timestamp 是重复 scan 输入检查，不代表 constant-speed Burger 停车。`ell` 的完整数组和固定 grid/operator/boundary 相同时复用已通过检查的 field，否则从实际 cached `V₀` 再做完整 max/min，并独立计算 cold upper/lower references。

| Replay | 已检查 events | 完整求解 / 复用 | 最大 discrepancy | 完整求解耗时 | 复用耗时 |
|---|---:|---:|---:|---:|---:|
| Burger A09 | 7/7 PASS | 4 / 3 | 4.15e-11 | 2.99～3.39 s | 21～22 ms |
| Burger A15 | 7/7 PASS | 6 / 1 | 5.46e-11 | 4.98～5.10 s | 42 ms |

14 events 的 matched-field 符号差异均为零。每个 changed-`ell` 求解有自己的 strict certificate；cache reuse 经 exact problem hash、full residual 和数组一致性检查。耗时不含 cold evaluator 与旧 field 的事后诊断，仍可能受同时运行的 QBot 任务影响。4 次复用符合本次 100 ms scan period；10 次完整求解均不符合。**这是离线阻塞式 replay，不是 asynchronous/closed-loop navigation 验收。**

三个具体发现：

1. A09 在 `t=0.1` 的 map 有新的 free observation，但 occupied cells 与 `ell` 没变，因此可复用；`t=0.2` 增加一个 occupied cell，faces 却没变，必须更新。`t=0.4` 也发生 faces 不变、`ell` 改变。因此后续不能只根据 faces 判断 PDE cache 是否有效。
2. 物理 obstacles 静止且 sensing noise 为零，A09/A15 仍分别出现 1/2 个 occupied→非occupied 的分类变化；A15 最后在相同 pose 重复 scan，也新增两个 occupied classifications。当前 hit/pass 累计模型不保证 occupied set 单调增长；同一 pose/scan 也不必得到同一累计 map。
3. A09 `t=0.2` 新 `ell` 下，旧 field 在 **62 个完整离散 state samples** 上满足 `ell_new<0 AND W_old>=0`。这不是 62 次实际 collision，而是直接复用旧 field 已不能正确表示新障碍物区域的证据。下一步 asynchronous publication 必须区分 map/`ell` 版本，不能把旧结果继续标成当前问题的已验证解。

此 replay 的 grid 固定在原 A1 detail window。A09 记录了 actual robot state 的插值查询；A15 的 robot state 在这个 window 外，明确记录 `inside_fixed_grid=False` 并禁止外推，因此 A15 只验证窗口内 field 随 observation 更新，不验证机器人位置的 filter query。Moving window、sparse dependency propagation、asynchronous scheduling 和 MPPI 尚未接回。

![Burger A09 successive scans](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/burger_A09_sequence.png)

[A15 successive scans](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/burger_A15_sequence.png) · [固定 protocol](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/protocol.json) · [全部逐帧结果](../nav_core/benchmarks/results/experiment_a/a11_observed_sequence/summary.json)

从 `nav_core` 运行：

```bash
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --collision-target observed_cells --unknown free --workers 2 \
  --cases qbot_forward_A04 qbot_forward_A09 qbot_forward_A15 \
  --out benchmarks/results/experiment_a/a11_observed_cells_qbot
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_collision \
  --out benchmarks/results/experiment_a/a11_observed_cells_qbot
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_observed_sequence
```

下一步先把 `ell` 的新增/删除和 cache invalidation 接入 sparse/windowed update，再做 asynchronous publication；每一步继续对照本次 complete results。保守性另用 observation/map resolution 的对照评估，保留 cached `V₀`，不继续逐 corner 调 patch。

<!-- TRIANGLE_ABLATION_START -->

<a id="triangle-terminal-ablation"></a>
## Triangle terminal 对照：统一规则测试，不做逐 case 调参（2026-12-24）

**结论需要分两层：把 terminal geometry 与 cached primitive initializer 分开是有效的减保守性方向；当前 endcap triangle 仍不能作为通用 physical-coverage guarantee。** 本节保留全部预先选定的结果和 A01 反例，未提升为 online default。下方大 rectangle prototype 是对应的对照版本。

### 改了什么，什么仍然共用？

Triangle 仍由 shared endpoint `P` 与两 parent rectangles 的 inward endcap points `A,B` 构造，见图中的标注。没有 triangle primitive，也没有重新计算 `V₀`。新增大 rectangle 只用于 cached primitive initializer；最终 collision target 改为原 rectangles 与精确 triangle 的 union。

`g_T` 是 triangle 三条边的 outward supporting-line signed distances 的 `max`：inside 为负，outside 为正；**它不是 Euclidean signed distance**。单个 patch 的 terminal 如下，多 patch 按同样的 `min` 组合：

$$
\ell_R=\min\{\ell_{\mathrm{base}},\ell_{\mathrm{patch}}\},\qquad
\ell_T=\min\{\ell_{\mathrm{base}},\max(\ell_{\mathrm{patch}},g_T)\},
$$

$$
\ell_R\le\ell_T\le\ell_{\mathrm{base}}.
$$

这个代数关系对每个 grid node 检查，不依赖真实 obstacle 或 reference。`ell` 改变后，继续执行实际 `V₀ → terminal cap/common XY boundary → strict max certificate → complete min`，并重新计算**相同 triangle target/operator** 的上下 reference。没有直接裁剪最终 BRT。A09 / QBot A04 的 raw cached initializer hash 与大 rectangle 版本完全一致；cap 与 boundary 随新 terminal 正常改变。

### 如何避免 case-by-case？

- 同一 shared-endpoint / same-component / inward-joint rule，固定 `alpha`、cached assets、grid、CFL、tolerance 与 iteration budget；placement 代码中没有 case ID、physical geometry 或 reference 输入。
- **全部 32 cases 做 geometry audit**。16 个有 patch，16 个无 patch；无 patch 的 terminal 精确不变，包括 8 个 A13–A16 negative controls。
- PDE 主组在运行前写入 `protocol.json`：现有 `G_range` 通过且有 joint，共 **11 cases = 5 Burger + 6 forward-only QBot**。被选的 normals 夹角覆盖约 **56.24°–107.89°**，world rotation 与 lengths 均不同。`G_range` 不等于 `G_observation`，不能因此宣称 closed-obstacle 全部被观测。
- 其余 5 个有 patch 但不满足 range gate 的 cases 保留 geometry 结果，不纳入完整 sensing 主组。所有 excluded cases 仍可查，不依据试验成败删 case。
- Kernel tests 覆盖 triangle vertex winding、rigid transforms、25 组变化的 joint angles / lengths、pointwise terminal ordering 与无 joint identity；共 25 个 kernel/query tests 和 8 个已有 gap-certificate tests 通过。

### Geometry 结果

全 32 个 archived XY grids 上，新增 target nodes 从 **640 → 205**；其中 physical-free nodes 从 **34 → 33**。这是离散 geometry samples，不是连续面积或 BRT 状态数。大部分被移除的 target 位于真实 obstacle 内部或既有 geometry 的相关区域；不能直接用 node reduction 推断安全性/保守性改善比例。

11 个主组 cases 在原 1 mm physical-boundary samples 上，没有丢失大 rectangle 版本已覆盖的 samples。**这仍不是连续 coverage 证明**：下面 A01 的窄缝被这份采样漏掉。主组外 Burger A02 / QBot A01 分别丢失 17 / 58 个 boundary samples，也保留在 JSON 中。QBot 的全 corner ROI 仍包含未表示的 boundary，不能将其总数直接计为已完整观测部分的方法失效。

![Base / rectangle / triangle target geometry](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/geometry_three_way.png)

### 完整求解与独立状态检查

本表 unsafe/safe 来自既有 **observed-corner、初始 heading/speed slice** 的独立轨迹/不可避免碰撞 certificates；它们原先都被 baseline 判为非负。不是 navigation success/collision rate，也不是穷尽所有 physical-safe states。最后一列另做了更宽的检查：对该 slice 的所有 observed-corner、physical-free interior nodes 搜索 admissible constant-turn circles，要求整圆在原 PDE domain 内、对 full physical scene 有正 clearance，不使用 numerical-reference disagreement 预筛选。这里扩展的是被检查的 nodes，控制族只包含 constant-speed circles；已有 braking / prefix-circle witnesses 仍单独保留。`0/0` 表示没有找到这一类 in-domain circle witness，不能解释为 safety 已通过。

| Case | Solver | 与 matched `J_h` 的最大 discrepancy | 已存 unsafe 中识别为负值 | 已存 safe 中误判为负值 | 扩展 circle audit：新增负值 / safe |
|---|---|---:|---:|---:|---:|
| Burger A01 | PASS | 6.73e-11 | 4/5 | 0/0 | 0/0 |
| Burger A05 | PASS | 4.06e-11 | 8/8 | 0/5 | 1/32 |
| Burger A06 | PASS | 5.88e-11 | 6/6 | 0/0 | 0/0 |
| Burger A09 | PASS | 3.80e-11 | 4/4 | 0/7 | 0/28 |
| Burger A10 | PASS | 3.79e-11 | 3/3 | 0/9 | 0/34 |
| forward-only QBot A04 | PASS | 4.73e-10 | 0/0 | 0/3 | 0/0 |
| forward-only QBot A05 | PASS | 1.39e-09 | 0/0 | 0/2 | 0/60 |
| forward-only QBot A07 | PASS | 1.56e-09 | 1/1 | 0/3 | 0/0 |
| forward-only QBot A08 | PASS | 6.85e-10 | 0/0 | 0/2 | 0/0 |
| forward-only QBot A09 | PASS | 5.93e-10 | 1/1 | 1/3 | 0/16 |
| forward-only QBot A12 | PASS | 1.02e-09 | 0/0 | 0/3 | 0/0 |

- **Burger A09：** 保留 4/4 unsafe 修正，同时大 rectangle 版本的 7/7 safe 负值分类恢复为 **0/7**。更宽 circle audit 的 28 个独立 safe states 中，负值数为 baseline **14**、大 rectangle **23**、triangle **14**。
- **forward-only QBot A04：** 已存 safe 样本的负值数从大 rectangle **1/3** 变为 triangle **0/3**。该组没有 independently proved unsafe samples，不能称为修复了已证 collision。
- **5 Burger 汇总：** 已存 unsafe 识别 **25/26**；safe 负值 **0/21**。更宽 circle audit 新增 **1** 个负值（相对 baseline），所以不能只用 A09 的恢复结果概括所有 cases。
- **6 forward-only QBot 汇总：** 已存 unsafe 识别 **2/2**；safe 负值 **1/16**。更宽 circle audit 新增 **0** 个负值。QBot physical-reference acceptance 限制仍然保留，独立 certificates 与 numerical reference 分开解释。
- Matched-geometry solver strict passes：**11/11**。这只验证当前 target 下的离散求解，不替代 physical coverage。

![Complete-update BRT with the three targets](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/brt_three_way.png)

蓝线是 physical C-space boundary，紫色是 complete-update `W<0` / `W=0`，不是把 physical BRT 当真值。绿色空心圈是 independent physical-safe states；红叉是 independent physical-unsafe states。三列 world coordinates / heading / speed 一致。

### A01：为什么还不能说 general coverage 已解决？

残留点 `(−0.115491, −0.170254) m` 的 physical clearance 约为零，即在真实 C-space boundary 上，不是严格 physical-free 起点。Triangle target 在这里仍为正：`ell = W = 0.00348110` model units，对应 **0.34811 mm** 的 positive level。因此该点的缺陷来自 target 没覆盖到，不是 max/min 未收敛；此 level 也不是整个 gap 的宽度。

该点还位于本次 scan 已记录的一个 occupied cell 加 robot footprint 后的区域内，clearance 为 **−23.368 mm**。说明原始 observation 已提供 collision evidence，后续 face/rectangle/triangle 表示没有保留它；这不等于 occupancy representation 对真实 geometry 无误差。

原 1 mm boundary sampling 距该点最近为 **0.52855 mm**，恰好漏过 narrow gap。局部改用 **10 μm** sampling 后，2000 个 points 中 **86 个**未覆盖。这里只加密诊断，没有根据该点修改 triangle 大小、加入 epsilon 或改变正式实验参数。

![A01 residual target gap](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/burger_A01_residual_geometry.png)

**下一步选择：** 保留 triangle 作为减保守性的 ablation，但不再围绕 A01 调一个专用 patch size。更 general 的方向是保留 detector 已观测部分的 filled collision geometry（例如明确 observation scope 的 occupancy / polygon 加 footprint），用该 geometry 定义 `ell`；cached primitives 负责 initializer，并由 certificate + local update 处理。Coverage 条件应针对这份明确的 observed target 建立，而不是由 rectangle 的长度/厚度间接决定。如何从有限 scan 保证真实 obstacle coverage，仍需要额外 sensing / geometry assumptions，不能由这个实验自动得到。

### 复现

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
export OPENBLAS_NUM_THREADS=1
export NUMBA_NUM_THREADS=1

/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_terminal

/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --joint-patches --joint-target triangle --workers 3 \
  --cases burger_A01 burger_A05 burger_A06 burger_A09 burger_A10 \
  qbot_forward_A04 qbot_forward_A05 qbot_forward_A07 \
  qbot_forward_A08 qbot_forward_A09 qbot_forward_A12

/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_terminal --analyze-pde
```

结果：[预先固定的 protocol](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/protocol.json)、[32-case geometry](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/geometry_summary.json)、[11-case paired analysis 与 safe-circle samples](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/paired_summary.json)、[A01 residual](../nav_core/benchmarks/results/experiment_a/a11_joint_triangles/burger_A01_residual_geometry.json)。实现：[triangle terminal](../fast-brt/fast_brt/joint_terminal.py)、[benchmark / visualization](../nav_core/benchmarks/a_joint_terminal.py)。大 rectangle 的 runner source 已单独 archive，历史结果未被重写。


<!-- TRIANGLE_ABLATION_END -->

<a id="joint-placement-prototype"></a>
## Joint-aware placement 原型：补 joint，并单独检查保守性（2026-12-24）

**已经实现 opt-in 原型，并对 Burger A09 / forward-only QBot A04 完成完整 max/min 对照。** 修复位置在 connected detected C-space faces → primitive rectangles，保留已有 faces、实际 cached `V₀`、length-dependent value shift 和 pose transform。没有用 physical geometry 或 BRT reference 决定 patch，也没有改变 online navigation defaults。

### 构造规则

1. 只匹配**同一 occupancy component、共享 endpoint** 的两条原始 faces；endpoint tolerance 为 `1e-9` model units。两条离开 endpoint 的 rays 必须分别在另一条 face 的 free side。Convex / collinear joints、分离的 observations、不同 components 不补；不会递归连接新 patches。
2. 设共享端点为 `p`，outward normals 为 `n_i,n_j`，原 rectangles 的完整 inward 厚度为 `d_i,d_j`。先定义由两条 endcaps 形成的 triangle `T_ij`，再用一个 cached primitive rectangle 包含它。
3. 新 rectangle 的 front edge 经过 `p`，normal 沿两法向的角平分线 `n`，tangent 为单位向量 `t`。以下长度同时满足 tangent coverage 与 primitive 的 length/thickness 关系；实际代码额外加浮点 outward margin，并检查 `L_ref` thickness cap 和三个顶点的 containment。

$$
T_{ij}=\operatorname{conv}\{p,\ p-d_i n_i,\ p-d_j n_j\},
\qquad n=\frac{n_i+n_j}{\|n_i+n_j\|}.
$$

$$
d=\max_{z\in T_{ij}}[-n^\top(z-p)],\qquad
L=\max\left\{2\max_{z\in T_{ij}}|t^\top(z-p)|,\sqrt{\alpha}\,d,L_{\min}\right\}.
$$

这意味着 **rectangle target 和 primitive union 同时增加同一个 patch**。不能只在 `ell` 中补 geometry，却仍用未补的 primitive union 而跳过 initializer certificate。当前原型走完整 `U → max certificate → complete min`。

可以局部保证两件事：原 rectangles 完整保留；`T_ij` 被新增 rectangle 包含。新增 rectangle 全在 `nᵀ(x−p) ≤ 0` 内，所以不会进入两 parent faces 的**共同 strict free wedge**：若 `n_iᵀ(x−p)>0` 且 `n_jᵀ(x−p)>0`，则 `nᵀ(x−p)>0`，与 patch 不相交。这**不是**整个 physical obstacle 的 containment proof，也不是保留所有真实 free space 或 BRT 不增加保守性的保证。

### 实测结果

| 检查 | Burger A09 | forward-only QBot A04 |
|---|---:|---:|
| 新增 cached primitive rectangles | 1 | 1 |
| Physical C-space corner 的 rectangle signed clearance | +12.571 → **−28.886 mm** | +51.341 → **−54.609 mm** |
| 严格 initializer certificate | 通过，284 sweeps | 通过，1017 sweeps |
| Complete min sweeps | 239 | 2686 |
| 与各自新 target 的 discrete reference 的最大 value discrepancy | 4.01e-11 | 4.73e-10 |
| 同 geometry 的离散符号差异 `miss / extra` | 0 / 0 | 0 / 0 |
| Independent reference bracket width | 7.38e-12 | 1.04e-10 |
| 全流程测量时间，含两条 reference solves | 5.5 s | 397.9 s |

这里 `miss / extra` 是与**加入 patch 后相同 represented geometry/operator** 的 discrete reference 比较，不是 physical BRT 的符号验收。时间来自本地两个 workers 的一次运行，不是在线性能或加速 benchmark。QBot 的 physical-reference acceptance 限制仍保留。

- **Burger A09：** archived observed-corner audit 中，4 个独立证明为 physical-unsafe 的漏判 samples 全部变为 `W<0`。典型 state `(0.074232, 0.132796, θ=−132°, v=0.1)` 的 `W` 从 **+0.059602 → −1.596990**。该 corner ROI 的 1 mm physical-boundary samples 中，未覆盖数 **26 → 0**。
- **新增保守性必须保留：** 同一 A09 audit 的 7 个 physical-safe witness samples 也全部变为 `W<0`。这 7 条已存 physical-safe circles 原本也都与 baseline represented rectangles 相交，因此不能将所有保守性单独归因于新 patch 的几何面积；这里能确认的是 patch 后最终 field 新增了 7 个 physical false-unsafe classifications。尚未分解 fitting、patch target 和 PDE discretization 的各自贡献。
- **forward-only QBot A04：** 红叉 corner 的 geometry 缺口闭合；baseline observed-corner audit 只有 3 safe / 0 independently proved unsafe / 3 unresolved，不能声称修复了已证实的 navigation collision。其中 1 个 safe sample 也新变为负值，另外 2 个仍非负。全 corner ROI 的 boundary samples 仍有未覆盖项，**1516 → 1407**，包括单次 scan 未表示的区域；不能把这个总数当作 fully observed faces 的 failure rate。
- **32 cases geometry audit：** 共添加 16 个 patches（Burger 7、QBot 9）；8 个 A13–A16 negative controls 都添加 0 个。它们的 geometry 和检查的 start→goal 直线 clearance 完全不变，不代表这些通道 baseline 已经正确。尤其 A15 原有保守阻塞并未因此修复。
- 原 XY grids 上，新增 target 中属于 physical-free 的 grid nodes 总共 **34**；A09 为 **4**，QBot A04 为 **0**。这是离散 geometry samples，既不是连续新增面积，也不是 BRT 状态计数；QBot 的零值也不能证明连续空间没有新增保守区域。

![Joint placement geometry before/after](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/geometry_before_after.png)

![Complete-update BRT before/after](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/brt_before_after.png)

第一图：橙色为原 rectangles，紫色为**新增 rectangle geometry，不是 BRT**；红叉为 physical C-space corner。第二图：紫色填充/实线是 complete-update `W<0`/`W=0`，蓝线只是 physical C-space boundary，**没有画未经验收的 QBot physical BRT**。红叉为 independently proved physical-unsafe state，绿色空心圈为 independent physical-safe witness state；均取存档 initial heading/speed slice，不是 navigation trajectory。

**当前决策：保留 opt-in，不设为 default。** Joint completion 的方向已由 A09 的独立反例验证，但覆盖整个 endcap triangle 的单 rectangle 可能比实际需要更大。下一步应以已观测 corner coverage 为约束，比较更紧的 patch / 多个短 primitives，显式衡量上述 physical-safe samples 和 passage clearance，不能直接把 patch 缩到恰好通过这两个 ground-truth cases。跨 components、缺失 faces、global coverage 与 online cache/revision 暂不由此原型解决。

### 复现与实现

以下命令在 `nav_core` 运行。Baseline artifacts 不覆盖；大 NPZ 留在本地，JSON 和 PNG 保留检查证据。

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache
export OPENBLAS_NUM_THREADS=1
export NUMBA_NUM_THREADS=1

# All 32 frozen-scan geometry checks; this does not solve 32 PDEs.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_placement

# Two complete actual-V0 -> max certificate -> min update -> reference checks.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_detection_certificate \
  --joint-patches --cases burger_A09 qbot_forward_A04 --workers 2 \
  --out benchmarks/results/experiment_a/a11_joint_patches

# Before/after fields, independent state certificates and figures.
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a_joint_placement --analyze-pde
```

实现：[joint placement kernel](../fast-brt/fast_brt/joint_placement.py)、[geometry / paired analysis](../nav_core/benchmarks/a_joint_placement.py)、[完整 solver 的 opt-in](../nav_core/benchmarks/a_detection_certificate.py)。结果：[32-case geometry summary](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/geometry_summary.json)、[paired PDE summary](../nav_core/benchmarks/results/experiment_a/a11_joint_patches/paired_pde_summary.json)。Kernel + query tests 21 项、已有 gap-certificate tests 8 项通过。

<a id="sensing-scope-gate"></a>
## 筛选条件更新：先排除 observation 不完整（2026-12-24）

**A1.1 主诊断只研究 sensing scope 足够、相关 obstacle geometry 已被观测的情况。** 如果 obstacle 超出 LiDAR range，或相关 boundary 被遮挡、尚未完整观测，那么 `unknown=free` 下方法与全 physical-scene BRT 不同是预期的信息限制；不能将这类缺口计为 detection conversion / local-update failure。它们也不应统称为待修复的 leaking corner。

这里的 radius 是 **LiDAR range `R_sensor`**，不是 robot footprint radius `r_robot`。筛选分三层，避免把 observation 与方法输出混在一起：

| 层级 | 判断什么 | 用途 |
|---|---|---|
| `G_range` | 当前 LiDAR sensing disk 完整包含 case 的 physical obstacles | 先排除 range truncation；检查的是 `case.boxes`，不包括外围 room walls |
| `G_observation` | 本次比较涉及的 physical boundary 确实无遮挡，并有 scan evidence；若宣称完整 obstacle coverage，需要完整观测证据 | 排除 occlusion / 尚未观测的 geometry；在 range 内不自动等于 fully detected |
| `G_representation` | Detection → footprint offset → rectangles 是否覆盖声明要表示的 collision geometry | 方法的**待验证结果**，不能预先只选通过 cases 而隐藏 conversion failure |

对 boxes，`G_range` 可精确检查所有顶点：最远点一定在顶点处。所有 32 个 snapshots 已补记 `sensing_scope`。当前结果：

| Dynamics | `G_range` 通过 / 16 | Cases |
|---|---:|---|
| Burger | **6** | A01、A05、A06、A09、A10、A13 |
| forward-only QBot | **7** | A04、A05、A07、A08、A09、A12、A13 |

**Burger A04/A08/A11、QBot A03 均未通过这个 range gate。** 前一轮的 component-split / missing-face 分析保留为历史结构诊断，但它们现在移出“完整 sensing 下的方法缺陷”主组。不能据这些 cases 要求 detector 重建 range 以外的真实 obstacle。

主组中仅经过 `G_range` 筛选的旧 observed-corner unsafe samples 为 Burger **26**、QBot **2**，不再使用未筛选的 208 / 4 作为主组结果。这些仍是 finite samples，而非完成 `G_observation` 的全域验收；QBot A13 缺 physical field，其他 QBot physical-reference acceptance 的限制保持不变。

### A09：排除 range truncation 后仍然存在的 conversion 缺口

- 全部 physical obstacle 顶点最大距离 **0.662049 m < R_sensor=0.8 m**，range margin 为 **0.137951 m**。
- 两条朝向 LiDAR 的 physical faces，各自 **501/501** geometry samples 无遮挡且在 range 内；原 360 beams 中分别有 **42 / 40** 个 first-return hits 落在这两条 faces 上。
- 这支持将 A09 作为 **已观测 front-facing corner → representation** 的主反例。有限 ray/geometry sampling 不是闭合 obstacle 全部表面（尤其 backside）均已完整观测的证明，不能据此宣称全 physical-scene coverage 已通过。
- 在该已观测 corner 附近，detected C-space faces 共享端点，但 rectangles 留下 **7.431 mm** 的 endcap gap，详见下一节。该点相对每条 supporting line 都在 inward 一侧，但超出有限端点范围；不是因为 rectangle 厚度不足，也不是因为 obstacle 超出 sensing range。

**如果“完整覆盖”指的是已经证明 `K_physical ⊆ K_represented`，那么 A09 并不满足这个条件。** 它显示的是 observation → represented collision geometry 的 coverage 丢失，不能称作“完整 geometry 已正确输入，但 local update 仍未修复”。在真正满足 target containment、共同 dynamics/horizon 等条件时，连续 BRT 应具有相应包含关系；离散比较还要满足 terminal ordering、共同 monotone operator / boundary 和收敛条件。到那一步若仍有符号缺口，才分别检查 numerical discretization、boundary、initializer certificate 和 stopping，而不是用未观测障碍物解释。

接下来的顺序因此是：**先 `G_range`，再针对比较区域审核 `G_observation`；优先用 A09 验证已观测 corner 的 rectangle coverage；最后才把 coverage 通过的 geometry 交给完整 max/min 去验证 physical inclusion。** 暂不根据 incomplete-range cases 推进跨 component 补片。下方旧结果不删除，但按本节筛选解释。

<a id="endpoint-diagnosis"></a>
## 当前诊断：并非所有缺口都是「detected faces 没接上」

本节记录 baseline 的 geometry diagnosis；上方 opt-in joint prototype 另行重跑了两例完整 PDE，未改变 navigation defaults。A1.1 的 `unknown=free`、一次初始 scan、complete max/min 结果构成 **A1.1 baseline 1**。主 A1 的 ideal represented geometry 与其 32/32 strict passes 保持独立。

当前最重要的修正是：**检测出的线段、由线段放置出的 filled rectangles、真实 physical C-space collision set，是三个不同对象。** 不能把图上所有蓝紫差异统称为 leaking corner，更不能只凭橙色线段在真实 boundary 外侧，就认定 represented target 包含真实 target。

```text
一次 LiDAR scan → occupancy components → fitted physical faces
    → footprint offset / 同一 boundary run 内的 line intersections
    → detected C-space faces → 有限长度、有限厚度的 inward rectangles
    → 实际 cached V₀ length/pose reuse → U → max certificate → complete min
```

最后三步只对这些 rectangles 构成的 target 工作。若 target 漏掉了 physical C-space 区域，再迭代不会自动恢复真实 obstacle。相反，若 represented target 本身正确，primitive union 的漏判才是 local update 应解决的 joint-dynamics / leaking-corner 问题。

<a id="joint-construction-step"></a>
### QBot A04 与 Burger A09：缺口发生在哪一步？

**两者有相同的局部结构：offset 后的两条 faces 已连接，但分别构造的 inward rectangles 未覆盖 joint 内侧。** 这里 QBot 指 forward-only QBot。实验统一称为 **A1.1**；文件名中的 `a1_detection_free` 只作为稳定 artifact path 保留。

![Burger A09 and forward-only QBot A04 joint comparison](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/burger_a09_qbot_a04_joint.png)

这张对照图统一在 **physical C-space 的 corner point** 检查：蓝线为真实 C-space boundary，橙线为 detected C-space faces，橙色填充为 rectangles，红叉为真实 corner。两图 world-coordinate 尺度不同；这是 geometry 对照，不是 BRT 或 performance 对比。

| 检查项 | Burger A09 | forward-only QBot A04 |
|---|---:|---:|
| 相邻 detected face indices（0-based） | 0 / 1 | 1 / 2 |
| 共同 endpoint | `(0.088669, 0.147844) m` | `(-0.292128, 0.435211) m` |
| 两条 faces 的 endpoint gap | **0** | **0** |
| 真实 C-space corner 到 rectangle union 的距离 | **12.571 mm** | **51.341 mm** |
| 该点在两条 face 的 inward 一侧？ | 是 | 是 |
| 该点超出两条有限 faces 的 tangent endpoint 范围？ | 是 | 是 |

**这里 A09 的 12.571 mm 与前面 7.431 mm 对应不同位置。** 本图红叉是 physical C-space corner；7.431 mm 对应已有 witness 首次碰撞的 boundary-entry point。两者都是到 rectangle union 的距离，不是缺口整体宽度。

按代码路径逐步看：

1. **LiDAR → occupancy → contour runs。** 扫描被写入 grid，`extract_obstacles` 从 free/non-free contour 中提取属于 obstacle components 的 runs。两例的相关 faces 属于同一 component，最终也确实接上了；这里没有发现“丢掉了一条相关 face”的证据。
2. **Line fitting + outward support + footprint offset。** `_run_faces` 用 `shift = max(0, max(dev)) + offset` 将每条拟合线向 free side 移动，`offset` 为 robot radius。相邻 shifted lines 的交点成为共享 endpoint。Rasterization / fitting 会使 detected corner 与真实 C-space corner 不完全重合；向外支持本来是为了保守包含 contour samples。
3. **这一阶段返回的是 `(a, b, normal)` faces，不是已经填充完整的 collision polygon。** Detector 只保证这两条边相接；没有在输出中保存一个随后可直接用于 PDE 的完整 joint interior。
4. **问题在 face → rectangle union 这一步具体出现。** `PrimitiveV0.place()` 分别计算每条 face 的 `half_len=L/2`、`half_wid=min(L,L_ref)/(2√α)`，并把 center 移到 face 内侧。Rectangle 的 tangent 范围仍只到两端。函数没有针对相邻 faces 构造 joint completion，也没有验证 rectangle union 包含它们共同表达的 inward corner region。
5. **PDE 使用的 target 已经缺少该区域。** A1.1 的 `ell` 来自这些 rectangles；实际 cached `V₀` reuse、max certificate 和 complete min 随后求解的是这个 target。后续迭代不会依据真实 obstacle 自动补 target。

因此更精确的定位是：**outward-fitted connected faces → 各自独立的有限 inward rectangles，没有保持 joint 的区域覆盖。** 不是先保存了完整 polygon，后来又把一块删掉；该 joint 区域没有被构造出来。上游 fitting 决定 corner 的偏移量，后续的独立 rectangle 表示没有保证这种局部 outward fitting 在区域层面仍然保守。不能据此声称 detector 在所有位置已经完全正确，但这两个点不需要用漏检或 PDE 数值误差来解释。

这个机制是 2D geometry 问题，不由 QBot 多一个 speed dimension 引起。QBot A04 在原 observed-corner audit 中的 6 个候选 state samples 为 **3 safe / 0 independently proved unsafe / 3 unresolved**；physical-reference overlay 仍未通过独立验收，因此“同类 geometry gap”不等于已经证明相同的 BRT failure 或 navigation collision。

代码入口：[face fitting / offset / intersection](../nav_core/nav_core/mapping/obstacles.py)、[faces → primitive placement](../nav_core/nav_core/safety/scene.py)、[独立 rectangle 构造](../fast-brt/fast_brt/query.py)、[A1.1 rectangle terminal](../nav_core/benchmarks/a_detection_certificate.py)。本节定位 baseline 原因；上方 prototype 单独验证 joint patch，production placement defaults 未改变。

### 1. Burger A09：faces 连着，但 rectangles 的端点后方有洞

![A01/A09 endpoint geometry details](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/endpoint_gaps.png)

此图只画 **geometry**：蓝色实线/浅蓝填充是 physical C-space boundary/collision region，**不是 BRT**；橙色粗线是 detected C-space obstacle boundary；浅橙色是实际 represented rectangles。红叉是下面检查的 physical boundary point。坐标均为 world meters。

A09 的两条 faces 共享端点 `(0.088669, 0.147844) m`，endpoint gap 恰好为 0。因此之前若将它理解成「两条 detected lines 断开了」，并不准确。

沿已保存的 rectangle-safe witness，从审计 state `(0.074232, 0.132796, θ=-132°)`、`v=0.1 m/s` 出发，先执行 `ω=-1 rad/s`。该 state 的 physical clearance 是 **4.792 mm**，不是碰撞起点。首次进入 physical C-space 的时刻为 **0.050372 s**，位置为 `(0.070769, 0.129139) m`；此处的 rectangle-union clearance 却仍为 **+7.431 mm**。

对 face 定义 tangent coordinate `s=(p-a)·t`，outward-normal coordinate `d=(p-a)·n`。A09 的 inward rectangle 必须同时满足 `0 ≤ s ≤ L` 和 `-2h ≤ d ≤ 0`：在 infinite supporting line 的 inward 一侧，还不够。

| A09 的 boundary-entry point | Face 0 | Face 1 |
|---|---:|---:|
| `L` | 459.695 mm | 467.426 mm |
| `s` | 467.126 mm | −16.488 mm |
| `d` | −24.800 mm | −19.961 mm |
| 超出端点范围 | **7.431 mm**，超过 `b` | **16.488 mm**，越过 `a` |

两条 faces 的向内方向都对，但该点在两个有限 rectangle 的 **endcaps 外侧**，形成 inward corner 后方的 wedge gap。诊断中把每个 rectangle 的 inward 厚度额外增加 2 m、保持 front edge 和 endcaps 不变，A09 的 +7.431 mm gap 完全不变。因此 **只增大厚度 / α 调参并不能修复这个具体缺口**；需要考虑 joint/endcap coverage。

这不是仅凭一条撞墙轨迹断言 unsafe：历史独立 all-control enclosure 已证明该 query state 对 physical scene 不可避免碰撞；另一方面，已有完整 prefix + perpetual circle 对 represented rectangles 的 clearance lower bound 为 **3.152 mm**。同一 state 下 complete update 的 `W=+0.05960166` 与独立 ODP rectangle-target 结果一致，而 ODP physical-target 为负。两种 geometry 的 viability 确实不同。

**这些 query states 来自保存的初始 heading/speed slice，不是 scenario 的初始机器人位置，也不是一次 navigation rollout。** 不能把它们直接算作 A2 collision；它们是在检查 field 的 physical validity。

A01 有类似的共享端点/endcap 缺口：红叉距 represented rectangles **21.402 mm**。但该 query state 已在 physical boundary 上（clearance 约零），所以它只作为 boundary-coverage 反例；严格从 physical-free state 进入碰撞的例子采用 A09。A01 若把所有远处 rectangles 一起加厚，其他 rectangle 可以遮住红叉，因此不把 A09 的厚度结论无条件推广到 A01。

### 2. A04 / A11：不同 occupancy components，C-space faces 没有做联合连接

**Historical / incomplete-range diagnostics：以下 A04/A08/A11 不满足新的 `G_range`，移出主组；图中局部 gap 不能单独作为完整 sensing 下的方法失败证据。**

![Component and missing-face diagnostics](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/detection_components.png)

图中 `f` 是 face index，`c` 是 occupancy-component ID，红色 `+` 是 case 的 corner focus。蓝色仍是 physical C-space geometry，不是 BRT。所有颜色沿用主 A1 gallery。

重新载入保存的 scan `hits/passes/state`，校验 map hash，然后调用当前 `extract_obstacles`；**32/32 snapshots 均复现原 faces（坐标/normal 误差 ≤ 1e-12）**。在这份复现中：

| Case | corner 附近 faces | component IDs | 最近端点间距 | 可以确认的原因 |
|---|---|---|---:|---|
| Burger A04 | `f3 / f4` | `2 / 1` | **79.649 mm** | 两条 run 分开处理，没有 corner join |
| Burger A11 | `f0 / f3` | `1 / 2` | **98.965 mm** | 同样没有跨 component 的 C-space join |
| Burger A08 | 仅 `f0` 靠近 corner | `2` | 最近 face 离 focus **152.954 mm** | 此 snapshot 缺失另一侧 local face，不只是 joint 太薄 |

`extract_obstacles` 先按 occupancy components 拆 contour runs，再在每个 run 内执行 fitting、offset 和相邻 line intersection。**物理 occupancy 的连通性与 footprint inflation 后 C-space 的连通性不是一回事**；即使原 components 不相连，膨胀后的 collision regions 也可能相交。当前流程没有对这些分开得到的 inflated faces 做统一 C-space union / boundary reconstruction。

A04、A08、A11 把 `min_len` 改成 0 后，face 数仍是 6、3、4；因此这三个例子不能归因于最后一步「短 face 被过滤掉」。这尚未分清每个 component split 究竟来自有限 range、occlusion、rasterization 或 component labeling。A08 的事实是已记录的 snapshot 中相关 local geometry 不完整，不能直接断言只改 fitting tolerance 就能恢复。

forward-only QBot A03 的两条主要 faces 则已连接（同 component）；图上仍能看见与 A09 同类的 endcap wedge。QBot A07/A09 也具有共享端点的局部结构。**这里是 geometry 证据；并未逐个建立与 A09 同样完整的 rectangle-safe witness。**

### 3. 哪些 cases 需要继续处理？不要把 sign mismatch 全当成真实危险

下面统计沿用已保存的 gap audit：只看 **observed robot-center + corner ROI + 初始 heading/speed slice** 中 `W >= 0`、旧 physical numerical reference `< 0`、physical clearance `>= 0` 的离散 state samples。

- `safe`：找到了独立 physical-safe trajectory，说明该点的旧 reference 过于保守。
- `unsafe`：独立 all-control enclosure 证明 physical collision 不可避免；不依赖 reference 的 value 准确性。
- `unresolved`：两种充分判据都未解决，不能当成 safe 或 unsafe。

| Case | Burger: safe / unsafe / unresolved | forward-only QBot: safe / unsafe / unresolved |
|---|---:|---:|
| A01 | 0 / 5 / 0 | 0 / 0 / 4 |
| A02 | 0 / 7 / 0 | 0 / 0 / 0 |
| A03 | 0 / 0 / 0 | 1 / 2 / 0 |
| A04 | 4 / 55 / 31 | 3 / 0 / 3 |
| A05 | 5 / 8 / 0 | 2 / 0 / 2 |
| A06 | 0 / 6 / 0 | 0 / 0 / 0 |
| A07 | 0 / 0 / 0 | 3 / 1 / 1 |
| A08 | 2 / 58 / 87 | 2 / 0 / 8 |
| A09 | 7 / 4 / 6 | 3 / 1 / 4 |
| A10 | 9 / 3 / 8 | 0 / 0 / 0 |
| A11 | 5 / 62 / 92 | 缺 physical field |
| A12 | 0 / 0 / 6 | 3 / 0 / 7 |
| A13 | 0 / 0 / 0 | 缺 physical field |
| A14 | 0 / 0 / 0 | 缺 physical field |
| A15 | 0 / 0 / 0 | 缺 physical field |
| A16 | 0 / 0 / 0 | 缺 physical field |


Burger 的 **A01/A02/A04/A05/A06/A08/A09/A10/A11** 有独立确认的 corner-region physical-unsafe samples，共 **208** 个。它们不是同一种原因：A01/A02/A05/A06/A09/A10 的最近两条 faces 共享端点；A04/A11 有 component split；A08 缺 local face。共享端点组除了 A01/A09，当前只完成结构检查和 boundary sampling，不能声称已为每个 state 建立唯一因果解释。

QBot 已确认的对应 samples 为 **A03：2、A07：1、A09：1**。已有 11 个 QBot physical fields 均未通过独立 reference acceptance；A11/A13/A14/A15/A16 缺 physical field，标为缺失而不是零失败。上述 4 个 unsafe certificates 本身不依赖该 reference 的收敛，但这份被 reference 筛选过的样本列表并不完整。

额外对 32 个 cases 做了 geometry-only boundary sampling：按 ≤1 mm 的间距取 exact disk-inflated physical boxes 的边界点，去掉被其他 inflated box 遮住的内部边界，再限制到原 corner ROI。全部 detected faces 的 sampled points 都落在其 represented union 内（最大数值偏差 **7.11e-16 m**）；问题不是 placement 普遍把 supplied front edges 丢了。另一方面，physical boundary 仍有 uncovered points，详见 [逐 case JSON](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/summary.json)。

**Boundary samples 与上表 state samples 是不同统计。** Boundary sampling 没有 visibility 筛选，可能包含 unseen backside；零缺口只表示这些样本未发现反例，不是全边界 coverage proof，也不能拿全局 uncovered 数量当 detector 失败率。

### 4. 修复顺序与验收条件

以下是候选技术路线；执行顺序服从上方 [sensing-scope gate](#sensing-scope-gate)。先完成观测范围筛选，不以 incomplete-range 的 A04/A11 作为立即修复要求。

1. **先解决 represented geometry 的 joint/endcap coverage。** 用 A09 做最小反例，构造有几何依据的 joint completion / overlapping rectangle placement，并保留 actual cached V₀。补片应覆盖需要保护的 C-space joint，不能只把 BRT 零线往外画，也不能靠 blind padding 把通道填死。该补法尚未实现。
2. **再处理跨 component 的 inflated geometry。** 先确认 C-space 中哪些 runs 应连接，再从合并后的 obstacle region 提取边界；不能只因两个 endpoints 接近就跨 unknown region 连接。A04/A11 是回归 cases。
3. **明确 sensing scope。** A08 等缺失 local face 的情况，必须区分未观测与已观测但丢失。`unknown=free` 保持原 setting；需要更完整 observation 或显式限制安全声明的适用区域，不能凭 max/min iteration 推断未见 geometry。
4. 每次只改变一个 geometry 环节，依次检查 physical coverage / 通道保留、actual V₀ union、max certificate、complete min 与新 matched `J_h`。先在上述反例通过，再扩到 32 cases，最后恢复 A1.2 online budgets。

这个顺序保留两个核心：**cached primitive V₀** 和 **joint HJ local update**。本轮定位的是输入 target 与 physical scene 的差异，不是否定 A1 对固定 represented geometry 的验证。

复现本轮诊断（无需 ODP、V₀ query 或 PDE solve；需要本地保存的 scan NPZ 与 JSON）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_boundary_coverage
```

[诊断源码](../nav_core/benchmarks/a1_boundary_coverage.py) · [结果 JSON](../nav_core/benchmarks/results/experiment_a/a1_boundary_coverage/summary.json)。输出放在单独目录，不覆盖旧 baseline records。下面保留旧结果、reference controls、所有原图及其限制。


<a id="figures"></a>
## Frozen-detection baseline：A1.1 结果

<a id="detection-followup"></a>

**以下内容属于加入 detection 后的独立验证，不是主 A1 的通过条件。** Pipeline：一次 LiDAR scan → 当前 detection → inward rectangles → 冻结 geometry → actual cached V₀ → max certificate → complete min update。使用 unknown=free；Burger/QBot sensor ranges 为 0.8/2 m，occupancy spacing 为 0.02/0.04 m。Matched solver agreement 与 physical coverage 分别验收。

| Frozen setting | Burger | forward-only QBot |
|---|---:|---:|
| LiDAR range | 0.8 m | 2 m |
| Rays / noise std | 360 / 0 | 360 / 0 |
| Occupancy spacing | 0.02 m | 0.04 m |
| Footprint radius | 0.124 m | 0.285 m |
| `face_tol_cells` / physical tolerance | 1.5 / 0.03 m | 1.5 / 0.06 m |
| `short_face_support` | true | true |
| Unknown / placement | free / inward | free / inward |


### A1.1 第一组结果：Frozen-detection baseline

这是 A1.1 的 **unknown=free + complete max/min** baseline。Occupied/window-solver 对照仍保留各自配置与验收范围。结果必须分成 matched solver agreement 与 physical coverage 两项；orange boundaries 看起来包住 obstacles 不是 coverage 验收。包含关系的充分条件见 [02 §6.1](02_online_detection.md#boundary-brt-inclusion)。

<!-- DETECTION_FREE_RESULTS_START -->
**进度：32/32 已完成，31 个通过 solver 验收，0 个待完成。** Practical agreement：32/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。 A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。 未通过（不能声称收敛）：qbot_forward_A11.

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

统计全部 interior state samples，使用相同 detected rectangles / grid / operator / terminal / boundary。Physical diagnostics 不计入 solver 验收。

32/32 geometry/scan replays 已审计；独立 numpy query 最大差异 0. [Audit](../nav_core/benchmarks/results/experiment_a/a1_detection_free/geometry_parity.json).

[32-case detection gallery](experiment_a1_1_detection.md#detection-gallery) · [All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)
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



**2026-12-24 coverage audit：** 当前 Burger A01/A09 的 same-geometry miss/extra 均为零，但相对于 physical numerical reference，在 nearest initial heading/speed 的 collision-free XY slice 上仍分别有 **46 / 58** 个 miss；16 个 Burger cases 中 13 个有此类差异。因而本章的 practical agreement 是 solver-consistency 结论，不是 physical-scene coverage 已通过。见 [逐 case 统计与并排诊断图](experiment_a1_1_detection.md#reference-scope-audit)。

[32-case detection gallery](experiment_a1_1_detection.md#detection-gallery) 保留四图布局和逐 case 大图链接：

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
### Physical numerical reference 不等于真实 BRT：A01/A09 的进一步对照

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
### Independent optimized_dp control：16/16 完成（2026-12-24）

Burger A01/A09 的 16 个 sequential jobs 已在 mars-14 完成并回传，archive 与逐文件 checksum 均通过。主 target 直接来自完整 **physical obstacles + robot radius**，从 terminal 初始化，不使用 cached primitive。使用 `uMode=max`、无 disturbance、`minVWithV0`、periodic theta，以及 ODP native XY derivative boundary；它与原 fixed-Dirichlet stationary reference 的离散问题不同。ODP commit 和实际 source hashes 保存在 [comparison summary](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/summary.json)。

这是 **finite-horizon numerical BRT**，不是解析 ground truth，也不是 stationary M5 的直接误差验收。所有 horizon 都从原始 terminal 独立求解。图集与 legend 见 [ODP visualization](experiment_a1_1_detection.md#odp-visualization)；原始 job 与回传命令见 [07 §1.2](07_reproduction_and_deployment.md#odp-physical-reference)。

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
### 用独立 safety knowledge 检查两套 reference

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

**与 [ODP control](#odp-reference-controls) 的 0/1 不矛盾**：那里只检查 11/23 个原先选定的 witnesses；这里先按 geometry 独立搜索整个 slice，controls 也更密。新发现的 4/8 个 fine-ODP 反例同时被旧 reference 误判；旧 reference 额外误判 58/76 个。所有数字仍只是该证实安全集合的测试结果，不是全域 error rate。

**不是只有贴边才出问题。** 当要求整圈 clearance $>5$ mm 时，A01/A09 分别还有 614/1639 个安全 states；旧 reference 误判 **32/41** 个，而 fine ODP 为 **0/0**。要求 clearance $>10$ mm，旧 reference 仍误判 **17/13** 个。Fine ODP 剩余误判的最大可证 clearance 分别为 **1.439 / 4.130 mm**。

两个直观反例：

| Case | `(x,y)` m；heading；control | 整圈最小 clearance | 原 physical-reference value | ODP fine/medium T=4 value |
|---|---|---:|---:|---:|
| A01 | `(-0.145491,-0.390254)`；`60°`；`omega=+1` | 23.401 mm | -0.006154 | +0.174510 |
| A09 | `(0.074232,0.312796)`；`-132°`；`omega=+1` | 24.212 mm | -0.002248 | +0.183254 |

这些不只是孤立的安全点：保持 heading/control，将初始位置平移 $\Delta p$，整条圆轨迹会同样平移。距离函数是 1-Lipschitz，因此新 clearance 至少为 $\delta-\|\Delta p\|$；只要 $\|\Delta p\|<\delta$，整个初始位置邻域也安全。图中小绿圆显示这个可证安全 neighborhood，而大绿圆是机器人中心实际轨迹。此区域论证与 PDE grid 无关。

还检查了两个必要条件：A01/A09 当前已经 physical collision 的 **3111/3042** 个内部 states，所有 reference 均判负；terminal-cap 的最大正偏差约 $1.14\times10^{-7}$，出现在 ODP float32 export。它们不能排除 free-space 中的 false-safe。安全轨迹也给出连续 physical value 的下界 $J_T\ge\delta/\text{length unit}$；两套数值结果都有违反此下界的 states，说明**符号正确也不代表 value 已精确**。完整 lower-bound diagnostics 保留在 [JSON](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/independent_witness_audit.json)。

**判断与下一步**：原 reference 不能作为严格的 physical ground truth；ODP low 与它在这些反例上接近，medium/refinement 明显改善，支持数值格式与 resolution 是重要因素，而不是简单地选一个软件库作真值。Fine ODP 仍有反例，也不能升级为 certified ground truth。已证安全集合是 continuum safe set 的一个子集，其余 states 暂不判定；下一步若要验证 false-safe，需要独立的 unavoidable-collision upper bound 或可验证 reachability enclosure，不能以“没找到安全圆轨迹”代替。当前不改 cached primitive、max/min theory、navigation 默认值或历史验收结果。

[独立安全区域与两套 reference 的配图](experiment_a1_1_detection.md#independent-safety-visualization)。复现（无 PDE 求解）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_reference_witnesses
```

<a id="gap-certificates"></a>
### A1 未覆盖区域：独立 safe / unsafe certificates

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

**Boundary coverage 的直接检查（2026-12-24）。** 对 A09 上述同一 represented-safe witness，initial physical clearance 为 **4.792 mm > 0**。用 constant-turn 解析位置及 physical signed distance 求第一次 entry，得到 `t=0.050371857 s`、`p=(0.070768702, 0.129139439) m`；该点在真实 C-space boundary 上，但距最近 represented rectangle 仍有 **7.431 mm**。因此这里存在真实 boundary 未被 rectangle union 覆盖的具体点，不依赖任何 PDE reference。此检查使用原始 geometry 与已保存 control，不改变 fields 或验收结果。A01 的所选 initial state 则在 physical boundary 上（floating-point clearance 约 `4e-17 m`），不能把它当作严格正 clearance 的起点；A09 是更清楚的外部起点反例。

[分类图与 geometry 反例图](experiment_a1_1_detection.md#gap-certificate-visualization)。现在应优先对这两个反例做 `physical C-space → detected boundaries → rectangle union` 的 containment / gap audit，并在保持 cached $V_0$ 与 max/min 流程的前提下修正 represented target。之后重跑同一批 certificates。不能用扩大 PDE horizon、更多 iterations 或一个统一 epsilon 掩盖这一 target 差异。

复现（不求解 PDE）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_certificates
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_gap_diagnostics
/opt/miniconda3/envs/hj_nav/bin/python -m pytest -q tests/test_a1_gap_certificates.py
```

<a id="reproduction"></a>
## 复现与保留的 artifacts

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

<a id="detection-gallery"></a>
## A1.1 第一组结果：Frozen-detection baseline

本节记录 A1.1 的 unknown=free + complete max/min batch：32/32 practical agreement、31/32 strict，physical coverage 未通过。原始记录和图保持不变。**Orange faces 的局部外包不等于 rectangle union 的完整覆盖**；见 [包含关系的条件](02_online_detection.md#boundary-brt-inclusion) 和下方 A01/A09 反例。

以下所有 detection、physical-reference 与 gap-audit 图保持原始结果，不与上面的主 A1 合并验收。


<a id="gap-certificate-visualization"></a>
## A1 gap audit：不能把全部缺口归为 numerical error

本轮扩大到所有可用 A1 fields，并同时检查“存在安全路径”和“所有 controls 都不可避免碰撞”。结果与逐 case 表见 [A1.1 gap audit](experiment_a1_1_detection.md#gap-certificates)。QBot 的 11 个 physical fields 尚未验收，另 5 个缺失，不计作通过。以下两图聚焦已确认的 Burger A01/A09 反例。

第一张：紫色为我们 update 后的负值区域；绿色点有 physical-safe witness，红叉有 all-control collision certificate，黄色点仍未判定。蓝色点线是 physical C-space obstacle boundary，橙色轮廓是 represented rectangles。下排粉色圆盘包含标注时刻所有 admissible controls 的可能位置，整个圆盘均在 physical C-space collision set 内。

![A1 safe and unsafe certificates](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates/burger_counterexamples.png)

第二张：**绿色轨迹只对橙色 rectangles 安全，不对灰色 physical C-space 安全。** A01/A09 两条轨迹对 rectangles 的连续 clearance 下界分别为 3.606/3.152 mm。这直接证明两个 targets 的可行性不同；我们的 W 与 ODP 的 rectangle-target value 几乎一致，却都不能代表 physical target。这不是只看一条失败 rollout 推断危险，physical-unsafe 结论来自上一张图的 all-control bound。

![Represented geometry versus physical geometry](../nav_core/benchmarks/results/experiment_a/a1_gap_certificates/represented_vs_physical.png)


<a id="independent-safety-visualization"></a>
## 独立安全区域检查：究竟哪个 reference 有问题？

按 physical geometry 独立搜索整个初始-heading slice，找到 A01/A09 **653/1703** 个具有永久安全圆轨迹的 states；所有圆轨迹都留在旧 PDE domain 内。旧 reference 误判 **62/84**，fine ODP T=4 或 8 s 误判 **4/8**。这比上次 11/23 个 witnesses 的检查范围更大，因此不能继续把 0/1 当作扩大测试后的结果。理论判据、clearance 分层和完整数值见 [A1.1 reference audit](experiment_a1_1_detection.md#independent-safety-audit)。

前三图的绿色表示已证安全且 reference 非负，红色表示已证安全却被 reference 判负；蓝色仅表示 reference 判负、圆轨迹搜索未给出安全证明，不能解释成已证危险。色块表示 grid node samples，不是整个 cell 的安全证明。右下图的小绿圆是由 clearance 推出的连续初始位置安全邻域，大绿圆是实际轨迹；两者要区分。所有图固定初始 heading，沿轨迹 heading 会改变。

![Burger A01 independent safety audit](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01_independent_witnesses.png)

![Burger A09 independent safety audit](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_independent_witnesses.png)

<a id="odp-visualization"></a>
## 2026-12-24 独立 ODP visualization：Burger A01 / A09

**本节是 mars-14 新回传的 ODP finite-horizon 结果；下方旧 stationary reference 图保持原样，二者不是同一 field。** 全部 16 jobs 完成。详细数字、counterexample 与复现命令见 [A1.1 ODP control](experiment_a1_1_detection.md#odp-reference-controls)。

读图约定：灰色是 **physical obstacles**；蓝色点线是考虑 robot radius 后的 **physical C-space obstacle boundary**；浅蓝填充是 **ODP `V<0`**，teal 实线是插值绘制的 **`V=0` contour**。填充直接显示 node signs（放大后有阶梯），contour 则由 value 插值，因此两者边缘不必逐像素重合。黑色星号/箭头是 initial position/heading。所有主图均为相同 world-coordinate `Detail view`，不是完整 PDE domain。A01 固定 `theta=60°`，A09 固定 `theta=-132°`，与 actual initial heading 的小差别已写在图脚。

绿色圆点与红色叉号都是已有安全圆轨迹证明的 states；绿点表示 ODP 判断非负，红叉表示 ODP 仍判断负值，即 numerical false-unsafe。它们只是选定的 witnesses，不是所有安全 states。

### Scheme / grid：同一 T=4 s

![Burger A01 ODP scheme/grid](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01.png)

![Burger A09 ODP scheme/grid](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09.png)

### Horizon 与 target geometry controls

每张图前三个 panel 分别为 physical target 的 `T=2/4/8 s`。右下角对比同一 `T=4 s` 下的 physical-target BRT（蓝）和 detected-rectangle-target BRT（紫）；橙色为 frozen detected rectangle approximation 的轮廓，浅紫蓝混合色表示两个负值区域重叠。**这里的紫色也是 ODP 直接求解，不是我们的 cached-primitive update**，因此不能读成 M4/M5 对比。Physical 与 detected target 还使用了不同 terminal encoding。

![Burger A01 ODP horizon/geometry](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A01_controls.png)

![Burger A09 ODP horizon/geometry](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_controls.png)

### A09 剩余 false-unsafe witness

红叉是细网格 ODP 仍误判的 state，绿色是 `omega=-1 rad/s` 的安全周期圆轨迹，右图放大该 state 附近。最小 physical clearance 约 **0.163 mm**，ODP `V(T=4)=-0.002734`。绿色轨迹上 heading 会持续改变；背景只画初始 heading 的 slice，不能因为绿线穿过蓝色投影就认定它不安全。

![Burger A09 remaining witness](../nav_core/benchmarks/results/experiment_a/a1_odp_reference/burger_A09_witness_10.png)


<!-- REFERENCE_SCOPE_AUDIT_START -->
<a id="reference-scope-audit"></a>

## 2026-12-24 图与统计核对：蓝色缺口不等于零

**A01、A09 的蓝色缺口真实存在于当前保存的数组中，不是单纯的画图问题。此前 `miss=extra=0` 只检验同一 detected-rectangle problem 的求解一致性，不能解释成 physical obstacle BRT 已被完全覆盖。**

统一区分三个 field：

- $W$：实际 cached $V_0$ → max certificate → complete min update 的结果。
- $J_{h,\mathrm{det}}$：相同 detected rectangles、terminal、grid、operator、boundary 的 numerical reference；当前表格的 `miss=extra=0` 比较 $W$ 与它。
- $J_{h,\mathrm{phys}}$：完整 physical obstacles + circular footprint 的 numerical reference；四图中的 teal 虚线和浅蓝色区域比较 $W$ 与它。它使用 signed-distance terminal 和自己的 XY boundary values，与上一个问题不同；通过 discrete convergence 检查不等于证明 continuum accuracy。

下面每行使用**同一个 $W$**，左图与 $J_{h,\mathrm{det}}$ 比，右图与 $J_{h,\mathrm{phys}}$ 比。灰色区域已处于 physical C-space collision 内；灰色区域外的蓝色才是本次重点关注的 free-space discrepancy。

![A01/A09：相同 update，不同 reference](../nav_core/benchmarks/results/experiment_a/a1_detection_free/reference_scope_audit.png)

**进一步核查：蓝色不是解析 ground truth。** A01 的 46 个 discrepancy states 中至少 11 个、A09 的 58 个中至少 23 个存在可无限重复的安全圆轨迹，physical reference 对它们是 false-unsafe。其中 11/20 个完整留在 PDE domain 内。重新计算 single-face initializer 再完整 update，仍得到与 cached 路径相同的结果；不是换掉 primitive 就会消失的差异。见 [initializer、encoding、boundary controls 与安全 witness](experiment_a1_1_detection.md#physical-reference-controls)。下表保留原始 numerical discrepancy counts，不能读成真实 collision counts。

### 不只 A01、A09：重新检查全部 cases

以下数字都是**离散 state samples 的符号不一致数量**：`miss = count(mask AND V_method >= 0 AND V_reference < 0)`。每行固定为 nearest initial heading/speed 的 XY slice，mask 排除 XY outer boundary，并要求 `physical_clearance >= 0`。`observed_center` 只说明中心被观测，不保证整个 footprint 或未来轨迹均可见。Corner ROI 使用原实验的 rotated ROI；不等同于图像裁剪边框。

| Burger case | Physical-free miss：union → update | Update：observed-center physical-free miss | Corner ROI physical-free miss：union → update |
|---|---:|---:|---:|
| A01 | 239 → 46 | 46 | 55 → 5 |
| A02 | 166 → 7 | 7 | 45 → 7 |
| A03 | 251 → 0 | 0 | 28 → 0 |
| A04 | 165 → 131 | 130 | 92 → 91 |
| A05 | 71 → 18 | 18 | 40 → 13 |
| A06 | 212 → 39 | 39 | 61 → 6 |
| A07 | 142 → 0 | 0 | 40 → 0 |
| A08 | 528 → 531 | 464 | 213 → 213 |
| A09 | 116 → 58 | 58 | 73 → 17 |
| A10 | 140 → 71 | 71 | 59 → 20 |
| A11 | 283 → 278 | 277 | 160 → 159 |
| A12 | 747 → 747 | 369 | 258 → 258 |
| A13 | 1 → 1 | 1 | 0 → 0 |
| A14 | 0 → 0 | 0 | 0 → 0 |
| A15 | 9 → 9 | 0 | 3 → 3 |
| A16 | 1366 → 1366 | 0 | 61 → 61 |

Burger 16 个 cases 的 physical reference 通过独立 discrete convergence 检查，其中 **13/16** 的 physical-free slice 仍有 miss，**11/16** 在 observed-center physical-free mask 中仍有 miss。Forward-only QBot 当前没有通过独立验收的 physical reference，因此本表不将其记为零或通过；same-geometry 的 32-case 结果另计。

A01 的全部 interior XY 蓝色 samples 为 2,753，其中 2,707 已在 physical C-space collision 内，free-space 部分为 46；A09 对应为 2,514、2,456、58。因此大块蓝色不能全称为 leaking corner，但剩余 free-space 缺口也不能忽略。A01/A09 的 same-geometry full-state 最大差异分别为 `6.94e-11`、`3.80e-11`，且 miss/extra 都为零；反复迭代相同 detected-rectangle problem 不能据此期待消除 physical-reference 缺口。

**已定位到的问题层次：** complete update 在求解被表示的 rectangle problem；该问题与 physical-scene problem 仍不同。仅靠这次对照不能进一步分离 geometry coverage、terminal encoding、XY boundary 与 numerical discretization 各自的贡献，也不能直接把 physical reference 当作解析 ground truth。下一步应在 A01/A09 的这些具体缺口上做单因素对照，而不是把它们归为“已经完全解决”。

当前四图 C/D 已直接标出 physical-free slice 的 miss/extra；原有顶部 full-state 数字仍明确指向 same-geometry reference。历史 occupied/window 图保留在下方折叠区域，不能与当前统计混用。历史 renderer 曾对 categorical classes 使用 `contourf`，可能产生额外细色带；本次判定来自原始节点数组，当前图和核对图均用 `pcolormesh`，因此不能用这个历史绘图问题解释上述 46/58 个 samples。

[机器可读 audit 与输入 SHA256](../nav_core/benchmarks/results/experiment_a/a1_detection_free/reference_scope_audit.json)。复现命令（只读已保存 field 并重画，不求解 PDE）：

```bash
cd nav_core
PYTHONPATH=.:../fast-brt MPLCONFIGDIR=/private/tmp/rsp-mpl-cache OPENBLAS_NUM_THREADS=1 \
  /opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.plot_a_detection_certificate
```

<!-- REFERENCE_SCOPE_AUDIT_END -->

<!-- DETECTION_FREE_GALLERY_START -->
## A1.1 detection 图集：unknown=free: detection + complete max/min update

**进度：32/32 已完成，31 个通过 solver 验收，0 个待完成。** Practical agreement：32/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。 A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。 未通过（不能声称收敛）：qbot_forward_A11.

本节链接是新 solver 重新计算的结果，不是给历史图换标签。完整流程和验收见 [Detection follow-up protocol](experiment_a1_1_detection.md#detection-followup)。

主流程现已与 physical diagnostics 拆分；后续 solver-only cases 不等待 physical PDE，也不伪造 physical overlay。已有 diagnostics 保留其独立验收状态。

| Dynamics | Completed / 16 | Practical | Strict | Max discrepancy | Final miss / extra |
|---|---:|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 16 | 1.42e-10 | 0 / 0 |
| forward-only QBot | 16 / 16 | 16 | 15 | 0.000451 | 0 / 0 |

四图：A physical scene；B true/detected C-space geometry；C terminal-capped primitive union；D complete max/min update。沿用配色：橙色 detected boundaries，灰色 frontier（只标观测边界，不进入 BRT），紫色 method zero contour，teal 虚线 **stationary physical numerical reference**。B–D 同一 world-coordinate Detail view，图中明确 nearest grid heading/speed；与 actual initial state 可能略有差异，部分 Burger initial positions 在 archived PDE domain 外，仅在 A 图完整标出。

图中 physical reference 的 geometry / encoding / boundary 数值不同。是否算对要看 same-detected-geometry reference 的验收；不要把紫色未覆盖 teal 的所有区域都解释成 PDE 未收敛。旧图的 finite-horizon reference 和 window solver 保留在下面的历史部分。

**未通过独立收敛验收的 physical reference 已隐藏，并在图内注明 `Physical overlay WITHHELD`。Method field 和 same-geometry solver 验收不受影响；完整验收状态见 [A1.1 acceptance](#detection-followup)。**

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [6.94e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A01.png) | [3.98e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A01.png) |
| A02 | [4.67e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A02.png) | [1.55e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A02.png) |
| A03 | [5.66e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A03.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A03.png) |
| A04 | [5.81e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A04.png) | [4.73e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png) |
| A05 | [3.96e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A05.png) | [1.4e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A05.png) |
| A06 | [6.19e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A06.png) | [1.25e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A06.png) |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A07.png) | [1.56e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A07.png) |
| A08 | [3.91e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A08.png) | [6.85e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A08.png) |
| A09 | [3.8e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png) | [5.93e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A09.png) |
| A10 | [3.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A10.png) | [5.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A10.png) |
| A11 | [3.47e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A11.png) | [0.000451](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A11.png) **practical only** |
| A12 | [4.63e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A12.png) | [1.02e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A12.png) |
| A13 | [4.02e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A13.png) | [9.32e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A13.png) |
| A14 | [4.38e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A14.png) | [1.44e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A14.png) |
| A15 | [1.42e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png) | [4.68e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A15.png) |
| A16 | [7.22e-12](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A16.png) | [1.58e-09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A16.png) |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_free/burger_A15.png)

![qbot_forward_A04](../nav_core/benchmarks/results/experiment_a/a1_detection_free/qbot_forward_A04.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_free/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_free/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_free/physical_free_slice_comparison.json)

## 以下为历史 gallery（原文与旧图保留）
<!-- DETECTION_FREE_GALLERY_END -->

<!-- HISTORICAL_GALLERY_COLLAPSED -->
<details>
<summary>历史 occupied/window 图集（不是当前 max/min 结果）</summary>

<!-- DETECTION_GALLERY_START -->
**Occupied baseline 状态补充：** Burger 16/16 已通过；QBot A01–A04 的 descending update 已触及 30,000 sweeps 上限但未收敛，references 仍在计算。不是“只剩等待就已经通过”，也不证明 theory 不收敛；它说明目前的 iteration budget 不足以完成这组实际离散问题。Frontier 是否是主要原因需要和 free 组配对检查。

| Case | Descending sweeps | Full F residual | Converged |
|---|---:|---:|---|
| qbot_forward_A01 | 30000 | 3.7871284e-06 | False |
| qbot_forward_A02 | 30000 | 3.6834947e-06 | False |
| qbot_forward_A03 | 30000 | 3.3510025e-06 | False |
| qbot_forward_A04 | 30000 | 3.9139592e-06 | False |

## Occupied baseline：Frozen detection + complete max/min update

**进度：16/32 已完成，16 个通过 solver 验收，16 个待完成。** QBot 完整求解仍在运行；不能把 pending cases 算作通过。这个区域由 batch publisher 随结果更新。

本节链接是新 solver 重新计算的结果，不是给历史图换标签。完整流程和验收见 [49 §9.10](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md)。

| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |
|---|---:|---:|---:|---:|
| Burger | 16 / 16 | 16 | 1.1e-10 | 0 / 0 |
| forward-only QBot | 0 / 16 | Pending | — | — |

四图：A physical scene；B true/detected C-space geometry；C terminal-capped primitive union；D complete max/min update。沿用配色：橙色 detected boundaries，灰色 frontier，紫色 method zero contour，teal 虚线 **stationary physical numerical reference**。B–D 同一 world-coordinate Detail view，图中明确 nearest grid heading/speed；与 actual initial state 可能略有差异，部分 Burger initial positions 在 archived PDE domain 外，仅在 A 图完整标出。

图中 physical reference 的 geometry / encoding / boundary 数值不同。是否算对要看 same-detected-geometry reference 的验收；不要把紫色未覆盖 teal 的所有区域都解释成 PDE 未收敛。旧图的 finite-horizon reference 和 window solver 保留在下面的历史部分。

| Case | Burger: max error / figure | forward-only QBot: max error / figure |
|---|---|---|
| A01 | [5.77e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A01.png) | Pending |
| A02 | [5.52e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A02.png) | Pending |
| A03 | [5.87e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A03.png) | Pending |
| A04 | [5.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A04.png) | Pending |
| A05 | [8.45e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A05.png) | Pending |
| A06 | [7.03e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A06.png) | Pending |
| A07 | [6.24e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A07.png) | Pending |
| A08 | [3.89e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A08.png) | Pending |
| A09 | [5.4e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png) | Pending |
| A10 | [5.79e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A10.png) | Pending |
| A11 | [3.17e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A11.png) | Pending |
| A12 | [5.12e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A12.png) | Pending |
| A13 | [6.74e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A13.png) | Pending |
| A14 | [1.1e-10](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A14.png) | Pending |
| A15 | [7.61e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png) | Pending |
| A16 | [4.46e-11](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A16.png) | Pending |

![burger_A09](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A09.png)

![burger_A15](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/burger_A15.png)

[All completed cases](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/published_summary.json) · [Aggregate](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/aggregate.json) · [Physical-free slices](../nav_core/benchmarks/results/experiment_a/a1_detection_certificate/physical_free_slice_comparison.json)

## 以下为历史 gallery（原文与旧图保留）
<!-- DETECTION_GALLERY_END -->

**2026-12-23 theory-stage 更新：** [49 §9.9](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md) 已记录新的 32/32 actual-V₀ max/min convergence 验证和全部 case figures。新测试冻结 ideal represented geometry；本 gallery 保留原 detection / geometry provenance，不把历史图重新标注为新 solver 的结果。

更新：2026-12-21

**结果 provenance：** 本图集保留 terminal-cap 修复前的归档 fields。初始化修复及新的四例/A15 对照单独记录在 [47 Deployment correctness](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/47_deployment_correctness.md)；不能把本图集视作修复后的 benchmark。

本图集包含 **16 个冻结 cases × 2 种 dynamics = 32 张四图 figures**：Burger 与 forward-only QBot 各 16 张。全部采用已确认的四图布局，用 **initial-scan detected geometry** 重新计算 primitive-union BRT 与 local-update BRT，并在两者上叠加同一份 physical-obstacle numerical reference。

这是原 A1 的 **detected-geometry 补充诊断**。原 A1 的 ideal-geometry arrays、计数和实验结论保留在 [Experiment A](06_navigation_experiments.md)，不把原来的 `miss/extra` 计数移植到新图。本篇先分析 geometry 与固定 state slice，不分析 A2 trajectory。

[Reference 与 local-update 审计](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md) 解释原 A1 计数口径，并分析 Burger A09、forward-only QBot A04/A05/A06 的 geometry、residual、window 和 resolution sensitivity。Reference 是 numerical result，不是解析或已认证的 ground truth。

当前 candidate corners / local windows 的完整实现说明见 [46](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/46_candidate_windows.md)：包含配对、grouping、三种半径、seeds、冻结边界、stopping、查询以及残余 miss 的证据。

## 四张图怎么读

| Panel | 内容与读法 |
|---|---|
| **A — Physical scene and initial robot state** | 深灰色是 physical obstacles；红色圆圈是初始 robot footprint，箭头是初始速度方向；绿色星号是 goal。黑色虚线框 `Detail view` 仅标出 B–D 的显示范围，**不是 local-update/PDE window**。 |
| **B — C-space geometry: true vs detected** | 蓝色实线是完整 physical obstacles 按圆形 footprint 膨胀后的 **C-space obstacle boundary**；橙色实线是经过 detection 与 footprint offset 后、用于 primitive placement 的 **Detected C-space obstacle boundary**；半透明橙色区域是对应的 **rectangle approximation**。两种 boundary 在同一坐标和 scale 下比较。 |
| **C — Primitive-union BRT** | 对 B 的 detected geometry 进行 primitive transfer，取 `min_i V_i`；同时保留当前 `unknown=occupied` policy 所产生的 frontier contributions。紫色实线是所得 field 的 `V=0` boundary。 |
| **D — Local-update BRT** | 在 C 的**同一份 detected geometry、同一个 initial heading/speed** 上完成 local update。紫色实线是更新后的 `V=0` boundary。 |

全部 panels 使用 **world coordinates，单位 m**；B、C、D 使用完全相同的显示范围。每张图顶部给出 initial position、heading、speed 和 footprint radius。BRT 是固定 initial heading/speed 的 XY slice，不是所有 heading/speed 的投影。

C/D 上的 **蓝绿色虚线 Physical reference BRT boundary** 完全相同，表示完整 physical obstacles 对应的 numerical BRT reference 的零水平集。它不是 rectangle 的上表面或下表面。图中不再混用原版紫色 rectangle-reference 虚线与黑色 physical-reference 实线。

| 填充或线条 | 含义 |
|---|---|
| 浅蓝填充 `Reference BRT only` | Reference field 非正、方法 field 为正的区域。 |
| 浅紫填充 `Computed BRT only` | 方法 field 非正、reference field 为正的区域。 |
| 灰紫填充 `Overlap of both BRTs` | 两个 field 都非正的区域。 |
| 白色 | 两个 field 都为正的区域。 |
| 灰色点线 `Unknown-space boundary` | 初始 scan 后的 unknown-space frontier，**不是 detected physical obstacle boundary**。 |

这些颜色比较 set membership，不直接等于经过认证的漏判/保守误差：方法与 reference 的 geometry information、terminal encoding 和 horizon 条件仍有区别。窗口外也可能有 BRT，`Detail view` 不代表完整 state-space BRT。

## Geometry 与计算设置

每个 case 使用冻结的 initial state、sensor extrinsic、range、beam count 和 map resolution，只做 **一次 t=0 LiDAR scan**；range noise 为零，pose 已知。沿用 `face_tol_cells=1.5`、`short_face_support`、`inward placement`、`primitive_extension` 和 `window_extension`。当前 `unknown=occupied`，所以 C/D 含 frontier contributions；local solves 按现有配置排除 frontier pairs。未被这一帧观测到的背面不能当成已经检测出的边界。

C/D 的 geometry arrays 在生成时逐项检查相同。D 使用 **synchronous frozen-snapshot diagnostic**，展示 local update 完成后的 field；它并不代表 asynchronous online navigation 在该时刻已经拿到结果。Local update 使用现有 stationary target 与 active-queue stopping rule；queue empty 表示满足当前数值停止规则，不是 continuous/global convergence certificate。每个 case 的窗口数及 queue 状态记录在 manifest 中。

**Physical reference BRT** 从完整 physical collision geometry 出发，包含 room walls，terminal field 为：

`ell_phys(p) = (min_box signed_distance(p, box) - footprint_radius) / model_length`。

它不经过 detection、fitted rectangles 或 primitive initialization。Box distance 可以解析计算，后续 **BRT 仍由一阶 full-grid Lax–Friedrichs solver 数值求解**，不是 analytic ground truth，也不是新增 ODP/mars-14 计算。

| Reference setting | Burger | forward-only QBot |
|---|---:|---:|
| XY spacing | 0.01 m | 0.08 m |
| Heading nodes | 30 | 30 |
| Speed nodes | constant speed | 11 |
| Requested horizon | 2.0 s | 3.2 s |
| 显示用 XY sampling | 301 × 301 | 301 × 301 |

PDE domain 随场景和显示范围调整，在显示区域之外增加 `v.reach + 0.2` model units 的 half-width padding；没有向旧的小 crop 外直接 extrapolate。实际 grid shape、`dt`、steps 和 effective horizon 逐 case 记录。Full-grid solver 运行 `ceil(T/dt)` 步，effective horizon 可能多出不到一个 time step。Local update 的 stationary target 与 reference 的 finite horizon 不同；此处也尚未做 grid/domain refinement，因此不把所有 contour 差异归因于单一 error source。

`ell_0 = max(|x'|, sqrt(alpha)|y'|)`、`ell_L = ell_0 - L/2` 定义的 rectangle 厚度为 `L/sqrt(alpha)`。相同 dynamics/controls/horizon 下，primitive 的 constant-shift identity 是 exact；用这些 rectangles 表示 physical obstacles 是 **geometry approximation**。有限网格求解、interpolation、query-domain continuation 是另外的 numerical/implementation 层面。参见 [primitive accuracy](01_primitive.md)。

建议按 **A → B → C → D** 阅读：先定位 physical scene，再看已观测 boundary 的拟合与未观测部分，最后观察 local update 在同一几何下改变了哪里。D 没变时先检查是否存在 local windows、当前 slice 是否经过其影响区域，不直接推断所有 states 上都没有作用。

## 复现与数据位置

需要当前 frozen manifest、robot profiles 及匹配的 primitive tables。以下命令在 repo 根目录开始：

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt NUMBA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=/private/tmp/rsp-mpl-cache XDG_CACHE_HOME=/private/tmp/rsp-font-cache

# 全部 32 cases；仅在 computation/input hashes 一致时复用已保存的 fields
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --all --workers 2 --reuse

# 已有 fields 时，只重新排版图片，不重新求解 PDE
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --all --workers 2 --render-only

# 单独重算选定 cases
/opt/miniconda3/envs/hj_nav/bin/python -m benchmarks.a1_overlay --cases burger_A01 qbot_forward_A01 --workers 2
```

[生成脚本](../nav_core/benchmarks/a1_overlay.py) · [全部参数与窗口记录](../nav_core/benchmarks/results/experiment_a/a1_overlay.json) · [原始 A1/A2 设计和结果](06_navigation_experiments.md)

新 fields/metadata 位于 `nav_core/outputs/experiment_a1_overlay/`；新 PNG 与可缩放 SVG 位于 `docs/figures/a1_overlay/`。原始 ideal-geometry A1 arrays 与旧六图文件保留。Manifest 中的 wall time 是离线诊断计算耗时，不作为 online timing benchmark。

## Case 索引与全部 32 张图

| Case | Burger | forward-only QBot |
|---|---|---|
| A01 | [Burger A01](#burger-a01) | [forward-only QBot A01](#qbot-forward-a01) |
| A02 | [Burger A02](#burger-a02) | [forward-only QBot A02](#qbot-forward-a02) |
| A03 | [Burger A03](#burger-a03) | [forward-only QBot A03](#qbot-forward-a03) |
| A04 | [Burger A04](#burger-a04) | [forward-only QBot A04](#qbot-forward-a04) |
| A05 | [Burger A05](#burger-a05) | [forward-only QBot A05](#qbot-forward-a05) |
| A06 | [Burger A06](#burger-a06) | [forward-only QBot A06](#qbot-forward-a06) |
| A07 | [Burger A07](#burger-a07) | [forward-only QBot A07](#qbot-forward-a07) |
| A08 | [Burger A08](#burger-a08) | [forward-only QBot A08](#qbot-forward-a08) |
| A09 | [Burger A09](#burger-a09) | [forward-only QBot A09](#qbot-forward-a09) |
| A10 | [Burger A10](#burger-a10) | [forward-only QBot A10](#qbot-forward-a10) |
| A11 | [Burger A11](#burger-a11) | [forward-only QBot A11](#qbot-forward-a11) |
| A12 | [Burger A12](#burger-a12) | [forward-only QBot A12](#qbot-forward-a12) |
| A13 | [Burger A13](#burger-a13) | [forward-only QBot A13](#qbot-forward-a13) |
| A14 | [Burger A14](#burger-a14) | [forward-only QBot A14](#qbot-forward-a14) |
| A15 | [Burger A15](#burger-a15) | [forward-only QBot A15](#qbot-forward-a15) |
| A16 | [Burger A16](#burger-a16) | [forward-only QBot A16](#qbot-forward-a16) |

<a id="burger-a01"></a>

## 历史结果 — Burger A01

`L, angle=74.1°` · initial `(x, y)=(-0.318, -0.525) m`, `heading=58.5°`, `speed=0.100 m/s`.

Initial scan 检出 **7** 个 obstacle faces；local-update windows：**5**；queue-empty windows：**5/5**。

![Burger A01: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A01.png)

[PNG](../docs/figures/a1_overlay/burger_A01.png) · [SVG](../docs/figures/a1_overlay/burger_A01.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a02"></a>

## 历史结果 — Burger A02

`L, angle=70.0°` · initial `(x, y)=(-0.735, -0.280) m`, `heading=0.3°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**4**；queue-empty windows：**4/4**。

![Burger A02: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A02.png)

[PNG](../docs/figures/a1_overlay/burger_A02.png) · [SVG](../docs/figures/a1_overlay/burger_A02.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a03"></a>

## 历史结果 — Burger A03

`L, angle=64.7°` · initial `(x, y)=(0.667, -0.512) m`, `heading=146.4°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**4**；queue-empty windows：**4/4**。

![Burger A03: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A03.png)

[PNG](../docs/figures/a1_overlay/burger_A03.png) · [SVG](../docs/figures/a1_overlay/burger_A03.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a04"></a>

## 历史结果 — Burger A04

`L, angle=79.5°` · initial `(x, y)=(0.615, 0.765) m`, `heading=-97.0°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A04: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A04.png)

[PNG](../docs/figures/a1_overlay/burger_A04.png) · [SVG](../docs/figures/a1_overlay/burger_A04.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a05"></a>

## 历史结果 — Burger A05

`L, angle=91.5°` · initial `(x, y)=(-0.445, 0.432) m`, `heading=-12.4°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A05: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A05.png)

[PNG](../docs/figures/a1_overlay/burger_A05.png) · [SVG](../docs/figures/a1_overlay/burger_A05.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a06"></a>

## 历史结果 — Burger A06

`L, angle=81.3°` · initial `(x, y)=(0.178, 0.690) m`, `heading=-99.9°`, `speed=0.100 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**3**；queue-empty windows：**3/3**。

![Burger A06: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A06.png)

[PNG](../docs/figures/a1_overlay/burger_A06.png) · [SVG](../docs/figures/a1_overlay/burger_A06.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a07"></a>

## 历史结果 — Burger A07

`L, angle=89.0°` · initial `(x, y)=(0.491, -0.687) m`, `heading=111.7°`, `speed=0.100 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**3**；queue-empty windows：**3/3**。

![Burger A07: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A07.png)

[PNG](../docs/figures/a1_overlay/burger_A07.png) · [SVG](../docs/figures/a1_overlay/burger_A07.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a08"></a>

## 历史结果 — Burger A08

`L, angle=96.5°` · initial `(x, y)=(0.005, -0.999) m`, `heading=84.3°`, `speed=0.100 m/s`.

Initial scan 检出 **3** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![Burger A08: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A08.png)

[PNG](../docs/figures/a1_overlay/burger_A08.png) · [SVG](../docs/figures/a1_overlay/burger_A08.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a09"></a>

## 历史结果 — Burger A09

`L, angle=119.6°` · initial `(x, y)=(0.338, 0.483) m`, `heading=-134.3°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A09: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A09.png)

[PNG](../docs/figures/a1_overlay/burger_A09.png) · [SVG](../docs/figures/a1_overlay/burger_A09.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a10"></a>

## 历史结果 — Burger A10

`L, angle=102.7°` · initial `(x, y)=(0.338, -0.559) m`, `heading=90.3°`, `speed=0.100 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**2**；queue-empty windows：**2/2**。

![Burger A10: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A10.png)

[PNG](../docs/figures/a1_overlay/burger_A10.png) · [SVG](../docs/figures/a1_overlay/burger_A10.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a11"></a>

## 历史结果 — Burger A11

`L, angle=106.0°` · initial `(x, y)=(0.147, 0.894) m`, `heading=-91.2°`, `speed=0.100 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![Burger A11: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A11.png)

[PNG](../docs/figures/a1_overlay/burger_A11.png) · [SVG](../docs/figures/a1_overlay/burger_A11.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a12"></a>

## 历史结果 — Burger A12

`L, angle=111.5°` · initial `(x, y)=(-1.040, -0.079) m`, `heading=16.7°`, `speed=0.100 m/s`.

Initial scan 检出 **1** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![Burger A12: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A12.png)

[PNG](../docs/figures/a1_overlay/burger_A12.png) · [SVG](../docs/figures/a1_overlay/burger_A12.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a13"></a>

## 历史结果 — Burger A13

`wall` · initial `(x, y)=(-0.296, 0.394) m`, `heading=-47.6°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A13: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A13.png)

[PNG](../docs/figures/a1_overlay/burger_A13.png) · [SVG](../docs/figures/a1_overlay/burger_A13.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a14"></a>

## 历史结果 — Burger A14

`convex` · initial `(x, y)=(0.004, 0.695) m`, `heading=-89.3°`, `speed=0.100 m/s`.

Initial scan 检出 **3** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A14: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A14.png)

[PNG](../docs/figures/a1_overlay/burger_A14.png) · [SVG](../docs/figures/a1_overlay/burger_A14.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a15"></a>

## 历史结果 — Burger A15


**A15 诊断补充：** initial snapshot 的窄口包含 frontier 与入口 fitting 两种贡献；追加 observation 后还发现 local-grid numerical conservativeness 可真正封住 fixed-heading slice。[查看可行 witness 与 resolution 对照](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。


`corridor` · initial `(x, y)=(-0.857, -0.228) m`, `heading=14.9°`, `speed=0.100 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**3**；queue-empty windows：**3/3**。

![Burger A15: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A15.png)

[PNG](../docs/figures/a1_overlay/burger_A15.png) · [SVG](../docs/figures/a1_overlay/burger_A15.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="burger-a16"></a>

## 历史结果 — Burger A16

`separated` · initial `(x, y)=(-0.679, -0.804) m`, `heading=42.5°`, `speed=0.100 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![Burger A16: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/burger_A16.png)

[PNG](../docs/figures/a1_overlay/burger_A16.png) · [SVG](../docs/figures/a1_overlay/burger_A16.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a01"></a>

## 历史结果 — forward-only QBot A01

`L, angle=74.7°` · initial `(x, y)=(2.302, 0.080) m`, `heading=-180.0°`, `speed=0.116 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A01: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A01.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A01.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A01.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a02"></a>

## 历史结果 — forward-only QBot A02

`L, angle=69.1°` · initial `(x, y)=(-1.738, -1.305) m`, `heading=7.8°`, `speed=0.402 m/s`.

Initial scan 检出 **8** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A02: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A02.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A02.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A02.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a03"></a>

## 历史结果 — forward-only QBot A03

`L, angle=64.2°` · initial `(x, y)=(-0.101, 2.294) m`, `heading=-83.8°`, `speed=0.539 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A03: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A03.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A03.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A03.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a04"></a>

## 历史结果 — forward-only QBot A04

`L, angle=77.9°` · initial `(x, y)=(-0.932, 1.423) m`, `heading=-22.6°`, `speed=0.669 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A04: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A04.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A04.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A04.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a05"></a>

## 历史结果 — forward-only QBot A05

`L, angle=94.4°` · initial `(x, y)=(-1.717, -0.106) m`, `heading=30.4°`, `speed=0.111 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A05: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A05.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A05.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A05.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a06"></a>

## 历史结果 — forward-only QBot A06

`L, angle=84.8°` · initial `(x, y)=(-1.501, -1.827) m`, `heading=55.2°`, `speed=0.392 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A06: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A06.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A06.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A06.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a07"></a>

## 历史结果 — forward-only QBot A07

`L, angle=85.7°` · initial `(x, y)=(0.101, -1.384) m`, `heading=74.2°`, `speed=0.532 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A07: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A07.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A07.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A07.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a08"></a>

## 历史结果 — forward-only QBot A08

`L, angle=95.1°` · initial `(x, y)=(1.753, 0.777) m`, `heading=-160.5°`, `speed=0.657 m/s`.

Initial scan 检出 **3** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A08: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A08.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A08.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A08.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a09"></a>

## 历史结果 — forward-only QBot A09

`L, angle=116.8°` · initial `(x, y)=(-0.057, 1.724) m`, `heading=-92.9°`, `speed=0.235 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A09: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A09.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A09.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A09.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a10"></a>

## 历史结果 — forward-only QBot A10

`L, angle=103.6°` · initial `(x, y)=(2.302, -0.663) m`, `heading=130.1°`, `speed=0.438 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A10: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A10.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A10.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A10.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a11"></a>

## 历史结果 — forward-only QBot A11

`L, angle=109.9°` · initial `(x, y)=(1.412, -1.613) m`, `heading=135.0°`, `speed=0.463 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A11: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A11.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A11.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A11.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a12"></a>

## 历史结果 — forward-only QBot A12

`L, angle=112.9°` · initial `(x, y)=(0.100, -1.841) m`, `heading=125.4°`, `speed=0.725 m/s`.

Initial scan 检出 **5** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A12: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A12.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A12.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A12.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a13"></a>

## 历史结果 — forward-only QBot A13

`wall` · initial `(x, y)=(1.655, -0.428) m`, `heading=166.1°`, `speed=0.112 m/s`.

Initial scan 检出 **2** 个 obstacle faces；local-update windows：**0**；queue-empty windows：**0/0**。 此初始 snapshot 没有 local-update window，因此 C/D 相同。

![forward-only QBot A13: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A13.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A13.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A13.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a14"></a>

## 历史结果 — forward-only QBot A14

`convex` · initial `(x, y)=(-1.163, -1.251) m`, `heading=50.3°`, `speed=0.427 m/s`.

Initial scan 检出 **4** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A14: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A14.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A14.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A14.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a15"></a>

## 历史结果 — forward-only QBot A15

`corridor` · initial `(x, y)=(1.983, -0.601) m`, `heading=156.4°`, `speed=0.546 m/s`.

Initial scan 检出 **8** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

![forward-only QBot A15: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A15.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A15.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A15.svg) · [返回索引](#case-索引与全部-32-张图)

<a id="qbot-forward-a16"></a>

## 历史结果 — forward-only QBot A16

`separated` · initial `(x, y)=(1.437, -1.443) m`, `heading=128.1°`, `speed=0.759 m/s`.

Initial scan 检出 **6** 个 obstacle faces；local-update windows：**1**；queue-empty windows：**1/1**。

**此图是历史 `unknown=occupied` + 旧 local-window solver 的结果，不是当前 `unknown=free` + max/min complete update。** D 只记录 1 个窗口 queue empty，不是新的 complete-domain convergence certificate。Teal 虚线/浅蓝区域来自完整 physical obstacles 的 finite-horizon numerical reference（requested T=3.2 s）；紫色来自单帧 detected rectangles + frontier 和旧 local update。两者 geometry、horizon 与求解流程不同，蓝色未被紫色覆盖不能全部归因为 leaking-corner update failure。当前新 A16 进度见本页顶部表格，不能用此旧图代替新结果。

**新增 physical-reference 反例（2026-12-23）：中间 gap 可以直行穿过，旧蓝色并非精确 ground truth。** 两障碍的 physical gap 为 **0.760 m**，robot diameter 为 **0.570 m**，C-space 净余宽 **0.190 m**。在旧图一个实际存储的 XY sample `(0.304343, -0.390749) m`，取与图相同的 `theta=128.06°`、`v=0.758503 m/s`，旧 reference 为 **−0.0185063**；但 admissible control `a=0, omega=0` 的 exact straight trajectory，在其完整 **3.223820 s** horizon 内、包括 room walls，continuous-time footprint clearance 下界为 **+0.0784173 m**。

验证用 `dt_sample≤0.0005 s`；由于 signed obstacle distance 是 1-Lipschitz，整条直线的 clearance 下界为 `min(sampled clearance) − v*max(dt_sample)/2`，不是仅凭采样点没有碰撞。对应连续问题的 value 至少为 `0.0784173/1.6=+0.0490108`，与旧数值 reference 的负号矛盾。因此旧图包含可证实的 **false-unsafe / over-conservative numerical classification**；不能要求我们的方法覆盖全部旧蓝色，再把未覆盖部分全算作真实 unsafe miss。

这条 witness 从 gap 前上述状态出发，不是从原 scenario initial position 直接沿原 heading 走；后者恒定 control 会碰撞。也只验证旧图的 finite horizon，不是 infinite-horizon viability。Gap 原点 `(0,0)` 的旧 reference bilinear query 约为 **+0.0048676**，所以图中不是每个 gap 点都为负。旧 reference 的 spatial spacing 为 **0.08 m**、30 heading nodes（一格 12°）、11 speed nodes，且使用旧 LF / speed-boundary 路径；后续受控审计已定位：8 cm → 4 cm spatial refinement 消除了这个 witness 的负号；单独修正 speed boundary、细化 theta/speed 或减小 time step 都没有消除。直接 PDE nodes 上也存在 false-unsafe，不只是 query interpolation。完整证据和图见 [45：A16 reference 审计](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/45_a1_reference_audit.md)。

完整 max/min 收敛到指定 discrete `J_h` 与逼近连续物理 BRT 是两层不同验证。本反例针对旧 physical-reference 的物理准确性，不推翻同一 grid/operator 下的 convergence 检查，也不宣称新 stationary reference 已有同样的问题。

[Witness 数据](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.json) · [复现脚本](../nav_core/benchmarks/a16_straight_witness.py)

![A16 safe straight passage versus archived numerical reference](../nav_core/benchmarks/results/experiment_a/a1_reference_witness/qbot_forward_A16.png)

![forward-only QBot A16: physical scene, detected geometry, primitive-union and local-update BRTs](../docs/figures/a1_overlay/qbot_forward_A16.png)

[PNG](../docs/figures/a1_overlay/qbot_forward_A16.png) · [SVG](../docs/figures/a1_overlay/qbot_forward_A16.svg) · [返回索引](#case-索引与全部-32-张图)

</details>
