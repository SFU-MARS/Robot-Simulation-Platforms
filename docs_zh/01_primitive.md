# 01 Primitive：定义、计算与 numerical reuse

更新：2026-12-24。

**Primitive 就是实际 offline canonical value function $V_0$。** “2D”指用于构造它的空间几何；table 仍包括完整 robot state，即 heading，以及 QBot 的 speed。Placed $V_i$ 是同一 primitive 的 instance；对应 rectangle 是 represented obstacle，不是另一种 value-function primitive。

- [定义与长度适配](#definition)
- [Pose、单位与 inward placement](#placement)
- [实际 assets 与 query path](#assets)
- [Resolution、短面和 extensions](#numerics)
- [证据与复现](#evidence)

<a id="definition"></a>
## 1. 定义与长度适配

Linear canonical terminal 使用 model coordinates：

$$
\ell_0(p')=\max\{|x'|,\sqrt\alpha|y'|\},\qquad
\ell_L(p')=\ell_0(p')-L/2,\qquad \alpha=20.
$$

Nonpositive set 是长 $L$、厚 $L/\sqrt\alpha$ 的 rectangle。Canonical terminal 中心在原点；length shift 后，若 free space 朝正 $y'$，free-facing edge 位于 $y'=L/(2\sqrt\alpha)$。因此 canonical origin 是 **rectangle center**，通常不是 facing edge 的中点。

对相容的 dynamics、controls、boundary treatment 和相同 horizon，continuous avoidance value 满足：

$$
V_L(x,t)=V_0(x,t)-L/2.
$$

常数可移出 trajectory minimum 和 control supremum。这是 value shift，不是缩放 robot dynamics 或 XY distances，也不要求 $V_0$ stationary。换 dynamics、control limits、encoding 或 horizon 需要对应 primitive；改变 detected face length 不需要重算。

Avoidance 使用 BRT，考虑 horizon 内任何时刻的碰撞；只看终点的 BRS 不表达同一目标，见 [BRT recursion](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/12_local_update_brt.md)。

术语约定：`length reuse` = **对应长度的 value shift + placement 坐标转换**。

<a id="placement"></a>
## 2. Pose、单位与 inward placement

Detected C-space face endpoints 为 $a,b$，长度 $L$，tangent angle 为 $\beta$，朝 free space 的单位 normal 为 $n$。调整 tangent 方向，使 $n$ 为其 left normal。在共同 model units 中：

$$
c=\frac{a+b}{2}-\frac{L}{2\sqrt\alpha}n,
\qquad p'=R(-\beta)(p-c),\qquad
\theta'=\operatorname{wrap}(\theta-\beta),
$$

$$
V_i(p,\theta,v)=V_0(p',\theta',v)-L/2.
$$

Pose adaptation 不改变 speed；Burger 没有 speed axis。这样 rectangle 的 free-facing edge 与 C-space face 重合，厚度向 obstacle 一侧延伸。Physical coordinates 和 length 必须先按 profile 统一换算。Spatial gradients 按 rotation 和 units 转换；theta/speed derivatives 按各自轴处理。

Pose invariance 来自这些 dynamics 的 planar equivariance；它不意味着旋转/插值后的 sampled array 仍是另一套 world-grid PDE 的精确离散解。当前 [initializer certificate](03_local_update.md#certificate) 保留实际 cache，处理这个 discrete compatibility 问题。

<a id="assets"></a>
## 3. 实际 assets 与 query path

| Profile | State/table | Physical length / time unit | Offline grid | Physical horizon |
|---|---|---|---|---|
| Burger (`burger`) | state $(x,y,\theta)$ | 0.1 m / 1 s | $241^2\times60$ | 2 s |
| forward-only QBot (`qbot_forward`) | state $(x,y,\theta,v)$；table `(x,y,v,theta)` | 1.6 m / 2 s | $385^2\times11\times36$ | 3.2 s |
| normal-QBot (`qbot`) | 可倒车、含 zero speed 的 Dubins4D | 见其 profile / asset metadata | 独立 asset | 见 metadata |

实际 NPZ 由 `optimized_dp` offline 计算，使用 BRT、linear encoding、alpha 20、`accuracy="low"`。历史 `medium`、quadratic、小 grid 都是对照，不能据此任意混用 local-update contract。相同 scheme order 也不足以证明 ordering。

[Profiles](../robots) 与 [release manifest](../robots/v0_release.yaml) 记录 assets 和 units；[PrimitiveV0](../fast-brt/fast_brt/query.py) 加载/查询 cache，[scene placement](../nav_core/nav_core/safety/scene.py) 创建 instances。大型 NPZ 不随文档提交。Forward-only asset 与 normal-QBot asset 不同；不能用可倒车 cache 代表 positive-speed-floor dynamics。

<a id="numerics"></a>
## 4. Resolution、短面与 extensions

![Burger 三种长度的 primitive reuse](figures/study_primitive_lengths.png)

此图的 analytic front 是 Burger 特定 fixed-heading、constant-speed 的比较，不是任意 scene/dynamics 的解析 reference。它与 interpolated zero contour 的差别包含 finite-grid PDE、存储和查询误差；不是每处差异都来自长度公式。

| Layer | 变化 / 不能自动保证的性质 |
|---|---|
| Physical geometry → rectangles | 有限厚度、有限 segments 可能少覆盖或过覆盖真实 C-space geometry |
| Offline PDE/table | Grid spacing、theta/speed nodes、horizon、boundary 影响数值结果 |
| Placement query | Multilinear interpolation、translation phase、rotation 引入 target-grid discrepancy |
| Joint composition | 单独可避让 faces 的 minimum 会遗漏 shared-control interactions |
| Online query continuation | `primitive_extension` / `window_extension` 改善查询连续性，不是域外 PDE solve |

Short-face heuristic 要求 rectangle thickness 大致能覆盖两个 spatial cells：

$$
L_{\min}\approx2\,\Delta x\sqrt\alpha.
$$

历史 Burger 241-grid setting 下约为 0.45 model units，即 4.5 cm。它取决于 asset resolution、encoding 和 units；robot radius 影响上游 C-space geometry，但不是 minimum primitive length 的唯一来源。短面可能被延长，长面可能触发 thickness cap / tangential collapse；这些都超出了精确 length-shift formula。

更大的 alpha 让 rectangle 更薄，可能减轻 backside over-coverage，也更难在 grid 上 resolve。历史图在某些 settings 下表现为 single-face unsafe front 被低估，但这不是对所有 states、rotations、dynamics 的 universal one-sided error bound。增加 theta resolution 可能改善 heading interpolation，不能单独修好 XY discretization 或 speed-boundary incompatibility。

## 5. 当前已建立的结论

- 在指定相容构造下，同-grid single-rectangle length-shift controls 达到 floating-point precision。
- Actual ODP-cache replay 和 speed-boundary controls 隔离了实现层差异；constrained speed treatment 不是换一个 interpolator。
- Raw reused union 不一定满足 $J_h\leq U$。Max certificate 在其 comparison assumptions 下建立 corrected initializer，然后做 complete min updates。
- 主 A1 和独立 detection follow-up 全程保留 actual $V_0$，不换成新求解的 single-face fields，见 [A1](04_experiment_a1.md)。

<a id="evidence"></a>
## 6. 证据与复现

从 repo root：

```bash
cd nav_core
export PYTHONPATH=.:../fast-brt
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/fetch_v0.py
$PY scripts/forward_v0.py --verify
```

新 forward-only ODP job、remote export、传输和安装命令见 [07: forward-only V₀](07_reproduction_and_deployment.md#forward-v0)。这些命令保留，但当前文档整理阶段不要求重算 primitive。每次实验保留所用 asset hash 和 dynamics metadata。

具体 single-face/grid controls 见[理论调查归档](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/49_theory_first_a1.md) §§9.3–9.8；[早期 primitive study](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs_zh/10_primitive_alpha_accuracy.md) 保留 alpha/accuracy sweeps、图片和注明原配置的 legacy commands。当前 accepted complete-update baseline 使用 [A1 复现流程](04_experiment_a1.md#reproduction)，这些不同 experiments 不能混用。
