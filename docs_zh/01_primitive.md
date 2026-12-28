# 01 Primitive：从一个 offline V₀ 到不同长度、位置和方向的障碍面

更新：2026-12-26。

**我们的 primitive 就是 offline 计算并保存的 `V₀`。** Online 时，先根据 detected boundary 的长度做 value shift，再把 robot state 转到这个 boundary 对应的局部坐标系，查询同一个 `V₀`。不同长度、位置和方向的 face 可以复用这张表，不需要每次重新计算 single-face BRT。

本章按这个顺序解释：rectangle 怎么定义 → 怎么放到 detected boundary 上 → 实际保存和查询了什么 → 图中的 numerical error 从哪里来。这里的“2D”指障碍物的空间几何；`V₀` 本身还包括 heading，QBot 还包括 speed。

<a id="definition"></a>
## 1. 定义与长度适配

### 1.1 先看 rectangle 的位置和尺寸

![Canonical rectangle 的中心、长度和厚度](../docs/figures/primitive_definition.png)

图中的 rectangle **中心在原点**，长度是 $L$，厚度是 $L/\sqrt\alpha$。Orange 上边是面向 free space 的一面。它的中点在 $(0,L/(2\sqrt\alpha))$，不在原点。这一点决定了后面 placement 时为什么还需要向 obstacle 内侧移动 rectangle center。

我们使用下面的函数描述这个区域，所有量先使用 model units：

$$
\ell_0(x',y')=\max\{|x'|,\sqrt\alpha|y'|\},\qquad
\ell_L(x',y')=\ell_0(x',y')-L/2,\qquad \alpha=20.
$$

`ell_L <= 0` 正好表示图中的 rectangle；等于零是 boundary，内部为负，外部为正。这是 rectangle 的一种 level-set 表示，不要求它处处等于 Euclidean distance。

### 1.2 为什么不同长度只需要减去 L/2？

`V₀` 是以 `ell₀` 为初始函数，求解 HJ PDE 后得到的 value function；`ell₀` 和 `V₀` 不是同一个东西。在相同 dynamics、control bounds、horizon，以及相容的 boundary 条件下：

$$
V_L(z,t)=V_0(z,t)-L/2.
$$

原因是 `ell_L` 只比 `ell₀` 少一个常数；沿 trajectory 取 minimum、再对 controls 取 supremum 时，都可以把这个常数移出来。所以 `length reuse` 指 **value shift**，不是把 robot 的速度、转弯半径或 XY distances 等比例缩放。这个关系也不要求 `V₀` 已经收敛到 stationary solution。

这里采用 BRT：只要在所考虑的 horizon 内任意时刻发生碰撞，就计入 unsafe；只检查最终时刻的 BRS 是另一个问题。换 dynamics、control bounds 或 horizon，需要相应的 cache；只换 face length 不需要重算。

<a id="placement"></a>
## 2. 如何把 primitive 放到 detected boundary 上？

![从 canonical frame 到 detected boundary 的 inward placement](../docs/figures/primitive_placement.png)

左边仍是上一节的 rectangle；右边把它旋转、平移到一个斜着的 obstacle 附近。Orange 线是 **Detected C-space obstacle boundary**，已经考虑 robot footprint。我们要对齐的是这条线和 rectangle 的 facing edge。

### 2.1 图中的 a、b、L、beta、n 分别是什么？

- $a,b$：这条 detected boundary 的两个 endpoints。
- $L=\|b-a\|$：face length。
- $\beta$：face tangent 相对 world x axis 的角度；选择 tangent 的方向，使其 left normal 指向 free space。
- $n$：指向 free space 的单位 normal。
- $m=(a+b)/2$：face midpoint。
- $c$：放置后 rectangle 的中心，也是查询这个 primitive 时使用的局部坐标原点。

Rectangle 的厚度向 obstacle 内侧延伸，所以：

$$
c=m-\frac{L}{2\sqrt\alpha}n.
$$

**不是把 canonical origin 直接放在 face midpoint 上。** 那样会有一半 rectangle 伸到 face 外侧。这里先沿 `-n` 移动半个厚度，才能使 rectangle 的 facing edge 与 detected boundary 重合。

### 2.2 Robot state 如何变换并查询 V₀？

对 world position $p$ 和 heading $\theta$，先转到该 primitive 的坐标系：

$$
p'=R(-\beta)(p-c),\qquad
\theta'=\operatorname{wrap}(\theta-\beta).
$$

然后查询：

$$
V_i(p,\theta,v)=V_0(p',\theta',v)-L/2.
$$

Speed 不随平面旋转改变；Burger 没有 speed axis。Physical positions 和 lengths 必须先除以 profile 中的 length unit，time 和 speed 也按对应单位换算。返回 world gradients 时再做相应 rotation 和单位转换。

这些公式描述普通长度、无额外 extension 的 placement。实际代码对过短、过长 faces 还有处理，见第 4.2 节；不能把这些工程处理也当作上面的精确 identity。

**重画本节两张示意图**（只画几何，不运行 PDE）：

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms
MPLCONFIGDIR=/private/tmp/rsp-mpl-cache \
  /opt/miniconda3/envs/hj_nav/bin/python nav_core/scripts/plot_primitive_geometry.py
```

### 2.3 为什么还需要 initializer certificate？是不是所有地方都用 offline grid？

**不是。** `V₀` 文件保留了它自己的 grid 信息，查询时必须用这些信息解释 table。但是 local update 可以在另一张 grid 上进行；这张 grid 上的节点转回 canonical frame 后，通常落在 `V₀` 的节点之间，需要 interpolation。即使两张 grid 的 spacing 一样，rotation 或半格 translation 也可能使节点不重合。

因此要分清两件事：

1. **连续坐标变换：** 同一 robot–obstacle 相对状态，只换坐标表示，理论 value 不变。
2. **离散求解：** 旋转后的 cache 查询结果，不一定是另一张 grid 上 HJ stencil 的精确解，也不一定满足后续迭代要求的 $J_h\leq U\leq\ell$。

我们的处理是：**仍从实际 `V₀` 查询得到初值，不丢掉 primitive；然后在选定的 update grid 上，用该 grid 的 operator 检查、修正初值。** Max iteration 通过检查后得到 $B$，满足 $J_h\leq B\leq\ell$，再做 min iteration。这就是 [03 中的 initializer certificate](03_local_update.md#certificate)。它不是统一所有 grid，也不是把原始 `V₀` 改写成“无误差的表”。

<a id="assets"></a>
## 3. Offline 保存了什么，online 怎么读取？

### 3.1 NPZ 文件与当前 assets

**NPZ 是 NumPy 用来在一个文件里保存多个数组的格式，扩展名是 `.npz`。** 这里存放 `V₀` value table，以及解释它所需的 grid、dynamics、horizon 等 metadata。它是文件格式，不是一种新的 BRT 方法。

| Profile | State / table axes | Physical length / time unit | Offline grid | Physical horizon |
|---|---|---|---|---|
| Burger (`burger`) | state $(x,y,\theta)$ | 0.1 m / 1 s | $241^2\times60$ | 2 s |
| forward-only QBot (`qbot_forward`) | state $(x,y,\theta,v)$；table `(x,y,v,theta)` | 1.6 m / 2 s | $385^2\times11\times36$ | 3.2 s |
| normal-QBot (`qbot`) | 含 zero speed、可倒车 | 见 profile / metadata | 独立 asset | 见 metadata |

当前 cache 由 `optimized_dp` offline 计算，采用 BRT、linear encoding、alpha 20、`accuracy="low"`。Forward-only QBot 与 normal-QBot 是不同 dynamics，不能共用同一份 cache。

[Robot profiles](../robots) 和 [release manifest](../robots/v0_release.yaml) 记录路径、单位和校验信息。读取与 placement 在 [query.py](../fast-brt/fast_brt/query.py)，navigation 如何创建这些 instances 在 [scene.py](../nav_core/nav_core/safety/scene.py)。大型 NPZ 不随文档提交。

**下载 / 检查已有 assets：**

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/fetch_v0.py
$PY scripts/forward_v0.py --verify
```

需要新算 forward-only cache 时，使用 [07 的 mars-14 命令](07_reproduction_and_deployment.md#forward-v0)。本次文档修改不要求重算。

### 3.2 当前 interpolation 是什么？

`PrimitiveV0.interpolate()` 使用 **multilinear interpolation**：Burger 在 `(x,y,theta)` 上，QBot 在 `(x,y,v,theta)` 上，按相邻节点的距离加权。Heading 是 periodic axis，需要跨越 `-pi/pi` 接缝。Spatial 查询超出可靠范围时，另有 fallback / extension 处理，不能当作仍在 table 内插值。

<a id="numerics"></a>
## 4. 图中的 gap、短面与 extensions

### 4.1 Analytic front 和 interpolated zero contour 为什么不重合？

![Burger 三种长度的 primitive reuse](figures/study_primitive_lengths.png)

**这张图主要展示连续解析边界与离散计算/查询边界之间的 numerical discrepancy，不是 length-shift 公式失效。** Analytic front 是 Burger 特定 heading 和 constant-speed 条件下的比较；interpolated zero contour 是从有限 grid 的缓存值查询后画出的 `V=0` 线。

从连续 PDE 到这条 contour，中间至少经过：

1. **PDE discretization：** offline 只在有限 XY/theta nodes 上计算，数值传播本身有误差。
2. **存储与 interpolation：** 保存的有限精度数值，再按相邻节点加权得到查询值；zero contour 还要从这些值之间提取。
3. **Horizon / boundary：** 只有在比较相同问题时，才可以把剩余差别归因于 numerical error。单靠这张图，不能分离每一项误差的占比。

提高 theta resolution 可能减少 heading 方向的误差，但不能消除 XY discretization。更高阶 interpolation 也不会自动恢复 ordering，甚至可能出现 overshoot。当前做法仍用明确的 multilinear query，再由 local-update 的初值检查处理 ordering。

这个 gap 与“用 rectangle 代替真实 obstacle”是两类误差：前者是在同一个 rectangle 问题中的数值误差；后者是 geometry approximation，会改变我们求解的障碍物区域。

### 4.2 为什么短 face 需要特别处理？

如果 $L$ 很小，rectangle 厚度 $L/\sqrt\alpha$ 可能小到只占一个甚至不到一个 spatial cell，数值上就难以表示。当前 minimum-length heuristic 大致要求厚度跨过两个 cells：

$$
L_{\min}\approx2\Delta x\sqrt\alpha.
$$

历史 Burger 241-grid setting 下约为 0.45 model units，即 4.5 cm。这主要取决于 grid resolution、alpha 和单位；robot radius 通过上游 C-space geometry 影响 face，不直接决定唯一的 minimum length。

`PrimitiveV0.place()` 会延长短 face；长 face 超过 reference length 时，会限制 rectangle 厚度并对切向坐标作 collapse。这些都属于工程近似，不是纯粹的 `V₀−L/2`。

### 4.3 两种 extension 分别做什么？

- `primitive_extension`：处理 primitive 可靠查询范围边缘的数值延拓。
- `window_extension`：处理 local-update window 的查询边缘。

它们用于减轻查询切换时的突变，不是在边界外重新求解 PDE，也不自动保证等价于完整-domain BRT。Speed-boundary stencil 是另一层问题，不等于 interpolation 选项。

<a id="evidence"></a>
<a id="odp13-native"></a>
### 4.4 mars-13 上的单面 ODP 验证

采用 Burger，$v=1$，$|\omega|\le1$，$T=2$，$\ell(x,y)=\max(|x|,\sqrt{20}|y|)-0.5$，均为 model units。矩形中心在原点。从 $(0,0.9,-\pi/2)$ 出发，任何控制都满足 $|x(1)|\le1-\cos(1)$ 和 $-0.1\le y(1)\le0.9-\sin(1)$，位置严格落在矩形内。因此连续问题的 value 为负。该状态在六组实验中都是原生节点。

正对矩形、初始距离为 $d$ 时，最大转向轨迹满足 $x=1-\cos t$ 和 $y=d-\sin t$。取 $d=0.9$，由 $1-\cos t=\sqrt{20}(d-\sin t)$ 的第一个交点可得准确 value 为 $-0.0890372$。在交点时刻，任何控制都满足 $|x|\le1-\cos t$ 和 $d-t\le y\le d-\sin t$，且 $|d-t|\le d-\sin t$。最大转向至与 face 平行再直行即可达到这个上界。临界轨迹在 $t=\pi/3$ 掠过角点，故 $d^*=\sqrt3/2+1/(2\sqrt{20})=0.977829$。在该阈值附近，用 $\pi/3$ 时刻的相同位移界可排除更优的转向。

[ODP 结果](../nav_core/benchmarks/results/experiment_a/primitive_odp_native/summary.json) 比较 $[-1.2,1.2]^2$ 内全部 60 个原始 heading 的 144,060 个共同原生状态。初始位于矩形外的 137,760 个状态中，6,744 个有全控制不可避界，130,004 个有安全轨迹，1,012 个未判定。不可避检查在 1.57 s 以内各采样时刻，用 $[\sin t,t]$ 和 $\pm(1-\cos t)$ 包围纵向与横向位移并投影到 XY。安全检查对恒定转向 $-1,0,1$ 的 2 s 轨迹采样，$\Delta t=0.005$，从最小采样 level 中扣除 $\sqrt{20}\Delta t/2$。$10^{-6}$ 的符号保护量仅用于诊断计数。这些充分条件由浮点运算求值，不能覆盖全部状态。

| Accuracy | XY | Heading | $V(d=0.9)$ | 零点 | 错误正号 | 错误负号 |
|---|---:|---:|---:|---:|---:|---:|
| low | 241² | 60 | +0.084487 | 0.846624 | 708 | 0 |
| medium | 241² | 60 | -0.047624 | 0.936341 | 288 | 20 |
| low | 241² | 120 | +0.046498 | 0.869045 | 578 | 0 |
| medium | 241² | 120 | -0.056235 | 0.945498 | 288 | 0 |
| low | 481² | 60 | +0.040663 | 0.873961 | 352 | 24 |
| medium | 481² | 60 | -0.063713 | 0.950287 | 166 | 40 |

发布的 low 表逐位复现。原网格上，直接求解矩形与先解零长度表再减 0.5，在两种 accuracy 下的符号差异均为零，最大绝对差分别为 $6.20\times10^{-6}$ 和 $0.00481$。low 直接求解在不可避测试点仍给出 $+0.084487$。这表明放置和联合传播之前已经存在偏差。medium 同时改变空间导数与时间积分，正面接近的零点更准确，仍有符号错误。实验没有证明 medium 的保序性、[离散初值 ordering](03_local_update.md#primitive-union-order) 或在线安全。[环境和命令](07_reproduction_and_deployment.md#odp13)。

<a id="burger-arcs"></a>
### 4.5 用两条圆弧求单个凸 primitive

考虑自由平面上的 Burger，固定速度 $v>0$，角速度界为 $\pm\Omega$，$\Omega>0$，无扰动。要求目标只依赖位置，连续且下水平集凸。令 $R=v/\Omega$，$\tau=\min(\Omega T,\pi/2)$，$e=(\cos\theta,\sin\theta)$，$n=(-\sin\theta,\cos\theta)$。在矩形局部坐标中取 $\rho=\max(|x|,\sqrt{20}|y|)$。未平移的 linear value 为

$$
M=\sup_u\inf_{0\le t\le T}\rho(p^u(t))
=\max_{\sigma=\pm1}\min_{0\le a\le\tau}\rho\big(p+R(e\sin a+\sigma n(1-\cos a))\big).
$$

在初始朝向坐标中用 $R$ 归一化位移。每条轨迹都以连续图像穿过 $0\le X\le\sin\tau$，位于 $\pm(1-\sqrt{1-X^2})$ 之间。因为在归一化时间 $s=\Omega t\le\tau$ 内，转角偏差至多为 $s$，所以 $X\ge\sin s$，$|Y|\le1-\cos s$。取两条极限弧最低值中较大者，该水平的凸下水平集包含一条连接两弧的线段。所有轨迹必与线段相交，由此得到上界。四分之一圈以内可选一条极限弧达到上界。时域更长时，两条弧分别沿切线直行。若两条延伸路径都达到严格更小的值，严格下水平集会包含一条同时截住两条原始弧的线段，导致矛盾。因此至少一条延伸路径可达到上界。

[解析求值器](../nav_core/benchmarks/burger_analytic.py) 检查每条弧的端点、坐标驻点及 $x=\pm\sqrt{20}y$ 的交点。单面连续 linear 和 quadratic 的值分别为 $M-L/2$ 和 $M^2-L^2/4$，后者对应 AnyBRT 草稿式 (4)。平方与离散加权平均通常不可交换。该证明不覆盖一般非凸 union、变速模型、梯度控制或固定网格边界问题。详见[完整证明与图表](../nav_core/benchmarks/results/experiment_a/primitive_encoding/primitive_theory.pdf)。

[配对实验](../nav_core/benchmarks/results/experiment_a/primitive_encoding/summary.json) 沿用 §4.4 的共同节点。公式与上次两组充分界一致，并额外判定了 1,012 点。初始位于矩形外的 137,760 点中，7,368 点为负、130,392 点为正。本节用全部外部点计数，故与 §4.4 不同。$10^{-6}$ 诊断保护带没有排除任何外部点。MAE 在全部 144,060 点上按 linear 尺度计算，quadratic 用 $\sqrt{\max(0,V_0^{\rm quad})}-0.5$。前两组 medium quadratic 各有 4 个原始负值。FS 表示解析负而数值正，FU 反之。

| medium | linear MAE | quadratic MAE | linear FS / FU | quadratic FS / FU |
|---|---:|---:|---:|---:|
| 241² × 60 | 0.012051 | 0.012983 | 628 / 80 | 832 / 40 |
| 241² × 120 | 0.007517 | 0.008698 | 588 / 4 | 716 / 4 |
| 481² × 60 | 0.009515 | 0.009668 | 442 / 120 | 584 / 64 |
| 961² × 120 | 0.003458 | 0.003653 | 202 / 72 | 238 / 16 |

最大网格采用 CUDA 复现 medium，其他组采用原生 ODP。大网格计算前，[六张对照表](../nav_core/benchmarks/results/experiment_a/primitive_encoding/gpu.json) 与原生 ODP 逐位一致。最大网格没有同尺寸原生对照。配对实验中 linear 的 FS 更少，最细网格上 quadratic 总错号数更少。这是与解析式浮点求值的有限比较。另见[离散兼容性](03_local_update.md#primitive-union-order)和[复现方法](07_reproduction_and_deployment.md#burger-pair)。

## 5. 接下来读什么？

[02](02_online_detection.md) 说明如何从 LiDAR 得到 boundary 与 `ell`；[03](03_local_update.md) 说明如何从 cached union 得到合格初值并更新；[A1.0](04.0_experiment_a1.0.md) 保存固定 geometry 下的验证、全部图和重算命令。本章负责说明 primitive 本身，具体实验结果放在对应实验中。
