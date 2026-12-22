# 10 Primitive placement, α and offline solve accuracy

> Date: 2026-11-21, updated 2026-11-22 (offline `V₀` wired in, defaults switched). Dynamics: constant-speed Dubins 3D (v = ω_max = 1, turning radius R = 1 model unit; R = 0.1 m on the Burger).
> All lengths are in units of **R**, so the conclusions convert directly to other robots.

Reading note: this document mixes the legacy baseline with the configuration after the migration. The current default is **inward placement + linear encoding + `accuracy="low"` + α = 20**. Figures and tables with quadratic / 121-grid are comparisons that explain old error sources, not the current default.

**Terminology (2026-12-20).** A **primitive** is the offline-computed, reusable canonical HJ value function `V₀`. Its numerical representation is a full-state value table with grid, units and dynamics metadata, for fixed dynamics, control bounds, encoding, α and look-back horizon. A **primitive instance** `V_i` is obtained by applying that primitive to a detected face through coordinate transformation and length adaptation. The associated rectangle is **obstacle geometry**, not the primitive itself. “2D” refers to the spatial obstacle geometry used to construct and instantiate the primitive; `V₀` still includes heading and, for QBot, speed. Historical “primitive counts” count instances / faces, not offline tables. The subscript `0` denotes the canonical encoding, not the unsolved PDE initial condition `ℓ₀`.

## 10.1 Conclusions

1. **Primitives should be placed "inward"**: the rectangle's free-facing side coincides with the detected face and its thickness lies entirely inside the obstacle. Then how far the BRT reaches into free space depends only on the face length L, and long faces no longer need to be cut. The earlier symmetric placement centred on the face, with cutting to limit how far it reached out, was a deployment deviation.
2. **The accuracy of the offline `V₀` matters far more than α.** The configuration used online before (quadratic encoding, first-order scheme, 121 grid) underestimated the BRT in front of a face by **about 0.22 R on average**, and by more than 40 % for short faces. With **linear encoding + 241 grid**: `accuracy="medium"` has a mean error of about **0.04 R**, `low` about **0.09 R**. **We use linear + low now** (decided 2026-11-22): the local-update kernel is a first-order scheme, primitives that enter the local update must use `low`, and only one `V₀` is used throughout. Medium and the quadratic encoding are kept as options; an offline solve takes 4–8 s.
3. **Recommended α = 20.** With the recommended configuration, α = 10 and α = 20 differ by only about 0.007 R in error; what decides is "reaching out through the back of thin walls", and α = 20 is thinner.
4. **The closed loop (backup filter) is insensitive to α**: the 5 values of α give almost identical results in three worlds. Inward placement vs symmetric + cutting: still 0 collisions, a lower intervention rate, 60–75 % fewer primitives. It is also insensitive to the accuracy of `V₀`: with the offline linear `V₀` (both low and medium tried), the results of the three worlds are exactly the same as before, see §10.5.
5. **A BRS cannot be used for avoidance.** fast-brt's `TargetSetMode "None"` computes a BRS, whose height in front of the face is **0** in every configuration: a state heading straight at the face is judged safe. Avoidance needs the BRT (`minVWithV0`). The local update has to switch to BRT as well, see [12](12_local_update_brt.md).
6. **Minimum face length**: the thickness needs about 2 cells of the `V₀` grid, i.e. `L_min ≈ 2·dx·√α`. With the 241 grid and α = 20 that is about 0.45 R (4.5 cm on the Burger). Shorter faces are extended symmetrically to `L_min` when converted, which is the conservative direction.

## 10.2 Inward placement

For a face `(a, b, n)` in configuration space (n pointing into free space):

$$
L = \|b - a\|, \qquad \beta = \operatorname{atan2}(b - a), \qquad
c = \frac{a+b}{2} - n\,\frac{L}{2\sqrt{\alpha}}, \qquad
V_f(x) = V_0\big(g^{-1}x\big) - \text{shift}(L),\ g = (c, \beta)
$$

`shift(L)` is `L²/4` with the quadratic encoding and `L/2` with the linear encoding. Code: fast-brt's `fast_brt.query.PrimitiveV0.place` (inward placement, short-face extension, long-face thickness cap) and Robot-Sim's `nav_core.safety.place_faces`. **`BackupFilter` defaults to inward placement without cutting**; symmetric + cutting is kept as an option (`placement="centered", cut=True`).

![primitives on map](figures/alpha_primitives_on_map.png)

The occluded world at the same moment: left, symmetric + cutting (72 primitives); right, inward without cutting (33). In the right panel the rectangle of the lower face of screen_1 (0.1 m thick) reaches about 0.2 m out of the back of the wall; this is "reaching out through a thin wall". That side was unknown at the time, so it had no effect.

Every rectangle's orientation was checked: no flipped normals. The front reaches at most 2.5 cm into the usable region, caused by the faces' enclosing shift; this is the conservative direction and smaller than the 3 cm clearance.

## 10.3 Accuracy check (mars-14, odp)

Script: `fast-brt/experiments/primitive_accuracy.py` (branch `robot-sim`). It reuses fast-brt's `Config`, `primitive_2d` and odp's `HJSolver`, and sweeps 3 grids × 5 α × 2 encodings × 2 scheme accuracies × {BRT, BRS} × 4 face lengths.

**Ground truth** (BRT, horizon ≥ π/2): heading straight at the face, at distance d from the nearer end point,

$$
h^*(d) = \sqrt{1 - (1-d)^2}\quad (d < 1), \qquad h^*(d) = 1\quad (d \ge 1)
$$

That is, away from the end points the BRT lies exactly 1 R in front of the face. Near the end points the robot can go around the end, so the BRT is lower there; for faces shorter than a turning diameter (L < 2R) the centre height is also below 1.

![accuracy](figures/primitive_accuracy.png)

The same result is easier to see drawn as the BRT itself: one face (thick black line, free space above), the inward primitive rectangle (dark grey), and the BRT slice with the heading straight at the face. The black dashed line with light-grey fill is the exact BRT; inside each curve is the numerical BRT. The figure below is **low accuracy** (a local first-order numpy scheme, the same kind as odp's `low`), α = 20:

![BRT of one face](figures/primitive_brt_low.png)

Every curve lies inside the exact front (the BRT is underestimated). Short faces (L = 1 R, 10 cm) differ the most; on the same grid, linear (blue) is always closer to exact than quadratic (red); a finer grid (dotted) improves both. The full version including `medium` is generated on mars-14 with `python experiments/primitive_accuracy.py --brt-figure` (`plots/primitive_brt.png`).

The vertical axis is the relative error at the face centre; negative means the BRT is underestimated. Mean error along the whole front (in R, averaged over the 4 face lengths):

| Encoding / accuracy / grid | α=5 | α=10 | α=20 | α=40 | α=80 |
| --- | --- | --- | --- | --- | --- |
| quadratic / low / 121 (legacy baseline) | −0.155 | −0.186 | **−0.220** | −0.256 | −0.289 |
| quadratic / low / 241 | −0.097 | −0.121 | −0.146 | −0.175 | −0.204 |
| quadratic / medium / 241 | −0.031 | −0.037 | −0.045 | −0.057 | −0.073 |
| linear / low / 241 | −0.051 | −0.069 | −0.088 | −0.109 | −0.130 |
| linear / medium / 241 (point-query accuracy reference) | −0.026 | −0.029 | **−0.036** | −0.045 | −0.057 |

`linear / low / 241` is chosen not because its single-face error is the smallest, but because the online local update uses a scheme of the same order. `medium` remains an accuracy reference when the corner update is off.

With the recommended configuration, by face length:

| α | L (Burger) | Thickness (cells) | Centre error | Maximum error along the front |
| --- | --- | --- | --- | --- |
| 20 | 0.5 R (5 cm) | 2.2 | −5.4% | 0.040 R |
| 20 | 1 R (10 cm) | 4.5 | −4.8% | 0.042 R |
| 20 | 2 R (20 cm) | 8.9 | −4.5% | 0.055 R |
| 20 | 4 R (40 cm) | 17.9 | +0.4% | 0.056 R |

Solve time (per `V₀`): the low scheme takes about 0.7 / 1.8 / 3.6 s on 121 / 181 / 241 grids, the medium scheme about 1.4 / 2.9 / 6.2 s.

### Why the error is always an underestimate, and why the linear encoding is better

Both encodings describe the same rectangle (`ℓ_q = ℓ_l² + L·ℓ_l`, strictly monotone), so their exact BRTs are identical; the difference comes entirely from the numerical scheme:

1. **Numerical dissipation fills in the narrow, shallow obstacle trough (main cause).** A first-order scheme effectively adds artificial diffusion of strength about Δx. In the value function the obstacle is a negative trough, with width equal to the thickness L/√α and depth about L²/4 (quadratic) or L/2 (linear). Diffusion lifts the trough, the zero level set shrinks inward, and the BRT becomes smaller. This one mechanism explains "larger α is worse" (narrower trough), "shorter faces are worse" (narrower and shallower trough), "quadratic is worse than linear" (shallower trough, and curvature `∂²ℓ/∂y² = 2α` everywhere), and why the error is always an underestimate.
2. **Conditioning.** The position error of the zero level set ≈ value error / gradient. With the quadratic encoding the gradient at the zero level set is `L·|∇ℓ_l|`, which is flat for short faces; with the linear encoding the gradient is always 1 or √α.

So both **a more accurate scheme** (less dissipation) and **the linear encoding** (better conditioning) help; the measurements show the former matters more.

## 10.4 α: numerical accuracy vs reaching out through thin walls

With inward placement, α acts only through the thickness L/√α:

- **numerical accuracy**: smaller α is better (see 10.3);
- **reaching out through thin walls**: larger α is better. When the thickness exceeds the real wall thickness, the rectangle sticks out of the back of the wall and makes the robot more conservative behind the wall. This cannot cause a collision.

| L | α=5 | α=10 | α=20 | α=40 | α=80 |
| --- | --- | --- | --- | --- | --- |
| 0.4 m | 0.18 | 0.13 | 0.09 | 0.06 | 0.05 |
| 1.4 m | 0.63 | 0.44 | 0.31 | 0.22 | 0.16 |

(rectangle thickness, in m)

Single-face BRTs overlaid (L = 4 R, inward placement, all α in one plot):

![BRT overlay](figures/alpha_brt_overlay.png)

This figure uses the **legacy quadratic / low / 121 configuration**, so every curve lies below the exact front (black dotted), lower for larger α. In the right panel (heading parallel to the face), the extent of the BRT on the end-point side depends on the thickness, but that area is behind the face.

## 10.5 Closed loop: α and placement

MPPI + backup filter (`unknown="occupied"`), comparing symmetric + cutting (α = 20) with inward without cutting (α ∈ {5, 10, 20, 40, 80}). Raw data: [figures/alpha_closedloop.csv](figures/alpha_closedloop.csv).

| World | Configuration | reached / collisions / timeouts | Intervention rate | Primitives | Minimum clearance | ms/step |
| --- | --- | --- | --- | --- | --- | --- |
| hj (27 runs) | symmetric + cutting | 16 / 0 / 11 | 0.062 | 49 | 5.5 cm | 24 |
| | inward, α=5–80 | 16 / 0 / 11 | **0.049** | **13** | 4.0 cm | 21 |
| pillar (28 runs) | symmetric + cutting | 28 / 0 / 0 | 0.012 | 50 | 5.8 cm | 34 |
| | inward, α=5–80 | 28 / 0 / 0 | **0.004** | **15.5** | 4.4 cm | 32 |
| occluded (23 runs) | symmetric + cutting | 16 / 0 / 7 | 0.072 | 94 | 5.0 cm | 39 |
| | inward, α=5–80 | 16–17 / 0 / 6–7 | **0.062–0.068** | **37** | 3.2 cm | 36 |

- **No configuration collides**;
- **inward beats symmetric + cutting**: lower intervention rate, 60–75 % fewer primitives, slightly faster; the minimum clearance is smaller, i.e. less conservative;
- **α barely affects the result**: the backup filter's safety rests on geometry, and the value only provides one candidate control. Where α really matters is the `hj` filter and the local update, to be retested once both are wired in;
- the 11 timeouts in the hj world are the structural limit of the 0.4 m gap (see [05 §5.6](05_safety_filter.md)), unrelated to α.

## 10.6 Next steps (status 2026-11-22)

1. ✅ fast-brt: `target_set_mode` (BRT / BRS), arbitrary length (`V − shift(L)`), point queries `fast_brt.query`, export command `export-v0` ([11](11_roadmap.md) steps 1, 2).
2. ✅ mars-14: four `V₀` files (linear / quadratic × low / medium, 241 grid, α = 20, BRT), last slice only, 14 MB each (step 3).
3. ✅ Robot-Sim: backup filter moved to `nav_core/safety`, loads `V₀` (default linear / low), inward without cutting by default, batches rerun (steps 4, 5).
4. Confirm with the labmate that the library should be a BRT when used for avoidance (the BRT version of the local update is done, see [12](12_local_update_brt.md)).
5. Test the effect of α on the `hj` filter and the local update once both are wired in.

## 10.7 Reproducing

```bash
# accuracy check (odp environment, e.g. mars-14)
cd fast-brt && python experiments/primitive_accuracy.py

# α experiments (legacy: needs Robot-Sim daac2c4 from before the migration and the numpy solver of Hu-Hanyang/FaST-BRT, see the script)
cd nav_core
PYTHONPATH=.:<FaST-BRT> python experiments/alpha_study.py {resolution,geometry,closedloop,figures}

# closed-loop batches after the migration (any V₀ file, any placement)
PYTHONPATH=. python experiments/filter_batch.py --v0 ../fast-brt/results/v0/*.npz --placements inward centered+cut
```
