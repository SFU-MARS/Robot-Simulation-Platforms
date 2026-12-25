# 02 Online detection: LiDAR to primitive geometry

Updated: 2026-12-24.

The robot starts with an unknown map. Detection converts accumulated scan evidence into fitted C-space faces, then inward rectangles for cached-primitive reuse. It does not reconstruct unseen physical obstacles. **Unknown defaults to free** for current runtime and the detection follow-up; historical occupied-policy results remain archived.

**Triangle terminal generality ablation (2026-12-24):** One fixed rule without case-specific tuning; cached rectangle `V₀` supplies the initializer while the terminal uses the exact joint triangle. A09 recovers safe samples misclassified by the enclosing rectangle, but A01 retains a 0.348 mm target gap despite existing occupied-cell collision evidence. Keep as an ablation; next define coverage against explicit observed collision geometry. [Protocol, all results and counterexample](experiment_a1_1_detection.md#triangle-terminal-ablation).

**Joint-aware placement prototype (2026-12-24):** Completed a 32-case geometry audit and complete max/min for Burger A09 / forward-only QBot A04; both pass matched-geometry strict checks. A09 fixes 4 independently unsafe false-safe samples but newly classifies 7 physical-safe samples as negative. Keep opt-in while refining coverage versus conservatism; all 8 negative controls receive no patches. See [construction, paired figures and results](experiment_a1_1_detection.md#joint-placement-prototype).

## 1. Terms and data flow

| Term | Meaning |
|---|---|
| Physical obstacle | Actual map geometry, used for synthetic sensing and evaluation |
| Physical C-space obstacle boundary | Physical obstacle inflated by the robot footprint |
| Detected physical face | Enclosing fitted face from observed occupancy, with zero footprint offset |
| Detected C-space obstacle boundary | Face fitted with robot-radius offset; orange in the current gallery |
| Rectangle approximation | Finite-thickness inward geometry used to instantiate $V_0$ |
| Frontier | Observed/unobserved boundary; not automatically an obstacle |

![Detection pipeline](figures/detect_pipeline.png)

```text
scan + timestamped sensor pose
  → occupancy evidence: FREE / OCCUPIED / UNKNOWN
  → obstacle components and FREE/non-FREE contours
  → obstacle-labelled runs → simplified, enclosing faces
  → footprint offset + endpoints → C-space faces
  → inward rectangles → actual cached V0 queries
```

Both MPPI and HJ use the accumulated observed map. Neither is supplied an initially complete obstacle map during navigation. Simulator ground truth is used for ray casting, scenario feasibility checks and scoring.

## 2. From a scan to occupancy evidence

Rays update traversed free cells and finite-range hit cells, accounting for sensor range and pose. UNKNOWN remains a distinct state. The ROS integration associates scan timestamps with pose history; sensor mounting offset and angular samples belong to the robot/sensor profile. See [mapping reference](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/03_mapping.md) and [ROS interface](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/06_simulation_and_ros.md).

`unknown=free` is a query/geometry policy, not a deletion of UNKNOWN evidence. With explicit `unknown=occupied`, the frontier additionally enters the modeled obstacle boundary; historical study manifests record that choice explicitly.

## 3. Face extraction, in execution order

| Stage | Operation | Important limit |
|---|---|---|
| Components | Dilate occupied mask for bridge matching, 8-connected labeling, retain original occupied cells | Close objects can share an ID |
| Contour | Marching squares on FREE mask at 0.5 | Boundary is between FREE and non-FREE samples, not a CAD edge |
| Labels/runs | Attribute contour to occupied component or frontier; bridge short same-object gaps | Occlusion can split or join runs |
| Simplification | Douglas–Peucker, corner snapping, shallow-turn merging | Fewer segments can require larger enclosing shifts |
| Enclosing lines | Assign contour samples to segments and shift toward free space | A line-side property, not global physical coverage |
| Offset/endpoints | Add footprint offset; intersect adjacent shifted lines; extend open ends | Finite segments and corner treatment matter |

For a segment anchored at $a$, outward/free-space normal $n$, assigned contour samples $p_j$ and footprint offset $r$,

$$
\delta=\max\{0,\max_j n^\top(p_j-a)\}+r.
$$

The line moves by $\delta n$. For those assigned samples, this supplies a local enclosing half-plane relation. It does **not** prove that the final finite union of thin rectangles contains every observed occupied cell, every physical C-space boundary point, or an unobserved portion of the obstacle. Endpoint joining, labels, removed short faces and subsequent placement must also be considered.

| Parameter | Detector default | Role |
|---|---:|---|
| `bridge` | 1 cell | Join components across small evidence gaps |
| `max_gap` | 4 contour vertices | Bridge short frontier gaps of the same obstacle |
| `tol` | 1.5 cells | Fit tolerance; callers can override |
| `min_turn_deg` | 20° | Corner / shallow-merge threshold |
| `min_len` | 1 cell | Remove shorter faces |
| `offset` | 0 or radius | Physical vs C-space extraction |
| `short_face_support` | Explicit option | Refit short chords using neighboring contour support |

The complete original pseudocode, endpoint construction and worked one-/multi-obstacle examples are retained in the [earlier detection chapter in Git](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/18_obstacle_detection.md). Code: [obstacles.py](../nav_core/nav_core/mapping/obstacles.py).

## 4. Footprint, short faces and placement

`extract_obstacles(grid, offset=0)` and `extract_obstacles(grid, offset=radius)` each fit geometry from the grid. Open endpoints are extended tangentially by the offset; joined lines can yield square corners rather than the rounded Minkowski boundary of a circular footprint. These differences can close a narrow passage before any PDE update occurs.

Short-face support changes the fitted chord direction using contour support while retaining the enclosing construction. It is separate from the primitive minimum-length extension. Historical normal-QBot experiments used `6 cm + short_face_support`; 6 cm corresponds to 1.5 cells at 4-cm resolution, not a universal tolerance for Burger's 2-cm grid.

Inward placement aligns a rectangle's free-facing edge to the detected C-space face. Length, thickness, minimum-length extension and long-face collapse are described in [primitive](01_primitive.md). More accurate fitting can increase segment count, candidate pairs and PDE work; compare coverage and passage errors alongside computation.

## 5. Frontier policy and geometry changes

Current free policy omits frontier primitives. Occupied policy can close space at range limits or occlusions; some historical passage failures came from that model rather than from a physical wall. Free policy can expose the robot to late discovery, so sensing range, dynamics, occlusion and publication delay still need paired navigation evaluation.

Geometry is extracted again from the accumulated map. `ObstacleTracker` matches components by occupied-cell overlap and records new, merged, split, updated and removed events. A stable obstacle ID does not freeze its faces. The ROS tracker describes physical faces; `SceneFilter` tracks its C-space geometry separately.

Local-update jobs are **not** triggered solely by tracker events. Current placed faces are paired, grouped into windows and compared with reusable window geometry. Unchanged associated geometry can reuse a result within tolerance. New observations, refitting, normals, endpoint changes and frontier disappearance can change the field even for a static physical object. See [candidate windows](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/46_candidate_windows.md) and [online conditions](03_local_update.md#local-execution).

Detector corners join consecutive faces of one contour. Local-update candidates also include pairs across runs/obstacles, near endpoints and crossing segments. Do not treat the detector's corner list as the complete PDE seed list.

## 6. How accuracy is evaluated

- **Geometry diagnostics:** compare observed contour samples, fitted faces, true C-space boundary and placed rectangles; separate under-coverage, excess coverage and artificial passage closure.
- **Detection follow-up:** replay one initial scan and freeze its geometry before solver comparison. All 32 scan/geometry replays and independent cached-query checks are retained, but the solver pass count is not a detection-coverage theorem.
- **Navigation diagnostics:** hold the robot state fixed across map/window revisions to distinguish perception jumps from query-window switches; then inspect actual command/trajectory effects.

![Curved boundaries and fitted faces](figures/detect_curve_zoom.png)

Historical curve experiments produce several tangent-like segments, but selected noisy polygons/curves do not establish arbitrary-position coverage. Any future coverage benchmark must define visibility, masks, robot footprint, geometric distance/coverage criteria and corner/end treatment separately from BRT consistency. See [physical reference audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/45_a1_reference_audit.md).


**Sensing-scope correction (2026-12-24):** Exclude incomplete range/observation before method diagnosis. Full physical-obstacle range containment passes Burger 6/16 and forward-only QBot 7/16; Burger A04/A08/A11 and QBot A03 leave the primary group. Prioritize A09: all obstacles are within 0.8 m and both front faces have visibility/scan evidence, yet represented rectangles leave an endcap gap. Range, observation and collision-target coverage are separate checks. [Scope and results](experiment_a1_1_detection.md#sensing-scope-gate).

**A1.1 geometry diagnosis (2026-12-24):** All 32 scan snapshots reproduce their recorded faces. A09 has connected faces but a gap behind finite inward endcaps; A04/A11 have separate occupancy components without a joint C-space connection; A08 lacks a local face. Re-screen this historical diagnosis using the sensing gate above before selecting repairs. [Evidence, case counts and figures](experiment_a1_1_detection.md#endpoint-diagnosis).

**A1.1 joint coverage:** Burger A09 and forward-only QBot A04 both have connected faces but a gap inward of independent rectangle endcaps. It enters region construction from `(a,b,normal)` to rectangle union; no existing polygon is deleted, and the mechanism does not depend on the speed dimension. [Step-by-step diagnosis and figure](experiment_a1_1_detection.md#joint-construction-step).

<a id="boundary-brt-inclusion"></a>
### 6.1 When does boundary coverage imply BRT inclusion?

Distinguish **orange fitted segments** from the **filled rectangle union** actually supplied to the PDE. Let $K_{\rm phys}$ be physical obstacles inflated by the robot footprint and $K_{\rm rep}=\bigcup_iR_i$ the placed-rectangle union. Lift these XY sets to the complete state space by taking their product with the admissible heading/speed axes.

For common dynamics, admissible controls, horizon $T$ and compatible domain/boundary semantics, continuous avoidance BRTs satisfy

$$
K_{\rm phys}\subseteq K_{\rm rep}
\quad\Longrightarrow\quad
\operatorname{BRT}_T(K_{\rm phys})\subseteq
\operatorname{BRT}_T(K_{\rm rep}).
$$

Every trajectory entering the physical target also enters the represented target. If all admissible controls fail to avoid the former, they also fail to avoid the latter. Enlarging the collision target therefore enlarges or preserves the unsafe BRT; this does not require equal numerical values.

**A complete boundary barrier is another sufficient condition, with a restricted scope.** If the entire $\partial K_{\rm phys}\subseteq K_{\rm rep}$, a continuous trajectory starting outside $K_{\rm phys}$ must cross that barrier before entering the physical collision set. Inclusion consequently holds for those initial states even if the obstacle interior is not filled by rectangles. If the barrier is a farther-out enclosing closed boundary, initial states must start outside that enclosing region. This uses closed-set collision, including contact; it is not an automatic proof about strictly negative samples on a finite grid.

The current detector returns local, possibly open finite segments, not a certified complete closed barrier. An orange segment lying outward of the true boundary establishes only a local line-side relation. Finite-length/inward-thickness placement can leave traversable endpoint, seam or unobserved gaps. Visual orange coverage thus establishes neither sufficient premise. Unknown=free and an observed-center mask do not supply the missing conditions.

**Check the discrete layer separately.** Geometry inclusion alone does not order values under different encodings. Sufficient discrete conditions include common monotone propagation/grid, $\ell_{\rm rep}\leq\ell_{\rm phys}$ and appropriately ordered boundary values; terminal-start iterations then preserve ordering. A1's max certificate certifies initialization for the specified $\ell_{\rm rep}$ problem, not physical geometry coverage.

<a id="coverage-plan"></a>
### A1.1: separate detection coverage from rectangle representation

Primary [A1](04_experiment_a1.md#pipeline) excludes detection and passes 32/32 strict numerical validations for fixed represented rectangles. The detection follow-up exposes a different failure: Burger A01/A09 contain states that are inevitably unsafe for physical obstacles yet admit safe trajectories for the represented rectangles. More PDE iterations cannot remove this target discrepancy, and visually aligned orange boundaries do not establish containment. [Independent counterexamples and figures](experiment_a1_1_detection.md#gap-certificates).

Keep actual cached V₀ and the max/min solver. The following controlled checks are planned, not completed fixes.

1. **Freeze both counterexamples.** Retain scan, pose, occupancy, raw contour samples, fitted segments, offset faces, placed rectangles and parameters at the same physical state.
2. **Locate coverage loss stage by stage.** Compare ideal and detected faces, then isolate footprint offset, endpoint joining, simplification, inward thickness and rectangle unions. Distinguish unseen geometry, fitting loss and holes introduced by face-to-rectangle representation instead of attributing everything to LiDAR.
3. **Define the claimed coverage scope.** Unknown=free does not establish the absence of unseen obstacles. An observed robot center does not imply visibility of the whole footprint or future path. Measure under-coverage, excess coverage and corridor connectivity within explicit observation/visibility scopes; do not require a single scan to reconstruct the whole physical map.
4. **Recheck BRT and navigation separately.** Freeze each revised target, rerun the strict matched-geometry A1 pipeline, independently revisit physical witnesses, then extend to all 32 cases. Geometric conservatism, same-problem solver convergence and continuous safety require separate checks.

For common dynamics/horizon and compatible boundary semantics, inclusion of the physical **collision set** in the represented collision set implies the corresponding continuous avoidance-BRT inclusion. Covering a few boundary segments does not establish that premise. Discrete value ordering additionally requires compatible terminal encoding, grid, operator and boundary; geometry inclusion alone does not establish it.

## 7. Reproduction and further evidence

```bash
cd /Users/hanyang/projects/Robot-Simulation-Platforms/nav_core
export PYTHONPATH=.:../fast-brt
PY=/opt/miniconda3/envs/hj_nav/bin/python
$PY scripts/detect_demo.py --seed 0 --polygons 6 --shapes poly \
  --views 30 --scans 5 --range 1.5 --rays 360 --noise 0.01 \
  --res 0.02 --offset 0.124 --out outputs/detection/polygons.png
$PY scripts/detect_demo.py --seed 0 --polygons 6 --shapes curve \
  --views 30 --scans 5 --range 1.5 --rays 360 --noise 0.01 \
  --res 0.02 --offset 0.124 --out outputs/detection/curves.png
```

These geometry demos use explicit noise/range settings; they are not the noiseless A1 manifest. Current frozen-detection commands and all case images are in [A1](04_experiment_a1.md#reproduction) and its [gallery](05_experiment_a1_gallery.md).

The [normal-QBot geometry audit](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/29_qbot_geometry.md), [fit comparison](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/30_qbot_fit.md), [controller/feedback comparisons](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/35_qbot_feedback.md) and [Burger fitting control](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/39_burger_feedback.md) retain their original configurations. Their success rates must not be relabeled as current max/min pipeline results.
