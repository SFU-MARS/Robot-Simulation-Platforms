# CLAUDE.md

Shared conventions for working in this repository with Claude Code. The detailed record is in [`docs/`](docs), written in English. Read [`docs/08_roadmap.md`](docs/08_roadmap.md) first: it has the decisions made so far, what is done, and the next steps.

## Collaboration

- Reply in Chinese with English variable names and technical terminology.
- Use **local update** consistently for online local HJ computation, including prose, headings, figure labels and future documentation. Preserve existing API/configuration keys.
- Explain geometry using the existing terms **obstacle region / 障碍物区域**, `ell`, and cached `V₀` initializer. Avoid introducing alternate names such as "collision target" without relating them to these definitions. `ell` is a level-set function and need not be an exact Euclidean signed distance; preserve API/configuration keys.
- Call the frozen-detection experiment **A1.1** consistently; reserve **A1** for ideal represented-geometry validation. Do not introduce historical aliases such as "old detected-A1". Preserve existing artifact paths for reproducibility.
- When editing English files under `docs/`, update the matching Chinese files under `docs_zh/` in the same task. Keep commands, defaults, results and caveats consistent. Both directories are tracked in Git; include the matching Chinese documentation in commits and pushes.
- Update existing documentation in place. Create a new documentation file only when the user explicitly requests one; do not add a new numbered Markdown document for each investigation.

## Study configuration

The frozen `nav_core/benchmarks/study.yaml` records the earlier paired M4/M5 comparison; preserve its explicit historical settings. Current protocols and next steps are in [the roadmap](docs/08_roadmap.md) and [navigation experiments](docs/06_navigation_experiments.md). Keep Local CFL available for research, require evidence of numerical equivalence before adopting it as a lossless acceleration. See [25](https://github.com/SFU-MARS/Robot-Simulation-Platforms/blob/1834a2e67b4738dda8c6d7b3d7caffbcafbaada3/docs/25_solver_decision.md) and [03](docs/03_local_update.md). Warnings are observational.

## What this repository is

The robot navigates an **unknown** map with a nominal controller (pursuit or MPPI) and builds an occupancy map from LiDAR while driving. HJ-based filtering uses the actual cached canonical **primitive V₀**, placed at detected C-space faces with length/pose adaptation. Joint **local updates** address interactions missed by the primitive union. Distinguish the current complete-grid max/min certificate from the deployed windowed solver; neither finite-case validation nor raw cache reuse establishes arbitrary online safety.

Robots:
- TurtleBot3 Burger: Dubins3D, constant speed; this one is ready.
- normal-QBot (`qbot`): reversible Dubins4D, including zero speed. Cached V₀ and ROS-free navigation are available; a simplified Gazebo Classic adapter exists, with desktop validation separate.
- forward-only QBot (`qbot_forward`): positive speed floor, distinct cached V₀ and ROS-free A1/A2/B records. The current Gazebo launch does not expose this profile. Normal-QBot is outside the positive-speed max-certificate comparison proof. See [asset reference](docs/07_reproduction_and_deployment.md#forward-v0) and [deployment](docs/07_reproduction_and_deployment.md).
- Crazyflie: 6D; placeholder.

## Where code goes

| Code | Repository |
| --- | --- |
| Primitives, value functions, offline solves, local update | `fast-brt/` (submodule, SFU-MARS/fast-brt, branch `robot-sim`) |
| Leaking-corner local update kernels | `fast-brt/HJ_local_update/` (submodule of fast-brt, SFU-MARS/HJ_local_update, branch `robot-sim`) |
| Online leaking-corner correction (stationary local update, numpy) | `fast-brt/fast_brt/corner.py`; used by `nav_core/nav_core/safety/scene.py` (`corners=True`), see `docs/03_local_update.md` |
| Robot profiles, mapping, obstacle detection, nominal controllers, safety filters, simulation | `nav_core/` (this repository) |
| ROS 2 integration | `ros2/fastbrt_nav/` (this repository) |

- **Dependency direction.** Dependencies point one way: this repository → fast-brt → HJ_local_update. Don't copy HJ code into this repository.
- **Reuse first.** Reuse the existing code in fast-brt and HJ_local_update where possible. Add code there only when it is missing, and keep it in the same structure.
- **Ownership.**
  - Dynamics (4D, 6D) are owned by a labmate.
  - In `HJ_local_update` the new behaviour must stay opt-in (for example `brt=False` by default). Check every change against a direct solve.
- **Offline V0.** The backup filter (`nav_core/nav_core/safety/backup_filter.py`) reads the robot's offline V₀ (`base_value` in `robots/<name>.yaml`, exported with `python -m fast_brt export-v0` on mars-14; not in git: assets of a GitHub release, listed with sha256 in `robots/v0_release.yaml`, fetched into `fast-brt/results/v0/` by `nav_core/scripts/fetch_v0.py`; a new V₀ gets a new release tag) through fast-brt's numpy-only `fast_brt.query`, imported from `PYTHONPATH` or the `fast-brt/` submodule. The old `Hu-Hanyang/FaST-BRT` is retired; never put it on `PYTHONPATH` (same package name).

## Git rules

- **Never push to `main` of SFU-MARS/fast-brt or SFU-MARS/HJ_local_update.** Those are the labmates' repositories. Push only our branch `robot-sim`:
  - name the refspec explicitly (`git push origin robot-sim:robot-sim`);
  - run `--dry-run` first.
- This repository works on branch `add_lidar`.
- **Order after a submodule change:**
  1. commit and push HJ_local_update;
  2. commit and push fast-brt, then bump its pointer to HJ_local_update;
  3. bump the `fast-brt` pointer here.
  
  Check with a fresh `git clone --recurse-submodules`.
- **Committing.** Don't commit or push unless asked. Commit messages are in English.

## Environment and commands

- **`nav_core`:**
  - ROS-free; never import `rclpy` in it;
  - keep it compatible with Python 3.10 and numpy 1.21 (ROS 2 Humble);
  - numpy, scipy, contourpy and pyyaml only.
- **numba (optional):** `fast_brt/corner_numba.py` compiles the corner correction (bit for bit the numpy result); used when numba is installed (`numba==0.56.4` with numpy 1.21 on Humble), never required.
- **odp:**
  - `optimized_dp` (odp) solves need HeteroCL and run offline on the desktop (mars-14, Python 3.8). Scripts meant for it must stay Python 3.8 compatible.
  - Online code may import odp's `Grid` / index utilities, which don't need HeteroCL.
  - fast-brt needs the old `Grid(min, max, dims, pts, pDim)` signature, i.e. an optimized_dp version from before commit 689548e.

```bash
cd nav_core
python scripts/fetch_v0.py                                             # download the V0 files (GitHub release)
PYTHONPATH=. python -m pytest -q tests                                  # nav_core tests (closed-loop filter tests skip without the V0 file; NAV_CORE_REQUIRE_V0=1 makes them fail)
PYTHONPATH=. python scripts/run_sim.py                                  # default: MPPI + HJ-backup
PYTHONPATH=. python scripts/run_sim.py --filter backup                  # backup-only baseline

cd fast-brt
python -m pytest -q tests                                               # quick tests; -m slow needs HeteroCL
```

## Conventions

- **Units.** HJ code works in nondimensional units: v = 1, ω_max = 1, turning radius 1. `nav_core.robots` converts physical ↔ model units (Burger: 1 unit = 0.1 m, 1 s).
- **Primitives:**
  - **inward placement**: the rectangle's free-facing side lies on the detected face;
  - linear encoding `max(|x|, √α|y|) − L/2`, α = 20;
  - **BRT** (`minVWithV0`), not BRS;
  - faces shorter than `L_min ≈ 2·dx·√α` are extended;
  - the Burger offline V₀ uses ODP `accuracy="low"` on a 241 XY grid (`robots/burger.yaml` → `v0_dubins_3d_linear_alpha20_low.npz`); forward-only QBot has a separate grid/asset;
  - the production local-update contract requires linear/low assets, but matching accuracy alone does not prove initializer ordering: check operator, axes, boundary, horizon and the certificate described in `docs/03_local_update.md`;
  - `medium` V₀ and the quadratic encoding are kept as options for comparisons (point query only, not the local update).
- **Obstacles.** Touching obstacles count as one obstacle.
- **Filter modes.** Four are available: `hj`, `hj_cbf`, `backup` and `hj_backup`. The "witness gatekeeper" is called the **backup filter** in new code and docs.
- **Docs:**
  - follow the numbered reading route in `docs/README.md`; update the relevant main chapter and EN/ZH module references together;
  - keep only current numbered chapters in `docs/` and `docs_zh/`; do not recreate documentation `archive/` or `reference/` directories; historical documents remain in Git history;
  - use `$...$` / `$$...$$` for Markdown math, outside code fences;
  - don't reintroduce the old sandwich certificate / B&B material.

- Write Chinese explanations in plain sequential prose with English variables/terminology defined on first use. Method chapters explain the current method with an overview diagram and matching sections; keep experiment results in experiment chapters. Put reproduction commands beside the section they reproduce, not in one opening/final block. Keep current details locally in their topic chapter; pinned historical links are provenance, not required reading. Distinguish tracked-record inspection, fresh solves and plots requiring local ignored arrays.
