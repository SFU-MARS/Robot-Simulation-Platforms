"""
Closed-loop batches of the Burger in three worlds, for comparing nominal controllers and the filters
(backup, hj, hj_backup, hj_cbf)
and their modes, V0 files (encoding, scheme accuracy, alpha), placements and LiDAR ranges.  The worlds, starts,
goals and metrics are those of docs/10 section 10.5 (experiments/alpha_study.py closedloop); every combination
of the options below is run.

    cd nav_core
    PYTHONPATH=. python experiments/filter_batch.py                                 # MPPI + HJ-backup, the profile's V0
    PYTHONPATH=. python experiments/filter_batch.py --v0 ../fast-brt/results/v0/v0_dubins_3d_linear_alpha20_low.npz \\
        ../fast-brt/results/v0/v0_dubins_3d_quadratic_alpha20_low.npz
    PYTHONPATH=. python experiments/filter_batch.py --placements inward centered+cut --worlds hj
    PYTHONPATH=. python experiments/filter_batch.py --nominals pursuit mppi --filters none backup --unknowns occupied free
    PYTHONPATH=. python experiments/filter_batch.py --filters backup hj hj_backup
    PYTHONPATH=. python experiments/filter_batch.py --filters hj hj_backup --worlds hj occluded --corners --corner-mode delayed
    PYTHONPATH=. python experiments/filter_batch.py --worlds occluded --ranges 0.3 0.5 0.8 --filters none backup \\
        --unknowns occupied free

Writes outputs/filter_batch.csv (--out).
"""

from __future__ import annotations

import argparse
import collections
import csv
import dataclasses
import time
from pathlib import Path

import numpy as np

from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.sim import Box, World, run_episode

PLACEMENTS = {"inward": dict(placement="inward", cut=False), "centered+cut": dict(placement="centered", cut=True)}


QBOT_WORLDS = ("arena", "occluded6")
GAPS = {"dubins3d": (0.35, 0.45, 0.55, 0.65), "dubins4d": (0.7, 0.85, 1.0, 1.2)}    # gap widths (m) of "gaps"
EPISODES = []                                      # one record per episode, for paired comparisons (--episodes-out)


def gap_worlds(profile) -> dict:
    """A room split by a wall with one gap (width w) in its middle: starts on the left, goals on the right, so every
    episode has to pass the gap. Burger: room 2 x 2 m, wall 5 cm; QBot: 3.6 x 3.6 m, wall 10 cm."""
    four = profile.dynamics == "dubins4d"
    half, t = (1.8, 0.1) if four else (1.0, 0.05)
    out = {}
    for w in GAPS[profile.dynamics]:
        boxes = [Box((0.0, half + 0.025), (half + 0.05, 0.025)), Box((0.0, -half - 0.025), (half + 0.05, 0.025)),
                 Box((-half - 0.025, 0.0), (0.025, half)), Box((half + 0.025, 0.0), (0.025, half)),
                 Box((0.0, (half + w / 2) / 2), (t / 2, (half - w / 2) / 2)),
                 Box((0.0, -(half + w / 2) / 2), (t / 2, (half - w / 2) / 2))]
        goals = [(1.1, 0.8), (1.1, -0.8)] if four else [(0.6, 0.5), (0.6, -0.5)]
        out[f"gap{w:g}"] = {"w": World(boxes), "xs": (-half + 0.3, -0.4) if four else (-half + 0.2, -0.25),
                            "xy": (-half + 0.3, half - 0.3) if four else (-half + 0.2, half - 0.2),
                            "goals": list(goals), "n": 6, "grid": None}
    return out


def worlds(profile):
    root = ROBOTS_DIR.parent
    if profile.dynamics == "dubins4d":                 # the QBot's worlds (scripts/make_qbot_worlds.py)
        arena = World.from_sdf(root / "turtlebot3/turtlebot3_controls/worlds/qbot_arena.world",
                               plane_z=profile.sensor.height)
        occ6 = World.from_sdf(root / "turtlebot3/turtlebot3_controls/worlds/qbot_occluded.world",
                              plane_z=profile.sensor.height)
        return {
            # goals: the corners but the closed north-west one, inside the L's concave corner, along the north wall
            "arena": {"w": arena, "xy": (-1.4, 1.4), "goals": [(1.3, 1.3), (1.3, -1.3), (-1.3, -1.3), (0.0, 0.3),
                                                               (-0.4, 1.2)], "n": 8, "grid": None},
            "occluded6": {"w": occ6, "xy": (-2.6, 2.6), "goals": [(2.3, 0.0), (-2.4, -0.2), (0.0, -2.2), (2.3, 2.4),
                                                                  (-1.0, 2.3), (-2.5, 2.3)], "n": 6,
                          "grid": occ6.bounds()},
            **gap_worlds(profile),
        }
    hj = World.from_sdf(root / profile.world, plane_z=profile.sensor.height)
    occ = World.from_sdf(root / "turtlebot3/turtlebot3_controls/worlds/occluded_4x4.world",
                         plane_z=profile.sensor.height)
    walls = [b for b in hj.boxes if max(b.half) > 0.9]
    return {
        "hj": {"w": hj, "xy": (-0.85, 0.85), "goals": [(0.7, 0.2), (0.65, 0.8), (-0.6, 0.6)], "n": 10, "grid": None},
        "pillar": {"w": World(walls + [Box((0.0, 0.0), (0.15, 0.15))]), "xy": (-0.85, 0.85),
                   "goals": [(0.6, 0.6), (-0.6, 0.6), (0.6, -0.6), (-0.6, -0.6)], "n": 8, "grid": None},
        "occluded": {"w": occ, "xy": (-1.8, 1.8), "goals": [(1.7, 0.6), (-1.6, -0.4), (0.9, -1.6), (-0.3, 1.7)],
                     "n": 6, "grid": occ.bounds()},
        **gap_worlds(profile),
    }


def cases(world, profile, seed=1):
    """Random starts (away from obstacles) x goals farther than 0.4 m, as in alpha_study."""
    rng = np.random.default_rng(seed)
    starts = []
    while len(starts) < world["n"]:
        x = np.r_[rng.uniform(*world["xy"], 2), rng.uniform(-np.pi, np.pi)]
        if "xs" in world:                                  # starts restricted in x (the gap worlds: the left side)
            x[0] = rng.uniform(*world["xs"])
        if world["w"].distance(x[None, :2])[0] > profile.footprint_radius + 0.12:
            starts.append(x)
    goals = [np.array(g) for g in world["goals"]]
    return [(x0, g) for x0 in starts for g in goals if np.linalg.norm(x0[:2] - g) > 0.4]


def run(profile, world, v0, kw, unknown="occupied", nominal="mppi", kind="hj_backup", t_max=100.0, corner_kw=None,
        margin=None, goal_radius=0.1, label=None, extra_kw=None):
    """One batch with filter ``kind`` (backup | hj | hj_backup | hj_cbf | none); v0 and kw (placement) are ignored without a filter.
    Every episode is also recorded in EPISODES (with ``label``), the same episode index for the same world in every
    batch: the same start, goal and seeds, so batches that differ in one setting compare episode by episode."""
    c, clr, interv, prims, t_goal, steps, t0 = collections.Counter(), np.inf, [], [], [], 0, time.perf_counter()
    solves, corner_s, stale = 0, 0.0, 0
    agg = collections.Counter()
    step_all, path_ratio = [], []
    todo = cases(world, profile)
    for i, (x0, goal) in enumerate(todo):
        extra = dict({} if margin is None else {"margin": margin}, **(extra_kw or {}))
        gate = make_filter(profile, kind, v0, unknown=unknown,
                           **(dict(kw, **(corner_kw or {}), **extra) if kind != "none" else {}))
        grid = None if world["grid"] is None else OccupancyGrid(*world["grid"], profile.map.resolution)
        nom = make_nominal(profile, nominal, **({"seed": i} if nominal == "mppi" else {}))
        step_ms = []
        safety = None
        if gate is not None:
            inline = getattr(gate, "corner_mode", None) in ("sync", "delayed")

            def safety(x, u, g, _gate=gate):
                # time of the control step itself: a corner solve ("sync" / "delayed": inside the call) runs on a
                # worker online, so it is left out; "thread" solves outside the call (corner_seconds counts them
                # when they finish), and the step time is the call's time as it is
                c0, s0 = getattr(_gate, "corner_seconds", 0.0), time.perf_counter()
                out = _gate(x, u, g)
                solved = getattr(_gate, "corner_seconds", 0.0) - c0 if inline else 0.0
                step_ms.append(1000 * (time.perf_counter() - s0 - solved))
                return out
        ep = run_episode(profile, world["w"], x0, goal, nom, safety=safety, t_max=t_max, seed=i, grid=grid,
                         goal_radius=goal_radius)
        path = float(np.sum(np.linalg.norm(np.diff(ep.traj[:, :2], axis=0), axis=1)))
        straight = float(np.linalg.norm(np.asarray(x0[:2]) - goal))
        rec = {"label": label, "world": world.get("name"), "episode": i, "status": ep.status, "t": round(ep.t, 2),
               "path_m": round(path, 3), "straight_m": round(straight, 3), "steps": len(ep.cmds),
               "min_clearance_m": round(float(world["w"].distance(ep.traj[:, :2]).min() - profile.footprint_radius), 4)}
        if gate is not None:
            backup_rej = getattr(gate, "backup_interventions", None)
            if backup_rej is None and hasattr(gate, "searches"):
                backup_rej = gate.interventions                   # the backup filter: every intervention is one
            hj_ev = getattr(gate, "hj_interventions", None)
            if hj_ev is None and not hasattr(gate, "searches"):
                hj_ev = gate.interventions                        # the HJ filter
            if kind == "hj_cbf":
                rec["cbf_infeasible"] = gate.infeasible
                rec["cbf_substeps"] = gate.steps * gate.n_sub
                agg["cbf_infeasible"] += gate.infeasible
                agg["cbf_substeps"] += rec["cbf_substeps"]
            rec.update({"interventions": gate.interventions, "backup_rejections": backup_rej, "hj_evasions": hj_ev,
                        "searches": getattr(gate, "searches", 0), "searches_found": getattr(gate, "searches_found", 0),
                        "searches_hj": getattr(gate, "searches_hj", 0),
                        "search_index_sum": getattr(gate, "search_index_sum", 0),
                        "search_ms": round(1000 * getattr(gate, "search_seconds", 0.0), 1),
                        "corner_solves": getattr(gate, "corner_solves", 0),
                        "corner_s": round(getattr(gate, "corner_seconds", 0.0), 2),
                        "corner_stale": getattr(gate, "corner_stale", 0),
                        "corner_delay_s": round(getattr(gate, "corner_delay_seconds", 0.0), 2),
                        "step_ms_mean": round(float(np.mean(step_ms)), 2) if step_ms else 0.0,
                        "step_ms_p95": round(float(np.percentile(step_ms, 95)), 2) if step_ms else 0.0,
                        "step_ms_max": round(float(np.max(step_ms)), 2) if step_ms else 0.0,
                        "deadline_misses": int(np.sum(np.array(step_ms) > 1000 * profile.ctrl_dt))})
            for k in ("backup_rejections", "hj_evasions", "searches", "searches_found", "searches_hj",
                      "search_index_sum", "deadline_misses"):
                agg[k] += rec[k] or 0
            agg["search_ms"] += rec["search_ms"]
            step_all += step_ms
        if ep.status == "reached" and straight > 0:
            path_ratio.append(path / straight)
        EPISODES.append(rec)
        c[ep.status] += 1
        steps += len(ep.cmds)
        if ep.status == "reached":
            t_goal.append(ep.t)
        if len(ep.traj) > 1:
            clr = min(clr, float(world["w"].distance(ep.traj[:, :2]).min() - profile.footprint_radius))
        if gate is not None and gate.steps:
            interv.append(gate.interventions / gate.steps)
        if gate is not None and gate.model is not None:
            prims.append(len(gate.model.frames))
        if gate is not None:
            solves += getattr(gate, "corner_solves", 0)
            corner_s += getattr(gate, "corner_seconds", 0.0)
            stale += getattr(gate, "corner_stale", 0)
    return {"episodes": len(todo), "reached": c["reached"], "collision": c["collision"], "timeout": c["timeout"],
            "init_failed": c["init_failed"],
            "cbf_infeasible": agg["cbf_infeasible"] if kind == "hj_cbf" else None,
            "cbf_infeasible_rate": (agg["cbf_infeasible"] / agg["cbf_substeps"] if agg["cbf_substeps"] else None),
            "other": len(todo) - c["reached"] - c["collision"] - c["timeout"] - c["init_failed"],
            "min_clearance_m": round(clr, 4), "intervention_rate": round(float(np.mean(interv)) if interv else 0.0, 3),
            "median_time_to_goal_s": round(float(np.median(t_goal)) if t_goal else 0.0, 1),
            "primitives_last": round(float(np.mean(prims)) if prims else 0.0, 1),
            "ms_per_step": round(1000 * (time.perf_counter() - t0) / max(steps, 1), 1),
            "corner_solves": solves, "corner_ms_per_step": round(1000 * corner_s / max(steps, 1), 1),
            "corner_stale_per_step": round(stale / max(steps, 1), 3),
            "backup_rejection_rate": round(agg["backup_rejections"] / max(steps, 1), 3),
            "hj_evasion_rate": round(agg["hj_evasions"] / max(steps, 1), 3),
            "search_ms_per_step": round(agg["search_ms"] / max(steps, 1), 2),
            "witness_hj_share": round(agg["searches_hj"] / max(agg["searches_found"], 1), 3),
            "witness_index_mean": round(agg["search_index_sum"] / max(agg["searches_found"], 1), 2),
            "witness_found_share": round(agg["searches_found"] / max(agg["searches"], 1), 3),
            "path_ratio_median": round(float(np.median(path_ratio)) if path_ratio else 0.0, 3),
            "step_ms_p95": round(float(np.percentile(step_all, 95)) if step_all else 0.0, 1),
            "step_ms_max": round(float(np.max(step_all)) if step_all else 0.0, 1),
            "deadline_miss_share": round(agg["deadline_misses"] / max(len(step_all), 1), 4)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--v0", nargs="+", default=None, help="V0 files (default: the profile's base_value)")
    ap.add_argument("--placements", nargs="+", default=["inward"], choices=list(PLACEMENTS))
    ap.add_argument("--robot", default="burger", help="robot profile (burger, qbot)")
    ap.add_argument("--worlds", nargs="+", default=None,
                    help="hj, pillar, occluded (Burger), arena, occluded6 (QBot), gaps (a wall with one gap, every width "
                         "in GAPS) or one gap<width>; default: hj pillar occluded (Burger), arena occluded6 (QBot)")
    ap.add_argument("--episodes-out", default=None, help="also write one row per episode (CSV), for paired comparisons")
    ap.add_argument("--label", default="", help="label of this run in --episodes-out (e.g. corners off / delayed)")
    ap.add_argument("--t-max", type=float, default=100.0, help="time limit of an episode (s)")
    ap.add_argument("--goal-radius", type=float, default=None,
                    help="reached within this distance (m); default 0.1 (Burger), 0.2 (QBot, 0.57 m wide)")
    ap.add_argument("--unknowns", nargs="+", default=["occupied"], choices=["occupied", "free"])
    ap.add_argument("--nominals", nargs="+", default=["mppi"], choices=["mppi", "pursuit"])
    ap.add_argument("--filters", nargs="+", default=["hj_backup"], choices=["backup", "hj", "hj_backup", "hj_cbf", "none"])
    ap.add_argument("--gamma", type=float, default=None, help="hj_cbf: alpha * dt per sub-step (default the filter's)")
    ap.add_argument("--ranges", nargs="+", type=float, default=[None],
                    help="LiDAR ranges (m) instead of the profile's")
    ap.add_argument("--corners", action="store_true",
                    help="correct the leaking corners (docs/13); without it the corners are off for every filter, also hj")
    ap.add_argument("--corner-warm", choices=["active_set", "cold", "value"], default="active_set",
                    help="initialization with --corners (default: order fresh seeds by previous activity)")
    ap.add_argument("--corner-theta", type=int, default=30, help="headings of the corner windows (default 30)")
    ap.add_argument("--corner-frontier", action="store_true",
                    help="also correct the corners with a frontier edge (default: only between obstacle faces)")
    ap.add_argument("--corner-mode", default="sync", choices=["sync", "delayed", "thread"],
                    help="when the corrected corners can be used: at once, after their solve time (simulated), "
                         "or from a background thread")
    ap.add_argument("--corner-grouping", default="cover", choices=["cover", "cost"],
                    help="how corners share windows (cost: merge while one larger window is cheaper)")
    ap.add_argument("--corner-convex", default="all", choices=["all", "skip", "last"],
                    help="convex corners: correct them, skip them, or queue them after the concave ones")
    ap.add_argument("--corner-max-scale", type=float, default=2.0,
                    help="cost grouping: largest merged window, times the standard half width")
    ap.add_argument("--corner-delay", default="measured", choices=["measured", "model"],
                    help="delayed mode: a solve takes its measured time, or the modelled one (reproducible)")
    ap.add_argument("--corner-delay-scale", type=float, default=1.0, help="modelled solve times times this")
    ap.add_argument("--corner-queue", default="fifo", choices=["fifo", "priority", "deadline"],
                    help="waiting solves by discovery order, nearest corner, or estimated latest start")
    ap.add_argument("--margin", type=float, default=None,
                    help="HJ margin (m) of hj and hj_backup (default: the filter's, 0 for hj, 0.02 for hj_backup)")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "outputs" / "filter_batch.csv"))
    args = ap.parse_args()

    base = load_profile(args.robot)
    all_worlds = worlds(base)
    if args.worlds is None:
        args.worlds = list(QBOT_WORLDS) if base.dynamics == "dubins4d" else ["hj", "pillar", "occluded"]
    if "gaps" in args.worlds:
        i = args.worlds.index("gaps")
        args.worlds[i:i + 1] = [f"gap{w:g}" for w in GAPS[base.dynamics]]
    for name, w in all_worlds.items():
        w["name"] = name
    if args.goal_radius is None:
        args.goal_radius = 0.2 if base.dynamics == "dubins4d" else 0.1
    missing = [w for w in args.worlds if w not in all_worlds]
    if missing:
        raise SystemExit(f"worlds {missing} are not worlds of {args.robot}: {list(all_worlds)}")
    v0s = [load_v0(path) for path in args.v0 or [base.base_value]]
    # without the filter, the V0, placement and mode do not matter: one batch per world, nominal and range
    combos = [(w, r, n, "none", None, None, None) for w in args.worlds for r in args.ranges for n in args.nominals
              if "none" in args.filters]
    combos += [(w, r, n, f, v0, pl, u) for w in args.worlds for r in args.ranges for n in args.nominals
               for f in args.filters if f != "none" for v0 in v0s for pl in args.placements for u in args.unknowns]
    rows = []
    for wname, lidar, nominal, kind, v0, placement, unknown in combos:
        profile = base if lidar is None else dataclasses.replace(base, sensor=dataclasses.replace(base.sensor, range=lidar))
        row = {"robot": base.name, "world": wname, "range_m": profile.sensor.range, "nominal": nominal,
               "filter": "none" if v0 is None else f"{kind}, unknown {unknown}",
               "v0": "" if v0 is None else f"{v0.encoding}, {v0.meta.get('accuracy', '?')}, alpha {v0.alpha:g}",
               "placement": "" if v0 is None else placement,
               "corners": ((args.corner_mode + f", warm {args.corner_warm}" + (", with frontier" if args.corner_frontier else "")
                            + "".join(f", {k} {v}" for k, v, d in (("grouping", args.corner_grouping, "cover"),
                                                                   ("convex", args.corner_convex, "all"),
                                                                   ("queue", args.corner_queue, "fifo"),
                                                                   ("max scale", args.corner_max_scale, 2.0),
                                                                   ("delay", args.corner_delay, "measured"),
                                                                   ("delay scale", args.corner_delay_scale, 1.0))
                              if v != d))
                           if args.corners else "") if v0 is not None else "",
               "margin_m": "" if args.margin is None or kind not in ("hj", "hj_backup", "hj_cbf") else args.margin,
               **run(profile, all_worlds[wname], v0, PLACEMENTS.get(placement, {}), unknown or "occupied", nominal,
                     kind, t_max=args.t_max, goal_radius=args.goal_radius, label=args.label, corner_kw=dict(corners=True, corner_theta=args.corner_theta, corner_mode=args.corner_mode,
                                    corner_warm=args.corner_warm, corner_frontier=args.corner_frontier,
                                    corner_grouping=args.corner_grouping,
                                    corner_convex=args.corner_convex, corner_queue=args.corner_queue,
                                    corner_max_scale=args.corner_max_scale,
                                    **({"corner_delay": args.corner_delay, "corner_delay_scale": args.corner_delay_scale}
                                       if args.corner_mode == "delayed" else {}))
                     if args.corners else dict(corners=False), margin=args.margin if kind in ("hj", "hj_backup", "hj_cbf") else None,
                     extra_kw={"gamma": args.gamma} if kind == "hj_cbf" and args.gamma is not None else None)}
        rows.append(row)
        print(" | ".join(f"{k} {v}" for k, v in row.items()), flush=True)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"wrote {out}")
    if args.episodes_out:
        with open(args.episodes_out, "w", newline="") as f:
            keys = list(dict.fromkeys(k for r in EPISODES for k in r))
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader()
            writer.writerows(EPISODES)
        print(f"wrote {args.episodes_out}")


if __name__ == "__main__":
    main()
