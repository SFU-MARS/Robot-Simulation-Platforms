"""
Obstacle detection on random polygons: how well the faces of ``nav_core.mapping.extract_obstacles`` estimate the true sides, and what the configuration-space faces (offset by the footprint radius, what the filters use) look like.

  random non-convex polygons with straight sides (star-shaped: random angles and radii around a centre)
  --> 2D LiDAR scans from a few random viewpoints (exact ray casting against the sides, Gaussian range noise)
  --> the accumulated OccupancyGrid (the same one as the closed loop)
  --> extract_obstacles(grid)          faces = enclosing straight lines, length = side length estimate
  --> extract_obstacles(grid, offset)  the same faces shifted out by the footprint radius (C-space)
  --> boundary_edges(grid, offset)     frontier edges: where the known free space (shrunk by the footprint) ends
                                       at unknown space; with unknown="occupied" the filters use them as faces too

Every detected face is compared with the stretch of true boundary it stands for: each seen point of the true
sides goes to the nearest face facing the same way, and a face's true length is the extent of its points (several
sides when the detector merged a shallow turn, below 20 deg, into one face). "seen" is the least-seen of those sides:
at 100 % the face should cover the whole stretch.
The figure: (1) the map, true polygons and viewpoints; (2) detected faces with their estimated / true length,
convex and concave corners; (3) the C-space faces (where faces of separate boundary runs cross, see docs/13 13.9).

    cd nav_core
    PYTHONPATH=. python scripts/detect_demo.py                        # 6 polygons, 3 viewpoints
    PYTHONPATH=. python scripts/detect_demo.py --views 40 --seed 2    # nearly the whole map seen
    PYTHONPATH=. python scripts/detect_demo.py --noise 0.02 --res 0.02 --range 0.8
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from nav_core.mapping import FREE, OCCUPIED, UNKNOWN, OccupancyGrid, boundary_edges, extract_obstacles


def random_polygon(rng, center, r_max, n_min=5, n_max=9, min_side=0.08):
    """Counter-clockwise star-shaped polygon (V, 2): straight sides, usually non-convex."""
    while True:
        n = int(rng.integers(n_min, n_max + 1))
        ang = np.sort(rng.uniform(0, 2 * np.pi, n))
        if np.min(np.diff(np.r_[ang, ang[0] + 2 * np.pi])) < 0.35:   # no sliver sides
            continue
        rad = rng.uniform(0.45, 1.0, n) * r_max
        V = np.asarray(center) + np.stack([rad * np.cos(ang), rad * np.sin(ang)], 1)
        sides = np.linalg.norm(np.roll(V, -1, axis=0) - V, axis=1)
        if sides.min() >= min_side:
            return V


def random_curve(rng, center, r_max, n=96):
    """Counter-clockwise circle or ellipse (axes ratio 0.45-1, random rotation), as n short straight sides
    (about 1 cm at these sizes: a curve at the map's 2 cm cells)."""
    a = rng.uniform(0.7, 1.0) * r_max
    b = a * (1.0 if rng.random() < 0.4 else rng.uniform(0.45, 0.9))
    rot = rng.uniform(0, np.pi)
    t = np.arange(n) * 2 * np.pi / n
    P = np.stack([a * np.cos(t), b * np.sin(t)], 1)
    R = np.array([[np.cos(rot), -np.sin(rot)], [np.sin(rot), np.cos(rot)]])
    return np.asarray(center) + P @ R.T


def regular_polygon(center, r, n, rot=0.0):
    t = rot + np.arange(n) * 2 * np.pi / n
    return np.asarray(center) + r * np.stack([np.cos(t), np.sin(t)], 1)


def place_polygons(rng, n, arena, r_range, gap, shapes="poly"):
    """``shapes``: "poly" (random straight-sided), "curve" (circles / ellipses), "mixed" (alternating)."""
    polys, discs = [], []
    lo, hi = arena
    for _ in range(2000):
        if len(polys) == n:
            break
        r = rng.uniform(*r_range)
        c = rng.uniform(lo + r + gap, hi - r - gap, 2)
        if all(np.linalg.norm(c - c2) > r + r2 + gap for c2, r2 in discs):
            curve = shapes == "curve" or (shapes == "mixed" and len(polys) % 2 == 1)
            polys.append(random_curve(rng, c, r) if curve else random_polygon(rng, c, r))
            discs.append((c, r))
    return polys


def inside(polys, xy):
    """Points (N, 2) inside any polygon (even-odd rule)."""
    out = np.zeros(len(xy), bool)
    for V in polys:
        a, b = V, np.roll(V, -1, axis=0)
        x, y = xy[:, 0:1], xy[:, 1:2]
        cond = (a[None, :, 1] > y) != (b[None, :, 1] > y)
        xc = a[None, :, 0] + (y - a[None, :, 1]) * (b[None, :, 0] - a[None, :, 0]) / (b[None, :, 1] - a[None, :, 1] + 1e-300)
        out |= (np.sum(cond & (x < xc), axis=1) % 2) == 1
    return out


def raycast(polys, pos, phis, range_max):
    """Range to the nearest side along each direction; +inf beyond range_max (LaserScan convention)."""
    a = np.vstack([V for V in polys])
    b = np.vstack([np.roll(V, -1, axis=0) for V in polys])
    d = np.stack([np.cos(phis), np.sin(phis)], 1)                       # (R, 2)
    e = b - a                                                            # (E, 2)
    w = a - np.asarray(pos)                                              # (E, 2)
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / den   # along the ray
        s = (w[None, :, 0] * d[:, None, 1] - w[None, :, 1] * d[:, None, 0]) / den   # along the side
    ok = (np.abs(den) > 1e-12) & (t > 1e-9) & (s >= 0) & (s <= 1)
    r = np.where(ok, t, np.inf).min(1)
    return np.where(r < range_max, r, np.inf)


def viewpoints(rng, polys, arena, n, clearance):
    lo, hi = arena
    pts = []
    for _ in range(20000):
        if len(pts) == n:
            break
        p = rng.uniform(lo + clearance, hi - clearance, 2)
        if inside(polys, p[None])[0]:
            continue
        d = min(_seg_dist(p, V) for V in polys)
        if d > clearance:
            pts.append(p)
    return np.array(pts)


def _seg_dist(p, V):
    a, b = V, np.roll(V, -1, axis=0)
    ab = b - a
    t = np.clip(np.sum((p - a) * ab, 1) / np.sum(ab * ab, 1), 0, 1)
    return float(np.min(np.linalg.norm(p - (a + t[:, None] * ab), axis=1)))


def boundary_samples(polys, grid, res):
    """Points every half cell along every true side: (poly, side, point, outward normal, seen), seen = an occupied
    cell within 1.5 cells (the LiDAR hit this part of the side; rays grazing past it do not count)."""
    from scipy.ndimage import distance_transform_edt
    occ = grid.state() == OCCUPIED
    near_occ = distance_transform_edt(~occ) <= 1.5
    out = []
    for k, V in enumerate(polys):
        for i in range(len(V)):
            a, b = V[i], V[(i + 1) % len(V)]
            L = float(np.linalg.norm(b - a))
            u = (b - a) / L
            n_out = np.array([u[1], -u[0]])                                 # CCW polygon: outward normal
            t = np.arange(0.25 * res, L, 0.5 * res)
            pts = a + t[:, None] * u
            ii, jj, ok = grid.world_to_cell(pts)
            seen = np.zeros(len(t), bool)
            seen[ok] = near_occ[ii[ok], jj[ok]]
            out += [(k, i, q, n_out, sv) for q, sv in zip(pts, seen)]
    return out


def match_faces(polys, faces, grid, res, max_deg=25.0, max_dist_cells=8):
    """For every detected face, the stretch of true boundary it stands for: every seen boundary point goes to the
    nearest face (distance to the face segment, at most ``max_dist_cells``) facing the same way (normals within
    ``max_deg``, just above the detector's 20 deg merge threshold); true = the extent of the points a face got, along the face. A face spans several true sides when
    the detector merged a shallow turn (below 20 deg) into one face; a side split by noise is shared."""
    samples = boundary_samples(polys, grid, res)
    P = np.array([q for _, _, q, _, _ in samples])
    N = np.array([n for _, _, _, n, _ in samples])
    seen = np.array([sv for *_, sv in samples])
    side = np.array([(k, i) for k, i, *_ in samples])
    D = np.full((len(P), len(faces)), np.inf)
    for j, f in enumerate(faces):
        ab = f.b - f.a
        t = np.clip((P - f.a) @ ab / max(ab @ ab, 1e-12), 0, 1)
        dist = np.linalg.norm(P - (f.a + t[:, None] * ab), axis=1)
        ok = (N @ f.normal >= math.cos(math.radians(max_deg))) & (dist <= max_dist_cells * res)
        D[ok, j] = dist[ok]
    owner = np.where(np.isfinite(D).any(1), D.argmin(1), -1)
    owner[~seen] = -1
    rows = []
    for j, f in enumerate(faces):
        mine = owner == j
        u = (f.b - f.a) / max(f.length, 1e-12)
        t = (P[mine] - f.a) @ u
        sides = sorted({(int(k), int(i)) for k, i in side[mine]})
        rows.append(dict(face=f, est=f.length, true=float(t.max() - t.min() + 0.5 * res) if mine.any() else None,
                         sides=sides))
    covered = {tuple(x) for x in side[owner >= 0]}
    unmatched = []
    for k, V in enumerate(polys):
        for i in range(len(V)):
            sel = (side[:, 0] == k) & (side[:, 1] == i)
            if seen[sel].mean() >= 0.5 and (k, i) not in covered:
                unmatched.append((k, i))
    side_seen = {(k, i): float(seen[(side[:, 0] == k) & (side[:, 1] == i)].mean())
                 for k, V in enumerate(polys) for i in range(len(V))}
    for r in rows:
        r["seen"] = min((side_seen[x] for x in r["sides"]), default=0.0)
    return rows, unmatched


def side_names(sides, polys, curve_sides=24):
    """'2.3+2.4', or for a curve (many short sides) 'curve 3, sides 10-21'."""
    if not sides:
        return "(none)"
    out = []
    for k in sorted({k for k, _ in sides}):
        idx = [i for kk, i in sides if kk == k]
        n = len(polys[k])
        if n > curve_sides:
            gaps = np.diff(sorted(idx) + [sorted(idx)[0] + n])          # the range wraps where the largest gap is
            g = int(np.argmax(gaps))
            first, last = sorted(idx)[(g + 1) % len(idx)], sorted(idx)[g]
            out.append(f"curve {k}, sides {first}-{last}")
        else:
            out.append("+".join(f"{k}.{i}" for i in idx))
    return " + ".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--polygons", type=int, default=6)
    ap.add_argument("--shapes", default="poly", choices=["poly", "curve", "mixed"],
                    help="straight-sided polygons, circles / ellipses (curved surfaces), or both")
    ap.add_argument("--arena", type=float, default=3.0, help="square arena side (m)")
    ap.add_argument("--views", type=int, default=3, help="LiDAR viewpoints (one 360 deg scan each)")
    ap.add_argument("--scans", type=int, default=5, help="scans per viewpoint (independent noise)")
    ap.add_argument("--range", type=float, default=1.5, help="LiDAR range (m); the Burger's cut-off is 0.8")
    ap.add_argument("--rays", type=int, default=360)
    ap.add_argument("--noise", type=float, default=0.01, help="range noise std (m)")
    ap.add_argument("--res", type=float, default=0.02, help="map resolution (m), the Burger's")
    ap.add_argument("--offset", type=float, default=0.124, help="footprint radius for the C-space faces (m)")
    ap.add_argument("--out", default="outputs/detect_demo.png")
    args = ap.parse_args()

    rng = np.random.default_rng(args.seed)
    half = args.arena / 2
    arena = (-half, half)
    polys = place_polygons(rng, args.polygons, arena, (0.15, 0.35), gap=0.3, shapes=args.shapes)
    views = viewpoints(rng, polys, arena, args.views, clearance=0.2)
    grid = OccupancyGrid((-half, -half), (args.arena, args.arena), args.res)
    angles = np.arange(args.rays) * 2 * np.pi / args.rays
    for p in views:
        th = rng.uniform(-np.pi, np.pi)
        for _ in range(args.scans):
            r = raycast(polys, p, th + angles, args.range)
            r = np.where(np.isfinite(r), r + rng.normal(0, args.noise, r.shape), r)
            grid.integrate_scan((p[0], p[1], th), angles, r, args.range)

    om = extract_obstacles(grid)                                         # physical faces: side length estimates
    cs = extract_obstacles(grid, offset=args.offset)                     # C-space faces (the filters')
    frontier = [e for e in boundary_edges(grid, footprint_radius=args.offset) if e.kind == "frontier"]
    rows, unmatched = match_faces(polys, om.faces, grid, args.res)
    print(f"C-space: {len(cs.faces)} obstacle faces; {len(frontier)} frontier edges, "
          f"{sum(e.length for e in frontier):.2f} m in all")

    print(f"{len(polys)} polygons, {sum(len(V) for V in polys)} sides; {len(views)} viewpoints x {args.scans} scans, "
          f"range {args.range} m, noise {args.noise} m, cells {args.res} m")
    print(f"detected: {om.n} obstacles, {len(om.faces)} faces, {sum(c.convex for c in om.corners)} convex / "
          f"{sum(not c.convex for c in om.corners)} concave corners")
    print(f"{'face':>4} {'obst':>4} {'est m':>6} {'true m':>6} {'err cm':>6} {'seen':>5}  true sides (polygon.side)")
    full = []
    for n, r in enumerate(rows):
        true = "-" if r["true"] is None else f"{r['true']:.3f}"
        err = "" if r["true"] is None else f"{100 * (r['est'] - r['true']):+.1f}"
        names = side_names(r["sides"], polys)
        print(f"{n:>4} {r['face'].obstacle:>4} {r['est']:6.3f} {true:>6} {err:>6} {r['seen']:5.0%}  {names}")
        if r["true"] is not None and r["seen"] >= 0.95:
            full.append(r["est"] - r["true"])
    if full:
        e = 100 * np.array(full)
        print(f"faces whose sides were fully seen ({len(e)}): error mean {e.mean():+.1f} cm, |error| median "
              f"{np.median(np.abs(e)):.1f} cm, max {np.abs(e).max():.1f} cm  (one cell = {100 * args.res:.0f} cm)")
    unmatched = [(k, i) for k, i in unmatched if len(polys[k]) <= 24]       # not the 1 cm pieces of a curve
    if unmatched:
        names = ", ".join(f"{k}.{i}" for k, i in unmatched)
        print(f"sides seen >= 50 % that no face stands for: {names}")
    plot(args, polys, views, grid, om, cs, rows, frontier)


def plot(args, polys, views, grid, om, cs, rows, frontier=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    st = grid.state()
    img = np.zeros(st.shape)
    img[st == UNKNOWN], img[st == FREE], img[st == OCCUPIED] = 0.5, 1.0, 0.0
    ext = (grid.origin[0], grid.origin[0] + grid.nx * grid.res, grid.origin[1], grid.origin[1] + grid.ny * grid.res)
    colors = plt.cm.tab10(np.arange(10))
    fig, axes = plt.subplots(1, 3, figsize=(21, 7.4))
    titles = ["map (white free, black occupied, grey unknown), true polygons, viewpoints",
              "detected faces: estimated / true length (m); corners: ▲ convex, ● concave",
              f"C-space (offset {args.offset} m): obstacle faces (colour), frontier edges (grey dashed)"]
    for ax, title in zip(axes, titles):
        ax.imshow(img, origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1,
                  alpha=1.0 if ax is axes[0] else 0.35, interpolation="nearest")
        for V in polys:
            W = np.vstack([V, V[:1]])
            ax.plot(W[:, 0], W[:, 1], color="tab:blue" if ax is axes[0] else "0.35", lw=1.0, ls="-" if ax is axes[0] else ":")
        ax.set_title(title, fontsize=10)
        ax.set_aspect("equal")
        ax.set_xlim(ext[0], ext[1])
        ax.set_ylim(ext[2], ext[3])
    ax = axes[0]
    ax.plot(views[:, 0], views[:, 1], "r*", ms=12)
    for p in views:
        ax.add_patch(plt.Circle(p, args.range, fill=False, color="r", lw=0.6, ls="--"))
    ax = axes[1]
    for r in rows:
        f = r["face"]
        c = colors[(f.obstacle - 1) % 10]
        ax.plot([f.a[0], f.b[0]], [f.a[1], f.b[1]], color=c, lw=2.4, solid_capstyle="butt")
        m = 0.5 * (f.a + f.b)
        ax.annotate("", m + 0.06 * f.normal, m, arrowprops=dict(arrowstyle="->", color=c, lw=0.8))
        label = f"{f.length:.2f}" + (f"/{r['true']:.2f}" if r["true"] is not None else "")
        ax.text(*(m + 0.09 * f.normal), label, fontsize=6.5, ha="center", va="center", color=c)
    for c in om.corners:
        ax.plot(*c.point, "^" if c.convex else "o", color="red" if c.convex else "tab:blue", ms=5)
    ax = axes[2]
    for f in cs.faces:
        c = colors[(f.obstacle - 1) % 10]
        ax.plot([f.a[0], f.b[0]], [f.a[1], f.b[1]], color=c, lw=1.8)
    for f in om.faces:
        ax.plot([f.a[0], f.b[0]], [f.a[1], f.b[1]], color="k", lw=0.6)
    for e in frontier:
        ax.plot([e.a[0], e.b[0]], [e.a[1], e.b[1]], color="0.45", lw=1.0, ls="--")
    fig.tight_layout()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)
    print(f"figure: {out}")

    # one zoomed panel per polygon: cells, true sides (numbered), faces (numbered as in the table)
    cols = min(len(polys), 3)
    rows_n = int(math.ceil(len(polys) / cols))
    fig, axes = plt.subplots(rows_n, cols, figsize=(5.6 * cols, 5.6 * rows_n), squeeze=False)
    for ax in axes.flat[len(polys):]:
        ax.axis("off")
    face_no = {id(r["face"]): n for n, r in enumerate(rows)}
    for k, (V, ax) in enumerate(zip(polys, axes.flat)):
        lo, hi = V.min(0) - 0.12, V.max(0) + 0.12
        c0, h = 0.5 * (lo + hi), 0.5 * max(hi - lo)
        ax.imshow(img, origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1, alpha=0.45, interpolation="nearest")
        W = np.vstack([V, V[:1]])
        ax.plot(W[:, 0], W[:, 1], color="tab:blue", lw=1.0, ls="--")
        for i in range(len(V)):
            if len(V) > 24 and i % 8:                                    # a curve: label every 8th side
                continue
            a, b = V[i], V[(i + 1) % len(V)]
            u = (b - a) / np.linalg.norm(b - a)
            ax.text(*(0.5 * (a + b) - 0.025 * np.array([u[1], -u[0]])), f"{k}.{i}", fontsize=8, color="tab:blue",
                    ha="center", va="center")
        for r in rows:
            f = r["face"]
            m = 0.5 * (f.a + f.b)
            if np.max(np.abs(m - c0)) > h:
                continue
            ax.plot([f.a[0], f.b[0]], [f.a[1], f.b[1]], color="tab:red", lw=2.0)
            ax.plot(*np.array([f.a, f.b]).T, "|", color="tab:red", ms=6)
            est = f"{f.length:.3f}" + ("" if r["true"] is None else f" / {r['true']:.3f}")
            ax.text(*(m + 0.035 * f.normal), f"[{face_no[id(f)]}] {est}", fontsize=8, color="tab:red", ha="center",
                    va="center")
        for c in om.corners:
            if np.max(np.abs(c.point - c0)) <= h:
                ax.plot(*c.point, "^" if c.convex else "o", color="red" if c.convex else "tab:green", ms=6)
        ax.set_xlim(c0[0] - h, c0[0] + h)
        ax.set_ylim(c0[1] - h, c0[1] + h)
        ax.set_aspect("equal")
        ax.set_title(f"polygon {k}: true sides (blue, dashed), faces [n] est / true m (red)", fontsize=9)
    fig.tight_layout()
    zoom = out.with_name(out.stem + "_zoom" + out.suffix)
    fig.savefig(zoom, dpi=120)
    print(f"figure: {zoom}")


if __name__ == "__main__":
    main()
