"""
Figures of docs/18 18.13: the detection pipeline step by step on one box, example 1 (one box seen once, then all
round) and example 2 (five boxes -> three obstacles: touching boxes and a 2 cm gap join). The same OccupancyGrid,
extract_obstacles and boundary_edges as the navigation; boxes and LiDAR simulated by scripts/detect_demo.py.

    cd nav_core
    PYTHONPATH=. python scripts/detect_examples.py                 # writes outputs/detection_pipeline.png,
                                                                   # outputs/example1_one_box.png, outputs/example2_five_objects.png
"""
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from contourpy import contour_generator
from scipy.ndimage import distance_transform_edt
sys.path.insert(0, str(Path(__file__).resolve().parent))
from detect_demo import raycast
from nav_core.mapping import OccupancyGrid, extract_obstacles, boundary_edges, FREE, OCCUPIED, UNKNOWN
from nav_core.mapping import obstacles as O
from nav_core.mapping.boundary import _padded
OUT = sys.argv[1] if len(sys.argv) > 1 else "outputs"
Path(OUT).mkdir(parents=True, exist_ok=True)
R = 0.124
def box(cx, cy, w, h):
    return np.array([[cx - w/2, cy - h/2], [cx + w/2, cy - h/2], [cx + w/2, cy + h/2], [cx - w/2, cy + h/2]])
def scan(polys, views, rng, grid, n=5, rng_max=1.5):
    ang = np.arange(360) * 2 * np.pi / 360
    for p in views:
        for _ in range(n):
            r = raycast(polys, np.array(p, float), ang, rng_max)
            grid.integrate_scan((p[0], p[1], 0.0), ang, np.where(np.isfinite(r), r + rng.normal(0, 0.01, r.shape), r), rng_max)
def background(ax, g, alpha=1.0):
    st = g.state(); img = np.zeros(st.shape)
    img[st == UNKNOWN], img[st == FREE], img[st == OCCUPIED] = 0.6, 1.0, 0.15
    ext = (g.origin[0], g.origin[0] + g.nx * g.res, g.origin[1], g.origin[1] + g.ny * g.res)
    ax.imshow(img, origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1, alpha=alpha, interpolation="nearest")
def truth(ax, polys, labels=None):
    for k, V in enumerate(polys):
        W = np.vstack([V, V[:1]]); ax.plot(W[:, 0], W[:, 1], color="tab:blue", lw=1.2, ls="--")
        if labels: ax.text(*V.mean(0), labels[k], color="tab:blue", fontsize=11, ha="center", va="center", weight="bold")
COL = plt.cm.tab10(np.arange(10))
def faces_panel(ax, g, polys, views, title, labels=None, show_cspace=True, lim=None):
    background(ax, g, 0.55); truth(ax, polys, labels)
    if views is not None:
        ax.plot(np.array(views)[:, 0], np.array(views)[:, 1], "r*", ms=13, zorder=5)
    om = extract_obstacles(g)
    for f in om.faces:
        c = COL[(f.obstacle + 2) % 10]
        ax.plot(*np.array([f.a, f.b]).T, color=c, lw=2.6, solid_capstyle="butt", zorder=4)
        m = 0.5 * (f.a + f.b)
        ax.annotate("", m + 0.05 * f.normal, m, arrowprops=dict(arrowstyle="->", color=c, lw=0.9))
        ax.text(*(m + 0.085 * f.normal), f"{f.length:.2f}", fontsize=8, color=c, ha="center", va="center", weight="bold")
    for c in om.corners:
        ax.plot(*c.point, "^" if c.convex else "o", color="red" if c.convex else "lime", ms=7, mec="k", mew=0.5, zorder=6)
    if show_cspace:
        for f in extract_obstacles(g, offset=R).faces:
            ax.plot(*np.array([f.a, f.b]).T, color="0.25", lw=1.2, ls="-.", zorder=3)
        for e in boundary_edges(g, footprint_radius=R):
            if e.kind == "frontier":
                ax.plot(*np.array([e.a, e.b]).T, color="darkorange", lw=1.1, ls=":", zorder=3)
    ax.set_title(title, fontsize=10); ax.set_aspect("equal")
    if lim: ax.set_xlim(*lim[0]); ax.set_ylim(*lim[1])
    return om
legend = [plt.Line2D([], [], color="tab:blue", ls="--", label="true object"),
          plt.Line2D([], [], color=COL[3], lw=2.6, label="physical face (number = Face.length, m)"),
          plt.Line2D([], [], color="0.25", ls="-.", label="C-space face (offset r = 0.124 m)"),
          plt.Line2D([], [], color="darkorange", ls=":", label="frontier edge"),
          plt.Line2D([], [], marker="^", color="red", ls="", mec="k", label="convex corner"),
          plt.Line2D([], [], marker="o", color="lime", ls="", mec="k", label="concave corner"),
          plt.Line2D([], [], marker="*", color="r", ls="", ms=11, label="LiDAR viewpoint")]
rng = np.random.default_rng(1)
# ---------- example 1 ----------
B = [box(0, 0, 0.40, 0.20)]
g = OccupancyGrid((-1, -1), (2, 2), 0.02)
v1 = [(0.0, -0.7)]
scan(B, v1, rng, g)
fig, axes = plt.subplots(1, 2, figsize=(14, 6.6))
faces_panel(axes[0], g, B, v1, "Example 1(a): one box 0.40 x 0.20 m, seen once from the south", lim=((-0.75, 0.75), (-0.8, 0.5)))
v2 = [(0.7, 0.0), (0.0, 0.7), (-0.7, 0.0)]
scan(B, v2, rng, g)
faces_panel(axes[1], g, B, v1 + v2, "Example 1(b): after circling it (4 viewpoints)", lim=((-0.75, 0.75), (-0.8, 0.8)))
fig.legend(handles=legend, loc="lower center", ncol=4, fontsize=9, frameon=False)
fig.tight_layout(rect=(0, 0.08, 1, 1)); fig.savefig(f"{OUT}/example1_one_box.png", dpi=130); plt.close(fig)
# ---------- pipeline figure on example 1(b) ----------
captured = []
orig = O._run_faces
def cap(pts, closed, free_at, res, tol, offset, min_turn):
    faces, flags = orig(pts, closed, free_at, res, tol, offset, min_turn)
    if offset == 0:
        q = pts
        if closed:
            first = O.simplify_polyline(np.vstack([q, q[:1]]), tol)[:-1]
            if len(first) >= 3:
                d_in, d_out = first - np.roll(first, 1, 0), np.roll(first, -1, 0) - first
                cosv = np.sum(d_in * d_out, 1) / np.maximum(np.linalg.norm(d_in, axis=1) * np.linalg.norm(d_out, axis=1), 1e-12)
                q = np.roll(q, -int(np.argmin(np.linalg.norm(q - first[int(np.argmin(cosv))], axis=1))), 0)
        dp = O.simplify_polyline(np.vstack([q, q[:1]]) if closed else q, tol)
        sn = O.snap_corners(dp, closed, short=2.5 * res)
        V = sn[:-1] if closed else sn
        Vm = O._merge_shallow(V, q, closed, min_turn, 2.0 * tol)
        captured.append(dict(pts=pts, dp=dp, merged=Vm, closed=closed, faces=faces))
    return faces, flags
O._run_faces = cap
om = extract_obstacles(g)
O._run_faces = orig
s, xs, ys = _padded(g)
free = s == FREE
lines = contour_generator(xs, ys, free.astype(float)).lines(0.5)
lab = np.pad(om.labels, 1); _, (ni, nj) = distance_transform_edt(free, return_indices=True); behind = lab[ni, nj]
fig, axes = plt.subplots(1, 4, figsize=(22, 6))
lim = ((-0.4, 0.4), (-0.32, 0.32))
ax = axes[0]; background(ax, g); truth(ax, B)
ax.set_title("1. OccupancyGrid: FREE (white) / OCCUPIED (black) / UNKNOWN (grey)\n+ connected components -> obstacle IDs", fontsize=9.5)
ax = axes[1]; background(ax, g, 0.4)
for ln in lines:
    j = np.clip(np.rint((ln[:, 0] - xs[0]) / g.res).astype(int), 0, len(xs) - 1); i = np.clip(np.rint((ln[:, 1] - ys[0]) / g.res).astype(int), 0, len(ys) - 1)
    lb = behind[i, j]
    ax.scatter(ln[:, 0], ln[:, 1], s=7, c=np.where(lb > 0, "tab:purple", "darkorange"), zorder=4)
ax.set_title("2. 0.5-contour of the FREE mask (dense points);\nlabel = what is behind: obstacle (purple) / unknown -> frontier (orange)", fontsize=9.5)
ax = axes[2]; background(ax, g, 0.4)
for c in captured:
    ax.scatter(c["pts"][:, 0], c["pts"][:, 1], s=5, c="tab:purple", alpha=0.5, zorder=3)
    M = np.vstack([c["merged"], c["merged"][:1]]) if c["closed"] else c["merged"]
    ax.plot(M[:, 0], M[:, 1], "-o", color="tab:green", lw=2, ms=5, zorder=4)
ax.set_title("3. Douglas-Peucker + snap_corners + merge turns < 20 deg\n-> a few straight segments (green), may cut into the points", fontsize=9.5)
ax = axes[3]; background(ax, g, 0.4); truth(ax, B)
for c in captured:
    ax.scatter(c["pts"][:, 0], c["pts"][:, 1], s=5, c="tab:purple", alpha=0.5, zorder=3)
    M = np.vstack([c["merged"], c["merged"][:1]]) if c["closed"] else c["merged"]
    ax.plot(M[:, 0], M[:, 1], color="tab:green", lw=1, alpha=0.6, zorder=3)
for f in om.faces:
    ax.plot(*np.array([f.a, f.b]).T, color=COL[3], lw=2.6, zorder=5)
    m = 0.5 * (f.a + f.b); ax.text(*(m + 0.04 * f.normal), f"{f.length:.2f}", fontsize=8, color=COL[3], ha="center", weight="bold")
for f in extract_obstacles(g, offset=R).faces:
    ax.plot(*np.array([f.a, f.b]).T, color="0.25", lw=1.2, ls="-.", zorder=4)
ax.set_title("4. enclosing shift (largest deviation) -> physical faces (red),\nlength = |b - a|; + robot radius r -> C-space faces (dash-dot)", fontsize=9.5)
for k, ax in enumerate(axes):
    ax.set_aspect("equal")
    if k: ax.set_xlim(*lim[0]); ax.set_ylim(*lim[1])
    else: ax.set_xlim(-0.4, 0.4); ax.set_ylim(-0.32, 0.32)
axes[3].set_xlim(-0.45, 0.45); axes[3].set_ylim(-0.4, 0.4)
fig.tight_layout(); fig.savefig(f"{OUT}/detection_pipeline.png", dpi=130); plt.close(fig)
# ---------- example 2 ----------
names = ["A", "B", "C", "D", "E"]
objs = [box(-0.60, 0.00, 0.30, 0.30), box(-0.30, 0.05, 0.30, 0.20), box(0.50, -0.30, 0.20, 0.20), box(0.50, -0.08, 0.20, 0.20), box(0.55, 0.55, 0.20, 0.20)]
g2 = OccupancyGrid((-1.2, -1.2), (2.4, 2.4), 0.02)
views = [(0.0, -0.8), (0.0, 0.8), (-1.0, 0.6), (1.0, 0.1), (-0.9, -0.7)]
scan(objs, views, rng, g2)
fig, axes = plt.subplots(1, 2, figsize=(15, 7.2))
background(axes[0], g2); truth(axes[0], objs, names)
axes[0].plot(np.array(views)[:, 0], np.array(views)[:, 1], "r*", ms=13)
om2 = extract_obstacles(g2)
lab2 = np.ma.masked_equal(om2.labels, 0)
ext = (g2.origin[0], g2.origin[0] + g2.nx * g2.res, g2.origin[1], g2.origin[1] + g2.ny * g2.res)
axes[0].imshow(lab2, origin="lower", extent=ext, cmap=matplotlib.colors.ListedColormap([COL[(i + 2) % 10] for i in range(1, om2.n + 1)]), interpolation="nearest", alpha=0.9)
for i in range(1, om2.n + 1):
    yy, xx = np.nonzero(om2.labels == i); c = np.array([ext[0] + (xx.mean() + 0.5) * g2.res, ext[2] + (yy.max() + 3) * g2.res])
    axes[0].text(*c, f"obstacle {i}", fontsize=10, color=COL[(i + 2) % 10], ha="center", weight="bold")
axes[0].set_title("Example 2: five objects -> connected occupied components\nA+B touch, C+D 2 cm apart (bridged): 3 obstacles", fontsize=10)
axes[0].set_aspect("equal"); axes[0].set_xlim(-1.0, 1.0); axes[0].set_ylim(-0.75, 0.95)
faces_panel(axes[1], g2, objs, views, "physical faces per obstacle (colour = obstacle ID), C-space faces, frontier", labels=names, lim=((-1.0, 1.0), (-0.75, 0.95)))
fig.legend(handles=legend, loc="lower center", ncol=4, fontsize=9, frameon=False)
fig.tight_layout(rect=(0, 0.08, 1, 1)); fig.savefig(f"{OUT}/example2_five_objects.png", dpi=130); plt.close(fig)
print("ok")
