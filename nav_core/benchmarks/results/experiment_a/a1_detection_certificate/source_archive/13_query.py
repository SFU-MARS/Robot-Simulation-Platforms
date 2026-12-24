import itertools
import json
import math
import warnings
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

"""
Point query of an exported V0 (python -m fast_brt export-v0), in numpy only: no odp, no HeteroCL, no scipy, so it
runs on the robot (Python 3.8+, numpy 1.21+).

V0 is the value function of the line primitive of length 0, at the center of its grid, at angle 0, at the full
look-back length T:
    linear:     l_0(x, y) = max(|x|, sqrt(alpha) |y|)        quadratic: l_0(x, y) = max(x^2, alpha y^2)
A line of length L is the rectangle |x| <= L/2, |y| <= L/(2 sqrt(alpha)), with l_L = l_0 - shift(L), shift(L) = L/2
(linear) or L^2/4 (quadratic). The length only enters as this constant, so V_L = V0 - shift(L), exactly.

A face (a, b, n) is a segment from a to b with n its unit normal pointing into free space. It is placed inward: the
rectangle's free-facing side lies on the face and its thickness is behind it, so its value at a state is
    V(x) = V0(g^-1 x) - shift(L),   g = (c, beta),   c = (a + b)/2 - n L/(2 sqrt(alpha)),
beta the angle of the face (of b - a or a - b, whichever has the free side on its left),
where g^-1 x is the state in the rectangle's frame: x and y rotated by -beta about c, theta - beta, other
dimensions (v) as they are. Faces shorter than l_min are extended on both ends to l_min (more conservative),
so that the rectangle is at least 2 cells of V0 thick.

Faces longer than l_ref do not fit in the reliable part of the V0 grid. For them the rectangle keeps the length L
but its thickness is capped at l_ref/sqrt(alpha), and the middle of the face is collapsed:
x -> sign(x) max(|x| - (L - l_ref)/2, 0), the value of the face of length l_ref. In the linear encoding this is
exact for the capped rectangle (both terminal costs are equal after the collapse, and a state in the middle cannot
reach either end within T when l_ref >= 2 v T). The quadratic encoding is the increasing map z -> z (z + L) of the
linear one (l_q = l_l (l_l + L)), and V commutes with increasing maps of the terminal cost, so its value is
V_q = f_L(f_ref^-1(V_q,ref)), f_L(z) = z (z + L): exact in the same sense, the same sign of dV/dtheta. With inward
placement the thickness is behind the face, so the cap only changes how far the rectangle reaches out of the back
of thin walls.

The reliable part of the grid leaves out edge_margin (default v T) on each side of x and y: near the edge the
solver's boundary condition distorts the values, and the distortion moves inwards by at most v T. Outside it the
query returns a lower bound of V instead, min of l over the states reachable within T (V >= that, since the
car moves at most v T); this is positive for every face up to l_ref, so far states are safe, never falsely unsafe.
"""

FORMAT = "fast_brt.v0"
VERSION = 1
ENCODINGS = ("linear", "quadratic")


def length_shift(length, encoding: str):
    """
    Constant of the face length L in l_L = l_0 - shift(L): L/2 (linear) or L^2/4 (quadratic)
    """
    length = np.asarray(length, dtype=float)
    if encoding == "linear":
        return length / 2.0
    if encoding == "quadratic":
        return length * length / 4.0
    raise ValueError(f"encoding must be one of {list(ENCODINGS)}, got {encoding!r}")


def kernel(x, y, alpha: float, encoding: str):
    """
    l_0, the initial value of V0: max(|x|, sqrt(alpha) |y|) (linear) or max(x^2, alpha y^2) (quadratic)
    """
    if encoding == "linear":
        return np.maximum(np.abs(x), math.sqrt(alpha) * np.abs(y))
    if encoding == "quadratic":
        return np.maximum(np.square(x), alpha * np.square(y))
    raise ValueError(f"encoding must be one of {list(ENCODINGS)}, got {encoding!r}")


@dataclass
class Faces:
    """
    Faces placed as primitives (PrimitiveV0.place), one entry per face

    Args:
        center (np.ndarray): (m, 2) centers of the rectangles (behind the faces)
        beta (np.ndarray): (m,) angles of the faces; the rectangle's local +y is the free side
        length (np.ndarray): (m,) modelled face lengths, after extending short faces to l_min
        half_len, half_wid (np.ndarray): (m,) half length and half thickness of the rectangles
        collapse (np.ndarray): (m,) how much of |x| the middle of a long face collapses (0 up to l_ref)
        shift (np.ndarray): (m,) the constant subtracted from V0, shift(min(length, l_ref))
    """
    center: np.ndarray
    beta: np.ndarray
    length: np.ndarray
    half_len: np.ndarray
    half_wid: np.ndarray
    collapse: np.ndarray
    shift: np.ndarray

    def __len__(self) -> int:
        return len(self.beta)

    def rectangles(self) -> List[Tuple[np.ndarray, float, float, float]]:
        """
        The modelled obstacles as (center, half length, half width, angle), the frames of Robot-Sim's
        primitive_frames, e.g. for a box margin max(|x_local| - half_len, |y_local| - half_wid)
        """
        return [(self.center[i].copy(), float(self.half_len[i]), float(self.half_wid[i]), float(self.beta[i]))
                for i in range(len(self))]


@dataclass
class Query:
    """
    Result of PrimitiveV0.query for N states

    Args:
        value (np.ndarray): (N,) V = min over the faces (inf without faces)
        face (np.ndarray): (N,) index of the face giving the minimum (-1 without faces)
        inside (np.ndarray): (N,) True where that face's value comes from the grid, False where it is the lower bound
        gradient (Dict[int, np.ndarray]): {dimension: (N,) dV/d(state[dimension])} of that face, for every dimension
            except x and y (theta; v and theta for the 4D car); 0 where inside is False
        control (np.ndarray): (N, number of controls) optimal control of the dynamics for those derivatives
            (dubins_3d: w; dubins_4d: a, w)
    """
    value: np.ndarray
    face: np.ndarray
    inside: np.ndarray
    gradient: Dict[int, np.ndarray] = field(default_factory=dict)
    control: Optional[np.ndarray] = None


class PrimitiveV0:
    """
    V0 on its grid, with the placement of faces and the point query

    Args:
        value (np.ndarray): V0 at the full look-back length, grid shape (x, y, then theta, or v and theta);
            kept as data
        grid_min, grid_max, grid_points, periodic_dims: the grid, as in the fast_brt config (odp Grid: a periodic
            dimension has grid_points points in [grid_min, grid_max)); x and y centered at 0
        alpha (float), encoding (str): the primitive, see the module docstring
        horizon (float): look-back length T of V0
        dynamics (str), dynamics_params (dict): "dubins_3d" or "dubins_4d" with the parameters of the config
        edge_margin (float): width of the unreliable band at the edge of x and y, default v T
        meta (dict): everything else of the file
    """

    def __init__(self, value, grid_min, grid_max, grid_points, periodic_dims, alpha: float, encoding: str,
                 horizon: float, dynamics: str, dynamics_params: dict, edge_margin: Optional[float] = None,
                 meta: Optional[dict] = None):
        self.data = np.asarray(value)
        self.n = np.asarray(grid_points, dtype=int)
        self.dims = len(self.n)
        if tuple(self.data.shape) != tuple(self.n):
            raise ValueError(f"value has shape {self.data.shape}, the grid has {tuple(self.n)} points")
        self.lo = np.asarray(grid_min, dtype=float)
        hi = np.asarray(grid_max, dtype=float)
        self.periodic = [int(d) for d in periodic_dims]
        if len(self.periodic) != 1 or self.periodic[0] < 2:
            raise ValueError(f"V0 needs exactly one periodic dimension (theta), not x or y, got {self.periodic}")
        self.heading_dim = self.periodic[0]
        self.period = float(hi[self.heading_dim] - self.lo[self.heading_dim])
        self.dx = np.array([(hi[d] - self.lo[d]) / (self.n[d] if d in self.periodic else self.n[d] - 1.0)
                            for d in range(self.dims)])
        for d in (0, 1):
            if not math.isclose(self.lo[d], -hi[d], abs_tol=1e-9):
                raise ValueError(f"x and y of V0 must be centered at 0, got [{self.lo[d]}, {hi[d]}] in dimension {d}")
        if encoding not in ENCODINGS:
            raise ValueError(f"encoding must be one of {list(ENCODINGS)}, got {encoding!r}")
        if dynamics not in ("dubins_3d", "dubins_4d"):
            raise ValueError(f"unknown dynamics {dynamics!r}, choose 'dubins_3d' or 'dubins_4d'")
        self.alpha, self.encoding, self.horizon = float(alpha), encoding, float(horizon)
        self.dynamics, self.dynamics_params = dynamics, dict(dynamics_params)
        self.meta = dict(meta or {})
        self.u_mode = self.dynamics_params.get("uMode", "max")

        p = self.dynamics_params
        speed = abs(p.get("v", 1.0)) if dynamics == "dubins_3d" else max(abs(p.get("vMin", 0.0)), abs(p.get("vMax", 2.0)))
        self.reach = speed * self.horizon                         # farthest the car moves within T
        self.edge_margin = self.reach if edge_margin is None else float(edge_margin)
        self.reliable = hi[:2] - self.edge_margin                 # reliable half-extent in x and y
        self.l_min = 2.0 * self.dx[0] * math.sqrt(self.alpha)    # rectangle 2 cells thick
        self.l_ref = float(min(2.0 * (self.reliable[0] - self.reach),
                               2.0 * math.sqrt(self.alpha) * (self.reliable[1] - self.reach)))
        if self.l_ref < self.l_min:
            raise ValueError(f"the V0 grid is too small for its horizon: faces up to {self.l_ref:.3g} fit in its "
                             f"reliable part, less than l_min {self.l_min:.3g}; use a larger grid or a smaller edge_margin")
        if self.l_ref < 2.0 * self.reach - 1e-9:
            warnings.warn(f"l_ref {self.l_ref:.3g} < 2 v T = {2 * self.reach:.3g}: the value of faces longer than l_ref "
                          "is not exact in the middle of the face; use a larger grid")
        self._gradients = {}
        self._drop = None

    @classmethod
    def load(cls, path, edge_margin: Optional[float] = None) -> "PrimitiveV0":
        """
        Read a file of python -m fast_brt export-v0
        """
        with np.load(str(path)) as data:
            meta = json.loads(str(data["meta"]))
            if meta.get("format") != FORMAT:
                raise ValueError(f"{path} is not a V0 file of fast_brt export-v0 (format {meta.get('format')!r})")
            if meta.get("version", 0) > VERSION:
                raise ValueError(f"{path} has V0 format version {meta['version']}, this fast_brt reads up to {VERSION}")
            return cls(data["value"], data["grid_min"], data["grid_max"], data["grid_points"], data["periodic_dims"],
                       meta["alpha"], meta["encoding"], meta["horizon"], meta["dynamics"], meta["dynamics_params"],
                       edge_margin, meta)

    def describe(self) -> str:
        m = self.meta
        return (f"V0: {self.dynamics} {self.dynamics_params}, grid {tuple(int(k) for k in self.n)}, dx {self.dx[0]:.4g}, "
                f"{self.encoding}, alpha {self.alpha:g}, accuracy {m.get('accuracy', '?')}, "
                f"{m.get('target_set_mode', '?')}, T {self.horizon:g}\n"
                f"    faces shorter than l_min = {self.l_min:.3g} are extended; faces longer than l_ref = {self.l_ref:.3g} "
                f"have their thickness capped; reliable |x|, |y| <= {self.reliable[0]:.3g}")

    # ---- placing faces ----

    def place(self, a, b, normal) -> Faces:
        """
        Place faces inward: a, b (m, 2) the ends of each face, normal (m, 2) the normals pointing into free space
        (only their side of the face is used). Short faces are extended to l_min, long faces (above l_ref) get the
        capped thickness, see the module docstring.
        """
        a = np.asarray(a, dtype=float).reshape(-1, 2)
        b = np.asarray(b, dtype=float).reshape(-1, 2)
        normal = np.asarray(normal, dtype=float).reshape(-1, 2)
        if not len(a) == len(b) == len(normal):
            raise ValueError(f"a, b and normal need one row per face, got {len(a)}, {len(b)} and {len(normal)}")
        along = b - a
        length = np.hypot(along[:, 0], along[:, 1])
        # direction of the face, such that the free side is on its left (local +y); from the normal if a == b
        from_normal = np.stack([normal[:, 1], -normal[:, 0]], axis=1)
        direction = np.where((length > 1e-12)[:, None], along / np.maximum(length, 1e-12)[:, None], from_normal)
        flip = direction[:, 0] * normal[:, 1] - direction[:, 1] * normal[:, 0] < 0
        direction[flip] *= -1.0
        direction /= np.maximum(np.hypot(direction[:, 0], direction[:, 1]), 1e-12)[:, None]
        left = np.stack([-direction[:, 1], direction[:, 0]], axis=1)

        length = np.maximum(length, self.l_min)
        effective = np.minimum(length, self.l_ref)
        half_wid = effective / (2.0 * math.sqrt(self.alpha))
        center = (a + b) / 2.0 - left * half_wid[:, None]
        return Faces(center=center, beta=np.arctan2(direction[:, 1], direction[:, 0]), length=length,
                     half_len=length / 2.0, half_wid=half_wid, collapse=(length - effective) / 2.0,
                     shift=length_shift(effective, self.encoding))

    # ---- point query ----

    def _states(self, states) -> np.ndarray:
        states = np.atleast_2d(np.asarray(states, dtype=float))
        if states.shape[1] != self.dims:
            raise ValueError(f"states need {self.dims} columns (the dimensions of V0), got {states.shape[1]}")
        return states

    def local(self, states, faces: Faces) -> Tuple[np.ndarray, np.ndarray]:
        """
        States in the frame of each face's V0 (after the collapse of long faces): (m, N, dims), and (m, N) True
        where they are in the reliable part of the grid
        """
        states = self._states(states)
        d = states[None, :, :2] - faces.center[:, None, :]
        c, s = np.cos(faces.beta)[:, None], np.sin(faces.beta)[:, None]
        x = c * d[..., 0] + s * d[..., 1]
        y = -s * d[..., 0] + c * d[..., 1]
        x = np.sign(x) * np.maximum(np.abs(x) - faces.collapse[:, None], 0.0)
        pts = np.broadcast_to(states[None], (len(faces),) + states.shape).copy()
        pts[..., 0], pts[..., 1] = x, y
        pts[..., self.heading_dim] -= faces.beta[:, None]
        inside = (np.abs(x) <= self.reliable[0]) & (np.abs(y) <= self.reliable[1])
        return pts, inside

    def _lower_bound(self, pts: np.ndarray) -> np.ndarray:
        """
        min of l_0 over the states reachable within T (x and y move at most v T): a lower bound of V0
        """
        return kernel(np.maximum(np.abs(pts[..., 0]) - self.reach, 0.0),
                      np.maximum(np.abs(pts[..., 1]) - self.reach, 0.0), self.alpha, self.encoding)

    def interpolate(self, array: np.ndarray, pts: np.ndarray) -> np.ndarray:
        """
        Multilinear interpolation of array (grid shape) at pts (K, dims): theta wraps around, the other
        dimensions are clipped to the grid
        """
        f = (pts - self.lo) / self.dx
        i0 = np.empty(f.shape, dtype=int)
        w = np.empty(f.shape)
        for d in range(self.dims):
            if d in self.periodic:
                fd = np.mod(f[:, d], self.n[d])
                base = np.floor(fd)
                i0[:, d] = base.astype(int) % self.n[d]
            else:
                fd = np.clip(f[:, d], 0.0, self.n[d] - 1.0)
                base = np.minimum(np.floor(fd), self.n[d] - 2.0)
                i0[:, d] = base.astype(int)
            w[:, d] = fd - base
        i1 = i0 + 1
        for d in self.periodic:
            i1[:, d] %= self.n[d]
        out = np.zeros(len(pts))
        lo_w = [1.0 - w[:, d] for d in range(self.dims)]
        hi_w = [w[:, d] for d in range(self.dims)]
        for corner in itertools.product((0, 1), repeat=self.dims):
            index = tuple(i1[:, d] if c else i0[:, d] for d, c in enumerate(corner))
            weight = hi_w[0] if corner[0] else lo_w[0]
            for d in range(1, self.dims):
                weight = weight * (hi_w[d] if corner[d] else lo_w[d])
            out += weight * array[index]
        return out

    def _face_values(self, pts: np.ndarray, inside: np.ndarray, faces: Faces) -> Tuple[np.ndarray, np.ndarray]:
        """
        V of every face (m, N), and dV/dV0 (m, N): 1, except for long faces in the quadratic encoding
        """
        out = self._lower_bound(pts)
        if inside.any():
            out[inside] = self.interpolate(self.data, pts[inside])
        out -= faces.shift[:, None]
        scale = np.ones_like(out)
        long = faces.collapse > 0
        if self.encoding == "quadratic" and long.any():
            # V_ref = z (z + L_ref) with z the linear value; the face of length L: z (z + L)
            length = faces.length[long, None]
            ref = length - 2.0 * faces.collapse[long, None]
            z = (np.sqrt(np.maximum(ref * ref + 4.0 * out[long], 0.0)) - ref) / 2.0
            scale[long] = (2.0 * z + length) / np.maximum(2.0 * z + ref, 1e-9)
            out[long] = z * (z + length)
        return out, scale

    def value_drop(self) -> float:
        """
        max over the grid of l_0 - V0 (>= 0): V0 >= l_0 - value_drop() everywhere on the grid, the bound that
        min_value prunes with. Computed once.
        """
        if self._drop is None:
            axes = [self.lo[d] + np.arange(self.n[d]) * self.dx[d] for d in (0, 1)]
            l0 = kernel(axes[0][:, None], axes[1][None, :], self.alpha, self.encoding)
            l0 = l0.reshape(l0.shape + (1,) * (self.dims - 2))
            self._drop = float(max(0.0, np.max(l0 - self.data.astype(float))))
        return self._drop

    def min_value(self, states, faces: Faces) -> np.ndarray:
        """
        The same as value() (min over the faces, inf without faces) for the linear encoding, faster for many states
        and faces: faces in order of distance to the states' center, and a face is only interpolated at the states
        where it can be below the running min (inside the reliable part V >= l - value_drop(), with l its terminal
        cost; outside it the lower bound costs no interpolation anyway).
        """
        states = self._states(states)
        if self.encoding != "linear" or len(faces) == 0:
            return self.value(states, faces)
        out = np.full(len(states), np.inf)
        drop = self.value_drop()
        center = states[:, :2].mean(axis=0)
        order = np.argsort(np.hypot(*(faces.center - center).T))
        for k in order:
            one = Faces(*(np.asarray(getattr(faces, f))[k:k + 1] for f in ("center", "beta", "length", "half_len",
                                                                            "half_wid", "collapse", "shift")))
            pts, inside = self.local(states, one)
            pts, inside = pts[0], inside[0]
            val = self._lower_bound(pts)
            ell = kernel(pts[:, 0], pts[:, 1], self.alpha, self.encoding)
            need = inside & (ell - drop - one.shift[0] < out)
            val[inside & ~need] = np.inf                  # cannot be below the running min
            if need.any():
                val[need] = self.interpolate(self.data, pts[need])
            out = np.minimum(out, val - one.shift[0])
        return out

    def values(self, states, faces: Faces) -> np.ndarray:
        """
        V of every face at the states: (m, N)
        """
        pts, inside = self.local(states, faces)
        return self._face_values(pts, inside, faces)[0]

    def value(self, states, faces: Faces) -> np.ndarray:
        """
        V of the union of the faces (min over the faces) at the states: (N,), inf without faces
        """
        if len(faces) == 0:
            return np.full(len(self._states(states)), np.inf)
        return self.values(states, faces).min(axis=0)

    def margins(self, states, faces: Faces) -> np.ndarray:
        """
        Distance margin of every face at the states (m, N), in model length units: the face's value in the linear
        encoding divided by its Lipschitz constant in x-y, max(1, sqrt(alpha)).  A quadratic value V is mapped back
        to the linear one through z = (sqrt(L^2 + 4 V) - L) / 2, the inverse of l_q = l_l (l_l + L).  The same
        control from two states with the same heading gives trajectories that differ by the same shift, so V is as
        Lipschitz in x-y as l: a positive margin d means that every state within d (same heading) is outside the
        face's BRT.  Unlike V it means the same for both encodings.
        """
        v = self.values(states, faces)
        if self.encoding == "quadratic":
            length = faces.length[:, None]
            v = (np.sqrt(np.maximum(length * length + 4.0 * v, 0.0)) - length) / 2.0
        return v / max(1.0, math.sqrt(self.alpha))

    def margin(self, states, faces: Faces) -> np.ndarray:
        """
        Distance margin of the union of the faces (min over the faces, see margins): (N,), inf without faces
        """
        if len(faces) == 0:
            return np.full(len(self._states(states)), np.inf)
        return self.margins(states, faces).min(axis=0)

    def gradient_array(self, dim: int) -> np.ndarray:
        """
        dV0/d(dimension dim) on the grid, central differences (wrapping around in theta), computed once
        """
        if dim < 2 or dim >= self.dims:
            raise ValueError(f"derivatives are available for dimensions 2 to {self.dims - 1}, not {dim}")
        if dim not in self._gradients:
            v = self.data.astype(float)
            if dim in self.periodic:
                g = (np.roll(v, -1, axis=dim) - np.roll(v, 1, axis=dim)) / (2.0 * self.dx[dim])
            else:
                g = np.gradient(v, self.dx[dim], axis=dim)
            self._gradients[dim] = g.astype(np.float32)
        return self._gradients[dim]

    def query(self, states, faces: Faces) -> Query:
        """
        V of the union of the faces, the face giving it, its derivatives in every dimension but x and y,
        and the optimal control, at the states (N, dims)
        """
        states = self._states(states)
        count = len(states)
        dims = range(2, self.dims)
        if len(faces) == 0:
            gradient = {d: np.zeros(count) for d in dims}
            return Query(np.full(count, np.inf), np.full(count, -1), np.zeros(count, dtype=bool), gradient,
                         self.optimal_control(gradient))
        pts, inside = self.local(states, faces)
        values, scale = self._face_values(pts, inside, faces)
        face = np.argmin(values, axis=0)
        columns = np.arange(count)
        best_pts, best_inside = pts[face, columns], inside[face, columns]
        gradient = {}
        for d in dims:
            g = np.zeros(count)
            if best_inside.any():
                g[best_inside] = self.interpolate(self.gradient_array(d), best_pts[best_inside])
            gradient[d] = g * scale[face, columns]
        return Query(values[face, columns], face, best_inside, gradient, self.optimal_control(gradient))

    def optimal_control(self, gradient: Dict[int, np.ndarray]) -> np.ndarray:
        """
        Bang-bang optimal control for the derivatives, as opt_ctrl_numpy of HJ_local_update's dynamics
        (uMode "max" avoids: the sign of the derivative, +max at 0; "min" reaches: the opposite sign, +max at 0).
        dubins_3d: (N, 1) w from dV/dtheta; dubins_4d: (N, 2) a from dV/dv and w from dV/dtheta
        """
        p = self.dynamics_params
        if self.dynamics == "dubins_3d":
            pairs = [(gradient[self.heading_dim], p.get("wMax", 1.0))]
        else:
            pairs = [(gradient[2], p.get("aMax", 1.0)), (gradient[self.heading_dim], p.get("wMax", 1.0))]
        if self.u_mode == "max":
            columns = [np.where(g < 0, -bound, bound) for g, bound in pairs]
        else:
            columns = [np.where(g > 0, -bound, bound) for g, bound in pairs]
        return np.stack(columns, axis=1).astype(float)
