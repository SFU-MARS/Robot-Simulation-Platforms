import math
import time
from copy import copy
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np

"""
Leaking corners of the union of primitives, corrected online, in numpy only (no odp, no HeteroCL).

Where two faces meet, the union U = min_i V_i of their values is too large (it says a state is safe although
every escape from one face runs into the other). The fix here is a stationary local update on a small window
around the corner:

    V <- min(l, V + dt H(V))           (one step of the backward reachable tube, HJSolver accuracy "low")

The implementation lowers values from a terminal-capped initializer. Active
queues are followed by whole-window residual checks and reactivation within
one total sweep budget. A converged flag certifies only the specified discrete
downward-residual tolerance on unfrozen nodes. Equivalence to terminal-start
iteration additionally requires J <= W0 <= l, compatible boundaries and a
common order-preserving operator; interpolated primitives do not automatically
satisfy those conditions. Finite windows and tolerance do not certify physical
or continuous-time safety.

The step is the one of HJ_local_update's value_change_numpy (and HJSolver "low") for the constant-speed Dubins
car: 1st order ENO derivatives (x and y extrapolated at the window edge, theta periodic), the optimal control
from the averaged derivative, Lax-Friedrichs dissipation with |v cos theta|, |v sin theta|, w_max, forward Euler,
all in 32-bit floats. ``direct_solve`` runs the same step everywhere for a fixed time, the reference.
"""

DTYPE = np.float32


@dataclass
class WindowGrid:
    """
    A grid on a window of the world, x and y axis-aligned (both ``n_xy`` points), theta periodic with ``n_theta``
    points in [theta_min, theta_min + 2 pi), like odp's Grid with periodic theta.
    """
    center: Tuple[float, float]
    half: float
    n_xy: int
    n_theta: int
    theta_min: float = -math.pi
    lo: np.ndarray = field(init=False)
    dx: np.ndarray = field(init=False)
    n: np.ndarray = field(init=False)

    def __post_init__(self):
        self.lo = np.array([self.center[0] - self.half, self.center[1] - self.half, self.theta_min])
        step = 2.0 * self.half / (self.n_xy - 1)
        self.dx = np.array([step, step, 2.0 * math.pi / self.n_theta])
        self.n = np.array([self.n_xy, self.n_xy, self.n_theta])

    @classmethod
    def around(cls, center, half: float, dx: float, n_theta: int, theta_min: float = -math.pi) -> "WindowGrid":
        """The window of half width at least ``half`` around ``center`` with spacing ``dx`` (odd number of points)."""
        cells = int(math.ceil(half / dx - 1e-9))
        return cls((float(center[0]), float(center[1])), cells * dx, 2 * cells + 1, n_theta, theta_min)

    @property
    def shape(self) -> Tuple[int, int, int]:
        return tuple(int(k) for k in self.n)

    def axes(self):
        return [self.lo[d] + np.arange(self.n[d]) * self.dx[d] for d in range(3)]

    def states(self) -> np.ndarray:
        """Every grid state (N, 3), x-major like the arrays."""
        X, Y, TH = np.meshgrid(*self.axes(), indexing="ij")
        return np.stack([X.ravel(), Y.ravel(), TH.ravel()], axis=1)

    def interpolate(self, array: np.ndarray, pts: np.ndarray) -> np.ndarray:
        """Multilinear interpolation at pts (K, 3), theta wrapping around, x and y clipped to the window."""
        pts = np.atleast_2d(pts)
        f = (pts - self.lo) / self.dx
        i0 = np.empty(f.shape, dtype=int)
        w = np.empty(f.shape)
        for d in range(3):
            if d == 2:
                fd = np.mod(f[:, d], self.n[d])
                base = np.floor(fd)
                i0[:, d] = base.astype(int) % self.n[d]
            else:
                fd = np.clip(f[:, d], 0.0, self.n[d] - 1.0)
                base = np.minimum(np.floor(fd), self.n[d] - 2.0)
                i0[:, d] = base.astype(int)
            w[:, d] = fd - base
        i1 = i0 + 1
        i1[:, 2] %= self.n[2]
        out = np.zeros(len(pts))
        for cx in (0, 1):
            for cy in (0, 1):
                for ct in (0, 1):
                    weight = ((w[:, 0] if cx else 1 - w[:, 0]) * (w[:, 1] if cy else 1 - w[:, 1])
                              * (w[:, 2] if ct else 1 - w[:, 2]))
                    out += weight * array[(i1 if cx else i0)[:, 0], (i1 if cy else i0)[:, 1], (i1 if ct else i0)[:, 2]]
        return out

    def contains(self, xy: np.ndarray, margin: float = 0.0) -> np.ndarray:
        """True where xy (K, 2) is inside the window shrunk by ``margin``."""
        xy = np.atleast_2d(xy)
        c = np.asarray(self.center)
        return np.all(np.abs(xy[:, :2] - c) <= self.half - margin, axis=1)


def cfl_dt(grid: WindowGrid, v: float = 1.0, w_max: float = 1.0, cfl: float = 0.8) -> float:
    """Largest stable time step of the scheme: cfl / (v / dx + v / dy + w_max / dtheta), as HJSolver."""
    return cfl / (v / grid.dx[0] + v / grid.dx[1] + w_max / grid.dx[2])


class Stepper:
    """
    One step of the scheme on a window, at every point (``step``) or only at some (``step_at``, flat indices).
    """

    def __init__(self, grid: WindowGrid, dt: float, v: float = 1.0, w_max: float = 1.0, u_mode: str = "max"):
        self.grid, self.dt = grid, DTYPE(dt)
        self.v, self.w_max, self.u_mode = float(v), float(w_max), u_mode
        theta = grid.axes()[2].astype(DTYPE)
        # rates as in dynamics_numpy: v cos(theta) of the 32-bit theta, rounded to 32 bits
        self.cos = np.array([DTYPE(self.v * math.cos(t)) for t in theta], dtype=DTYPE)
        self.sin = np.array([DTYPE(self.v * math.sin(t)) for t in theta], dtype=DTYPE)
        self.dxs = [DTYPE(d) for d in grid.dx]
        self.strides = (grid.shape[1] * grid.shape[2], grid.shape[2], 1)

    # --- derivatives at flat indices ---

    def _neighbours(self, idx: np.ndarray):
        """For flat indices: the (i, j, k) indices and the flat indices of the -1 / +1 neighbours per dimension."""
        n = self.grid.shape
        i, rem = np.divmod(idx, self.strides[0])
        j, k = np.divmod(rem, self.strides[1])
        ijk = (i, j, k)
        prev, nxt = [], []
        for d in range(3):
            a = ijk[d]
            if d == 2:
                am, ap = (a - 1) % n[2], (a + 1) % n[2]
            else:
                am, ap = np.maximum(a - 1, 0), np.minimum(a + 1, n[d] - 1)
            prev.append(idx + (am - a) * self.strides[d])
            nxt.append(idx + (ap - a) * self.strides[d])
        return ijk, prev, nxt

    def change_at(self, V: np.ndarray, idx: np.ndarray) -> np.ndarray:
        """Value change of one step at the flat indices idx (32-bit), the arithmetic of value_change_numpy."""
        flat = V.reshape(-1)
        n = self.grid.shape
        f = DTYPE
        (i, j, k), prev, nxt = self._neighbours(idx)
        here = flat[idx]
        left, right = [], []
        for d, a in enumerate((i, j, k)):
            vp, vn = flat[prev[d]], flat[nxt[d]]
            dx = self.dxs[d]
            l = (here - vp) / dx
            r = (vn - here) / dx
            if d < 2:                                    # extrapolated ghost point at the window edge
                first, last = a == 0, a == n[d] - 1
                if first.any():
                    ghost = here[first] + np.abs(vn[first] - here[first]) * np.sign(here[first])
                    l[first] = (here[first] - ghost) / dx
                if last.any():
                    ghost = here[last] + np.abs(here[last] - vp[last]) * np.sign(here[last])
                    r[last] = (ghost - here[last]) / dx
            left.append(l.astype(f))
            right.append(r.astype(f))
        grad = [((left[d] + right[d]) / f(2)).astype(f) for d in range(3)]
        if self.u_mode == "max":
            w = np.where(grad[2] < 0, f(-self.w_max), f(self.w_max))
        else:
            w = np.where(grad[2] > 0, f(-self.w_max), f(self.w_max))
        rates = [self.cos[k], self.sin[k], w.astype(f)]
        alphas = [np.abs(self.cos[k]), np.abs(self.sin[k]), np.full(len(idx), f(abs(self.w_max)))]
        diss = ((right[0] - left[0]) * alphas[0]).astype(f)
        ham = (rates[0] * grad[0]).astype(f)
        for d in (1, 2):
            diss = (diss + ((right[d] - left[d]) * alphas[d]).astype(f)).astype(f)
            ham = (ham + (rates[d] * grad[d]).astype(f)).astype(f)
        return ((ham + (f(0.5) * diss).astype(f)).astype(f) * self.dt).astype(f)

    def step(self, V: np.ndarray, l: Optional[np.ndarray] = None) -> np.ndarray:
        """One step at every point; with ``l``, the tube: min(l, V + change)."""
        idx = np.arange(V.size)
        out = (V.reshape(-1) + self.change_at(V, idx)).astype(DTYPE).reshape(V.shape)
        return out if l is None else np.minimum(out, l)


@dataclass
class WindowGrid4D(WindowGrid):
    """
    The 4D car's grid on a window: (x, y, v, theta) like odp's Grid and HJ_local_update's dubins_4d, x and y as in
    WindowGrid, v with ``n_v`` points from ``v_min`` to ``v_max`` (not periodic), theta periodic.
    """
    n_v: int = 11
    v_min: float = 0.0
    v_max: float = 1.0

    def __post_init__(self):
        super().__post_init__()
        self.lo = np.array([self.lo[0], self.lo[1], self.v_min, self.lo[2]])
        self.dx = np.array([self.dx[0], self.dx[1], (self.v_max - self.v_min) / (self.n_v - 1), self.dx[2]])
        self.n = np.array([self.n_xy, self.n_xy, self.n_v, self.n_theta])

    @classmethod
    def around(cls, center, half: float, dx: float, n_theta: int, n_v: int = 11, v_min: float = 0.0,
               v_max: float = 1.0, theta_min: float = -math.pi) -> "WindowGrid4D":
        cells = int(math.ceil(half / dx - 1e-9))
        return cls((float(center[0]), float(center[1])), cells * dx, 2 * cells + 1, n_theta, theta_min,
                   n_v=n_v, v_min=v_min, v_max=v_max)

    @property
    def shape(self) -> Tuple[int, int, int, int]:
        return tuple(int(k) for k in self.n)

    def axes(self):
        axes = [self.lo[d] + np.arange(self.n[d]) * self.dx[d] for d in range(4)]
        axes[2] = np.linspace(self.v_min, self.v_max, self.n_v)     # the end points exactly, as odp's Grid
        return axes

    def states(self) -> np.ndarray:
        """Every grid state (N, 4), x-major like the arrays."""
        return np.stack([a.ravel() for a in np.meshgrid(*self.axes(), indexing="ij")], axis=1)

    def interpolate(self, array: np.ndarray, pts: np.ndarray) -> np.ndarray:
        """Multilinear interpolation at pts (K, 4), theta wrapping around, x, y and v clipped to the grid."""
        pts = np.atleast_2d(pts)
        f = (pts - self.lo) / self.dx
        i0 = np.empty(f.shape, dtype=int)
        w = np.empty(f.shape)
        for d in range(4):
            if d == 3:
                fd = np.mod(f[:, d], self.n[d])
                base = np.floor(fd)
                i0[:, d] = base.astype(int) % self.n[d]
            else:
                fd = np.clip(f[:, d], 0.0, self.n[d] - 1.0)
                base = np.minimum(np.floor(fd), self.n[d] - 2.0)
                i0[:, d] = base.astype(int)
            w[:, d] = fd - base
        i1 = i0 + 1
        i1[:, 3] %= self.n[3]
        out = np.zeros(len(pts))
        for corner in np.ndindex(2, 2, 2, 2):
            weight = np.prod([w[:, d] if c else 1 - w[:, d] for d, c in enumerate(corner)], axis=0)
            out += weight * array[tuple((i1 if c else i0)[:, d] for d, c in enumerate(corner))]
        return out


def cfl_dt_4d(grid: WindowGrid4D, a_max: float, w_max: float, cfl: float = 0.8) -> float:
    """Largest stable time step on the 4D grid: cfl / (|v|max / dx + |v|max / dy + a_max / dv + w_max / dtheta)."""
    v = max(abs(grid.v_min), abs(grid.v_max))
    return cfl / (v / grid.dx[0] + v / grid.dx[1] + a_max / grid.dx[2] + w_max / grid.dx[3])


class Stepper4D(Stepper):
    """
    One step of the scheme for the 4D car (x, y, v, theta), control (a, w): HJ_local_update's dubins_4d with the
    speed limits in the dynamics (v_dot = 0 when the acceleration pushes past v_min or v_max), the arithmetic of
    value_change_numpy: 1st order ENO derivatives (x, y and v extrapolated at the grid edge, theta periodic), the
    optimal control from the averaged derivative, Lax-Friedrichs dissipation from the rates at the optimal controls
    of the global min and max derivative in v (dissipation_coeffs_numpy, deriv_bounds_numpy of dimension 2; the
    others enter as 0), forward Euler, 32-bit floats.
    """

    def __init__(self, grid: WindowGrid4D, dt: float, a_max: float = 1.0, w_max: float = 1.0, u_mode: str = "max",
                 v_limits: Optional[Tuple[float, float]] = None, speed_boundary: str = "legacy"):
        """``v_limits``: the speed limits of the dynamics (default the ends of the grid's v axis, as dubins_4d;
        (-inf, inf) for odp's DubinsCar4D without limits)"""
        self.grid, self.dt = grid, DTYPE(dt)
        self.a_max, self.w_max, self.u_mode = float(a_max), float(w_max), u_mode
        self.v_min, self.v_max = (float(grid.v_min), float(grid.v_max)) if v_limits is None else map(float, v_limits)
        if speed_boundary not in ("legacy", "constrained"):
            raise ValueError("speed_boundary must be legacy or constrained")
        if speed_boundary == "constrained" and (u_mode != "max" or
                not np.isclose(self.v_min, grid.v_min) or not np.isclose(self.v_max, grid.v_max)):
            raise ValueError("constrained speed boundary needs max control and grid endpoints equal to dynamics limits")
        self.speed_boundary = speed_boundary
        axes = grid.axes()
        self.v = axes[2].astype(DTYPE)
        theta = axes[3].astype(DTYPE)
        self.cos = np.array([DTYPE(math.cos(t)) for t in theta], dtype=DTYPE)   # dynamics_numpy: f(v) * f(cos)
        self.sin = np.array([DTYPE(math.sin(t)) for t in theta], dtype=DTYPE)
        self.dxs = [DTYPE(d) for d in grid.dx]
        n = grid.shape
        self.strides = (n[1] * n[2] * n[3], n[2] * n[3], n[3], 1)
        self.fixed_bounds = None      # (lo, hi) of dV/dv to use instead of recomputing them on every call

    def _neighbours(self, idx: np.ndarray):
        n = self.grid.shape
        rest, ijkl = idx, []
        for s in self.strides[:-1]:
            a, rest = np.divmod(rest, s)
            ijkl.append(a)
        ijkl.append(rest)
        prev, nxt = [], []
        for d in range(4):
            a = ijkl[d]
            if d == 3:
                am, ap = (a - 1) % n[3], (a + 1) % n[3]
            else:
                am, ap = np.maximum(a - 1, 0), np.minimum(a + 1, n[d] - 1)
            prev.append(idx + (am - a) * self.strides[d])
            nxt.append(idx + (ap - a) * self.strides[d])
        return tuple(ijkl), prev, nxt

    def _a(self, grad_v):
        """Optimal acceleration from dV/dv (opt_ctrl_numpy)."""
        f = DTYPE
        if self.u_mode == "max":
            return np.where(grad_v < 0, f(-self.a_max), f(self.a_max))
        return np.where(grad_v > 0, f(-self.a_max), f(self.a_max))

    def _v_rate(self, v, a):
        """v_dot with the speed limits (dynamics_numpy)."""
        blocked = ((v <= self.v_min) & (a < 0)) | ((v >= self.v_max) & (a > 0))
        return np.where(blocked, DTYPE(0), a).astype(DTYPE)

    def deriv_bounds_v(self, V: np.ndarray):
        """Global min and max of the left and right derivatives in v (deriv_bounds_numpy, dimension 2)."""
        if self.speed_boundary == "constrained":
            return DTYPE(0), DTYPE(0)  # no field-dependent speed dissipation
        f, dv = DTYPE, self.dxs[2]
        diff = ((V[:, :, 1:] - V[:, :, :-1]) / dv).astype(f)
        v0, v1, vl, vl1 = V[:, :, :1], V[:, :, 1:2], V[:, :, -1:], V[:, :, -2:-1]
        left_edge = (v0 - (v0 + np.abs(v1 - v0) * np.sign(v0))) / dv
        right_edge = ((vl + np.abs(vl - vl1) * np.sign(vl)) - vl) / dv
        lo = min(diff.min(), left_edge.min(), right_edge.min())
        hi = max(diff.max(), left_edge.max(), right_edge.max())
        return f(lo), f(hi)

    def change_at(self, V: np.ndarray, idx: np.ndarray, bounds=None) -> np.ndarray:
        """Value change of one step at the flat indices idx (32-bit), the arithmetic of value_change_numpy; ``bounds``
        (deriv_bounds_v of V) can be passed when it was computed already."""
        flat = V.reshape(-1)
        n = self.grid.shape
        f = DTYPE
        ijkl, prev, nxt = self._neighbours(idx)
        here = flat[idx]
        left, right = [], []
        for d in range(4):
            vp, vn = flat[prev[d]], flat[nxt[d]]
            dx = self.dxs[d]
            l = (here - vp) / dx
            r = (vn - here) / dx
            if d < 3:                                    # extrapolated ghost point at the grid edge
                a = ijkl[d]
                first, last = a == 0, a == n[d] - 1
                if first.any():
                    ghost = here[first] + np.abs(vn[first] - here[first]) * np.sign(here[first])
                    l[first] = (here[first] - ghost) / dx
                if last.any():
                    ghost = here[last] + np.abs(here[last] - vp[last]) * np.sign(here[last])
                    r[last] = (ghost - here[last]) / dx
            left.append(l.astype(f))
            right.append(r.astype(f))
        grad = [((left[d] + right[d]) / f(2)).astype(f) for d in range(4)]
        v, k = self.v[ijkl[2]], ijkl[3]
        if self.u_mode == "max":
            w = np.where(grad[3] < 0, f(-self.w_max), f(self.w_max))
        else:
            w = np.where(grad[3] > 0, f(-self.w_max), f(self.w_max))
        x_rate, y_rate = (v * self.cos[k]).astype(f), (v * self.sin[k]).astype(f)
        rates = [x_rate, y_rate, self._v_rate(v, self._a(grad[2])), w.astype(f)]
        if bounds is None:
            bounds = self.fixed_bounds if self.fixed_bounds is not None else self.deriv_bounds_v(V)
        lo, hi = bounds
        v_lo = self._v_rate(v, self._a(np.full(len(idx), lo)))
        v_hi = self._v_rate(v, self._a(np.full(len(idx), hi)))
        alphas = [np.abs(x_rate), np.abs(y_rate), np.maximum(np.abs(v_lo), np.abs(v_hi)),
                  np.full(len(idx), f(abs(self.w_max)))]
        if self.speed_boundary == "constrained":
            rates[2] = np.zeros(len(idx), dtype=f)
            alphas[2] = np.zeros(len(idx), dtype=f)
        diss = ((right[0] - left[0]) * alphas[0]).astype(f)
        ham = (rates[0] * grad[0]).astype(f)
        for d in (1, 2, 3):
            diss = (diss + ((right[d] - left[d]) * alphas[d]).astype(f)).astype(f)
            ham = (ham + (rates[d] * grad[d]).astype(f)).astype(f)
        if self.speed_boundary == "constrained":
            speed = (f(self.a_max / self.dxs[2]) *
                     (np.maximum(flat[prev[2]], flat[nxt[2]]) - here).astype(f)).astype(f)
            return (((ham + (f(0.5) * diss).astype(f)).astype(f) + speed).astype(f) * self.dt).astype(f)
        return ((ham + (f(0.5) * diss).astype(f)).astype(f) * self.dt).astype(f)


def dilate(mask: np.ndarray) -> np.ndarray:
    """mask and its neighbours along every axis (the last one, theta, wrapping; the others not)."""
    out = mask.copy()
    for d in range(mask.ndim - 1):
        lo, hi = [slice(None)] * mask.ndim, [slice(None)] * mask.ndim
        lo[d], hi[d] = slice(1, None), slice(None, -1)
        out[tuple(lo)] |= mask[tuple(hi)]
        out[tuple(hi)] |= mask[tuple(lo)]
    out |= np.roll(mask, 1, axis=-1) | np.roll(mask, -1, axis=-1)
    return out


@dataclass
class UpdateStats:
    sweeps: int = 0
    point_updates: int = 0
    initial_region: int = 0
    seconds: float = 0.0
    converged: bool = False
    prioritized: int = 0
    unique_nodes: Optional[int] = None
    queue_empty: bool = False
    residual_max: Optional[float] = None
    residual_above_tol: Optional[int] = None
    residual_checks: int = 0
    residual_evaluations: int = 0
    residual_seconds: float = 0.0
    reactivations: int = 0
    stop_reason: str = "unchecked"
    small_changes_committed: Optional[bool] = None
    small_change_policy: str = "unchecked"


def numba_available() -> bool:
    """True if the compiled sweeps (fast_brt.corner_numba, needs numba) can be used."""
    try:
        import fast_brt.corner_numba  # noqa: F401
        return True
    except ImportError:
        return False


def downward_residual(V, l, stepper, frozen=None, backend="auto"):
    """Read-only r = V - min(V, l, S_h(V)) on unfrozen nodes, global-step units.

    The caller supplies the exact frozen mask (including XY edges) and the
    solve's fixed 4D bounds. A small residual is not a value-error bound.
    """
    frozen = np.zeros(V.shape, bool) if frozen is None else np.asarray(frozen, dtype=bool)
    if backend in ("numba", "packed") or (backend == "auto" and numba_available()):
        from fast_brt.corner_numba import downward_residual as compiled_residual
        return compiled_residual(V, l, frozen, stepper)
    out = np.zeros(V.size, dtype=DTYPE)
    values, terminal = V.ravel(), np.asarray(l, dtype=DTYPE).ravel()
    allowed = ~frozen.ravel()
    for first in range(0, V.size, 100000):
        idx = np.flatnonzero(allowed[first:first + 100000]) + first
        new = np.minimum(values[idx], np.minimum(terminal[idx],
                         (values[idx] + stepper.change_at(V, idx)).astype(DTYPE)))
        out[idx] = values[idx] - new
    return out.reshape(V.shape)


def stationary_update(U: np.ndarray, l: np.ndarray, stepper: Stepper, tol: float = 1e-4,
                      max_sweeps: int = 2000, edge: int = 2, region: Optional[np.ndarray] = None,
                      frozen: Optional[np.ndarray] = None, backend: str = "auto",
                      priority: Optional[np.ndarray] = None, local_cfl: bool = False,
                      track_nodes: bool = False, residual_reactivation: bool = True,
                      commit_small_changes: Optional[bool] = None):
    """
    Lower U towards the fixed point of V = min(l, step(V)) (see the module docstring): start where U - step(U) is
    above ``tol`` (or at ``region``), then update only the points that changed by more than ``tol`` in the last
    sweep and their neighbours. A value is never raised (V <= U everywhere), also where U is not quite a
    supersolution. The ``edge`` cells at the x and y edges of the window are kept at U (the window
    must be large enough that the corner does not reach them), and so are the points of ``frozen``. Returns
    (V, UpdateStats). A boolean priority mask only reorders the first Jacobi queue. All current seeds
    are evaluated from the same field before any writes, including when max_sweeps truncates the solve.

    Queue exhaustion triggers a full unfrozen-grid residual check. Reactivate
    all residuals above tol until that check passes or the TOTAL sweep budget
    is exhausted. ``converged`` means the final downward residual is <= tol,
    not just that the queue is empty. ``residual_reactivation=False`` disables
    restarts for diagnostics but still reports the final residual honestly.
    The check uses the global pseudo-time step even with experimental Local CFL.
    Frozen values and the solve's 4D derivative bounds stay fixed across restarts.

    By default (``commit_small_changes=None``), retain historical writes in
    the FIRST seed pass, then commit only changes above the activation
    tolerance on residual restarts. Thus closure only lowers the historical
    result, and every closure write reactivates its stencil neighbours.
    ``True`` keeps small writes throughout (many scans may be needed);
    ``False`` suppresses them from the first pass too (a different finite-tol
    field). Both explicit modes are diagnostic controls with the same PDE
    operator and final tolerance.

    Experimental ``backend="packed"`` groups active headings in words (4D, up to 32 headings, global CFL).
    Experimental ``local_cfl`` uses a state-dependent pseudo-time step (Numba only).
    Its finite-tolerance solution can change sign near zero. ``track_nodes`` counts
    distinct visited sites separately from repeated point updates.

    ``backend``: "numpy", "numba" (fast_brt.corner_numba: the same sweeps compiled, bit for bit the same result) or
    "auto" (numba if it is installed).
    """
    if backend not in ("auto", "numpy", "numba", "packed"):
        raise ValueError(f"backend must be 'auto', 'numpy', 'numba' or 'packed', got {backend!r}")
    use_numba = backend == "numba" or (backend == "auto" and numba_available())
    if backend == "packed" and local_cfl:
        raise ValueError("packed supports global CFL only")
    if local_cfl and not use_numba:
        raise ValueError("experimental local_cfl requires the numba backend")
    start = time.perf_counter()
    V = np.array(U, dtype=DTYPE, copy=True)
    l = np.asarray(l, dtype=DTYPE)
    if not np.isfinite(V).all() or not np.isfinite(l).all():
        raise ValueError("stationary_update requires finite initial and terminal values")
    if not np.isfinite(tol) or tol < 0 or max_sweeps < 0:
        raise ValueError("tol and max_sweeps must be nonnegative, with finite tol")
    # Compiled sweeps already hold these bounds fixed. Make that contract
    # explicit across restarts and for NumPy, without mutating the caller.
    if hasattr(stepper, "a_max") and stepper.fixed_bounds is None:
        stepper = copy(stepper)
        stepper.fixed_bounds = stepper.deriv_bounds_v(V)
    frozen = np.zeros(V.shape, dtype=bool) if frozen is None else np.array(frozen, dtype=bool, copy=True)
    if edge > 0:
        frozen[:edge] = frozen[-edge:] = True
        frozen[:, :edge] = frozen[:, -edge:] = True
    flat_l, flat_V = l.reshape(-1), V.reshape(-1)
    if region is None:
        residual = V - stepper.step(V, l)
        region = residual > tol
    stats = UpdateStats(initial_region=int(region.sum()), small_changes_committed=commit_small_changes)
    stats.small_change_policy = ("initial_only" if commit_small_changes is None
                                 else "always" if commit_small_changes else "never")
    region = region & ~frozen
    queue = np.flatnonzero(region)
    if priority is not None:
        if priority.shape != region.shape or priority.dtype != np.bool_:
            raise ValueError("priority must be a boolean mask matching the grid")
        first = priority.ravel()[queue]
        stats.prioritized = int(first.sum())
        if 0 < stats.prioritized < len(queue):
            queue = np.concatenate((queue[first], queue[~first]))
    visited = np.zeros(V.size, dtype=bool) if track_nodes else None
    allowed_count = int((~frozen).sum())
    while True:
        remaining = max_sweeps - stats.sweeps
        commit_small = stats.reactivations == 0 if commit_small_changes is None else commit_small_changes
        if backend == "packed":
            from fast_brt.corner_packed import packed_sweeps
            n, updates, empty = packed_sweeps(V, l, frozen, region, stepper, tol, remaining, visited,
                                              commit_small_changes=commit_small)
            stats.sweeps += n
            stats.point_updates += updates
            stats.queue_empty = empty
        elif use_numba:
            from fast_brt.corner_numba import stationary_sweeps
            n, updates, empty = stationary_sweeps(V, l, frozen, region, stepper, tol, remaining,
                queue=queue, local_cfl=local_cfl, visited=visited, commit_small_changes=commit_small)
            stats.sweeps += n
            stats.point_updates += updates
            stats.queue_empty = empty
        else:
            while queue.size and stats.sweeps < max_sweeps:
                idx = queue
                if track_nodes:
                    visited[idx] = True
                # Jacobi: evaluate every queued node before writing any value.
                new = np.minimum(flat_V[idx], np.minimum(flat_l[idx],
                                 (flat_V[idx] + stepper.change_at(V, idx)).astype(DTYPE)))
                changed = np.abs(new - flat_V[idx]) > tol
                if commit_small:
                    flat_V[idx] = new
                else:
                    flat_V[idx[changed]] = new[changed]
                stats.sweeps += 1
                stats.point_updates += len(idx)
                mask = np.zeros(V.size, dtype=bool)
                mask[idx[changed]] = True
                queue = np.flatnonzero(dilate(mask.reshape(V.shape)) & ~frozen)
            stats.queue_empty = not queue.size
        checked = time.perf_counter()
        r = downward_residual(V, l, stepper, frozen, backend)
        stats.residual_checks += 1
        stats.residual_evaluations += allowed_count
        stats.residual_max = float(r.max())
        region = r > tol
        stats.residual_above_tol = int(region.sum())
        stats.residual_seconds += time.perf_counter() - checked
        if not np.isfinite(r).all():
            stats.stop_reason = "nonfinite_residual"
            break
        stats.converged = stats.residual_above_tol == 0
        if stats.converged:
            stats.stop_reason = "residual_tolerance"
            break
        if stats.sweeps >= max_sweeps:
            stats.stop_reason = "max_sweeps"
            break
        if not residual_reactivation:
            stats.stop_reason = "queue_empty_with_residual"
            break
        stats.reactivations += 1
        queue = np.flatnonzero(region)
    if track_nodes:
        stats.unique_nodes = int(visited.sum())
    stats.seconds = time.perf_counter() - start
    return V, stats


def direct_solve(l: np.ndarray, stepper: Stepper, horizon: float) -> np.ndarray:
    """The tube of l over ``horizon`` with the same step everywhere (the reference)."""
    V = np.array(l, dtype=DTYPE, copy=True)
    for _ in range(int(math.ceil(horizon / float(stepper.dt) - 1e-9))):
        V = stepper.step(V, l)
    return V


def rectangles_plane(grid: WindowGrid, frames, alpha: float) -> np.ndarray:
    """rectangles_terminal on the x-y plane of the window only (it does not depend on theta or v)."""
    X, Y = np.meshgrid(*grid.axes()[:2], indexing="ij")
    out = np.full(X.shape, np.inf)
    sa = math.sqrt(alpha)
    for c, hl, hw, beta in frames:
        dx, dy = X - c[0], Y - c[1]
        xl = math.cos(beta) * dx + math.sin(beta) * dy
        yl = -math.sin(beta) * dx + math.cos(beta) * dy
        out = np.minimum(out, np.maximum(np.abs(xl) - hl, sa * (np.abs(yl) - hw)))
    return out


def rectangles_terminal(grid: WindowGrid, frames, alpha: float) -> np.ndarray:
    """
    l of the union of rectangles (center, half length, half width, angle) on the window, in the linear encoding
    of the primitives: max(|x_l| - half_len, sqrt(alpha) (|y_l| - half_wid)), the min over the rectangles.
    Every theta (and v, on a 4D window) has the same value.
    """
    X, Y = np.meshgrid(*grid.axes()[:2], indexing="ij")
    out = np.full(X.shape, np.inf)
    sa = math.sqrt(alpha)
    for c, hl, hw, beta in frames:
        dx, dy = X - c[0], Y - c[1]
        xl = math.cos(beta) * dx + math.sin(beta) * dy
        yl = -math.sin(beta) * dx + math.cos(beta) * dy
        out = np.minimum(out, np.maximum(np.abs(xl) - hl, sa * (np.abs(yl) - hw)))
    out = out.reshape(out.shape + (1,) * (len(grid.shape) - 2))
    return np.broadcast_to(out, grid.shape).astype(DTYPE)


# ---------- corners of placed faces, and their windows ----------

def _segment_distance(a0, a1, b0, b1) -> Tuple[float, np.ndarray]:
    """Distance between segments a0-a1 and b0-b1, and the midpoint of the closest pair of points (the crossing
    point, at distance 0, when they cross)."""
    da, db = a1 - a0, b1 - b0
    den = da[0] * db[1] - da[1] * db[0]
    if abs(den) > 1e-12:                                  # not parallel: do they cross inside both segments?
        w = b0 - a0
        s = (w[0] * db[1] - w[1] * db[0]) / den
        t = (w[0] * da[1] - w[1] * da[0]) / den
        if 0.0 <= s <= 1.0 and 0.0 <= t <= 1.0:
            return 0.0, a0 + s * da

    def closest(p, s0, s1):
        d = s1 - s0
        t = 0.0 if not d.any() else float(np.clip(np.dot(p - s0, d) / np.dot(d, d), 0.0, 1.0))
        return s0 + t * d
    best = (np.inf, None)
    for p, (s0, s1) in ((a0, (b0, b1)), (a1, (b0, b1)), (b0, (a0, a1)), (b1, (a0, a1))):
        q = closest(p, s0, s1)
        dist = float(np.linalg.norm(p - q))
        if dist < best[0]:
            best = (dist, (p + q) / 2.0)
    return best


def face_segments(faces):
    """The free-facing side of every placed rectangle (where the face is): (m, 2, 2) end points."""
    out = []
    for c, hl, hw, beta in faces.rectangles():
        d = np.array([math.cos(beta), math.sin(beta)])
        n = np.array([-math.sin(beta), math.cos(beta)])
        front = np.asarray(c) + hw * n
        out.append((front - hl * d, front + hl * d))
    return np.array(out).reshape(-1, 2, 2)


def find_corners(faces, gap: float = 0.3):
    """
    Points where two faces meet: every pair of faces whose free-facing sides come within ``gap`` (model units),
    as (point, i, j). Faces that meet at an end, cross, or nearly touch all count.
    """
    seg = face_segments(faces)
    out = []
    for i in range(len(seg)):
        for j in range(i + 1, len(seg)):
            dist, point = _segment_distance(seg[i][0], seg[i][1], seg[j][0], seg[j][1])
            if dist <= gap:
                out.append((point, i, j))
    return out


def corner_concave(faces, corners) -> np.ndarray:
    """
    For corners (point, i, j) of find_corners: True at a concave corner of the obstacles (an inside corner, as
    the room corner of an L: the free space between the faces is a wedge under 180 deg, and the union leaks there
    by up to a turning radius, docs/13 of Robot-Sim), False at a convex corner of an obstacle (an outside corner,
    as the corner of a box: it leaks little). Concave when a substantial part of either face (more than a
    quarter of its length from the corner: not the stub of a short face extended to l_min) lies in front of the
    other face; faces that cross count as concave.
    """
    seg = face_segments(faces)
    normals = [np.array([-math.sin(b), math.cos(b)]) for _, _, _, b in faces.rectangles()]
    out = np.zeros(len(corners), bool)
    for k, (point, i, j) in enumerate(corners):
        p = np.asarray(point, float)
        for a, b in ((i, j), (j, i)):
            L = float(np.linalg.norm(seg[b][1] - seg[b][0]))
            for q in seg[b]:
                if np.linalg.norm(q - p) > 0.25 * L and float(normals[a] @ (q - p)) > 1e-3 * max(L, 1e-9):
                    out[k] = True
    return out


@dataclass
class CornerWindow:
    """
    The corrected value on one window: ``value`` (window grid shape) and dV/dtheta. Used only inside the window
    shrunk by ``edge`` (model units), where the window edge does not reach.
    """
    grid: WindowGrid
    value: np.ndarray
    edge: float
    faces: Tuple[int, ...]
    corners: int
    stats: UpdateStats
    _dtheta: Optional[np.ndarray] = None
    _dv: Optional[np.ndarray] = None
    active: Optional[np.ndarray] = None  # where this solve lowered fresh U by more than tol

    def active_on(self, grid):
        """Nearest old activity on the new XY grid. Ignore non-overlap and incompatible state axes."""
        old = self.grid
        if (self.active is None or old.shape[2:] != grid.shape[2:]
                or not np.array_equal(old.lo[2:], grid.lo[2:])
                or not np.array_equal(old.dx[2:], grid.dx[2:])):
            return None
        axes = grid.axes()
        dst, src = [], []
        for d in (0, 1):
            f = (axes[d] - old.lo[d]) / old.dx[d]
            inside = np.flatnonzero((f >= 0) & (f <= old.n[d] - 1))
            if not inside.size:
                return None
            dst.append(inside)
            src.append(np.rint(f[inside]).astype(int))
        mask = np.zeros(grid.shape, dtype=bool)
        mask[np.ix_(*dst)] = self.active[np.ix_(*src)]
        return mask

    def covers(self, states) -> np.ndarray:
        return self.grid.contains(np.atleast_2d(states)[:, :2], self.edge)

    def values(self, states) -> np.ndarray:
        """Corrected value at the states (K, 3), or (K, 4) = (x, y, v, theta) on a 4D window; inf outside the usable
        part of the window."""
        states = np.atleast_2d(states)
        out = np.full(len(states), np.inf)
        inside = self.covers(states)
        if inside.any():
            out[inside] = self.grid.interpolate(self.value, states[inside])
        return out

    def grid_values(self, states) -> np.ndarray:
        """The value anywhere on the window (also near its edge), inf outside it: for warm starts."""
        states = np.atleast_2d(states)
        out = np.full(len(states), np.inf)
        inside = self.grid.contains(states[:, :2])
        if inside.any():
            out[inside] = self.grid.interpolate(self.value, states[inside])
        return out

    def dtheta(self, states) -> np.ndarray:
        """dV/dtheta of the corrected value (central differences, theta wraps), 0 outside the usable part."""
        if self._dtheta is None:
            v = self.value.astype(float)
            axis = v.ndim - 1                              # theta is the last dimension (3D and 4D)
            self._dtheta = (np.roll(v, -1, axis=axis) - np.roll(v, 1, axis=axis)) / (2.0 * self.grid.dx[axis])
        return self._at(self._dtheta, states)

    def dv(self, states) -> np.ndarray:
        """4D windows: dV/dv of the corrected value (central differences, one-sided at the ends of the v axis), 0
        outside the usable part."""
        if self._dv is None:
            self._dv = np.gradient(self.value.astype(float), self.grid.dx[2], axis=2)
        return self._at(self._dv, states)

    def _at(self, array, states) -> np.ndarray:
        states = np.atleast_2d(states)
        out = np.zeros(len(states))
        inside = self.covers(states)
        if inside.any():
            out[inside] = self.grid.interpolate(array, states[inside])
        return out


@dataclass
class WindowSpec:
    """A window to correct: its grid, the faces that reach into it (indices), and its corners (point, i, j)."""
    grid: WindowGrid
    faces: Tuple[int, ...]
    pairs: list

    def key(self, faces, digits: int = 1) -> tuple:
        """Geometry of the window, rounded (model units, ``digits`` decimals): equal keys give the same correction,
        so a caller can keep solved windows while the map only jitters."""
        rects = faces.rectangles()
        r = lambda x: round(float(x), digits)
        return (r(self.grid.center[0]), r(self.grid.center[1]),
                tuple(sorted((r(rects[k][0][0]), r(rects[k][0][1]), r(rects[k][1]), r(rects[k][2]),
                              round(float(rects[k][3]) % (2 * math.pi), 2)) for k in self.faces)))


def window_defaults(v0) -> dict:
    """Window settings by dynamics (model units).  Dubins 3D: dx 0.1, reach = v T of V0, extra 1.5, edge 1.2.
    Dubins 4D: the car can stop, so how far a corner's tube reaches into free space is set by braking, not by v T:
    reach 1.5 v_max^2 / (2 a_max) (0.6 for the QBot; the tube of one face reaches 0.4 in front of it), extra 0.8,
    edge 0.6, dx 0.05 (the windows have 11 times more points per x-y cell, the v axis of V0)."""
    if v0.dynamics == "dubins_4d":
        p = v0.dynamics_params
        reach = 1.5 * max(abs(p.get("vMin", 0.0)), abs(p.get("vMax", 2.0))) ** 2 / (2.0 * abs(p.get("aMax", 1.0)))
        return {"dx": 0.05, "reach": reach, "extra": 0.8, "edge": 0.6}
    return {"dx": 0.1, "reach": v0.reach, "extra": 1.5, "edge": 1.2}


def _cost_groups(points, half: float, usable: float, edge: float, dx: float, max_half: float):
    """Greedy agglomeration of corner points into windows, by cost: a window of half width h costs its number of
    x-y points (2 ceil(h / dx) + 1)^2 (the solve time grows about as the points, Robot-Sim docs/16); a group's
    window is centred on its points' bounding box, with half width max(half, box half + usable / 2 + edge), so every
    corner keeps the cover of the "cover" grouping (usable / 2 to the usable edge). Two groups merge while one
    window, of at most ``max_half``, is cheaper than the two; the largest saving first (the first pair in row order
    on ties). All pairs at once with numpy: a few ms for 100 corners. Returns lists of indices."""
    pts = np.asarray(points, float).reshape(-1, 2)
    if len(pts) == 0:
        return []
    pad = usable / 2.0 + edge

    def window(lo, hi):
        h = np.maximum(half, 0.5 * np.max(hi - lo, axis=-1) + pad)
        return (2 * np.ceil(h / dx - 1e-9) + 1) ** 2, h

    groups = [[k] for k in range(len(pts))]
    lo, hi = pts.copy(), pts.copy()
    costs = window(lo, hi)[0]
    while len(groups) > 1:
        LO, HI = np.minimum(lo[:, None], lo[None]), np.maximum(hi[:, None], hi[None])
        cost, h = window(LO, HI)
        saving = costs[:, None] + costs[None] - cost
        saving[h > max_half] = -np.inf
        np.fill_diagonal(saving, -np.inf)
        a, b = np.unravel_index(int(np.argmax(saving)), saving.shape)
        if not saving[a, b] > 0:
            break
        a, b = min(a, b), max(a, b)
        groups[a] = groups[a] + groups[b]
        lo[a], hi[a], costs[a] = LO[a, b], HI[a, b], cost[a, b]
        del groups[b]
        lo, hi, costs = np.delete(lo, b, 0), np.delete(hi, b, 0), np.delete(costs, b)
    return groups


def corner_windows(v0, faces, dx: Optional[float] = None, gap: float = 0.3, extra: Optional[float] = None,
                   edge: Optional[float] = None, n_theta: Optional[int] = None, reach: Optional[float] = None,
                   n_v: Optional[int] = None, grouping: str = "cover", convex: bool = True,
                   max_half: Optional[float] = None):
    """
    The windows to correct for the placed faces (``PrimitiveV0.place``): one per group of corners (find_corners),
    half width reach + ``extra`` (reach: how far a corner's tube reaches, ``window_defaults``), usable half width
    half - ``edge``. ``grouping``: "cover" (default) -- corners closer than half the usable width share a window;
    "cost" -- groups merge while one larger window is cheaper than separate ones (_cost_groups; at most
    ``max_half``, default twice the standard half width), with the same cover around every corner: a whole obstacle
    in one window for the QBot (its windows are large next to its obstacles, 3-5 times faster than "cover"),
    nearby corners only for the Burger. ``convex`` False: only the concave corners (corner_concave). Unset settings
    come from ``window_defaults``; ``n_theta`` and ``n_v`` (4D) default to V0's. Returns a list of WindowSpec.
    """
    if grouping not in ("cover", "cost"):
        raise ValueError(f"grouping must be 'cover' or 'cost', got {grouping!r}")
    d = window_defaults(v0)
    dx = d["dx"] if dx is None else dx
    extra = d["extra"] if extra is None else extra
    edge = d["edge"] if edge is None else edge
    reach = d["reach"] if reach is None else reach
    corners = find_corners(faces, gap)
    if not convex and corners:
        corners = [c for c, concave in zip(corners, corner_concave(faces, corners)) if concave]
    half = reach + extra
    usable = half - edge
    groups = []
    if grouping == "cost":
        for idx in _cost_groups([c[0] for c in corners], half, usable, edge, dx,
                                2.0 * half if max_half is None else max_half):
            pts = np.array([corners[k][0] for k in idx], float)
            lo, hi = pts.min(0), pts.max(0)
            groups.append({"center": 0.5 * (lo + hi), "pairs": [corners[k] for k in idx],
                           "half": max(half, 0.5 * float(np.max(hi - lo)) + usable / 2.0 + edge)})
    else:
        for point, i, j in corners:                 # greedy: a corner joins the first group within usable / 2
            for g in groups:
                if np.linalg.norm(point - g["center"]) <= usable / 2.0:
                    g["points"].append(point)
                    g["pairs"].append((point, i, j))
                    g["center"] = np.mean(g["points"], axis=0)
                    break
            else:
                groups.append({"center": np.asarray(point, float), "points": [point], "pairs": [(point, i, j)],
                               "half": half})
    n_theta = int(v0.n[v0.heading_dim]) if n_theta is None else n_theta
    theta_min = float(v0.lo[v0.heading_dim])
    rects = faces.rectangles()
    specs = []
    four = v0.dynamics == "dubins_4d"
    for g in groups:
        if four:
            grid = WindowGrid4D.around(g["center"], g["half"], dx, n_theta,
                                       n_v=int(v0.n[2]) if n_v is None else n_v, v_min=float(v0.lo[2]),
                                       v_max=float(v0.lo[2] + v0.dx[2] * (v0.n[2] - 1)), theta_min=theta_min)
        else:
            grid = WindowGrid.around(g["center"], g["half"], dx, n_theta, theta_min)
        inside = tuple(k for k, (c, hl, hw, beta) in enumerate(rects)       # bounding circle within the window
                       if np.max(np.abs(np.asarray(c) - grid.center)) <= g["half"] + math.hypot(hl, hw))
        specs.append(WindowSpec(grid, inside, g["pairs"]))
    return specs


def solve_window(v0, faces, spec: WindowSpec, tol: float = 1e-4, edge: Optional[float] = None,
                 max_sweeps: int = 2000, previous: Optional["CornerWindow"] = None,
                 reach: Optional[float] = None, backend: str = "auto",
                 warm_start: str = "value", local_cfl: bool = False,
                 track_nodes: bool = False, halo_cells: Optional[int] = None,
                 residual_reactivation: bool = True, commit_small_changes: Optional[bool] = None,
                 speed_boundary: str = "legacy") -> "CornerWindow":
    """
    The stationary local update on one window: U_raw = min of the values of its faces from V0, l = min of their
    rectangle terminals. Cap the initializer by l before freezing nodes and computing derivative bounds:
    interpolation alone need not preserve U_raw <= l. This enforces the upper ordering, not J <= U_raw.
    It starts where the two faces of a corner switch, within reach of the corner and in front of at least one
    of them (the leaking set), not at the interpolation residual along other faces. Inside the rectangles
    the value stays at the capped initializer, which is nonpositive there.

    ``warm_start="active_set"`` keeps fresh terminal-capped U and the cold seed set. A previous window only prioritizes
    seeds near its corrections. ``"cold"`` ignores history. The legacy ``"value"`` mode caps U by interpolated
    previous values before the terminal cap. With refitted geometry or a moving grid those caps can persist below a fresh solution.

    Experimental ``backend="packed"`` groups active headings in words (4D, up to 32 headings, global CFL).
    Experimental ``local_cfl`` uses a state-dependent pseudo-time step (Numba only).
    Its finite-tolerance solution can change sign near zero. ``track_nodes`` counts
    distinct visited sites separately from repeated point updates.

    ``backend``: "numpy", "numba" (fast_brt.corner_numba) or "auto" (numba if installed), for U and the update.

    ``halo_cells`` optionally limits the updated XY padding beyond the usable
    window. This approximation is for offline boundary sensitivity tests.

    ``residual_reactivation`` closes omitted active regions after queue exhaustion.
    All passes share max_sweeps; disabling restarts is a diagnostic only and does
    not bypass the final residual check or set converged on queue exhaustion.
    ``commit_small_changes=True`` restores historical sub-tolerance writes for
    diagnostic comparisons; the default retains the initial pass and tracks
    every actual dependency change during residual closure.

    Dubins 4D (the window is a WindowGrid4D, states (x, y, v, theta) as V0): the step of Stepper4D, with the bounds of
    dV/dv taken once from U (they set the dissipation in v, a_max unless both bounds have the same sign) instead of
    on every sweep; the leaking set within ``reach`` of ``window_defaults`` (braking) of the corner.
    """
    if speed_boundary not in ("legacy", "constrained"):
        raise ValueError("speed_boundary must be legacy or constrained")
    if v0.encoding != "linear":
        raise ValueError("the corner correction needs a V0 in the linear encoding")
    if v0.dynamics not in ("dubins_3d", "dubins_4d"):
        raise NotImplementedError(f"no corner correction for {v0.dynamics!r}")
    d = window_defaults(v0)
    edge = d["edge"] if edge is None else edge
    reach = d["reach"] if reach is None else reach
    four = v0.dynamics == "dubins_4d"
    grid, rects = spec.grid, faces.rectangles()
    sub = type(faces)(*(getattr(faces, f)[list(spec.faces)] for f in ("center", "beta", "length", "half_len",
                                                                      "half_wid", "collapse", "shift")))
    use_numba = backend == "numba" or (backend == "auto" and numba_available())
    if use_numba or backend == "packed":
        from fast_brt.corner_numba import grid_min_value
        U = grid_min_value(v0, grid, sub).astype(DTYPE)
    else:
        U = v0.min_value(grid.states(), sub).reshape(grid.shape).astype(DTYPE)
    if warm_start not in ("cold", "active_set", "value"):
        raise ValueError(f"unknown warm_start {warm_start!r}")
    priority = None
    if previous is not None and warm_start == "active_set":
        priority = previous.active_on(grid)
    if previous is not None and warm_start == "value":
        U = np.minimum(U, previous.grid_values(grid.states()).reshape(grid.shape)).astype(DTYPE)
    l = rectangles_terminal(grid, [rects[k] for k in spec.faces], v0.alpha)
    # Regridding/interpolating V0 need not preserve U <= l. Enforce the
    # terminal cap BEFORE freezing obstacle/outer nodes or deriving 4D bounds;
    # otherwise a positive value inside a represented obstacle can stay frozen.
    # This restores only the upper ordering, not the unverified lower bound J <= U.
    np.minimum(U, l, out=U)
    X, Y = np.meshgrid(*grid.axes()[:2], indexing="ij")
    start = np.zeros(X.shape, dtype=bool)
    band = 1.5 * math.sqrt(v0.alpha) * grid.dx[0]
    for point, i, j in spec.pairs:
        li = rectangles_plane(grid, [rects[i]], v0.alpha).astype(DTYPE)
        lj = rectangles_plane(grid, [rects[j]], v0.alpha).astype(DTYPE)
        near = np.hypot(X - point[0], Y - point[1]) <= reach
        front = np.zeros(X.shape, dtype=bool)
        for k in (i, j):
            c, hl, hw, beta = rects[k]
            front |= (X - c[0]) * -math.sin(beta) + (Y - c[1]) * math.cos(beta) >= hw
        start |= near & front & (np.abs(li - lj) < band)
    start = dilate(np.broadcast_to(start.reshape(start.shape + (1,) * (len(grid.shape) - 2)), grid.shape).copy())
    p = v0.dynamics_params
    if four:
        a_max, w_max = abs(p.get("aMax", 1.0)), abs(p.get("wMax", 1.0))
        stepper = Stepper4D(grid, cfl_dt_4d(grid, a_max, w_max), a_max, w_max, p.get("uMode", "max"),
                            v_limits=(p.get("vMin", 0.0), p.get("vMax", 2.0)), speed_boundary=speed_boundary)
        stepper.fixed_bounds = stepper.deriv_bounds_v(U)
    else:
        stepper = Stepper(grid, cfl_dt(grid, abs(p.get("v", 1.0)), abs(p.get("wMax", 1.0))),
                          p.get("v", 1.0), p.get("wMax", 1.0), p.get("uMode", "max"))
    # Experimental ablation: freeze more exterior cells while keeping the
    # same query domain, placement, grid and spacing. Boundary effects can
    # propagate back into the usable domain, even with a nonzero halo.
    frozen_edge = 2
    if halo_cells is not None:
        if not isinstance(halo_cells, int) or halo_cells < 1:
            raise ValueError("halo_cells must be a positive integer")
        frozen_edge = max(2, int(math.floor(edge / grid.dx[0] + 1e-9)) - halo_cells)
    V, stats = stationary_update(U, l, stepper, tol=tol, max_sweeps=max_sweeps, edge=frozen_edge,
                                 region=start & (l > 0),
                                 frozen=l <= 0, backend=backend, priority=priority, local_cfl=local_cfl,
                                 track_nodes=track_nodes, residual_reactivation=residual_reactivation,
                                 commit_small_changes=commit_small_changes)
    active = U - V > tol if warm_start == "active_set" else None
    return CornerWindow(grid, V, edge, spec.faces, len(spec.pairs), stats, active=active)


def correct_corners(v0, faces, dx: Optional[float] = None, tol: float = 1e-4, gap: float = 0.3,
                    extra: Optional[float] = None, edge: Optional[float] = None, n_theta: Optional[int] = None,
                    max_sweeps: int = 2000):
    """Every window of the placed faces, solved (corner_windows + solve_window). Returns a list of CornerWindow."""
    return [solve_window(v0, faces, spec, tol, edge, max_sweeps)
            for spec in corner_windows(v0, faces, dx, gap, extra, edge, n_theta)]
