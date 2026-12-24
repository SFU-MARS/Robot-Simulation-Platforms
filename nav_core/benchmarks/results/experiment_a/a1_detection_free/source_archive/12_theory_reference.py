"""Offline monotone reference for discrete initialization/local-execution tests.

This does not replace the navigation kernel. Arrays have shape (x,y,v,theta),
with a singleton v axis for Burger. XY Dirichlet data must be identical across
all initializers; theta is periodic. At speed endpoints an unavailable neighbor
is the current node (state-constrained one-sided control). No sign ghost, no
initializer-dependent dissipation, no obstacle-interior freezing.
"""
from dataclasses import dataclass
from time import perf_counter

import numpy as np
from numba import njit


@njit(cache=True)
def _proposal(src, i, nx, ny, nv, nt, cx, cy, bt, bv):
    t = i % nt
    v = (i // nt) % nv
    sy, sx = nv * nt, ny * nv * nt
    here = src[i]
    xm = i - sx if cx[v, t] < 0 else i + sx
    ym = i - sy if cy[v, t] < 0 else i + sy
    tm = i - 1 if t else i + nt - 1
    tp = i + 1 if t + 1 < nt else i - nt + 1
    vm = i - nt if v else i
    vp = i + nt if v + 1 < nv else i
    return (here + abs(cx[v, t]) * (src[xm] - here)
            + abs(cy[v, t]) * (src[ym] - here)
            + bt * (max(src[tm], src[tp]) - here)
            + bv * (max(src[vm], src[vp]) - here))


@njit(cache=True)
def _full(src, term, shape, cx, cy, bt, bv, tol, budget, descending):
    nx, ny, nv, nt = shape
    dst = src.copy()
    largest_increase = 0.
    evaluations = 0
    for sweep in range(budget):
        change = 0.
        for x in range(1, nx - 1):
            for y in range(1, ny - 1):
                base = (x * ny + y) * nv * nt
                for k in range(nv * nt):
                    i = base + k
                    q = min(term[i], _proposal(src, i, nx, ny, nv, nt, cx, cy, bt, bv))
                    largest_increase = max(largest_increase, q - src[i])
                    if descending:
                        q = min(src[i], q)
                    change = max(change, abs(q - src[i]))
                    dst[i] = q
        evaluations += (nx - 2) * (ny - 2) * nv * nt
        src, dst = dst, src
        if change <= tol:
            return src, sweep + 1, evaluations, largest_increase
    return src, budget, evaluations, largest_increase


@njit(cache=True)
def _active(src, term, shape, cx, cy, bt, bv, tol, budget):
    nx, ny, nv, nt = shape
    sy, sx = nv * nt, ny * nv * nt
    pending = np.ones(src.size, np.bool_)
    nxt = np.zeros(src.size, np.bool_)
    changed = np.empty(src.size, np.int64)
    values = np.empty(src.size, np.float64)
    evaluations = 0
    for sweep in range(budget):
        count = 0
        # Jacobi proposals first; commit only after every pending node is read.
        for x in range(1, nx - 1):
            for y in range(1, ny - 1):
                base = (x * ny + y) * nv * nt
                for k in range(nv * nt):
                    i = base + k
                    if not pending[i]:
                        continue
                    evaluations += 1
                    q = min(src[i], term[i], _proposal(src, i, nx, ny, nv, nt, cx, cy, bt, bv))
                    if src[i] - q > tol:
                        changed[count], values[count] = i, q
                        count += 1
        if not count:
            return src, sweep + 1, evaluations
        nxt[:] = False
        for j in range(count):
            i, q = changed[j], values[j]
            src[i] = q
            t, v = i % nt, (i // nt) % nv
            nxt[i] = True
            nxt[i - sx] = nxt[i + sx] = True
            nxt[i - sy] = nxt[i + sy] = True
            nxt[i - 1 if t else i + nt - 1] = True
            nxt[i + 1 if t + 1 < nt else i - nt + 1] = True
            if v:
                nxt[i - nt] = True
            if v + 1 < nv:
                nxt[i + nt] = True
        pending, nxt = nxt, pending
    return src, budget, evaluations


@dataclass
class MonotoneReference:
    """A convex max-neighbor stencil; positive control maximizes safety value."""
    shape: tuple
    dx: float
    dy: float
    theta: np.ndarray
    speeds: np.ndarray
    w_max: float = 1.
    a_max: float = 0.
    cfl: float = .8

    def __post_init__(self):
        nx, ny, nv, nt = self.shape
        if min(nx, ny) < 3 or nt < 3 or nv < 1:
            raise ValueError('invalid grid')
        if len(self.speeds) != nv or len(self.theta) != nt:
            raise ValueError('axis size mismatch')
        if not (0 < self.cfl <= 1) or min(self.dx, self.dy) <= 0:
            raise ValueError('invalid CFL or grid spacing')
        if min(self.w_max, self.a_max) < 0:
            raise ValueError('negative control bound')
        if nv == 1 and self.a_max:
            raise ValueError('acceleration needs a speed axis')
        dtheta = 2 * np.pi / nt
        if not np.allclose(np.diff(self.theta), dtheta):
            raise ValueError('theta must be uniformly spaced with no repeated endpoint')
        dv = self.speeds[1] - self.speeds[0] if nv > 1 else 1.
        if nv > 1 and (dv <= 0 or not np.allclose(np.diff(self.speeds), dv)):
            raise ValueError('speed must be increasing and uniformly spaced')
        vmax = float(np.max(np.abs(self.speeds)))
        self.dt = self.cfl / (vmax / self.dx + vmax / self.dy
                             + self.w_max / dtheta + self.a_max / dv)
        self.cx = self.dt * self.speeds[:, None] * np.cos(self.theta)[None, :] / self.dx
        self.cy = self.dt * self.speeds[:, None] * np.sin(self.theta)[None, :] / self.dy
        self.bt, self.bv = self.dt * self.w_max / dtheta, self.dt * self.a_max / dv
        self.center_weight_min = float(np.min(1 - abs(self.cx) - abs(self.cy) - self.bt - self.bv))
        if self.center_weight_min < -1e-14:
            raise ValueError('non-monotone CFL')

    def step_numpy(self, W, ell):
        """Independent vectorized stencil; outer XY values stay fixed."""
        out = W.copy()
        h = W[1:-1, 1:-1]
        cx, cy = self.cx, self.cy
        xnb = np.where(cx >= 0, W[2:, 1:-1], W[:-2, 1:-1])
        ynb = np.where(cy >= 0, W[1:-1, 2:], W[1:-1, :-2])
        tn = np.maximum(np.roll(h, 1, axis=-1), np.roll(h, -1, axis=-1))
        vn = np.maximum(np.concatenate((h[:, :, :1], h[:, :, :-1]), axis=2),
                        np.concatenate((h[:, :, 1:], h[:, :, -1:]), axis=2))
        out[1:-1, 1:-1] = np.minimum(ell[1:-1, 1:-1], h + abs(cx) * (xnb - h)
                                              + abs(cy) * (ynb - h) + self.bt * (tn - h) + self.bv * (vn - h))
        return out

    def solve(self, initial, ell, tol=1e-6, budget=30000, mode='full_g'):
        if initial.shape != self.shape or ell.shape != self.shape:
            raise ValueError('field shape mismatch')
        if mode not in ('full_f', 'full_g', 'active') or tol < 0 or budget < 1:
            raise ValueError('invalid solver settings')
        W = np.array(initial, dtype=np.float64, order='C', copy=True)
        term = np.asarray(ell, dtype=np.float64, order='C')
        if not np.isfinite(W).all() or not np.isfinite(term).all():
            raise ValueError('nonfinite field')
        start = perf_counter()
        args = (W.ravel(), term.ravel(), self.shape, self.cx, self.cy, self.bt, self.bv, tol, budget)
        if mode == 'active':
            flat, sweeps, work = _active(*args)
            increase = None
        else:
            flat, sweeps, work, increase = _full(*args, mode == 'full_g')
        W = flat.reshape(self.shape)
        # Never infer convergence from queue exhaustion alone.
        F = self.step_numpy(W, term)
        residual = float(np.max(np.maximum(W - F, 0)))
        full_residual = float(np.max(np.abs(W - F)))
        return W, dict(sweeps=int(sweeps), evaluations=int(work), seconds=perf_counter() - start,
                       residual_down=residual, residual_F=full_residual,
                       residual_per_dt=residual / self.dt,
                       converged=bool((full_residual if mode == 'full_f' else residual) <= tol * (1 + 1e-8)),
                       max_proposed_increase=increase, minimum=float(W.min()), maximum=float(W.max()))
