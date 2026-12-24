"""
Compiled (numba) stationary update of fast_brt.corner: the same Jacobi sweeps and 32-bit arithmetic as
``stationary_update`` with ``Stepper`` (Dubins 3D) or ``Stepper4D`` (Dubins 4D), so the result is bit for bit the
same, without the whole-window array operations of every numpy sweep (the dilation of the update region, the
neighbour indices). Optional: ``fast_brt.corner`` uses it when numba is importable (``backend="auto"``).
"""

import numpy as np
from numba import njit, prange

F = np.float32


@njit(cache=True)
def _derivs(V, idx, coord, n, stride, dx, periodic):
    """Left and right 1st order derivatives along one dimension (32-bit), extrapolated ghost at a non-periodic edge,
    as Stepper.change_at."""
    here = V[idx]
    if periodic:
        vp = V[idx - stride] if coord > 0 else V[idx + (n - 1) * stride]
        vn = V[idx + stride] if coord < n - 1 else V[idx - (n - 1) * stride]
    else:
        vp = V[idx - stride] if coord > 0 else here
        vn = V[idx + stride] if coord < n - 1 else here
    left = F((here - vp) / dx)
    right = F((vn - here) / dx)
    if not periodic:
        if coord == 0:
            ghost = F(here + F(abs(vn - here)) * F(np.sign(here)))
            left = F((here - ghost) / dx)
        if coord == n - 1:
            ghost = F(here + F(abs(here - vp)) * F(np.sign(here)))
            right = F((ghost - here) / dx)
    return left, right


@njit(cache=True)
def _new_3d(V, l, idx, n0, n1, n2, dxs, dt, cos, sin, w_max, max_mode):
    s0, s1 = n1 * n2, n2
    i = idx // s0
    rem = idx - i * s0
    j = rem // s1
    k = rem - j * s1
    l0, r0 = _derivs(V, idx, i, n0, s0, dxs[0], False)
    l1, r1 = _derivs(V, idx, j, n1, s1, dxs[1], False)
    l2, r2 = _derivs(V, idx, k, n2, 1, dxs[2], True)
    two, half = F(2), F(0.5)
    g0, g1, g2 = F((l0 + r0) / two), F((l1 + r1) / two), F((l2 + r2) / two)
    if max_mode:
        w = -w_max if g2 < 0 else w_max
    else:
        w = -w_max if g2 > 0 else w_max
    c, s = cos[k], sin[k]
    diss = F(F(r0 - l0) * abs(c))
    diss = F(diss + F(F(r1 - l1) * abs(s)))
    diss = F(diss + F(F(r2 - l2) * abs(w_max)))
    ham = F(c * g0)
    ham = F(ham + F(s * g1))
    ham = F(ham + F(w * g2))
    change = F(F(ham + F(half * diss)) * dt)
    v = V[idx]
    return min(v, min(l[idx], F(v + change)))


@njit(cache=True)
def _v_rate(v, a, v_min, v_max):
    if (v <= v_min and a < 0) or (v >= v_max and a > 0):
        return F(0)
    return a


@njit(cache=True)
def _new_4d(V, l, idx, n0, n1, n2, n3, dxs, dt, cos, sin, vaxis, a_max, w_max, v_min, v_max, lo, hi, max_mode, speed_constrained=False):
    s0, s1, s2 = n1 * n2 * n3, n2 * n3, n3
    i = idx // s0
    rem = idx - i * s0
    j = rem // s1
    rem = rem - j * s1
    kv = rem // s2
    k = rem - kv * s2
    l0, r0 = _derivs(V, idx, i, n0, s0, dxs[0], False)
    l1, r1 = _derivs(V, idx, j, n1, s1, dxs[1], False)
    l2, r2 = _derivs(V, idx, kv, n2, s2, dxs[2], False)
    l3, r3 = _derivs(V, idx, k, n3, 1, dxs[3], True)
    two, half = F(2), F(0.5)
    g0, g1, g2, g3 = F((l0 + r0) / two), F((l1 + r1) / two), F((l2 + r2) / two), F((l3 + r3) / two)
    if max_mode:
        w = -w_max if g3 < 0 else w_max
        a = -a_max if g2 < 0 else a_max
        a_lo = -a_max if lo < 0 else a_max
        a_hi = -a_max if hi < 0 else a_max
    else:
        w = -w_max if g3 > 0 else w_max
        a = -a_max if g2 > 0 else a_max
        a_lo = -a_max if lo > 0 else a_max
        a_hi = -a_max if hi > 0 else a_max
    v = vaxis[kv]
    xr, yr = F(v * cos[k]), F(v * sin[k])
    vr = _v_rate(v, a, v_min, v_max)
    alpha_v = max(abs(_v_rate(v, a_lo, v_min, v_max)), abs(_v_rate(v, a_hi, v_min, v_max)))
    speed = F(0)
    if speed_constrained:
        vm = V[idx-s2] if kv else V[idx]
        vp = V[idx+s2] if kv < n2-1 else V[idx]
        speed = F(F(a_max / dxs[2]) * F(max(vm, vp) - V[idx]))
        vr, alpha_v = F(0), F(0)
    diss = F(F(r0 - l0) * abs(xr))
    diss = F(diss + F(F(r1 - l1) * abs(yr)))
    diss = F(diss + F(F(r2 - l2) * alpha_v))
    diss = F(diss + F(F(r3 - l3) * abs(w_max)))
    ham = F(xr * g0)
    ham = F(ham + F(yr * g1))
    ham = F(ham + F(vr * g2))
    ham = F(ham + F(w * g3))
    change = F(F(ham + F(half * diss)) * dt)
    if speed_constrained:
        change = F(F(F(ham + F(half * diss)) + speed) * dt)
    value = V[idx]
    return min(value, min(l[idx], F(value + change)))


@njit(cache=True, inline="always")
def _enqueue(i, mark, nxt, count):
    # Frozen nodes remain marked for the whole solve. A queued node is reset after the sweep.
    if mark[i] == 0:
        mark[i] = 1
        nxt[count] = i
        count += 1
    return count


@njit(cache=True)
def _push_neighbours(idx, shape, strides, mark, nxt, count):
    """Same dilation as numpy, with wrapping only along theta."""
    count = _enqueue(idx, mark, nxt, count)
    for d in range(len(shape) - 1):
        step = strides[d]
        coord = (idx // step) % shape[d]
        if coord > 0:
            count = _enqueue(idx - step, mark, nxt, count)
        if coord + 1 < shape[d]:
            count = _enqueue(idx + step, mark, nxt, count)
    theta = idx % shape[-1]
    count = _enqueue(idx - 1 if theta else idx + shape[-1] - 1, mark, nxt, count)
    return _enqueue(idx + 1 if theta + 1 < shape[-1] else idx - theta, mark, nxt, count)


@njit(cache=True, inline="always")
def _push_interior(idx, sx, sy, nt, four, mark, nxt, count):
    # Standard windows have frozen x/y edges. Only velocity needs a bounds test.
    count = _enqueue(idx, mark, nxt, count)
    count = _enqueue(idx - sx, mark, nxt, count)
    count = _enqueue(idx + sx, mark, nxt, count)
    count = _enqueue(idx - sy, mark, nxt, count)
    count = _enqueue(idx + sy, mark, nxt, count)
    if four:
        vtheta = idx % sy
        if vtheta >= nt:
            count = _enqueue(idx - nt, mark, nxt, count)
        if vtheta + nt < sy:
            count = _enqueue(idx + nt, mark, nxt, count)
    theta = idx % nt
    count = _enqueue(idx - 1 if theta else idx + nt - 1, mark, nxt, count)
    return _enqueue(idx + 1 if theta + 1 < nt else idx - theta, mark, nxt, count)


@njit(cache=True, parallel=True, nogil=True)
def _sweeps(V, l, frozen, interior, queue, shape, tol, max_sweeps, four, dxs, dt, cos, sin, vaxis, a_max, w_max, v_min,
            v_max, lo, hi, max_mode, steps, visited, commit_small_changes, speed_constrained=False):
    """Jacobi sweeps from the region ``queue`` until nothing changes by more than tol: (sweeps, point updates,
    converged). V is updated in place."""
    N = V.size
    mark = frozen.astype(np.uint8)
    nxt = np.empty(N, np.int64)
    new = np.empty(N, np.float32)
    local = len(steps) > 0
    sweeps, updates = 0, 0
    count = len(queue)
    nd = len(shape)
    stride = 1
    strides = np.empty(nd, np.int64)
    for d in range(nd - 1, -1, -1):
        strides[d] = stride
        stride *= shape[d]
    # Two fixed buffers avoid an allocation and a queue copy on each Jacobi sweep.
    cur = np.empty(N, np.int64)
    cur[:count] = queue
    while count > 0 and sweeps < max_sweeps:
        for q in prange(count):                               # Jacobi: every new value from the old V
            idx = cur[q]
            if len(visited):
                visited[idx] = True  # unique queue indices in each Jacobi sweep
            step = steps[idx % len(steps)] if local else dt
            if four:
                new[q] = _new_4d(V, l, idx, shape[0], shape[1], shape[2], shape[3], dxs, step, cos, sin, vaxis,
                                 a_max, w_max, v_min, v_max, lo, hi, max_mode, speed_constrained)
            else:
                new[q] = _new_3d(V, l, idx, shape[0], shape[1], shape[2], dxs, step, cos, sin, w_max, max_mode)
        n_next = 0
        for q in range(count):
            idx = cur[q]
            # Compare residuals in units of the original global pseudo-time step.
            # Clipping and finite tolerance can still change the active set.
            threshold = tol * (steps[idx % len(steps)] / dt) if local else tol
            changed = abs(new[q] - V[idx]) > threshold
            if changed or commit_small_changes:
                V[idx] = new[q]
            if changed:
                if interior:
                    n_next = _push_interior(idx, strides[0], strides[1], shape[-1], four, mark, nxt, n_next)
                else:
                    n_next = _push_neighbours(idx, shape, strides, mark, nxt, n_next)
        sweeps += 1
        updates += count
        for q in range(n_next):
            mark[nxt[q]] = 0
        cur, nxt = nxt, cur
        count = n_next
    return sweeps, updates, count == 0


def local_steps(stepper):
    """Stationary pseudo-time steps for each (speed, heading), in flattened grid order."""
    dx = stepper.dxs
    rate = np.abs(stepper.cos) / dx[0] + np.abs(stepper.sin) / dx[1]
    if hasattr(stepper, "a_max"):
        rate = np.abs(stepper.v[:, None]) * rate[None, :] + abs(stepper.a_max) / dx[2]
    rate = rate + abs(stepper.w_max) / dx[-1]
    return np.divide(F(0.8), rate, out=np.full_like(rate, stepper.dt), where=rate > 0).ravel()


@njit(cache=True, parallel=True, nogil=True)
def _residual(V, l, frozen, shape, four, dxs, dt, cos, sin, vaxis, a_max, w_max,
              v_min, v_max, lo, hi, max_mode, speed_constrained=False):
    """Read-only global-step downward residual, using the update's exact stencil."""
    out = np.zeros(V.size, np.float32)
    for idx in prange(V.size):
        if not frozen[idx]:
            if four:
                new = _new_4d(V, l, idx, shape[0], shape[1], shape[2], shape[3], dxs, dt,
                              cos, sin, vaxis, a_max, w_max, v_min, v_max, lo, hi, max_mode, speed_constrained)
            else:
                new = _new_3d(V, l, idx, shape[0], shape[1], shape[2], dxs, dt,
                              cos, sin, w_max, max_mode)
            out[idx] = V[idx] - new
    return out.reshape(l.shape)


def downward_residual(V, l, frozen, stepper):
    """A full unfrozen-grid check; does not modify V or count as a PDE sweep."""
    four = hasattr(stepper, "a_max")
    if four:
        lo, hi = stepper.fixed_bounds if stepper.fixed_bounds is not None else stepper.deriv_bounds_v(V)
        args = (stepper.cos, stepper.sin, stepper.v, F(stepper.a_max), F(stepper.w_max),
                F(stepper.v_min), F(stepper.v_max), F(lo), F(hi))
    else:
        args = (stepper.cos, stepper.sin, np.zeros(1, np.float32), F(0), F(stepper.w_max),
                F(0), F(0), F(0), F(0))
    return _residual(V.ravel(), np.ascontiguousarray(l, dtype=np.float32).ravel(), frozen.ravel(),
                     np.array(V.shape, dtype=np.int64), four, np.array(stepper.dxs, dtype=np.float32),
                     F(stepper.dt), *args, stepper.u_mode == "max",
                     getattr(stepper, "speed_boundary", "legacy") == "constrained").reshape(V.shape)


def stationary_sweeps(V, l, frozen, region, stepper, tol, max_sweeps, *, queue=None, local_cfl=False, visited=None,
                      commit_small_changes=True):
    """Run compiled sweeps on a boolean region, optionally with preordered unfrozen seed indices."""
    if queue is None:
        queue = np.flatnonzero(region & ~frozen)
    four = hasattr(stepper, "a_max")
    shape = np.array(V.shape, dtype=np.int64)
    dxs = np.array(stepper.dxs, dtype=np.float32)
    if four:
        lo, hi = stepper.fixed_bounds if stepper.fixed_bounds is not None else stepper.deriv_bounds_v(V)
        args = (stepper.cos, stepper.sin, stepper.v, F(stepper.a_max), F(stepper.w_max), F(stepper.v_min),
                F(stepper.v_max), F(lo), F(hi))
    else:
        args = (stepper.cos, stepper.sin, np.zeros(1, np.float32), F(0), F(stepper.w_max), F(0), F(0), F(0), F(0))
    flat_V, flat_l = V.reshape(-1), np.ascontiguousarray(l, dtype=np.float32).reshape(-1)
    interior = frozen[0].all() and frozen[-1].all() and frozen[:, 0].all() and frozen[:, -1].all()
    if visited is None:
        visited = np.empty(0, np.bool_)
    steps = local_steps(stepper) if local_cfl else np.empty(0, np.float32)
    return _sweeps(flat_V, flat_l, frozen.reshape(-1), interior, queue, shape, F(tol), max_sweeps, four, dxs, F(stepper.dt),
                   *args, stepper.u_mode == "max", steps, visited, commit_small_changes,
                   getattr(stepper, "speed_boundary", "legacy") == "constrained")


@njit(cache=True, parallel=True, nogil=True)
def _min_value_kernel(states, data_flat, lo, dx, n, heading, sa, reach, rel0, rel1, drop, centers, cosb, sinb,
                      collapse, shift, betas, order, out):
    """PrimitiveV0.min_value (linear encoding) for every state: the faces in ``order``, each one interpolated only
    where it can be below the running min (V >= l - drop inside the reliable part)."""
    dims = len(n)
    strides = np.empty(dims, np.int64)
    s = 1
    for d in range(dims - 1, -1, -1):
        strides[d] = s
        s *= n[d]
    for p in prange(states.shape[0]):
        i0 = np.empty(dims, np.int64)
        i1 = np.empty(dims, np.int64)
        wl = np.empty(dims)
        wh = np.empty(dims)
        best = np.inf
        for t in range(len(order)):
            k = order[t]
            dxp = states[p, 0] - centers[k, 0]
            dyp = states[p, 1] - centers[k, 1]
            x = cosb[k] * dxp + sinb[k] * dyp
            y = -sinb[k] * dxp + cosb[k] * dyp
            x = np.sign(x) * max(abs(x) - collapse[k], 0.0)
            inside = abs(x) <= rel0 and abs(y) <= rel1
            if not inside:                                  # the lower bound, no interpolation
                val = max(max(abs(x) - reach, 0.0), sa * max(abs(y) - reach, 0.0)) - shift[k]
                if val < best:
                    best = val
                continue
            ell = max(abs(x), sa * abs(y))
            if not (ell - drop - shift[k] < best):
                continue
            for d in range(dims):
                if d == 0:
                    q = x
                elif d == 1:
                    q = y
                elif d == heading:
                    q = states[p, d] - betas[k]
                else:
                    q = states[p, d]
                f = (q - lo[d]) / dx[d]
                if d == heading:
                    fd = np.mod(f, n[d])
                    base = np.floor(fd)
                    i0[d] = np.int64(base) % n[d]
                    i1[d] = (i0[d] + 1) % n[d]
                else:
                    fd = min(max(f, 0.0), n[d] - 1.0)
                    base = min(np.floor(fd), n[d] - 2.0)
                    i0[d] = np.int64(base)
                    i1[d] = i0[d] + 1
                wh[d] = fd - base
                wl[d] = 1.0 - wh[d]
            acc = 0.0
            for m in range(1 << dims):
                c0 = (m >> (dims - 1)) & 1
                weight = wh[0] if c0 else wl[0]
                flat = (i1[0] if c0 else i0[0]) * strides[0]
                for d in range(1, dims):
                    c = (m >> (dims - 1 - d)) & 1
                    weight = weight * (wh[d] if c else wl[d])
                    flat += (i1[d] if c else i0[d]) * strides[d]
                acc += weight * data_flat[flat]
            val = acc - shift[k]
            if val < best:
                best = val
        out[p] = best


def min_value(v0, states, faces) -> np.ndarray:
    """``PrimitiveV0.min_value`` compiled (linear encoding): the same pruning and multilinear interpolation, without
    the temporary arrays of every face; equal up to floating point rounding."""
    states = np.ascontiguousarray(np.atleast_2d(states), dtype=float)
    if v0.encoding != "linear" or len(faces) == 0:
        return v0.value(states, faces)
    center = states[:, :2].mean(axis=0)
    order = np.argsort(np.hypot(*(faces.center - center).T)).astype(np.int64)
    out = np.empty(len(states))
    _min_value_kernel(states, np.ascontiguousarray(v0.data).reshape(-1), v0.lo.astype(float), v0.dx.astype(float),
                      v0.n.astype(np.int64), int(v0.heading_dim), float(np.sqrt(v0.alpha)), float(v0.reach),
                      float(v0.reliable[0]), float(v0.reliable[1]), float(v0.value_drop()),
                      np.ascontiguousarray(faces.center, dtype=float), np.cos(faces.beta), np.sin(faces.beta),
                      np.asarray(faces.collapse, float), np.asarray(faces.shift, float), np.asarray(faces.beta, float),
                      order, out)
    return out


@njit(cache=True, parallel=True, nogil=True)
def _grid_min(xy, data, lo, dx, sa, reach, rel, drop, centers, cosb, sinb, collapse, shift, order,
              vi, vw, ti, tw, four, out):
    """Share planar placement across each XY column. Preserve min_value's pruning and summation order."""
    nx, ny, nv, nt = data.shape
    for p in prange(len(xy)):
        for k in order:
            rx, ry = xy[p, 0] - centers[k, 0], xy[p, 1] - centers[k, 1]
            x = cosb[k] * rx + sinb[k] * ry
            y = -sinb[k] * rx + cosb[k] * ry
            x = np.sign(x) * max(abs(x) - collapse[k], 0.0)
            if abs(x) > rel[0] or abs(y) > rel[1]:
                lower = max(max(abs(x) - reach, 0.0), sa * max(abs(y) - reach, 0.0)) - shift[k]
                for j in range(out.shape[1]):
                    out[p, j] = min(out[p, j], lower)
                continue
            bound = max(abs(x), sa * abs(y)) - drop - shift[k]
            fx = min(max((x - lo[0]) / dx[0], 0.), nx - 1.)
            fy = min(max((y - lo[1]) / dx[1], 0.), ny - 1.)
            ix, iy = min(int(fx), nx - 2), min(int(fy), ny - 2)
            wx, wy = fx - ix, fy - iy
            for j in range(out.shape[1]):
                if bound >= out[p, j]:
                    continue
                v, t = j // ti.shape[1], j % ti.shape[1]
                t0 = ti[k, t]
                t1 = t0 + 1 if t0 + 1 < nt else 0
                wt = tw[k, t]
                acc = 0.
                for corner in range(4):
                    a, b = corner // 2, corner % 2
                    w = (wx if a else 1. - wx) * (wy if b else 1. - wy)
                    row = data[ix + a, iy + b]
                    if four:
                        w0 = w * (1. - vw[v])
                        w1 = w * vw[v]
                        acc += (w0 * (1. - wt)) * row[vi[v], t0]
                        acc += (w0 * wt) * row[vi[v], t1]
                        acc += (w1 * (1. - wt)) * row[vi[v] + 1, t0]
                        acc += (w1 * wt) * row[vi[v] + 1, t1]
                    else:
                        acc += (w * (1. - wt)) * row[0, t0]
                        acc += (w * wt) * row[0, t1]
                out[p, j] = min(out[p, j], acc - shift[k])


def grid_min_value(v0, grid, faces):
    """Window-only equivalent of min_value. Heading weights depend on face and theta, not on XY."""
    if (v0.encoding != 'linear' or v0.heading_dim != len(grid.shape) - 1 or not len(faces)):
        return min_value(v0, grid.states(), faces).reshape(grid.shape)
    axes = grid.axes()
    xy = np.stack(np.meshgrid(*axes[:2], indexing='ij'), axis=-1).reshape(-1, 2)
    four = len(axes) == 4
    beta = np.asarray(faces.beta, float)
    f = ((axes[-1][None, :] - beta[:, None] - v0.lo[-1]) / v0.dx[-1]) % v0.n[-1]
    ti = np.floor(f).astype(np.int64)
    tw = f - ti
    if four:
        fv = np.clip((axes[2] - v0.lo[2]) / v0.dx[2], 0., v0.n[2] - 1.)
        vi = np.minimum(fv.astype(np.int64), v0.n[2] - 2)
        vw = fv - vi
    else:
        vi, vw = np.zeros(1, np.int64), np.zeros(1)
    out = np.full((len(xy), len(vi) * len(axes[-1])), np.inf)
    data = np.ascontiguousarray(v0.data).reshape(v0.n[0], v0.n[1], -1, v0.n[-1])
    order = np.argsort(np.hypot(*(faces.center - grid.center).T)).astype(np.int64)
    _grid_min(xy, data, v0.lo.astype(float), v0.dx.astype(float), float(np.sqrt(v0.alpha)), float(v0.reach),
              np.asarray(v0.reliable, float), float(v0.value_drop()), np.asarray(faces.center, float),
              np.cos(beta), np.sin(beta), np.asarray(faces.collapse, float), np.asarray(faces.shift, float),
              order, vi, vw, ti % v0.n[-1], tw, four, out)
    return out.reshape(grid.shape)
