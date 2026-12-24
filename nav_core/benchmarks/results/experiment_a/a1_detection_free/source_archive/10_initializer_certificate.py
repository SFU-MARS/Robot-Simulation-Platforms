"""Warm upward projection with a reference-free discrete supersolution check.

For this Cartesian positive-speed stencil, F(B)<=B plus the prescribed XY
boundary implies J_h<=B by a maximum principle. No claim is made for zero-speed
nodes, arbitrary operators/boundaries, or a merely small positive residual.
"""
from time import perf_counter
import numpy as np
from numba import njit
from .upper_envelope import _up


@njit(cache=True, inline='always')
def _proposal_up(src, i, shape, cx, cy, bt, bv):
    nx, ny, nv, nt = shape
    sx, sy = ny*nv*nt, nv*nt
    t = i % nt; v = (i//nt) % nv; h = src[i]
    xm = i-sx if cx[v,t]<0 else i+sx
    ym = i-sy if cy[v,t]<0 else i+sy
    tm = i-1 if t else i+nt-1; tp = i+1 if t<nt-1 else i-nt+1
    vm = i-nt if v else i; vp = i+nt if v<nv-1 else i
    q = _up(h+_up(abs(cx[v,t])*_up(src[xm]-h)))
    q = _up(q+_up(abs(cy[v,t])*_up(src[ym]-h)))
    q = _up(q+_up(bt*_up(max(src[tm],src[tp])-h)))
    return _up(q+_up(bv*_up(max(src[vm],src[vp])-h)))


@njit(cache=True)
def _raise(src, ell, shape, cx, cy, bt, bv, budget):
    nx, ny, nv, nt = shape; dst = src.copy()
    for sweep in range(budget):
        changed = False
        for x in range(1,nx-1):
            for y in range(1,ny-1):
                base = (x*ny+y)*nv*nt
                for k in range(nv*nt):
                    i = base+k
                    q = min(ell[i], max(src[i], _proposal_up(src,i,shape,cx,cy,bt,bv)))
                    dst[i] = q
                    changed = changed or q>src[i]
        src,dst = dst,src
        if not changed:
            return src,sweep+1
    return src,budget


@njit(cache=True)
def _check(src, ell, shape, cx, cy, bt, bv):
    nx, ny, nv, nt = shape; violation = 0.; count = 0
    for x in range(1,nx-1):
        for y in range(1,ny-1):
            base = (x*ny+y)*nv*nt
            for k in range(nv*nt):
                i = base+k
                q = min(ell[i], _proposal_up(src,i,shape,cx,cy,bt,bv))
                if q>src[i]:
                    count += 1; violation = max(violation,q-src[i])
    return violation,count


class UpwardInitializer:
    """Start at the actual cache; return a certificate only after a full check.

    B <- min(ell, max(B, rounded_up(S_h B))). Intermediate B is NOT certified.
    Terminal and initial field must share the fixed boundary. The strictly
    positive speed restriction provides the spatial escape path used in the
    comparison proof; normal-QBot with a zero-speed node is rejected.
    """
    def __init__(self, cached, terminal, operator):
        if cached.shape != operator.shape or terminal.shape != operator.shape:
            raise ValueError('shape mismatch')
        if not np.isfinite(cached).all() or not np.isfinite(terminal).all():
            raise ValueError('finite fields required')
        if np.any(cached>terminal):
            raise ValueError('terminal cap required')
        if not np.array_equal(cached[[0,-1]],terminal[[0,-1]]) or not np.array_equal(cached[:,[0,-1]],terminal[:,[0,-1]]):
            raise ValueError('common fixed XY boundary required')
        if np.min(operator.speeds)<=0 or np.min(np.maximum(abs(operator.cx),abs(operator.cy)))<=0:
            raise ValueError('certificate requires strictly positive-speed spatial escape')
        if np.max(abs(operator.cx)+abs(operator.cy)+operator.bt+operator.bv)>1-1e-12:
            raise ValueError('strict monotone CFL margin required')
        self.value = np.array(cached,dtype=np.float64,order='C',copy=True)
        self.terminal = np.array(terminal,dtype=np.float64,order='C',copy=True)
        self.operator = operator; self.seconds = 0.; self.sweeps = 0

    def check(self):
        op = self.operator
        violation,count = _check(self.value.ravel(),self.terminal.ravel(),op.shape,op.cx,op.cy,op.bt,op.bv)
        return dict(certified=count==0,positive_residual=float(violation),violating_nodes=int(count))

    def advance(self, steps):
        if not isinstance(steps,(int,np.integer)) or steps<1:
            raise ValueError('positive integer steps required')
        start = perf_counter(); op = self.operator
        flat,n = _raise(self.value.ravel(),self.terminal.ravel(),op.shape,op.cx,op.cy,op.bt,op.bv,steps)
        self.value = flat.reshape(op.shape); self.sweeps += n
        certificate = self.check()
        self.seconds += perf_counter()-start
        return certificate
