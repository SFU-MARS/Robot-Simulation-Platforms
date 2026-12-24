"""Reference-free, cold-seeded upper envelope with an actual cached-field floor.

Correctness baseline, NOT an algebraic transfer or an online default. Starting
from ell is essential to select the greatest cold fixed point. P remains an
obstacle/floor throughout; no direct or joint-reference field is an input.
"""
from time import perf_counter
import numpy as np
from numba import njit


@njit(cache=True, inline='always')
def _up(x):
    return np.nextafter(x, np.inf)


@njit(cache=True)
def _advance(src, floor, ell, shape, cx, cy, bt, bv, steps):
    nx, ny, nv, nt = shape
    sx, sy = ny*nv*nt, nv*nt
    dst = src.copy()
    for sweep in range(steps):
        changed = False
        for x in range(1,nx-1):
            for y in range(1,ny-1):
                base=(x*ny+y)*nv*nt
                for k in range(nv*nt):
                    i=base+k;t=k%nt;v=k//nt;h=src[i]
                    xm=i-sx if cx[v,t]<0 else i+sx
                    ym=i-sy if cy[v,t]<0 else i+sy
                    tm=i-1 if t else i+nt-1;tp=i+1 if t<nt-1 else i-nt+1
                    vm=i-nt if v else i;vp=i+nt if v<nv-1 else i
                    # Each subtraction, product and sum is rounded upward.
                    # No fastmath: the real operator uses the stored coefficients.
                    q=_up(h+_up(abs(cx[v,t])*_up(src[xm]-h)))
                    q=_up(q+_up(abs(cy[v,t])*_up(src[ym]-h)))
                    q=_up(q+_up(bt*_up(max(src[tm],src[tp])-h)))
                    q=_up(q+_up(bv*_up(max(src[vm],src[vp])-h)))
                    new=min(h,ell[i],max(floor[i],q))
                    dst[i]=new
                    changed=changed or new<h
        src,dst=dst,src
        if not changed:return src,sweep+1
    return src,steps


class CachedUpperEnvelope:
    """B^0=ell; B^+=min(B, ell, max(P, rounded_up(S_h B))).

    Shape is (x,y,v,theta). Every face must use the SAME joint boundary b.
    P is the actual placed primitive, capped by its single-face terminal.
    B-P is a nonnegative error envelope. The initial envelope is ell-P, so
    this still pays cold-grid propagation work; it is not a free warm start.
    """
    def __init__(self, cached, terminal, operator):
        if cached.shape!=operator.shape or terminal.shape!=operator.shape:
            raise ValueError('shape mismatch')
        if not np.isfinite(cached).all() or not np.isfinite(terminal).all():
            raise ValueError('finite fields required')
        if np.any(cached>terminal):raise ValueError('cap cached field by terminal first')
        if not np.array_equal(cached[[0,-1]],terminal[[0,-1]]) or not np.array_equal(cached[:,[0,-1]],terminal[:,[0,-1]]):
            raise ValueError('common fixed XY boundary required')
        total=abs(operator.cx)+abs(operator.cy)+operator.bt+operator.bv
        if np.max(total)>1-1e-12:raise ValueError('strict monotone CFL margin required')
        self.floor=np.array(cached,dtype=np.float64,order='C',copy=True)
        self.terminal=np.array(terminal,dtype=np.float64,order='C',copy=True)
        self.value=self.terminal.copy()
        self.operator=operator;self.sweeps=0;self.seconds=0.

    def advance(self, steps):
        if not isinstance(steps,(int,np.integer)) or steps<1:raise ValueError('positive integer steps required')
        op=self.operator;start=perf_counter()
        flat,n=_advance(self.value.ravel(),self.floor.ravel(),self.terminal.ravel(),op.shape,
                        op.cx,op.cy,op.bt,op.bv,steps)
        self.value=flat.reshape(op.shape);self.sweeps+=n;self.seconds+=perf_counter()-start
        return self.value
