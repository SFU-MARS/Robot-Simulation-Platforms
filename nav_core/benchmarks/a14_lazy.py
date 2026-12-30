"""Query-time evaluation of the verified point primitive minimum, CPU FP32 samples."""
import numpy as np
from numba import njit


@njit(cache=True)
def lazy_upper(plane,ids,cap,u):
    """Check dominance only for winning shifts. No verification survives a call."""
    m=cap.shape[0]//2
    ny=plane.shape[1]
    nv,nt=u.shape[2:]
    # The center test is necessary. Every other location in a tile must also pass.
    centers=np.argwhere(plane<=cap[m,m])
    status=np.zeros(len(centers),np.int8)
    high=np.empty(len(ids),np.float64)
    checked=0
    for k in range(len(ids)):
        i=ids[k]
        t,v,x,y=i%nt,i//nt%nv,i//nt//nv//ny,i//nt//nv%ny
        while True:
            best=plane[x,y]
            winner=-1
            for r in range(len(centers)):
                if status[r]<0:
                    continue
                a,b=centers[r,0],centers[r,1]
                if not (m<=a<len(plane)-m and m<=b<ny-m):
                    continue
                dx,dy=x-a+m,y-b+m
                if 0<=dx<len(cap) and 0<=dy<len(cap):
                    val=u[dx,dy,v,t]
                    if val<best:
                        best,winner=val,r
            if winner<0 or status[winner]>0:
                high[k]=best
                break
            checked+=1
            a,b=centers[winner,0],centers[winner,1]
            valid=True
            for dx in range(len(cap)):
                for dy in range(len(cap)):
                    if not plane[a-m+dx,b-m+dy]<=cap[dx,dy]:
                        valid=False
                        break
                if not valid:
                    break
            status[winner]=1 if valid else -1
            if valid:
                high[k]=best
                break
    return high,checked
