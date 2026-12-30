"""Fast CPU map and ROS callback for the simulation-only A1.4 benchmark."""
from time import monotonic
import numpy as np
from numba import njit, prange

from benchmarks.a12_frontend import Counts, FixedLevel


@njit(cache=True,nogil=True)
def extend_rows(level,xy,centers,half,radius):
    """Minimum distance to equal, axis-aligned occupied squares grouped by y."""
    if not len(centers):
        return
    ys=np.empty(len(centers))
    offset=np.empty(len(centers)+1,np.int64)
    n=0
    for k in range(len(centers)):
        if not k or centers[k,1]!=centers[k-1,1]:
            ys[n]=centers[k,1]
            offset[n]=k
            n+=1
    offset[n]=len(centers)
    ay=np.empty((level.shape[1],n))
    for j in range(level.shape[1]):
        for r in range(n):
            ay[j,r]=abs(xy[0,j,1]-ys[r])-half
    for i in prange(level.shape[0]):
        ax=np.empty(n)
        x=xy[i,0,0]
        for r in range(n):
            dx=abs(x-centers[offset[r],0])
            for k in range(offset[r]+1,offset[r+1]):
                dx=min(dx,abs(x-centers[k,0]))
            ax[r]=dx-half
        for j in range(level.shape[1]):
            best=level[i,j]
            for r in range(n):
                qx,qy=ax[r],ay[j,r]
                if max(qx,qy)-radius>=best:
                    continue
                a,b=max(qx,0.),max(qy,0.)
                d=np.sqrt(a*a+b*b)+min(max(qx,qy),0.)
                best=min(best,d-radius)
            level[i,j]=best


# Serial default and parallel variant share the same scalar arithmetic.
_parallel=njit(cache=True,nogil=True,parallel=True)(extend_rows.py_func)


class RowMinimum(FixedLevel):
    extend=staticmethod(extend_rows)

    def update(self,grid,xy,radius):
        if not np.all(xy[:,:,0]==xy[:,0:1,0]) or not np.all(xy[:,:,1]==xy[0:1,:,1]):
            raise ValueError('requires Cartesian XY grid')
        return super().update(grid,xy,radius)


class ParallelMinimum(RowMinimum):
    extend=staticmethod(_parallel)


def setup(node,align,extent):
    from fastbrt_nav.alignment import ScanAlignment
    node.grid=Counts([-extent]*2,[2*extent]*2,node.profile.map.resolution)
    node.alignment=ScanAlignment() if align else None
    node.last_result=None
    # Warm up the integration path on an independent grid before ROS callbacks.
    tmp=Counts([0.,0.],[1.,1.],node.grid.res)
    tmp.integrate_scan(np.zeros(3),np.zeros(1),np.ones(1),2.,.15)


def tick(node,limit):
    """Use original odometry, controls and publishing. No tracking or RViz in this path."""
    if node.state in ('reached','stopped') or node.pose is None:
        return
    if node.scan_time is None and not node.scans:
        return
    now=node.now()
    if max(now-node.scan_rx,now-node.odom_rx)>node.sensor_timeout:
        node.finish('stopped','silent')
        return
    p=node.profile
    x=np.r_[node.pose,np.clip(node.speed+node.speed_offset,p.model.v_min,p.model.v_max)]
    s=p.sensor
    for stamp,angles,ranges in node.scans:
        pose=node.history.at(stamp) if len(node.history) else x
        if node.alignment is not None:
            pose=node.alignment.update(pose,s,angles,ranges)
        node.grid.integrate_scan(p.sensor_pose(pose),angles,ranges,s.range,s.range_min)
        node.scan_time=stamp
    node.scans=[]
    if node.alignment is not None:
        x[:3]=node.alignment.apply(x[:3])
    d=float(np.linalg.norm(x[:2]-node.goal))
    node.last_result=dict(state=x.tolist(),goal_error=d,scan_age=now-node.scan_time,
                          odom_age=now-node.odom_stamp)
    if d<=node.goal_radius:
        node.finish('reached','goal reached')
        return
    t=monotonic()
    u=node.nominal.control(x,node.goal,node.grid)
    if limit is not None:
        u[0]=min(u[0],max(-p.model.a_max,2*(limit-x[3])))
    try:
        us=node.safety(x,u,node.grid)
    except RuntimeError as exc:
        node.finish('stopped',str(exc))
        return
    node.queue=node.commands(us,x)
    if monotonic()-node.begin>p.ctrl_dt:
        node.finish('stopped','late before publication')
        return
    node.period_start=node.now()
    node.state='driving'
    node.publish_rate()
    node.log.append((node.elapsed(),*x.tolist(),float(u[1]),node.queue[0][1],float(u[0]),float(us[0,0]),
                     node.queue[0][0],monotonic()-t,now-node.scan_time,
                     int(node.safety.history[-1]['idx']>0),node.safety.interventions,0,0,0.))
