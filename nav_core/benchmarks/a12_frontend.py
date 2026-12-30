"""Opt-in CPU acceleration for the noiseless, counts-model A1.2 experiments."""
import numpy as np
from numba import njit

from benchmarks.a12_open_loop import Sensor
from nav_core.mapping import OccupancyGrid, OCCUPIED


@njit(cache=True, nogil=True)
def _raycast(origins, half, dx, dy, limit):
    out = np.full(dx.shape[1], np.inf)
    for k in range(dx.shape[1]):
        for b in range(len(half)):
            x, y = dx[b,k], dy[b,k]
            ix = 1./(1e-12 if abs(x)<1e-12 else x)
            iy = 1./(1e-12 if abs(y)<1e-12 else y)
            x0, y0 = origins[b]
            hx, hy = half[b]
            a, b1 = (-hx-x0)*ix, (hx-x0)*ix
            c, d = (-hy-y0)*iy, (hy-y0)*iy
            near, far = max(min(a,b1), min(c,d)), min(max(a,b1),max(c,d))
            t = near if near>0. else far
            if near<=far and 0.<t<limit and t<out[k]:
                out[k] = t
    return out


class Rays:
    def __init__(self, world):
        self.boxes = world.boxes
        self.angle = np.array([b.yaw for b in self.boxes])[:,None]
        self.half = np.array([b.half for b in self.boxes],dtype=float)

    def raycast(self, pos, phis, range_max):
        # Keep NumPy trig and box transforms identical to the reference.
        origins = np.stack([b.to_local(pos)[0] for b in self.boxes])
        a = phis[None,:]-self.angle
        return _raycast(origins,self.half,np.cos(a),np.sin(a),range_max)


@njit(cache=True, nogil=True)
def _counts(hits, passes, origin, res, graze, x, y, c, s, ranges, low, high, along):
    ny,nx = hits.shape
    updates = np.zeros((ny,nx),np.uint8)
    for k,r in enumerate(ranges):
        if not (r>=low or r==np.inf):
            continue
        hit = r<high
        r = min(r,high)
        if hit:
            j = int(np.floor((x+r*c[k]-origin[0])/res))
            i = int(np.floor((y+r*s[k]-origin[1])/res))
            if 0<=i<ny and 0<=j<nx:
                updates[i,j] = 2
        for t in along:
            if t>=r-.5*res:
                break
            j = int(np.floor((x+t*c[k]-origin[0])/res))
            i = int(np.floor((y+t*s[k]-origin[1])/res))
            if 0<=i<ny and 0<=j<nx and not updates[i,j]:
                if hits[i,j]>0.:
                    cx = origin[0]+(j+.5)*res-x
                    cy = origin[1]+(i+.5)*res-y
                    if abs(c[k]*cy-s[k]*cx)>=graze*res:
                        continue
                updates[i,j]=1
    for i in range(ny):
        for j in range(nx):
            if updates[i,j]==2:
                hits[i,j]+=1.
            elif updates[i,j]==1:
                passes[i,j]+=1.


class Counts(OccupancyGrid):
    def integrate_scan(self, pose, angles, ranges, range_max, range_min=0.):
        if self.model!='counts' or self.graze is None:
            return super().integrate_scan(pose,angles,ranges,range_max,range_min)
        phi = np.asarray(angles,float)+pose[2]
        r = np.asarray(ranges,float)
        if phi.ndim!=1 or phi.shape!=r.shape:
            raise ValueError('inconsistent rays')
        along = np.arange(0.,range_max+.5*self.res,.5*self.res)
        _counts(self.hits,self.passes,self.origin,self.res,self.graze,pose[0],pose[1],
                np.cos(phi),np.sin(phi),r,range_min,range_max,along)


@njit(cache=True, nogil=True)
def _extend(level, xy, centers, half, radius):
    for i in range(level.shape[0]):
        for j in range(level.shape[1]):
            best = level[i,j]
            x,y = xy[i,j]
            for k in range(len(centers)):
                qx = abs(x-centers[k,0])-half
                qy = abs(y-centers[k,1])-half
                u,v = max(qx,0.),max(qy,0.)
                distance = np.sqrt(u*u+v*v)+min(max(qx,qy),0.)
                best = min(best,distance-radius)
            level[i,j] = best


class FixedLevel:
    """Per-sensor cache. Invalidate on removal, footprint or grid changes."""
    def __init__(self):
        self.old = self.mask = self.xy = self.spec = None
        self.revision = 0

    extend = staticmethod(_extend)

    def update(self, grid, xy, radius):
        if xy.ndim!=3 or xy.shape[-1]!=2 or not np.isfinite(xy).all() or not 0<=radius<np.inf:
            raise ValueError('invalid XY plane or radius')
        mask = grid.state()==OCCUPIED
        spec = (tuple(grid.origin),grid.res,mask.shape,radius)
        same = spec==self.spec and np.array_equal(self.xy,xy)
        added = mask & ~self.mask if same else mask
        removed = self.mask & ~mask if same else np.zeros_like(mask)
        rebuild = not same or bool(removed.any())
        cells = np.argwhere(mask if rebuild else added)
        if len(cells) or rebuild:
            level = np.full(xy.shape[:2],np.inf) if rebuild else self.old.copy()
            centers = grid.origin+(cells[:,::-1]+.5)*grid.res
            self.extend(level,xy,np.ascontiguousarray(centers),.5*grid.res,radius)
            level.flags.writeable = False
        else:
            level = self.old
        changed = not same or not np.array_equal(self.old,level)
        self.revision += int(changed)
        self.mask,self.xy,self.spec,self.old = mask,xy.copy(),spec,level
        mode = 'rebuild' if rebuild else 'additions_only' if len(cells) else 'reuse'
        return level, dict(mode=mode,added_cells=int(added.sum()),removed_cells=int(removed.sum()),
                           evaluated_cells=len(cells),ell_changed=changed,revision=self.revision)


class AcceleratedSensor(Sensor):
    def __init__(self, g, p, case, contract):
        super().__init__(g,p,case,contract)
        self.occ = Counts(*self.world.bounds(), p.map.resolution)
        self.world = Rays(self.world)
        self.cache = FixedLevel()

