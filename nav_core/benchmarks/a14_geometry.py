"""Opt-in experiments on tracked C-space faces. Physical metres until placement."""
from collections import defaultdict
import numpy as np

from nav_core.mapping.obstacles import Face
from nav_core.safety.scene import place_faces


def bevel(obstacles, grid, radius):
    """Cut protruding convex joins against support of the inflated component.

    For each outward bisector n use all occupied squares with this ID. A cut
    cannot remove an inflated square from the retained half-space. Re-placing
    V0 on shorter faces does not inherit that one-sided geometric property.
    """
    faces=list(obstacles.faces)
    centers={}
    for c in obstacles.corners:
        if not c.convex:
            continue
        i,j=c.faces
        a,b=faces[i],faces[j]
        n=a.normal+b.normal
        length=np.linalg.norm(n)
        if length<1e-10 or np.linalg.norm(a.b-b.a)>1e-8:
            continue
        n=n/length
        if c.obstacle not in centers:
            cells=np.argwhere(obstacles.labels==c.obstacle)
            centers[c.obstacle]=grid.origin+(cells[:,::-1]+.5)*grid.res
        points=centers[c.obstacle]
        if not len(points):
            continue
        limit=(points@n).max()+.5*grid.res*np.abs(n).sum()+radius
        extra=a.b@n-limit
        if extra<=1e-9:
            continue
        # Only clip when the two intersections are internal to the current segments.
        da,db=a.b-a.a,b.a-b.b
        if min(da@n,db@n)<=extra+1e-9:
            continue
        left=a.b-da*(extra/(da@n))
        right=b.a-db*(extra/(db@n))
        if min(np.linalg.norm(left-a.a),np.linalg.norm(right-b.b),
               np.linalg.norm(left-right))<grid.res:
            continue
        faces[i]=Face(c.obstacle,a.a,left,a.normal)
        faces[j]=Face(c.obstacle,right,b.b,b.normal)
        faces.append(Face(c.obstacle,left,right,n))
    return faces


def place(gate,segments):
    convert=gate.units.pos_to_model
    ends=[(convert(f.a),convert(f.b),f.normal) for f in segments]
    return place_faces(gate.v0,ends,gate.placement,gate.max_side_len)


def first_reports(segments,events):
    ids={e.obstacle for e in events if e.kind=='new'}
    return [f for f in segments if f.obstacle in ids]


def endpoints(segments):
    result=defaultdict(list)
    for f in segments:
        result[f.obstacle].extend((f.a,f.b))
    return {i:np.asarray(p) for i,p in result.items()}


def jump(old,new):
    """Symmetric Hausdorff distance between endpoint sets of persistent IDs."""
    value=0.
    for i in old.keys() & new.keys():
        dist=np.linalg.norm(old[i][:,None]-new[i][None],axis=2)
        value=max(value,dist.min(axis=0).max(),dist.min(axis=1).max())
    return float(value)


class Discovery:
    """Inject bootstrap faces once, then only first reports of unseen component IDs."""
    def __init__(self):
        self.seen=set()

    def choose(self,segments,events,first):
        selected=segments if first else [f for f in first_reports(segments,events)
                                         if f.obstacle not in self.seen]
        self.seen.update(f.obstacle for f in selected)
        return selected
