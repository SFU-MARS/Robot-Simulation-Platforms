"""Collision target of observed occupied cells, independent of fitted faces."""
import numpy as np
from .occupancy import OCCUPIED


def occupied_cell_level(grid, xy, footprint_radius):
    """Return min_cell(signed_distance_to_closed_cell) - radius, in metres.

    Its nonpositive set is exactly the union of occupied square cells inflated
    by a circular footprint (in real arithmetic). Unknown/free cells add no
    target. This is a continuous level set, not an exact union signed distance
    inside overlaps. No raster dilation, center-only approximation, interpolation,
    fitted face or physical-scene oracle is used. Empty maps return +inf.
    """
    xy = np.asarray(xy, dtype=float)
    if xy.ndim < 1 or xy.shape[-1] != 2 or not np.isfinite(xy).all():
        raise ValueError('finite 2D query points required')
    if not np.isfinite(footprint_radius) or footprint_radius < 0:
        raise ValueError('finite nonnegative footprint radius required')
    if not np.isfinite(grid.res) or grid.res <= 0:
        raise ValueError('finite positive cell resolution required')
    result = np.full(xy.shape[:-1], np.inf)
    for i, j in np.argwhere(grid.state() == OCCUPIED):
        center = grid.origin + (np.array([j, i]) + .5) * grid.res
        q = np.abs(xy - center) - grid.res / 2
        distance = np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(axis=-1), 0)
        result = np.minimum(result, distance - footprint_radius)
    return result
