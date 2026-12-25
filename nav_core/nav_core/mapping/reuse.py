"""Exact reuse of occupied-cell level sets on a fixed query grid.

This cache concerns observed geometry, not a BRT or a safety certificate.
Evidence is still integrated by OccupancyGrid on every scan. No tolerance,
obstacle-ID heuristic or permanent occupancy is introduced here.
"""
import numpy as np

from .collision import occupied_cell_level
from .occupancy import OCCUPIED


class _SelectedCells:
    def __init__(self, grid, mask):
        self.origin, self.res = grid.origin, grid.res
        self._state = np.where(mask, OCCUPIED, 0)

    def state(self):
        return self._state


class OccupiedLevelCache:
    """Reuse unchanged ell; additions use min(old ell, added-cell levels).

    Deletions or changes to grid coordinates/footprint rebuild the level set.
    Returned arrays are read-only so a caller cannot corrupt the next update.
    UNKNOWN/FREE differences do not invalidate this unknown=free geometry.
    This cache must not be used for an unknown=occupied level-set definition.
    """
    def __init__(self):
        self._mask = self._xy = self._level = self._contract = None
        self.revision = 0

    def update(self, grid, xy, footprint_radius):
        xy = np.asarray(xy, dtype=float)
        mask = grid.state() == OCCUPIED
        contract = (tuple(grid.origin), float(grid.res), mask.shape, float(footprint_radius))
        compatible = (self._contract == contract and self._xy is not None
                      and np.array_equal(xy, self._xy))
        added = mask if not compatible else mask & ~self._mask
        removed = np.zeros_like(mask) if not compatible else self._mask & ~mask
        if compatible and not added.any() and not removed.any():
            return self._level, dict(mode='reuse', added_cells=0, removed_cells=0,
                                    evaluated_cells=0, ell_changed=False, revision=self.revision)
        if compatible and not removed.any():
            new = occupied_cell_level(_SelectedCells(grid, added), xy, footprint_radius)
            level = np.minimum(self._level, new)
            mode, evaluated = 'additions_only', int(added.sum())
        else:
            level = occupied_cell_level(grid, xy, footprint_radius)
            mode, evaluated = 'rebuild', int(mask.sum())
        changed = not compatible or not np.array_equal(level, self._level)
        self.revision += int(changed)
        self._mask, self._xy, self._contract = mask.copy(), xy.copy(), contract
        level.flags.writeable = False
        self._level = level
        return level, dict(mode=mode, added_cells=int(added.sum()), removed_cells=int(removed.sum()),
                           evaluated_cells=evaluated, ell_changed=changed, revision=self.revision)
