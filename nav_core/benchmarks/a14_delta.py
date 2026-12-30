"""Incremental union over the actual placement parameters used by the GPU."""
from dataclasses import fields

import numpy as np


class FaceDelta:
    """One instance per trajectory. Compare to the last changed map, never a global cache."""

    def __init__(self):
        self.previous = set()

    def select(self, faces):
        # Fixed grid and V0. These arguments determine every entry in the placement table.
        # Compare before FP32 packing. A tiny refit may cause extra work, never a tolerance skip.
        params = np.column_stack((faces.center, faces.beta, faces.collapse, faces.shift))
        if not np.isfinite(params).all():
            raise ValueError("nonfinite face placement")
        current = set()
        indices = []
        for i, key in enumerate(map(tuple, params)):
            if key not in self.previous and key not in current:
                indices.append(i)
            current.add(key)
        info = dict(total_faces=len(faces), added=len(indices),
                    retained=len(current & self.previous), dropped=len(self.previous - current))
        self.previous = current
        return type(faces)(**{f.name: getattr(faces, f.name)[indices] for f in fields(faces)}), info
