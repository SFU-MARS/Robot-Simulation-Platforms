"""Option C: soft HJ rollout costs with the same external HJ-CBF projection."""
from time import perf_counter

import numpy as np


class GuidedMPPI:
    """Prepare one current Scene per period, then consume that scene exactly once."""

    def __init__(self, planner, gate, steps, buffer_m, weight):
        indices = np.asarray(steps)
        if (indices.ndim != 1 or not indices.size or indices.dtype.kind not in 'iu'
                or np.any(indices < 1) or np.any(indices > planner.H)
                or len(set(steps)) != len(steps)):
            raise ValueError('steps must be distinct one-based rollout steps within the horizon')
        if not (np.isfinite([buffer_m, weight]).all() and buffer_m > 0 and weight >= 0):
            raise ValueError('expected a positive buffer and nonnegative weight')
        self.planner, self.gate = planner, gate
        self.indices = indices - 1
        self.buffer_m, self.weight = buffer_m, weight
        self.pending = None

    def penalty(self, rollout):
        """Input (horizon, samples, state) in SI. Scene expects model units in plant order."""
        start = perf_counter()
        units = self.gate.units
        z = rollout[self.indices]
        z[..., :2] = units.pos_to_model(z[..., :2])
        z[..., 2] %= 2 * np.pi
        if self.gate.four:
            z[..., 3] = units.speed_to_model(z[..., 3])
        h = self.pending.hj_margin(z.reshape(-1, z.shape[-1])).reshape(z.shape[:2])
        h = h * units.length - self.gate.margin
        cost = self.weight * np.square(np.maximum(0., 1. - h / self.buffer_m)).sum(axis=0)
        self.hj_cost_s = perf_counter() - start
        return cost

    def control(self, x, goal, grid):
        if self.pending is not None:
            raise RuntimeError('previous proposal was not filtered')
        start = perf_counter()
        self.pending = self.gate.scene(x, grid)
        self.scene_s = perf_counter() - start
        self.hj_cost_s = 0.
        return self.planner.control(x, goal, grid, rollout_cost=self.penalty if self.weight else None)

    def filter(self, x, u, grid):
        scene, self.pending = self.pending, None
        if scene is None:
            raise RuntimeError('missing scene for this decision')
        return self.gate.apply_scene(x, u, scene)
