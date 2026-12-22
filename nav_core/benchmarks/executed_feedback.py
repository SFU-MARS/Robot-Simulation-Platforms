"""Executed-action MPPI ablations for both simulation models."""
import numpy as np


class Feedback:
    """Physical commands after a completed period. The MPPI buffer has already shifted."""
    def __init__(self, mode, decay=.7):
        if mode not in ('shifted', 'zero', 'decay', 'last', 'mean') or not 0 < decay < 1:
            raise ValueError('invalid MPPI feedback settings')
        self.mode, self.decay = mode, decay
        self.count = 0

    def __call__(self, planner, nominal, applied):
        if self.mode == 'shifted' or not (np.linalg.norm((applied-nominal)/planner.high, axis=1) > 1e-9).any():
            return
        self.count += 1
        if self.mode == 'zero':
            planner.u.fill(0.)
        elif self.mode == 'decay':
            weights = self.decay ** np.arange(len(planner.u))
            correction = np.outer(weights, applied[-1]-nominal).reshape(planner.u.shape)
            np.clip(planner.u + correction, planner.low, planner.high, out=planner.u)
        else:
            # Average equal-duration substeps (four on Burger, two on QBot). The mean is a diagnostic, not an exact plant equivalent.
            planner.u[:] = applied[-1] if self.mode == 'last' else applied.mean(axis=0)
