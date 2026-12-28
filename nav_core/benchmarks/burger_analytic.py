"""Independent free-plane Burger BRT reference. All lengths are in model units."""
import numpy as np


def primitive(states, horizon=2., alpha=20., speed=1., turn_rate=1.):
    """Unshifted linear V0 for (..., x/y/theta) states in the rectangle frame.

    Evaluate the two extreme arcs, stopping at a quarter turn. The convex
    sublevel proof applies to constant forward speed with symmetric turn bounds.
    The expression is analytic, its float64 evaluation is not an interval bound.
    """
    z = np.asarray(states, dtype=float)
    if z.ndim < 1 or z.shape[-1] != 3 or not np.isfinite(z).all():
        raise ValueError('expected finite states of shape (..., 3)')
    if not np.isfinite([horizon, alpha, speed, turn_rate]).all() or (
            horizon < 0 or min(alpha, speed, turn_rate) <= 0):
        raise ValueError('need T >= 0 and positive alpha, speed and turn rate')
    x, y, theta = np.moveaxis(z, -1, 0)
    k = np.sqrt(alpha)
    radius = speed / turn_rate
    stop = min(turn_rate * horizon, np.pi / 2)
    ex, ey = radius * np.cos(theta), radius * np.sin(theta)

    def arc(side):
        # Position = p + e sin(a) + side * n (1-cos(a)), e,n scaled by R.
        nx, ny = -side * ey, side * ex

        def level(a):
            s, d = np.sin(a), 2 * np.sin(.5 * a)**2
            return np.maximum(abs(x + ex*s + nx*d), k*abs(y + ey*s + ny*d))

        best = np.minimum(level(0.), level(stop))
        # Interior minima are stationary on a smooth branch or at x = +/- k y.
        for b, c in ((ex, -nx), (ey, -ny)):
            best = np.minimum(best, level(np.minimum(np.arctan2(b, c) % np.pi, stop)))
        for weight in (-k, k):
            a = x + weight*y + (nx + weight*ny)
            b, c = ex + weight*ey, -(nx + weight*ny)
            phase = np.arctan2(b, c)
            # Clipping an absent root only adds a valid point on the arc.
            angle = np.arccos(np.clip(-a / np.hypot(b, c), -1., 1.))
            for root in (phase-angle, phase+angle):
                best = np.minimum(best, level(np.minimum(root % (2*np.pi), stop)))
        return best

    return np.maximum(arc(-1), arc(1))
