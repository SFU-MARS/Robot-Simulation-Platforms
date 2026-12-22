"""Continuous contact bounds for constant-speed Dubins arcs and frozen face rectangles.

Diagnostic only. Coordinates, times and angular rates are in model units (speed 1).
"""
import numpy as np

from .witness import arc_step


def arc_bounds(faces, points, rates, durations):
    """Return (possible, certain) contact for each segment of one or more paths.

    points is (..., n + 1, 2). Each segment must join the endpoints of an exact
    Dubins arc. The maximum linear interpolation error is |omega| dt² / 8.
    A chord missing every expanded rectangle excludes arc contact. Intersection
    with a contracted rectangle implies contact. Boundary contact counts.
    """
    xy = np.asarray(points, dtype=float)
    shape = xy.shape[:-2] + (xy.shape[-2]-1,)
    if not len(faces):
        return np.zeros(shape, bool), np.zeros(shape, bool)
    error = np.broadcast_to(np.abs(rates)*np.square(durations)/8, shape).reshape(-1, 1) + 1e-12
    delta = xy.reshape(-1, 2)[:, None] - faces.center
    c, s = np.cos(faces.beta), np.sin(faces.beta)
    local_shape = xy.shape[:-1] + (len(faces),)
    def chord(q):
        a = q.reshape(local_shape)
        lo, hi = a[..., :-1, :].reshape(-1, len(faces)), a[..., 1:, :].reshape(-1, len(faces))
        return .5*(lo + hi), .5*(hi - lo)
    x, dx = chord(c*delta[..., 0] + s*delta[..., 1])
    y, dy = chord(c*delta[..., 1] - s*delta[..., 0])
    # Separating axes of a box and segment: both box axes and the chord normal.
    cross = np.abs(x*dy - y*dx)
    adx, ady = np.abs(dx), np.abs(dy)
    def intersects(pad):
        w, h = faces.half_len + pad, faces.half_wid + pad
        hit = ((w >= 0) & (h >= 0) & (np.abs(x) <= w+adx) & (np.abs(y) <= h+ady)
               & (cross <= w*ady + h*adx))
        return np.any(hit, axis=1).reshape(shape)
    return intersects(error), intersects(-error)


def constant_turns(faces, z, rates, dt=.05, steps=40):
    """Test a fixed bank of constant turns. Never consult the true world or a future map."""
    rates = np.asarray(rates, float).reshape(-1, 1)
    t = np.arange(steps+1)*dt
    # Mid-chord direction and sinc give exact endpoints including the straight case.
    angle = rates*t/2
    length = t*np.sinc(angle/np.pi)
    points = z[:2] + length[..., None]*np.stack((np.cos(z[2]+angle), np.sin(z[2]+angle)), -1)
    possible, certain = arc_bounds(faces, points, rates, dt)
    return ~possible.any(axis=1), certain.any(axis=1)


def command_path(z, rates, durations):
    """Exact Dubins states along a sequence of held controls."""
    states = np.empty((len(rates)+1, 3))
    states[0] = z
    for i, (w, dt) in enumerate(zip(rates, durations)):
        states[i+1] = states[i]
        arc_step(states[i+1:i+2], np.array([w]), dt)
    return states
