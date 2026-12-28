import numpy as np
import pytest
from benchmarks.burger_analytic import primitive


def test_head_on():
    d = np.sqrt(3)/2 + .5/np.sqrt(20)
    z = np.array([[0., .9, -np.pi/2], [0., d, -np.pi/2], [0., 0., 0.]])
    np.testing.assert_allclose(primitive(z) - .5, [-.0890372, 0., -.5], atol=1e-7)
    np.testing.assert_allclose(primitive(z, 0), np.sqrt(20)*z[:, 1])
    np.testing.assert_allclose(primitive(z, 10), primitive(z, np.pi/2))


@pytest.mark.parametrize('time', [.08, .9, np.pi/2, 2., 4.])
def test_arc_minimum_and_trajectory_bounds(time):
    rng = np.random.default_rng(311)
    z = rng.uniform(-2, 2, (80, 3))
    val = primitive(z, time)
    np.testing.assert_allclose(val, primitive(z * [1, -1, -1], time), atol=2e-14)
    x, y, th = z.T[:, :, None]
    a = np.linspace(0, min(time, np.pi/2), 4097)

    def clearance(xp, yp):
        return np.maximum(abs(xp), np.sqrt(20)*abs(yp)).min(axis=1)

    def sampled(sign):
        return clearance(x + sign*(np.sin(th + sign*a)-np.sin(th)),
                         y - sign*(np.cos(th + sign*a)-np.cos(th)))

    gap = np.maximum(sampled(-1), sampled(1)) - val
    assert gap.min() >= -1e-12
    assert gap.max() <= np.sqrt(20)*a[1]/2 + 1e-12
    # Independent controls, exact piecewise constant turn integration.
    dt = time/1024
    da = rng.uniform(-dt, dt, (len(z), 1024))
    heading = th + np.cumsum(da, axis=1) - da/2
    length = dt*np.sinc(da/(2*np.pi))
    observed = clearance(x + np.cumsum(length*np.cos(heading), axis=1),
                         y + np.cumsum(length*np.sin(heading), axis=1))
    assert np.all(observed - np.sqrt(20)*dt <= val + 1e-12)


def test_exact_continuous_value_can_increase_under_discrete_step():
    # Page 9 of the proof note. The two neighbors suffice for a strict lower bound.
    h = np.pi/30
    center, forward, turn = primitive([[0, .9, -np.pi/2], [0, .85, -np.pi/2],
                                       [0, .9, -np.pi/2+h]])
    assert center < .411 and forward > .361 and turn > .530
    assert (forward-center)/.05 + (turn-center)/h > .13
    assert .9*np.sqrt(20) > center


def test_turn_radius_scaling():
    z = np.array([[-.4, .9, -1.3], [.2, -.1, .9]])
    expected = primitive(z, horizon=.8, alpha=7)
    actual = primitive(z*[1.5, 1.5, 1], horizon=.4, alpha=7, speed=3, turn_rate=2)
    np.testing.assert_allclose(actual, 1.5*expected, atol=1e-13)
