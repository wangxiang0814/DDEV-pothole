"""Short wide pit torque guard: domains, traction reserve and yaw invariance."""

import numpy as np
from ddevsim.strategies.shallow_press.short_exit import redistribute, weight, relief


def test_front_relief_guards():
    remain = np.full(4, 0.142)
    loads = np.array([2400.0, 1499.0])
    np.testing.assert_allclose(relief(remain, loads, 1.0), [900.0, 0.0])
    np.testing.assert_allclose(relief(remain, np.full(2, 1950.0), 0.5), [225.0, 225.0])
    np.testing.assert_allclose(relief(remain, loads, 0.0), 0.0)
    np.testing.assert_allclose(relief(remain + 0.10, loads, 1.0), 0.0)


def test_short_domain():
    assert weight(0.50, 1.71, 0.04, 2.1) == 1
    for args in [
        (0.58, 1.71, 0.04, 2.1),
        (0.50, 0.7, 0.04, 2.1),
        (0.50, 1.8, 0.04, 1.9),
        (0.50, 1.8, 0.03, 2.2),
        (0.50, 1.8, 0.05, 2.2),
    ]:
        assert weight(*args) == 0
    assert 0 < weight(0.55, 2.0, 0.04, 2.0) < 1


def test_side_totals_and_margins():
    rng = np.random.default_rng(42)
    for _ in range(500):
        cap = rng.uniform(0, 500, 4)
        requested = cap * rng.uniform(-1.0, 1.0, 4)
        slip = rng.uniform(-0.2, 0.3, 4)
        out = redistribute(requested, cap, slip, rng.uniform(0.05, 0.17, 4), 1.0)
        assert np.allclose(out[:2] + out[2:], requested[:2] + requested[2:])
        assert np.all(abs(out) <= cap + 1e-10)
        assert np.all(out[:2] <= requested[:2])
        assert np.all(out[:2] >= np.minimum(requested[:2], 0))
        blocked = (slip[2:] >= 0.12) | (requested[2:] < 0)
        assert np.all(out[2:][blocked] == requested[2:][blocked])


def test_no_rear_contact_no_transfer():
    x = np.array([90.0, 80.0, 0.0, 0.0])
    for cap, remain in [([300.0, 300.0, 0.0, 0.0], 0.12), ([300.0] * 4, 0.3)]:
        assert np.array_equal(
            redistribute(x, np.array(cap), np.zeros(4), np.full(4, remain), 1.0), x
        )
