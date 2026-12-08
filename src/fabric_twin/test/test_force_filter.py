import numpy as np
import pytest

from fabric_twin.force_filter import WristForceFilter


def run(flt, t, x):
    out = [flt.update(ti, xi) for ti, xi in zip(t, x)]
    return np.array([np.full(3, np.nan) if y is None else y for y in out])


def test_starts_in_steady_state_and_passes_a_constant():
    flt = WristForceFilter()
    t = np.arange(0, 2, .01)
    y = run(flt, t, np.tile([1., -2., 3.], (len(t), 1)))
    ready = np.isfinite(y).all(axis=1)
    assert not ready[:9].any() and ready[-1]
    assert t[ready][0] >= t[8]+flt.settle-1e-9
    np.testing.assert_allclose(y[ready], np.tile([1., -2., 3.], (ready.sum(), 1)), atol=1e-9)


def test_rejects_vibration_and_keeps_the_slow_load():
    flt = WristForceFilter()
    t = np.arange(0, 10, .01)
    slow = .5*np.sin(2*np.pi*.3*t)
    vibration = 9.*np.sin(2*np.pi*12*t)
    y = run(flt, t, np.column_stack((slow+vibration, np.zeros_like(t), np.zeros_like(t))))
    settled = t > 3
    lag = flt.delay_s()
    reference = .5*np.sin(2*np.pi*.3*(t-lag))
    assert np.sqrt(np.mean((y[settled, 0]-reference[settled])**2)) < .15   # 9 N at 12 Hz -> < 0.15 N
    assert 0.1 < lag < 0.2


def test_irregular_arrivals_match_regular_ones_on_a_smooth_signal():
    t = np.arange(0, 5, .01)
    keep = np.ones(len(t), bool); keep[::3] = False                        # 20 ms gaps, as recorded
    x = np.column_stack((np.sin(t), np.cos(t), t/5))
    regular = run(WristForceFilter(), t, x)[-1]
    irregular = run(WristForceFilter(), t[keep], x[keep])[-1]
    np.testing.assert_allclose(regular, irregular, atol=2e-3)


def test_a_spike_after_a_gap_does_not_become_the_state():
    # live_125135: after the twin's rebuild gap the first sample was the arm's start-up jerk (10 N).
    flt = WristForceFilter(max_gap_s=.1)
    run(flt, np.arange(0, 1, .01), np.tile([2., 0., 0.], (100, 1)))
    t = 1.8+np.arange(80)*.01
    x = np.tile([2., 0., 0.], (80, 1)); x[0] = [10., -4.7, -.3]
    y = run(flt, t, x)
    assert flt.resets == 1
    ready = np.isfinite(y).all(axis=1)
    assert not ready[:9].any() and ready[-1]
    np.testing.assert_allclose(y[ready], np.tile([2., 0., 0.], (ready.sum(), 1)), atol=1e-9)


def test_bad_samples_are_ignored():
    flt = WristForceFilter(restart_samples=1, settle_s=0.)
    flt.update(1., [1., 1., 1.])
    assert np.allclose(flt.update(.5, [9., 9., 9.]), [1., 1., 1.])        # out of order
    assert np.allclose(flt.update(1.01, [np.nan, 0., 0.]), [1., 1., 1.])  # not finite
    assert flt.rejected == 2


def test_invalid_settings():
    with pytest.raises(ValueError):
        WristForceFilter(cutoff_hz=60.)
    with pytest.raises(ValueError):
        WristForceFilter(order=0)


def test_guard_gets_the_fresh_filtered_size_without_any_offset():
    import time
    from types import SimpleNamespace
    pytest.importorskip('rclpy')
    from fabric_twin.node import FabricTwinNode
    seen = []
    spec = SimpleNamespace(enabled=True, force_feedback=True, force_max_age_sec=.2)
    node = SimpleNamespace(
        guard=SimpleNamespace(spec=spec, filter=lambda r, h, v, c, f: (seen.append(f), (c, {}))[1]),
        measured_now=lambda: (np.zeros((2, 3)), np.zeros((2, 3)), np.zeros((2, 3))))
    now = time.monotonic()
    node.filtered = [(now, np.array([3., 4., 0.])), (now-1., np.array([9., 0., 0.]))]   # Silver stale
    FabricTwinNode.guarded(node, np.zeros((2, 3)))
    assert seen[-1][0] == pytest.approx(5.) and seen[-1][1] is None
    node.filtered = [None, None]
    FabricTwinNode.guarded(node, np.zeros((2, 3)))
    assert seen[-1] == [None, None]
    spec.force_feedback = False
    FabricTwinNode.guarded(node, np.zeros((2, 3)))
    assert seen[-1] is None
