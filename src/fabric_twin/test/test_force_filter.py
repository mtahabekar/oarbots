import numpy as np
import pytest

from fabric_twin.force_filter import WristForceFilter


def run(flt, t, x):
    return np.array([flt.update(ti, xi) for ti, xi in zip(t, x)])


def test_starts_in_steady_state_and_passes_a_constant():
    flt = WristForceFilter()
    t = np.arange(0, 2, .01)
    y = run(flt, t, np.tile([1., -2., 3.], (len(t), 1)))
    np.testing.assert_allclose(y, np.tile([1., -2., 3.], (len(t), 1)), atol=1e-9)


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


def test_a_long_gap_restarts_at_the_new_sample():
    flt = WristForceFilter(max_gap_s=.1)
    run(flt, np.arange(0, 1, .01), np.zeros((100, 3)))
    assert np.allclose(flt.update(1.5, [4., 0., 0.]), [4., 0., 0.])
    assert flt.resets == 1


def test_bad_samples_are_ignored():
    flt = WristForceFilter()
    flt.update(1., [1., 1., 1.])
    assert np.allclose(flt.update(.5, [9., 9., 9.]), [1., 1., 1.])        # out of order
    assert np.allclose(flt.update(1.01, [np.nan, 0., 0.]), [1., 1., 1.])  # not finite
    assert flt.rejected == 2


def test_invalid_settings():
    with pytest.raises(ValueError):
        WristForceFilter(cutoff_hz=60.)
    with pytest.raises(ValueError):
        WristForceFilter(order=0)


def test_node_anchors_the_measured_change_to_the_twin_force_at_enable():
    import time
    from types import SimpleNamespace
    pytest.importorskip('rclpy')
    from fabric_twin.node import FabricTwinNode
    logger = SimpleNamespace(info=lambda *a: None, error=lambda *a: None)
    now = time.monotonic()
    node = SimpleNamespace(
        force_options=dict(wrist=dict(max_age_s=.25)), force_filters=[WristForceFilter(), WristForceFilter()],
        filtered=[(now, np.array([2.5, -.5, -.9])), (now, np.array([-.5, 1., -1.]))],
        forces=[(now, np.zeros(3)), (now, np.zeros(3))], wrist_cbf=True, wrist_tare=None,
        mechanics=SimpleNamespace(world=lambda: np.array([[.5, .3, -.5], [-.2, 0., -.3], [0, 0, 0], [0, 0, 0]])),
        get_logger=lambda: logger,
        cloth=SimpleNamespace(vector_to_twin=lambda v: -np.asarray(v)),       # any fixed frame change
        cbf=SimpleNamespace(controller=SimpleNamespace(measured_forces=None)))
    for name in ('fresh_filtered', 'take_wrist_tare', 'wrist_forces'):
        setattr(node, name, getattr(FabricTwinNode, name).__get__(node))
    FabricTwinNode.take_wrist_tare(node)
    node.filtered[0] = (time.monotonic(), np.array([3.5, -.5, -.9]))    # +1 N along x on Blue after the press
    node.filtered[1] = (time.monotonic()-1., np.array([9., 9., 9.]))   # Silver stale -> model fallback
    report = FabricTwinNode.measured_to_cbf(node)
    forces = node.cbf.controller.measured_forces
    np.testing.assert_allclose(forces[0], -np.array([1.5, .3, -.5]))
    assert np.isnan(forces[1:]).all()
    assert report['tared'] and report['used'][1] is None
