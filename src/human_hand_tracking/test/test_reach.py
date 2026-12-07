import numpy as np

from human_hand_tracking.reach import corner_spans, project_into_reach

W = .84
SPANS = corner_spans(W, W)
REST = np.array([[0., 0., 1.], [W, 0., 1.], [0., W, 1.], [W, W, 1.]])


def test_grips_within_reach_are_unchanged():
    g = REST*[.98, .98, 1.]
    out, shift = project_into_reach(g, SPANS, [0., 0., 1e-4, 1e-4])
    assert np.allclose(out, g) and shift.max() == 0.


def test_robots_never_move_and_the_less_certain_hand_moves_more():
    g = REST.copy(); g[2, 1] += .05; g[3, 1] += .05            # both hands 5 cm too far from the robots
    out, shift = project_into_reach(g, SPANS, [0., 0., .01**2, .02**2], slack=0.)
    assert np.allclose(out[:2], g[:2])                         # robot grips (TF) are trusted
    for (i, j), rest in SPANS.items():
        assert np.linalg.norm(out[i]-out[j]) <= rest+1e-6
    assert shift[3] > shift[2] > 0                             # the 2 cm hand gives way more than the 1 cm hand


def test_a_missing_grip_constrains_nothing():
    g = REST.copy(); g[2] = np.nan; g[3, 1] += .05
    out, _ = project_into_reach(g, SPANS, [0., 0., 1e-4, 1e-4], slack=0.)
    assert np.isnan(out[2]).all() and np.linalg.norm(out[3]-out[1]) <= W+1e-6


def test_twin_and_estimator_get_identical_corners():
    """The twin (fabric_twin.node) and the estimator (fabric_state_estimator.node) both call this function with the
    sheet's corner spans, the robot variance 0 and the hand filter variance: same input, same corners."""
    rng = np.random.default_rng(1)
    for _ in range(50):
        g = REST+rng.normal(0, .03, (4, 3))
        var = [0., 0., *rng.uniform(1e-5, 1e-3, 2)]
        a, _ = project_into_reach(g, SPANS, var)
        b, _ = project_into_reach(g.copy(), corner_spans(W, W), list(var))
        assert np.array_equal(a, b)
