import argparse
import json

import numpy as np
import pytest

from experiments.nedo.benchmark import (
    _compare,
    box_clearance,
    compare_rollouts,
    timing_summary,
    validate_rollout,
)


def _case_and_result():
    starting_positions = np.array([
        [-0.12, -0.12, 0.33],
        [0.12, -0.12, 0.33],
        [-0.12, 0.12, 0.33],
        [0.12, 0.12, 0.33],
        [0.0, 0.0, 0.30],
    ])
    times_ns = np.array([0, 16_666_667, 33_333_333, 50_000_000])
    positions = np.tile(starting_positions, (4, 1, 1))
    case = {
        "times_ns": times_ns,
        "positions": starting_positions,
        "corners": positions[:, :4].copy(),
        "pin_indices": np.arange(4),
        "uv": np.array([[0, 0], [1, 0], [0, 1], [1, 1], [0.5, 0.5]]),
        "triangles": np.array([[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]]),
        "box": np.array([[-0.2, -0.2, 0.0], [0.2, 0.2, 0.2]]),
    }
    return case, {"positions": positions, "times_ns": times_ns, "frame_ms": np.array([0, 10, 20, 5])}


def test_budget_counts():
    timing = timing_summary(np.array([10, 16, 18, 25]))
    assert timing["frames_over_budget"] == 2
    assert timing["fraction_over_budget"] == 0.5
    assert timing["frame_budget_ms"] == pytest.approx(16.6666667)


def test_pins_and_finite_state():
    case, result = _case_and_result()
    assert validate_rollout(case, result["positions"]) == 0
    result["positions"][1, 0, 2] += 0.0002
    with pytest.raises(ValueError, match="frame 1, corner 0"):
        validate_rollout(case, result["positions"])
    result["positions"][2, 4, 0] = np.nan
    with pytest.raises(ValueError, match="finite positions"):
        validate_rollout(case, result["positions"])


def test_signed_box_distance():
    points = np.array([[[0.0, 0.0, 0.4]], [[0.0, 0.0, 0.1]], [[0.3, 0.3, 0.2]]])
    box = np.array([[-0.2, -0.2, 0], [0.2, 0.2, 0.2]])
    np.testing.assert_allclose(box_clearance(points, box), [0.2, -0.1, np.sqrt(0.02)])


def test_comparison_sees_missed_threshold_and_stops_at_sampled_contact():
    case, candidate = _case_and_result()
    reference = {**candidate, "positions": candidate["positions"].copy()}
    reference["positions"][1, 4, 2] = 0.24
    candidate["positions"][2, 4, 2] = 0.18

    comparison = compare_rollouts(case, candidate, reference)
    assert comparison["scored_frames"] == 1
    assert comparison["first_sampled_contact_frame"] == 2
    assert comparison["missed_below_threshold_frames"] == 1
    assert comparison["false_alarm_frames"] == 0
    assert comparison["clearance_overestimate_p95_mm"] == pytest.approx(60)
    assert comparison["candidate_timing"]["median_ms"] == 10


def test_immediate_contact_has_no_scored_frames():
    case, candidate = _case_and_result()
    reference = {**candidate, "positions": candidate["positions"].copy()}
    reference["positions"][1, 4, 2] = 0.19

    comparison = compare_rollouts(case, candidate, reference)
    assert comparison == {"scored_frames": 0, "first_sampled_contact_frame": 1}


def test_compare_requires_same_case(tmp_path, capsys):
    from experiments.nedo.benchmark import _case_hash

    case, result = _case_and_result()
    case_path = tmp_path / "case.npz"
    candidate_path = tmp_path / "candidate.npz"
    reference_path = tmp_path / "reference.npz"
    np.savez_compressed(case_path, **case)
    digest = _case_hash(case_path)
    np.savez_compressed(candidate_path, **result, case_sha256=np.array(digest))
    np.savez_compressed(reference_path, **result, case_sha256=np.array("another-case"))
    args = argparse.Namespace(case=case_path, candidate=candidate_path, reference=reference_path)

    with pytest.raises(ValueError, match="same case file"):
        _compare(args)
    np.savez_compressed(reference_path, **result, case_sha256=np.array(digest))
    _compare(args)
    assert json.loads(capsys.readouterr().out)["clearance_absolute_p95_mm"] == 0


def test_vbd_steps_from_supplied_sagged_state():
    pytest.importorskip("warp")
    pytest.importorskip("newton")
    from experiments.nedo.cases import make_case
    from experiments.nedo.solvers import rollout

    case = make_case("hold", cells=4)
    case["times_ns"] = case["times_ns"][:4]
    case["corners"] = case["corners"][:4]
    result = rollout(case, "vbd", device="cpu", substeps=4, warmup_frames=2)
    validate_rollout(case, result["positions"])
    center_height = result["positions"][:, 12, 2]
    assert np.max(np.abs(np.diff(center_height))) < 0.10
    assert np.min(center_height) > 0.55
