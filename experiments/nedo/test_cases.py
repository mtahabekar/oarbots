import numpy as np
import pytest

from experiments.nedo.cases import CASE_NAMES, main, make_case


def test_corner_order_and_axes():
    case = make_case("lift-blue", cells=4)
    np.testing.assert_array_equal(case["pin_indices"], [0, 4, 20, 24])
    np.testing.assert_array_equal(
        case["uv"][case["pin_indices"]], [[0, 0], [1, 0], [0, 1], [1, 1]]
    )
    np.testing.assert_allclose(
        case["corners"][0],
        [
            [-0.38, -0.38, 0.77],
            [0.38, -0.38, 0.77],
            [-0.38, 0.38, 0.77],
            [0.38, 0.38, 0.77],
        ],
        atol=1e-5,
    )
    np.testing.assert_allclose(
        case["corners"][-1] - case["corners"][0],
        [[0, 0, 0.06], [0, 0, 0], [0, 0, 0], [0, 0, 0]],
        atol=1e-5,
    )


@pytest.mark.parametrize("name", CASE_NAMES)
def test_reproducible_trace(name):
    first = make_case(name)
    second = make_case(name)
    assert first.keys() == second.keys()
    for field in first:
        np.testing.assert_array_equal(first[field], second[field])

    times = first["times_ns"]
    assert times[[0, 120, 240, 360]].tolist() == [0, 2_000_000_000, 4_000_000_000, 6_000_000_000]
    assert set(np.diff(times)) == {16_666_666, 16_666_667}
    assert first["corners"].shape == (361, 4, 3)
    assert first["positions"].shape == first["rest_positions"].shape == (841, 3)
    assert first["triangles"].shape == (1568, 3)
    np.testing.assert_array_equal(first["triangles"][:2], [[0, 1, 30], [0, 30, 29]])
    np.testing.assert_array_equal(first["positions"][first["pin_indices"]], first["corners"][0])
    np.testing.assert_array_equal(first["velocities"], np.zeros((841, 3)))
    np.testing.assert_array_equal(first["corners"][:121], np.broadcast_to(first["corners"][0], (121, 4, 3)))
    np.testing.assert_array_equal(first["corners"][240:], np.broadcast_to(first["corners"][-1], (121, 4, 3)))


@pytest.mark.parametrize(
    ("name", "expected"),
    [
        ("hold", np.zeros((4, 3))),
        ("lower-right", [[0, 0, 0], [0, 0, 0], [0, 0, -0.10], [0, 0, 0]]),
        ("lateral-carry", [[0.12, 0, 0]] * 4),
    ],
)
def test_case_motion(name, expected):
    corners = make_case(name, cells=2)["corners"]
    np.testing.assert_allclose(corners[-1] - corners[0], expected, atol=1e-5)


def test_cli_writes_portable_npz(tmp_path):
    output = tmp_path / "inputs" / "fixture.npz"
    main(["--case", "lower-right", "--cells", "14", "--box-height-m", "0.42", "--output", str(output)])
    with np.load(output, allow_pickle=False) as data:
        expected = make_case("lower-right", cells=14, box_height_m=0.42)
        assert set(data.files) == expected.keys()
        for field, values in expected.items():
            np.testing.assert_array_equal(data[field], values)
