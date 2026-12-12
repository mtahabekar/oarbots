"""Generate deterministic four-corner motions for an offline cloth benchmark.

Case files use metres, metres per second, and integer nanoseconds in a Z-up
world. Corner order is Blue, Silver, human right, and human left. The box is
an axis-aligned scoring volume, with its minimum and maximum in that order.
"""

import argparse
from pathlib import Path

import numpy as np


CASE_NAMES = ("hold", "lift-blue", "lower-right", "lateral-carry")
FRAME_RATE = 60
PHASE_SECONDS = 2
SHEET_SIDE_M = 0.84
INITIAL_GRIP_SPACING_M = 0.76
INITIAL_GRIP_HEIGHT_M = 0.77
INITIAL_SAG_M = 0.10
DEFAULT_BOX_HEIGHT_M = 0.32


def make_case(
    name: str, cells: int = 28, *, box_height_m: float = DEFAULT_BOX_HEIGHT_M
) -> dict[str, np.ndarray]:
    """Return a mesh, initial state, corner trajectory, and scoring box."""
    if name not in CASE_NAMES:
        raise ValueError(f"Unknown case {name!r}. Choose one of {', '.join(CASE_NAMES)}.")
    if not isinstance(cells, (int, np.integer)) or cells < 2:
        raise ValueError("Cells per side must be an integer of at least 2.")
    if not np.isfinite(box_height_m) or box_height_m <= 0:
        raise ValueError("Box height must be finite and positive.")

    # Match MaterialMesh's row-major material coordinates and triangle winding.
    vertices_per_side = cells + 1
    axis = np.linspace(0.0, 1.0, vertices_per_side)
    u, v = np.meshgrid(axis, axis)
    uv = np.column_stack((u.ravel(), v.ravel()))
    rest_positions = np.column_stack(
        (SHEET_SIDE_M * (uv - 0.5), np.zeros(len(uv)))
    )
    row, column = np.indices((cells, cells))
    bottom_left = (row * vertices_per_side + column).ravel()
    bottom_right = bottom_left + 1
    top_left = bottom_left + vertices_per_side
    top_right = top_left + 1
    triangles = np.column_stack(
        (bottom_left, bottom_right, top_right, bottom_left, top_right, top_left)
    ).reshape(-1, 3)
    pin_indices = np.array([0, cells, cells * vertices_per_side, len(uv) - 1])

    positions = rest_positions.copy()
    positions[:, :2] = INITIAL_GRIP_SPACING_M * (uv - 0.5)
    # Preserve slack at all four pins and throughout the free edges.
    sag_profile = 2.0 * (uv * (1.0 - uv)).sum(axis=1)
    positions[:, 2] = INITIAL_GRIP_HEIGHT_M - INITIAL_SAG_M * sag_profile
    motion = np.zeros((4, 3))
    if name == "lift-blue":
        motion[0, 2] = 0.06
    elif name == "lower-right":
        motion[2, 2] = -0.10
    elif name == "lateral-carry":
        positions[:, 0] -= 0.06
        motion[:, 0] = 0.12

    phase_frames = FRAME_RATE * PHASE_SECONDS
    frame_indices = np.arange(3 * phase_frames + 1)
    times_ns = np.rint(frame_indices * (1e9 / FRAME_RATE)).astype(np.int64)
    progress = np.clip((frame_indices - phase_frames) / phase_frames, 0.0, 1.0)
    # Quintic interpolation has zero velocity and acceleration at phase boundaries.
    progress = progress**3 * (10.0 + progress * (-15.0 + 6.0 * progress))
    corners = positions[pin_indices] + progress[:, None, None] * motion

    return {
        "times_ns": times_ns,
        "corners": corners,
        "positions": positions,
        "velocities": np.zeros_like(positions),
        "rest_positions": rest_positions,
        "uv": uv,
        "triangles": triangles,
        "pin_indices": pin_indices,
        "box": np.array([[-0.22, -0.22, 0.0], [0.22, 0.22, box_height_m]]),
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASE_NAMES, required=True)
    parser.add_argument("--cells", type=int, default=28, help="mesh cells per side")
    parser.add_argument("--box-height-m", type=float, default=DEFAULT_BOX_HEIGHT_M,
                        help="scoring box height in metres")
    parser.add_argument("--output", type=Path, required=True, help="output NPZ file")
    args = parser.parse_args(argv)
    try:
        case = make_case(args.case, args.cells, box_height_m=args.box_height_m)
    except ValueError as exc:
        parser.error(str(exc))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("wb") as output:
        np.savez_compressed(output, **case)


if __name__ == "__main__":
    main()
