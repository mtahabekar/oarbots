"""Time a four-corner rollout and score it against a reference rollout."""

import argparse
import hashlib
import json
from pathlib import Path
import platform
import sys
from zipfile import BadZipFile

import numpy as np


FRAME_BUDGET_MS = 1000 / 60
PIN_TOLERANCE_M = 0.0001
CLEARANCE_THRESHOLD_M = 0.095


def timing_summary(frame_ms: np.ndarray) -> dict:
    if (frame_ms.ndim != 1 or not frame_ms.size
            or not np.isfinite(frame_ms).all() or np.any(frame_ms < 0)):
        raise ValueError("Expected at least one finite, nonnegative frame time")
    exceedances = int(np.count_nonzero(frame_ms > FRAME_BUDGET_MS))
    return {
        "frame_count": int(frame_ms.size),
        "median_ms": float(np.median(frame_ms)),
        "p95_ms": float(np.percentile(frame_ms, 95)),
        "p99_ms": float(np.percentile(frame_ms, 99)),
        "frame_budget_ms": FRAME_BUDGET_MS,
        "frames_over_budget": exceedances,
        "fraction_over_budget": exceedances / frame_ms.size,
    }


def validate_rollout(case: dict, positions: np.ndarray) -> float:
    expected_shape = (len(case["times_ns"]), *case["positions"].shape)
    if positions.shape != expected_shape or not np.isfinite(positions).all():
        raise ValueError(f"Rollout must contain finite positions with shape {expected_shape}")
    pin_error = np.linalg.norm(positions[:, case["pin_indices"]] - case["corners"], axis=2)
    maximum_m = float(pin_error.max())
    if maximum_m > PIN_TOLERANCE_M:
        frame, corner = np.unravel_index(np.argmax(pin_error), pin_error.shape)
        raise ValueError(
            f"Pin moved {maximum_m * 1000:.3f} mm from its target at frame {frame}, "
            f"corner {corner} (limit {PIN_TOLERANCE_M * 1000:.1f} mm)"
        )
    return maximum_m


def box_clearance(positions: np.ndarray, box: np.ndarray) -> np.ndarray:
    """Minimum signed point-to-box distance for each frame, in metres."""
    lower, upper = box
    offset = np.abs(positions - (lower + upper) / 2) - (upper - lower) / 2
    outside = np.linalg.norm(np.maximum(offset, 0), axis=2)
    inside = np.minimum(offset.max(axis=2), 0)
    return (outside + inside).min(axis=1)


def clearance_trace(positions: np.ndarray, case: dict) -> np.ndarray:
    """Sample vertices, edge midpoints and face centers in bounded memory."""
    clearance = []
    for start in range(0, len(positions), 32):
        chunk = positions[start:start + 32]
        faces = chunk[:, case["triangles"]]
        edges = (faces + np.roll(faces, -1, axis=2)) / 2
        samples = np.concatenate((chunk, edges.reshape(len(chunk), -1, 3), faces.mean(axis=2)), axis=1)
        clearance.append(box_clearance(samples, case["box"]))
    return np.concatenate(clearance)


def _load(path: Path) -> dict:
    try:
        archive = np.load(path, allow_pickle=False)
        if not isinstance(archive, np.lib.npyio.NpzFile):
            raise ValueError("expected an NPZ archive")
        with archive:
            return {key: archive[key] for key in archive.files}
    except (BadZipFile, EOFError, ValueError) as error:
        raise ValueError(f"Invalid NPZ archive {path}: {error}") from error


def _case_hash(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, report: dict) -> None:
    with path.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


def _benchmark(args: argparse.Namespace) -> None:
    from experiments.nedo.solvers import rollout

    output = args.output
    summary = output.with_suffix(".json")
    if output.exists() or summary.exists():
        raise ValueError(f"Output already exists: {output} or {summary}")
    output.parent.mkdir(parents=True, exist_ok=True)
    case = _load(args.case)
    digest = _case_hash(args.case)
    report = {
        "case": args.case.name,
        "case_sha256": digest,
        "solver": args.solver,
        "device": args.device,
        "substeps": args.substeps,
        "iterations": args.iterations,
        "warmup_frames": args.warmup_frames,
        "python": platform.python_version(),
    }
    try:
        result = rollout(
            case, args.solver, substeps=args.substeps, iterations=args.iterations,
            device=args.device, warmup_frames=args.warmup_frames,
        )
        positions = np.asarray(result["positions"])
        frame_ms = np.asarray(result["frame_ms"])
        pin_error = validate_rollout(case, positions)
        if frame_ms.shape != (len(case["times_ns"]),):
            raise ValueError("Expected one frame time per timestamp")
        timing = timing_summary(frame_ms[1:])
        clearance_m = clearance_trace(positions, case)
    except (ValueError, RuntimeError, ImportError, OSError, KeyError) as error:
        _write_json(summary, {**report, "status": "failed", "error": str(error)})
        raise
    with output.open("xb") as stream:
        np.savez_compressed(
            stream, times_ns=case["times_ns"], positions=positions, frame_ms=frame_ms,
            clearance_m=clearance_m, case_sha256=np.array(digest),
        )
    _write_json(summary, {
        **report, "status": "complete", "max_pin_error_mm": pin_error * 1000,
        "timing": timing, "runtime": result["metadata"],
    })
    print(summary)


def compare_rollouts(case: dict, candidate: dict, reference: dict) -> dict:
    """Score both rollouts over their shared pre-contact interval."""
    positions = candidate["positions"]
    reference_positions = reference["positions"]
    for result in (candidate, reference):
        validate_rollout(case, result["positions"])
        if not np.array_equal(result["times_ns"], case["times_ns"]):
            raise ValueError("Rollout timestamps must match the input trace")
        if result["frame_ms"].shape != case["times_ns"].shape:
            raise ValueError("Expected one frame time per timestamp")
    candidate_gap = clearance_trace(positions, case)
    reference_gap = clearance_trace(reference_positions, case)
    sampled_contact = np.flatnonzero((candidate_gap <= 0) | (reference_gap <= 0))
    end = int(sampled_contact[0]) if sampled_contact.size else len(candidate_gap)
    # Frame zero is the supplied starting shape.
    selected = slice(1, end)
    if end <= 1:
        return {"scored_frames": 0, "first_sampled_contact_frame": end}
    center = int(np.argmin(np.linalg.norm(case["uv"] - 0.5, axis=1)))
    center_z_error = positions[selected, center, 2] - reference_positions[selected, center, 2]
    gap_error = candidate_gap[selected] - reference_gap[selected]
    under_margin = reference_gap[selected] < CLEARANCE_THRESHOLD_M
    candidate_under = candidate_gap[selected] < CLEARANCE_THRESHOLD_M
    return {
        "scored_frames": len(gap_error),
        "first_sampled_contact_frame": end if sampled_contact.size else None,
        "center_height_rmse_mm": float(np.sqrt(np.mean(center_z_error**2)) * 1000),
        "clearance_absolute_p95_mm": float(np.percentile(np.abs(gap_error), 95) * 1000),
        "clearance_overestimate_p95_mm": float(np.percentile(np.maximum(gap_error, 0), 95) * 1000),
        "clearance_threshold_m": CLEARANCE_THRESHOLD_M,
        "reference_frames_below_threshold": int(np.count_nonzero(under_margin)),
        "missed_below_threshold_frames": int(np.count_nonzero(under_margin & ~candidate_under)),
        "false_alarm_frames": int(np.count_nonzero(~under_margin & candidate_under)),
        "candidate_timing": timing_summary(candidate["frame_ms"][selected]),
        "reference_timing": timing_summary(reference["frame_ms"][selected]),
    }


def _compare(args: argparse.Namespace) -> None:
    case = _load(args.case)
    digest = _case_hash(args.case)
    candidate, reference = _load(args.candidate), _load(args.reference)
    if any(result["case_sha256"].item() != digest for result in (candidate, reference)):
        raise ValueError("Both rollouts must have been produced from the same case file")
    print(json.dumps({
        "case_sha256": digest, "candidate": args.candidate.name, "reference": args.reference.name,
        **compare_rollouts(case, candidate, reference),
    }, indent=2, allow_nan=False))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest="command", required=True)
    run = subcommands.add_parser("run", help="Save a rollout, raw frame times and a summary")
    run.add_argument("case", type=Path)
    run.add_argument("output", type=Path)
    run.add_argument("--solver", choices=("vbd", "nedo", "style3d"), required=True)
    run.add_argument("--device", default="cuda:0")
    run.add_argument("--substeps", type=int, default=8)
    run.add_argument("--iterations", type=int, default=6)
    run.add_argument("--warmup-frames", type=int, default=10)
    run.set_defaults(handler=_benchmark)
    compare = subcommands.add_parser("compare", help="Score a candidate against a reference")
    compare.add_argument("case", type=Path)
    compare.add_argument("candidate", type=Path)
    compare.add_argument("reference", type=Path)
    compare.set_defaults(handler=_compare)
    args = parser.parse_args()
    if args.command == "run" and args.output.suffix != ".npz":
        parser.error("run output must have an .npz suffix")
    try:
        args.handler(args)
    except (ValueError, RuntimeError, ImportError, OSError, KeyError) as error:
        print(f"benchmark: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
