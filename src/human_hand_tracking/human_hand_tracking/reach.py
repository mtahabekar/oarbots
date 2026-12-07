"""One grip set for the twin and the estimator: measured grips projected into the sheet's reach.

A held sheet cannot be longer between two grips than its rest length (it barely stretches). A measured
pair farther apart than that is measurement error: millimetres of it are tens of newtons of false
tension in the twin, and a stretched band in the estimator's mesh. Before 2026-12-06 the twin pulled the
human grips in (equal split, 0.2 % slack) and the estimator did not (it only narrowed its ensemble's
spread at 2 %), so whenever a glove read long the two sheets were held at different corners and the
nudging compared shapes with different boundaries.

Both now call `project_into_reach` with the same grips, variances, rest lengths and slack:

- Trust: a robot grip comes from the arm's forward kinematics and a calibrated grip point (TF, ~5 mm),
  a human grip from the glove filter (1-2 cm, more while extrapolating). Robot grips are never moved
  (variance 0).
- Each violated pair is corrected along the line between its grips, and the correction is shared
  in proportion to each grip's position variance: the projection of a Gaussian estimate onto an
  equality/inequality constraint with the covariance as metric (constrained Kalman filtering, Simon &
  Chia 2002; Simon 2010), which for distance constraints is exactly the Gauss-Seidel projection of
  position-based dynamics with inverse mass replaced by variance (Mueller et al. 2007).
- The few constraints (six pairs, two movable grips) converge in a handful of sweeps.
"""
import numpy as np

DEFAULT_SLACK = .002  # fraction of the rest length allowed beyond it (strain of a taut stand-in sheet)


def corner_spans(width_m, height_m, corner_uv=((0, 0), (1, 0), (0, 1), (1, 1))):
    """Rest length between every pair of the four held corners: {(i, j): metres}."""
    p = np.asarray(corner_uv, float)*[width_m, height_m]
    return {(i, j): float(np.linalg.norm(p[i]-p[j])) for i in range(4) for j in range(i+1, 4)}


def project_into_reach(grips, spans, variances, slack=DEFAULT_SLACK, sweeps=8):
    """Grips (4, 3) with no pair farther apart than rest*(1+slack).

    `spans`: {(i, j): rest length}. `variances`: (4,) position variance (m^2) of each grip; 0 = never
    moved, NaN rows in `grips` (unmeasured) are left alone and constrain nothing.
    Returns (projected grips, per-grip displacement in metres)."""
    grips = np.array(grips, float)
    start = grips.copy()
    var = np.nan_to_num(np.asarray(variances, float), nan=0.)
    var = np.where(var > 0, var, 0.)
    known = np.isfinite(grips).all(axis=1)
    for _ in range(sweeps):
        moved = False
        for (i, j), rest in spans.items():
            if not (known[i] and known[j]) or var[i]+var[j] <= 0:
                continue
            delta = grips[j]-grips[i]
            length = float(np.linalg.norm(delta))
            excess = length-rest*(1+slack)
            if excess <= 1e-9 or length <= 0:
                continue
            direction = delta/length
            share = excess/(var[i]+var[j])
            grips[i] += share*var[i]*direction
            grips[j] -= share*var[j]*direction
            moved = True
        if not moved:
            break
    shift = np.where(known, np.linalg.norm(np.nan_to_num(grips-start), axis=1), 0.)
    return grips, shift
