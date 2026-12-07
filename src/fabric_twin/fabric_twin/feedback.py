"""Keep the twin on the estimated sheet with a bounded corrective force (nudging).

At each estimator analysis the twin, as it was at that analysis's measurement time, is sampled at the
estimator's vertices and compared with the estimate. The difference becomes a spring-damper acceleration
(plus a slowly learned residual) at those vertices, which is lifted to the twin's particles through
material coordinates. It is a force, not a position overwrite: a jump would break constraints, inject
energy and show up in the CBF as prediction error.

Two modes.

`legacy` (the 2026-11-19..22 hardware runs): every vertex nudged, weighted by trusted_sigma^2 /
(trusted_sigma^2 + ensemble variance) times a fixed visibility factor, full 3-D error, every free particle
moved. Kept bit-for-bit so the recorded runs can be replayed as they ran. A twin.yaml written before
2026-12-06 has no `mode` and loads as legacy (node.load_twin_config).

`gated` (2026-12-06, docs/fabric_hardware2_prep.md section 4). Observation nudging as in mesoscale data
assimilation (Hoke & Anthes 1976; Stauffer & Seaman 1990), whose weight is a product of factors that
each can switch an observation off, with the gain of an optimal-interpolation analysis and a background
(gross-error) quality check (Lorenc & Hammon 1988):

  w_i = support_i * confidence_i * gain_i * robust_i       at estimator vertex i
  force_p = mass_p * edge_mask_p * lift(w * K e)            at twin particle p

- support: the vertex was observed by a camera (FabricState.OBSERVED) within max_observation_age_sec,
  weight falling linearly to 0 at that age. Inferred (never seen) and stale vertices get 0: the
  estimate there is the estimator's own physics prior, not a measurement, and nudging toward it only
  replaces one model with a coarser one.
- confidence: 0 if the estimate's standard deviation there (ensemble spread x spread_scale, floored)
  exceeds max_estimate_sigma_m. Low-confidence estimates are ignored, not down-weighted.
- gain: twin_sigma^2 / (twin_sigma^2 + estimate_sigma^2), the optimal-interpolation weight of an
  estimate with error estimate_sigma against a background (the twin) with error twin_sigma.
- robust: innovation r = |e| / sqrt(twin_sigma^2 + estimate_sigma^2); Huber weight min(1, huber_c / r)
  and 0 beyond gate_sigmas (a gross error, more likely a bad association than a twin error).
- normal_only: only the component of the error along the twin's surface normal is used. Depth cameras
  constrain the sheet across its surface; the in-plane position of the coarse mesh is barely observed,
  and pushing particles in-plane shears and twists the cloth.
- edge_mask: 0 for particles within edge_exclusion_m of any sheet edge, rising smoothly (cosine) to 1
  over edge_ramp_m. Edges curl, are hidden by hands and grippers, carry the grip-offset errors, and sit
  half a coarse cell from the nearest interior estimator vertex; the middle of the sheet is where the
  cameras see it and where it meets the obstacle.
- A whole analysis is skipped when the estimator flags it degraded (no visual factors, an unobserved
  hand, a large innovation, a collapsed ensemble or a strain violation).

The gains are lower than legacy: the corrective acceleration must stay small against gravity and the
cloth's own dynamics (Hoke & Anthes), so that the twin's physics, not the correction, shapes the sheet.
"""
from dataclasses import dataclass
import numpy as np

from .cloth import material_lift

VISIBILITY_WEIGHT = np.array([.5, 1., .25])  # legacy: inferred, observed, stale (FabricState.visibility)
OBSERVED = 1


@dataclass(frozen=True)
class FeedbackSpec:
    mode: str = 'gated'               # 'gated' (2026-12-06) or 'legacy' (as run on 2026-11-19..22)
    # Gains. Defaults are the gated values: critically damped (damping = 2 sqrt(stiffness)), relaxation
    # time about 1 s, at most 0.2 g of corrective acceleration. Legacy runs carry 25 / 6 / 150 / 5 / 5 / 20
    # explicitly in their twin.yaml.
    stiffness_per_s2: float = 4.      # acceleration per metre of position error
    damping_per_s: float = 4.         # acceleration per m/s of velocity error
    # Integral term: a slowly learned residual force field, so that a persistent error in the trusted
    # middle can be held without a large proportional gain. Bounded and leaking.
    integral_per_s3: float = 10.
    integral_limit_mps2: float = .5
    integral_leak_sec: float = 5.
    accel_limit_mps2: float = 2.
    trusted_sigma_m: float = .02      # legacy only: an estimate this uncertain gets half weight
    max_error_m: float = .25          # beyond this (p95 over the vertices used) the twin is re-placed, not nudged
    # Gated weighting (ignored in legacy mode).
    twin_sigma_m: float = .03         # the twin's own error scale (hardware: ~3 cm RMS against depth, A7)
    max_estimate_sigma_m: float = .03  # an estimate less certain than this is ignored
    spread_scale: float = 1.          # ensemble spread -> estimate error (1: the near-obstacle coverage was ~calibrated, P1)
    sigma_floor_m: float = .005       # never trust an estimate more than this
    max_observation_age_sec: float = .5
    huber_c: float = 2.5
    gate_sigmas: float = 5.
    normal_only: bool = True
    edge_exclusion_m: float = .12     # no correction within this distance (material) of any sheet edge
    edge_ramp_m: float = .06          # then rising to full over this distance
    # False: the twin is driven by the measured grips alone (an ablation baseline). The estimator
    # still runs and is still monitored for staleness; its analyses are just not applied.
    enabled: bool = True

    def validate(self):
        if self.mode not in ('gated', 'legacy'):
            raise ValueError("feedback.mode must be 'gated' or 'legacy'")
        values = [self.stiffness_per_s2, self.damping_per_s, self.accel_limit_mps2, self.trusted_sigma_m, self.max_error_m,
                  self.integral_per_s3, self.integral_limit_mps2, self.integral_leak_sec, self.twin_sigma_m,
                  self.max_estimate_sigma_m, self.spread_scale, self.sigma_floor_m, self.max_observation_age_sec,
                  self.huber_c, self.gate_sigmas, self.edge_exclusion_m, self.edge_ramp_m]
        if (not np.isfinite(values).all() or min(values) < 0 or self.trusted_sigma_m <= 0 or self.twin_sigma_m <= 0
                or self.max_estimate_sigma_m <= 0 or self.spread_scale <= 0 or self.max_observation_age_sec <= 0
                or self.huber_c <= 0 or self.gate_sigmas <= self.huber_c or self.integral_leak_sec <= 0):
            raise ValueError('Invalid feedback settings')


def edge_mask(uv, width_m, height_m, exclusion_m, ramp_m):
    """0 within `exclusion_m` of any edge (material distance), 1 beyond exclusion + ramp, cosine between."""
    uv = np.asarray(uv, float)
    d = np.minimum.reduce([uv[:, 0]*width_m, (1-uv[:, 0])*width_m, uv[:, 1]*height_m, (1-uv[:, 1])*height_m])
    if ramp_m <= 0:
        return (d > exclusion_m).astype(float)
    x = np.clip((d-exclusion_m)/ramp_m, 0., 1.)
    return .5-.5*np.cos(np.pi*x)


def grid_normals(points, rows, columns):
    """Unit normals of a row-major rows x columns point grid (central differences, one-sided at the border)."""
    p = np.asarray(points, float).reshape(rows, columns, 3)
    du, dv = np.gradient(p, axis=1), np.gradient(p, axis=0)
    n = np.cross(du, dv).reshape(-1, 3)
    return n/np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


class Nudger:
    def __init__(self, cloth, rows, columns, spec=FeedbackSpec()):
        spec.validate()
        self.cloth, self.spec, self.rows, self.columns = cloth, spec, rows, columns
        self.residual = np.zeros((rows*columns, 3))  # learned residual acceleration at the estimator's vertices
        self.lift = material_lift(cloth.uv, rows, columns)
        # The twin sampled at the estimator's vertices. The error is formed there and then
        # lifted: lifting the coarse estimate itself would flatten every curve between its
        # vertices (12 cm apart at 8 x 8) and pull the twin's finer shape toward that.
        u, v = np.meshgrid(np.linspace(0, 1, columns), np.linspace(0, 1, rows))
        nx, ny = cloth.spec.cells_x+1, cloth.spec.cells_y+1
        grid = np.lexsort((cloth.uv[:, 0], cloth.uv[:, 1]))  # particles in row-major material order
        if not np.allclose(cloth.uv[grid].reshape(ny, nx, 2)[0, :, 0], np.linspace(0, 1, nx), atol=1e-6):
            raise ValueError('Twin particles are not a regular material grid')
        order = np.empty(cloth.count, int); order[grid] = np.arange(cloth.count)
        sample = material_lift(np.column_stack((u.ravel(), v.ravel())), ny, nx).tocsc()
        self.sample = sample[:, order].tocsr()
        self.mask = (np.ones(cloth.count) if spec.mode == 'legacy' else
                     edge_mask(cloth.uv, cloth.spec.width_m, cloth.spec.height_m, spec.edge_exclusion_m, spec.edge_ramp_m))

    def reset(self):
        self.residual[:] = 0.

    def weights(self, coarse_error, covariance=None, visibility=None, observation_age=None, normals=None):
        """Per-vertex weight (gated mode) and a dict of counts, for diagnostics and tests."""
        s, n = self.spec, len(coarse_error)
        support = np.zeros(n)
        if visibility is not None:
            observed = np.asarray(visibility, int) == OBSERVED
            age = np.zeros(n) if observation_age is None else np.asarray(observation_age, float)
            age = np.where(np.isfinite(age) & (age >= 0), age, np.inf)
            support = np.where(observed, np.clip(1.-age/s.max_observation_age_sec, 0., 1.), 0.)
        if covariance is not None:
            variance = np.trace(np.asarray(covariance, float)[:, :3, :3], axis1=1, axis2=2)/3
            sigma = np.maximum(np.sqrt(np.maximum(variance, 0.))*s.spread_scale, s.sigma_floor_m)
        else:
            sigma = np.full(n, np.inf)  # no uncertainty: nothing is trusted
        confident = sigma <= s.max_estimate_sigma_m
        gain = s.twin_sigma_m**2/(s.twin_sigma_m**2+np.where(np.isfinite(sigma), sigma, 1e6)**2)
        e = coarse_error if normals is None else np.sum(coarse_error*normals, axis=1, keepdims=True)*normals
        r = np.linalg.norm(e, axis=1)/np.sqrt(s.twin_sigma_m**2+np.where(np.isfinite(sigma), sigma, 1e6)**2)
        robust = np.where(r > s.gate_sigmas, 0., np.minimum(1., s.huber_c/np.maximum(r, 1e-12)))
        w = support*confident*gain*robust
        return w, dict(vertices=n, observed=int(np.count_nonzero(support > 0)), confident=int(np.count_nonzero(confident)),
                       gross_errors=int(np.count_nonzero((r > s.gate_sigmas) & (support > 0) & confident)),
                       used=int(np.count_nonzero(w > 0)), mean_weight_used=float(w[w > 0].mean()) if np.any(w > 0) else 0.,
                       sigma_p50_m=float(np.median(sigma[np.isfinite(sigma)])) if np.isfinite(sigma).any() else None)

    def force(self, twin_q, twin_v, estimate_q, estimate_v=None, covariance=None, visibility=None, dt=1/15,
              observation_age=None, degraded=False):
        """Corrective force (N, world) and diagnostics, from one estimate and the twin state at
        the estimate's measurement time (all world frame). `dt`: time since the previous estimate."""
        if self.spec.mode == 'legacy':
            return self._legacy(twin_q, twin_v, estimate_q, estimate_v, covariance, visibility, dt)
        s = self.spec
        twin_at = self.sample @ twin_q
        coarse_error = np.asarray(estimate_q, float)-twin_at
        distance = np.linalg.norm(coarse_error, axis=1)
        leak = np.exp(-min(dt, .5)/s.integral_leak_sec)
        if degraded:
            self.residual *= leak
            return np.zeros((self.cloth.count, 3)), dict(
                skipped='degraded estimate', error_p50_m=float(np.percentile(distance, 50)),
                error_p95_m=float(np.percentile(distance, 95)), error_max_m=float(distance.max()), force_total_n=0.,
                residual_total_n=self._residual_total(), force_net_n=[0., 0., 0.], diverged=False, used=0)
        normals = grid_normals(twin_at, self.rows, self.columns) if s.normal_only else None
        w, counts = self.weights(coarse_error, covariance, visibility, observation_age, normals)
        e = coarse_error if normals is None else np.sum(coarse_error*normals, axis=1, keepdims=True)*normals
        self.residual *= leak
        self.residual += s.integral_per_s3*min(dt, .5)*w[:, None]*e
        norm = np.linalg.norm(self.residual, axis=1, keepdims=True)
        self.residual *= np.minimum(1., s.integral_limit_mps2/np.maximum(norm, 1e-12))
        acceleration = s.stiffness_per_s2*w[:, None]*e
        if estimate_v is not None:
            ev = np.asarray(estimate_v, float)-self.sample @ twin_v
            if normals is not None:
                ev = np.sum(ev*normals, axis=1, keepdims=True)*normals
            acceleration += s.damping_per_s*w[:, None]*ev
        acceleration = self.mask[:, None]*(self.lift @ (acceleration+self.residual))
        norm = np.linalg.norm(acceleration, axis=1, keepdims=True)
        acceleration *= np.minimum(1., s.accel_limit_mps2/np.maximum(norm, 1e-12))
        force = self.cloth.mass[:, None]*acceleration
        force[~self.cloth.free] = 0.
        used = w > 0
        # Re-place only on a gross disagreement where the estimate is trusted: an untrusted estimate is
        # no reason to move the whole twin onto it.
        diverged = bool(used.sum() >= 4 and np.percentile(distance[used], 95) > s.max_error_m)
        return force, dict(error_p50_m=float(np.percentile(distance, 50)), error_p95_m=float(np.percentile(distance, 95)),
                           error_max_m=float(distance.max()),
                           error_used_p50_m=float(np.percentile(distance[used], 50)) if used.any() else None,
                           force_total_n=float(np.linalg.norm(force, axis=1).sum()),
                           residual_total_n=self._residual_total(),
                           force_net_n=np.round(force.sum(axis=0), 4).tolist(), diverged=diverged, **counts)

    def _residual_total(self):
        learned = self.cloth.mass[:, None]*(self.mask[:, None]*(self.lift @ self.residual))
        return float(np.linalg.norm(learned[self.cloth.free], axis=1).sum())

    def _legacy(self, twin_q, twin_v, estimate_q, estimate_v, covariance, visibility, dt):
        spec = self.spec
        coarse_error = np.asarray(estimate_q, float)-self.sample @ twin_q
        weight = np.ones(len(coarse_error))
        if covariance is not None:
            variance = np.trace(np.asarray(covariance, float)[:, :3, :3], axis1=1, axis2=2)/3
            weight = spec.trusted_sigma_m**2/(spec.trusted_sigma_m**2+variance)
        if visibility is not None:
            weight = weight*VISIBILITY_WEIGHT[np.asarray(visibility, int)]
        self.residual *= np.exp(-min(dt, .5)/spec.integral_leak_sec)
        self.residual += spec.integral_per_s3*min(dt, .5)*weight[:, None]*coarse_error
        norm = np.linalg.norm(self.residual, axis=1, keepdims=True)
        self.residual *= np.minimum(1., spec.integral_limit_mps2/np.maximum(norm, 1e-12))
        acceleration = spec.stiffness_per_s2*weight[:, None]*coarse_error
        if estimate_v is not None:
            acceleration += spec.damping_per_s*weight[:, None]*(np.asarray(estimate_v, float)-self.sample @ twin_v)
        acceleration = self.lift @ (acceleration+self.residual)
        norm = np.linalg.norm(acceleration, axis=1, keepdims=True)
        acceleration *= np.minimum(1., spec.accel_limit_mps2/np.maximum(norm, 1e-12))
        force = self.cloth.mass[:, None]*acceleration
        force[~self.cloth.free] = 0.
        distance = np.linalg.norm(coarse_error, axis=1)
        learned = self.cloth.mass[:, None]*(self.lift @ self.residual)
        return force, dict(error_p50_m=float(np.percentile(distance, 50)), error_p95_m=float(np.percentile(distance, 95)),
                           error_max_m=float(distance.max()), force_total_n=float(np.linalg.norm(force, axis=1).sum()),
                           residual_total_n=float(np.linalg.norm(learned[self.cloth.free], axis=1).sum()),
                           force_net_n=np.round(force.sum(axis=0), 4).tolist(),
                           diverged=bool(np.percentile(distance, 95) > spec.max_error_m))
