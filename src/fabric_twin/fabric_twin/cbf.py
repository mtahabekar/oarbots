"""The simulator's sensitivity CBF, run on the twin's state.

`capsule_cbf.SensitivityCbfController` is used unchanged. It filters the two follower (robot)
grip velocities so the predicted sheet keeps its clearance from the obstacle's enclosing
capsule and stays inside the tension and strain limits, given the leader (human) grip
velocities. The controller works in the twin frame; this wrapper converts to and from the world.
"""
from dataclasses import replace
from pathlib import Path
import numpy as np

from .vendor import use_capsule_cbf

use_capsule_cbf()
from capsule_cbf.capsule import Capsule  # noqa: E402
from capsule_cbf.cloth_model import ClothMechanics  # noqa: E402
from capsule_cbf.cloth_state import ClothState  # noqa: E402
from capsule_cbf.reduced_cloth import ReducedCloth  # noqa: E402
from capsule_cbf.sensitivity_cbf import SensitivityCbfController  # noqa: E402

SETTLE_S = 2.0  # s; see TwinCbf.settle
from capsule_cbf.settings import Settings, load_settings  # noqa: E402,F401


def default_settings_path():
    """This package's CBF settings (clearance rows only), from the source tree or the install."""
    source = Path(__file__).resolve().parents[1]/'config'/'cbf.json'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('fabric_twin'))/'config'/'cbf.json'


class GripPull:
    """The twin's own pull on each grip: the sum of the sheet's internal stretch and bending force on the grip patch
    (capsule_cbf ClothMechanics.resultant, the CBF's tension output), from the twin's full mesh, as a world vector.

    Logged on every control update in every mode (debug `grip_pull_n`, corners 0 Blue, 1 Silver, 2 right hand,
    3 left hand), so the twin's mechanics can be compared with the wrist sensors (force test). Copies the model's
    stiffness: rebuild after a material change.
    """

    def __init__(self, cloth):
        self.cloth = cloth
        self.mechanics = ClothMechanics.from_newton(cloth.model, 0, cloth.count)
        corner = np.asarray(cloth.patch_corners, int)
        self.patches = [np.asarray(cloth.patch, int)[corner == c] for c in range(4)]

    def twin(self, q_twin=None):
        q = self.cloth.state_twin()[0] if q_twin is None else np.asarray(q_twin, float)
        return np.array([self.mechanics.resultant(q, p) for p in self.patches])

    def world(self, q_twin=None):
        """(4, 3) world vectors, newtons in the twin's material (rounded to 1 mN)."""
        return np.round(self.cloth.vector_to_world(self.twin(q_twin)), 3)


class TwinCbf:
    def __init__(self, cloth, settings, period=4, max_speed=.1, margin=None):
        """`period`: twin frames per control update (the command is held in between).

        The controller is built for that control period with the same prediction model
        (horizon in seconds, output spacing, model step), as the simulator does for
        `--cbf-period`. `max_speed` caps the follower speed at what the arms can deliver.
        """
        cfg = settings
        stride = max(1, cfg.horizon_stride//period)
        if cfg.horizon_frames % period or (cfg.model_substeps*stride*period) % cfg.horizon_stride:
            raise ValueError(f'CBF period {period} does not divide the horizon ({cfg.horizon_frames} frames, stride {cfg.horizon_stride})')
        speed = min(cfg.max_speed, max_speed) if cfg.max_speed > 0 else max_speed
        self.settings = replace(cfg, horizon_stride=stride, horizon_frames=cfg.horizon_frames//period,
                                model_substeps=cfg.model_substeps*stride*period//cfg.horizon_stride, max_speed=speed,
                                margin=cfg.margin if margin is None else margin)
        self.cloth, self.period = cloth, period
        self.control_dt = period*cloth.spec.frame_dt
        center, half, _ = cloth.obstacle_twin
        # A detected obstacle brings its capsule fitted to its prism; otherwise the capsule around the configured box.
        self.capsule = (cloth.obstacle_capsule if getattr(cloth, 'obstacle_capsule', None) is not None
                        else Capsule(center, half, cfg.top_cap_mode, cfg.top_cap_radius_scale))
        self.rest_corners = cloth.targets.copy()
        self.build()

    def build(self):
        """(Re)build the reduced model and controller from the twin's current material.

        The reduced model copies stiffness from the Newton model, so this must run again after
        every material change. The formation reference and the last command are kept; the
        prediction-error history restarts, because it described the old model.
        """
        cloth, cfg = self.cloth, self.settings
        previous = getattr(self, 'controller', None)
        reduced = ReducedCloth(cloth.model, cloth.patch, cloth.patch_corners, cloth.patch_offsets, self.control_dt,
                               particle_start=0, particle_count=cloth.count, particle_radius=cloth.spec.particle_radius,
                               cells=cfg.prediction_grid_cells, substeps=cfg.model_substeps, stride=cfg.horizon_stride,
                               plant_substeps=cloth.spec.substeps*self.period, jacobian=cfg.model_jacobian)
        self.controller = SensitivityCbfController(self.capsule, reduced, self.rest_corners, cloth.spec.particle_radius,
                                                   cfg, self.control_dt)
        if previous is not None:
            self.controller.u_prev = previous.u_prev.copy()
        self.settle()

    def settle(self):
        """Hold off learning and the stretch rows while a newly placed sheet rings (after every build and
        re-placement). 2 s: the force transient lasted at most 1.2 s after the twin started (8 Dec 2026, 9 runs)."""
        self.controller.settle(int(np.ceil(SETTLE_S/self.control_dt)))

    def velocity_bounds(self, bounds):
        """World per-axis velocity bounds ((2, 3) lower, (2, 3) upper) in the controller's (twin) frame, (6,) each.
        Exact when the twin frame is the world frame turned by a multiple of 90 degrees about z (the cells so far: the
        sheet's edges along world axes); an axis that is not aligned with a world axis is left unbounded."""
        lo_w, hi_w = (np.asarray(b, float).reshape(2, 3) for b in bounds)
        A = self.cloth.A
        lo, hi = np.full((2, 3), -np.inf), np.full((2, 3), np.inf)
        for i in range(3):
            j = int(np.argmax(np.abs(A[i])))
            if abs(A[i, j]) < .99:
                continue
            if A[i, j] > 0:
                lo[:, i], hi[:, i] = lo_w[:, j], hi_w[:, j]
            else:
                lo[:, i], hi[:, i] = -hi_w[:, j], -lo_w[:, j]
        return lo.ravel(), hi.ravel()

    def update(self, leader_velocity, nominal=None, bounds=None):
        """Follower velocities (2, 3) in the world frame, and the controller's diagnostics.

        `leader_velocity` (2, 3): the human grip velocities, world. `nominal` (2, 3): an optional
        task command for the followers, world; the default follows the leaders and restores the
        initial follower-leader offsets. `bounds`: optional world per-axis velocity bounds ((2, 3) lower,
        (2, 3) upper), e.g. the arms' workspace walls (2026-11-25, re-run R7); the QP then plans inside them.
        """
        cloth = self.cloth
        self.controller.velocity_bounds = None if bounds is None else self.velocity_bounds(bounds)
        q, v = cloth.state_twin()
        leaders = cloth.vector_to_twin(leader_velocity)
        nominal = None if nominal is None else cloth.vector_to_twin(nominal)
        followers, debug = self.controller.update(ClothState(q, v), q[cloth.corner_particles], leaders, self.control_dt, nominal)
        followers = np.asarray(followers, float)
        speed = np.linalg.norm(followers, axis=1, keepdims=True)  # the controller bounds each axis; the arm limit is a norm
        followers = followers*np.minimum(1., self.settings.max_speed/np.maximum(speed, 1e-12))
        return cloth.vector_to_world(followers), debug

    def applied(self, followers_world, leader_velocity):
        """Tell the controller which follower velocities were actually sent (world, (2, 3)).

        A later layer (the stretch guard) may change the CBF's output. The controller's rate box,
        command smoothing and prediction scoring must continue from what was sent, not from
        what it proposed.
        """
        c = self.controller
        followers = self.cloth.vector_to_twin(np.asarray(followers_world, float).reshape(2, 3))
        c.u_prev = followers.copy()
        last = c.frame-1
        if last in c.history:
            c.history[last] = np.concatenate((followers.ravel(), self.cloth.vector_to_twin(leader_velocity).ravel()))

    def clearance(self):
        """Smallest signed distance (m) from the sheet to the capsule."""
        q, _ = self.cloth.state_twin()
        return float(self.capsule.distances(q, self.cloth.spec.particle_radius)[0].min())
