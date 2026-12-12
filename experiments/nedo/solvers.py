"""Offline Newton rollouts for the four-corner cloth benchmark."""

from hashlib import file_digest
from importlib.metadata import version
from time import perf_counter

import numpy as np

try:
    import warp as wp
except ImportError:
    wp = None


# Areal mass and Style3D coefficients from the Sheet B twin configuration.
# Use the draft NeDO cloth scene's isotropic coefficients for both VBD and NeDO.
# The Style3D coefficients are effective values calibrated for the OARBots twin.
AREAL_DENSITY_KG_M2 = 0.2041
STRETCH = (30000.0, 30000.0, 6000.0)
BENDING = 0.002588
AREA_STIFFNESS = 5000.0
TRIANGLE_DAMPING = 5e-5
EDGE_DAMPING = 1e-5
VBD_TRI_STIFFNESS = 10.0
VBD_AREA_STIFFNESS = 20.0
VBD_BENDING = 0.001


if wp is not None:
    @wp.kernel
    def _prescribe_pins(
        pin_indices: wp.array(dtype=wp.int32),
        corners: wp.array2d(dtype=wp.vec3),
        frame: int,
        fraction: float,
        frame_dt: float,
        positions: wp.array(dtype=wp.vec3),
        velocities: wp.array(dtype=wp.vec3),
    ):
        corner = wp.tid()
        vertex = pin_indices[corner]
        start = corners[frame - 1, corner]
        displacement = corners[frame, corner] - start
        positions[vertex] = start + fraction * displacement
        velocities[vertex] = displacement / frame_dt


def _cloth_model(newton, solver, rest_positions, triangles, pin_indices, device):
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z)
    mesh = dict(
        pos=wp.vec3(),
        rot=wp.quat_identity(),
        vel=wp.vec3(),
        vertices=rest_positions.tolist(),
        indices=triangles.ravel().tolist(),
        density=AREAL_DENSITY_KG_M2,
    )
    if solver == "style3d":
        from newton.solvers import style3d

        newton.solvers.SolverStyle3D.register_custom_attributes(builder)
        style3d.add_cloth_mesh(
            builder,
            **mesh,
            panel_verts=rest_positions[:, :2].tolist(),
            tri_aniso_ke=wp.vec3(*STRETCH),
            edge_aniso_ke=wp.vec3(BENDING, BENDING, BENDING),
            tri_ka=AREA_STIFFNESS,
            tri_kd=TRIANGLE_DAMPING,
            edge_kd=EDGE_DAMPING,
        )
    else:
        builder.add_cloth_mesh(
            scale=1.0,
            **mesh,
            tri_ke=VBD_TRI_STIFFNESS,
            tri_ka=VBD_AREA_STIFFNESS,
            edge_ke=VBD_BENDING,
            tri_kd=0.0,
            edge_kd=0.0,
        )

    for pin in pin_indices:
        builder.particle_flags[int(pin)] &= ~int(newton.ParticleFlags.ACTIVE)
    if solver != "style3d":
        builder.color()
    model = builder.finalize(device=device)
    model.set_gravity((0.0, 0.0, -9.81))
    return model


def _make_solver(newton, model, solver, iterations):
    if solver == "style3d":
        solver_type = newton.solvers.SolverStyle3D
        integrator = solver_type(
            model, config=solver_type.Config(iterations=iterations, linear_iterations=3)
        )
        integrator.collision = None
        return integrator
    if solver == "nedo":
        try:
            from newton_neural.nedo import SolverNeDO
        except ImportError as error:
            raise RuntimeError(
                "NeDO requires the newton-neural SolverNeDO draft from PR #8"
            ) from error
        return SolverNeDO(
            model,
            iterations=iterations,
            initialization="inertia-full",
            precision="fp32",
            compile=False,
            particle_enable_self_contact=False,
        )
    return newton.solvers.SolverVBD(
        model,
        iterations=iterations,
        particle_enable_tile_solve=False,
        particle_enable_self_contact=False,
    )


def rollout(case, solver, *, substeps=8, iterations=6, device="cuda:0", warmup_frames=1):
    """Return world positions and synchronized physics frame times.

    `case` is the NumPy fixture from `make_case`. The first frame is the
    common initial state and has zero compute time. Times include pin updates
    and device synchronization, and exclude setup and trajectory readback.
    """
    if solver not in ("vbd", "nedo", "style3d"):
        raise ValueError(f"Unknown solver: {solver}")
    if substeps < 1 or iterations < 1 or warmup_frames < 0:
        raise ValueError("Require positive substeps and iterations and nonnegative warmup frames")
    if wp is None:
        raise RuntimeError("The benchmark requires Warp and Newton 1.8.0")
    try:
        import newton
    except ImportError as error:
        raise RuntimeError("The benchmark requires Newton 1.8.0") from error

    times_ns = np.asarray(case["times_ns"])
    corners = np.asarray(case["corners"], dtype=np.float32)
    positions = np.asarray(case["positions"], dtype=np.float32)
    velocities = np.asarray(case["velocities"], dtype=np.float32)
    rest_positions = np.asarray(case["rest_positions"], dtype=np.float32)
    triangles = np.asarray(case["triangles"], dtype=np.int32)
    pin_indices = np.asarray(case["pin_indices"], dtype=np.int32)

    if times_ns.ndim != 1 or len(times_ns) < 2 or np.any(times_ns[1:] <= times_ns[:-1]):
        raise ValueError("Require at least two strictly increasing frame timestamps")
    intervals = np.diff(times_ns) * 1e-9
    if corners.shape != (len(times_ns), 4, 3):
        raise ValueError("Require four 3D corners per frame")
    if pin_indices.shape != (4,) or len(np.unique(pin_indices)) != 4:
        raise ValueError("Require four distinct pin indices")
    if np.any(pin_indices < 0) or np.any(pin_indices >= len(positions)):
        raise ValueError("Pin indices must refer to vertices in the initial state")
    if not np.allclose(positions[pin_indices], corners[0], rtol=0.0, atol=1e-6):
        raise ValueError("Initial pin positions must match the first corner sample")

    trajectory = np.empty((len(times_ns), len(positions), 3), dtype=np.float32)
    trajectory[0] = positions
    frame_ms = np.zeros(len(times_ns))

    with wp.ScopedDevice(device):
        active_device = wp.get_device(device)
        model = _cloth_model(newton, solver, rest_positions, triangles, pin_indices, active_device)
        integrator = _make_solver(newton, model, solver, iterations)
        corner_targets = wp.array(corners, dtype=wp.vec3, ndim=2, device=active_device)
        ids = wp.array(pin_indices, dtype=wp.int32, device=active_device)
        control = model.control()
        state, scratch = model.state(), model.state()

        def reset():
            # VBD resets particle positions to the model's flat rest geometry.
            # Apply the shared starting shape after resetting solver history.
            integrator.reset(state)
            for state_buffer in (state, scratch):
                state_buffer.particle_q.assign(positions)
                state_buffer.particle_qd.assign(velocities)
                state_buffer.clear_forces()
            wp.synchronize_device(active_device)

        def advance(frame, current, next_state):
            frame_dt = float(intervals[frame - 1])
            dt = frame_dt / substeps
            for substep in range(1, substeps + 1):
                pin_targets = [ids, corner_targets, frame, substep / substeps, frame_dt]
                current.clear_forces()
                wp.launch(
                    _prescribe_pins,
                    dim=4,
                    inputs=[*pin_targets, current.particle_q, current.particle_qd],
                    device=active_device,
                )
                integrator.step(current, next_state, control, None, dt)
                wp.launch(
                    _prescribe_pins,
                    dim=4,
                    inputs=[*pin_targets, next_state.particle_q, next_state.particle_qd],
                    device=active_device,
                )
                current, next_state = next_state, current
            return current, next_state

        reset()
        warmed_frames = min(warmup_frames, len(times_ns) - 1)
        for frame in range(1, warmed_frames + 1):
            state, scratch = advance(frame, state, scratch)
        if warmed_frames:
            reset()

        for frame in range(1, len(times_ns)):
            started = perf_counter()
            state, scratch = advance(frame, state, scratch)
            wp.synchronize_device(active_device)
            frame_ms[frame] = (perf_counter() - started) * 1000.0
            trajectory[frame] = state.particle_q.numpy()
            if not np.isfinite(trajectory[frame]).all():
                raise RuntimeError(f"{solver} produced nonfinite positions at frame {frame}")

    metadata = {
        "solver": solver,
        "physics_model": "style3d-anisotropic" if solver == "style3d" else "newton-vbd-isotropic",
        "contact_model": "disabled",
        "areal_density_kg_m2": AREAL_DENSITY_KG_M2,
        "stretch_stiffness": list(STRETCH) if solver == "style3d" else VBD_TRI_STIFFNESS,
        "area_stiffness": AREA_STIFFNESS if solver == "style3d" else VBD_AREA_STIFFNESS,
        "triangle_damping": TRIANGLE_DAMPING if solver == "style3d" else 0.0,
        "bending_stiffness": BENDING if solver == "style3d" else VBD_BENDING,
        "edge_damping": EDGE_DAMPING if solver == "style3d" else 0.0,
        "device": str(active_device),
        "newton_version": newton.__version__,
        "warp_version": wp.__version__,
        "substeps": substeps,
        "iterations": iterations,
        "warmup_frames": warmed_frames,
        "timing": "eager Warp dispatch, pin updates and sync, excluding trajectory readback",
    }
    if solver == "nedo":
        with integrator.particle_optimizer.checkpoint.open("rb") as checkpoint:
            checkpoint_sha256 = file_digest(checkpoint, "sha256").hexdigest()
        metadata.update(
            newton_neural_version=version("newton-neural"),
            checkpoint_sha256=checkpoint_sha256,
            precision="fp32",
            initialization="inertia-full",
            torch_compile=False,
        )
    return {"positions": trajectory, "frame_ms": frame_ms, "metadata": metadata}
