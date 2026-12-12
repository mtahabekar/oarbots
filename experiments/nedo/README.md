# Offline NeDO benchmark

OARBots uses a cloth simulation to predict how a sheet held at four corners will sag near an obstacle. This benchmark drives each solver with the same corner positions and records the resulting mesh and physics frame times.

The December hardware review counted 130 episodes below the 9.5 cm clearance target across 16 Sheet A carries with the distance guard. The existing twin stayed above the target during 43 of those episodes. The benchmark measures numerical behavior on a synthetic sheet. The archived lab depth and grip data are needed to score forecasts on those carries. [Hardware review](../hardware/results/paper/hw2_timeline/REPORT.md)

## Run

Run the commands from the OARBots root with Python 3.11 or newer. Case generation, scoring and their tests use NumPy. Solver runs use Newton 1.8.0 and Warp. For CUDA NeDO, install a CUDA-enabled PyTorch build and the draft Newton-Neural integration at commit `64911417bcb9b3fcd5105087c52ba47da4ac3733`, including its bundled weights. Follow the upstream installation instructions in a separate Python environment from the ROS workspace. The benchmark imports the physics libraries only when running a solver. Use `--device cpu` for a smoke run. [Newton-Neural integration](https://github.com/newton-physics/newton-neural/pull/8)

```bash
python -m experiments.nedo.cases --case lower-right --output /tmp/oarbots-nedo/lower-right.npz
python -m experiments.nedo.benchmark run /tmp/oarbots-nedo/lower-right.npz /tmp/oarbots-nedo/vbd-10.npz --solver vbd --iterations 10
python -m experiments.nedo.benchmark run /tmp/oarbots-nedo/lower-right.npz /tmp/oarbots-nedo/nedo-10.npz --solver nedo --iterations 10
python -m experiments.nedo.benchmark run /tmp/oarbots-nedo/lower-right.npz /tmp/oarbots-nedo/vbd-40.npz --solver vbd --iterations 40
python -m experiments.nedo.benchmark compare /tmp/oarbots-nedo/lower-right.npz /tmp/oarbots-nedo/nedo-10.npz /tmp/oarbots-nedo/vbd-40.npz
python -m pytest -q experiments/nedo
```

The four cases are `hold`, `lift-blue`, `lower-right`, and `lateral-carry`. The default sheet is an 84 cm square with 28 cells along each side. `--cells 14` and `--cells 56` enable a mesh-size comparison. The scoring box defaults to 32 cm high. Use `--box-height-m` to configure a specific clearance test. The benchmark defaults to eight substeps per 60 Hz frame. Use distinct output names for each repetition, including any failed attempt. The output archive includes per-frame positions, frame times, and the estimated clearance. The adjacent JSON records settings, timing statistics and solver failure messages.

## Interpret the results

- Compare `vbd` and `nedo` at matched settings to isolate the learned optimizer. They use the same isotropic stiffness and damping coefficients from the upstream NeDO cloth example. Verify that a higher-budget reference converges by comparing it with another run at twice the iteration count before interpreting error against it. The 40-iteration command above is a starting point for that check. [Upstream cloth parameters](https://github.com/AnkaChan/newton-neural/blob/64911417bcb9b3fcd5105087c52ba47da4ac3733/newton_neural/examples/nedo_scene.py)
- Include `--solver style3d --iterations 6` as a comparison to OARBots' style of anisotropic cloth model. It uses a different material law and a standalone simulation loop.
- Clearance is the minimum signed distance to a box across sampled vertices, edge midpoints and triangle centers. The solvers run without contact. Comparisons stop before the first frame in either rollout with a sample inside or on the box. Use a contact-enabled model and lab measurements for physical obstacle-avoidance claims.
- Time the candidate on the same GPU as the reference. Run each configuration five times in varied order. The recorded per-frame physics times include synchronization and exclude startup and state readback. Use the median, p95, p99, and share of frames above 16.7 ms to compare runs. The production twin has additional camera, estimation and control work.

The comparison reports center height error, clearance error, and misses of the 9.5 cm threshold against the chosen numerical reference. `frame_ms[0]` represents the supplied starting state and is excluded from timing summaries. All saved distances are in metres unless the field name ends in `_mm`.
