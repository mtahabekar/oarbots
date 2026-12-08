# Hardware session 2: preparation (6 Dec 2026)

Changes made before the second block of hardware tests, the reasons for them, how each was tested, and what is left
for the lab. It follows the direction review of the same day ([fabric-direction-review-2026-12-06.md](fabric-direction-review-2026-12-06.md)).

The request, in short:
- calibrate the wrist F/T sensors and test the force claim, whether or not force goes into paper 1;
- remove the workspace limits;
- use the Dingo bases for part of the motion, following the lab's legacy controller;
- redesign the nudging (middle only, weaker, literature-based uncertainty weights, ignore low-confidence estimates);
- find the twin–estimate mismatch and give both the same grasp positions.

**The claim being tested is not a smaller shape error.** It is that the twin's mechanics are physically
meaningful (its predicted pull follows the measured pull) and that the material can be identified from force, so
the twin adapts to a different fabric.

## 0. Summary

| Item | State | Tested by |
| --- | --- | --- |
| F/T calibration (gates H5/H6) | Scripted end to end: pose set, calibration, apply, four validation modes. **Not run** (needs the arms). | Pose-set recovery in simulation (§1.3) |
| Force claim | Twin logs its own grip pull; `TWIN=force`, `FORCE=on` conditions exist. Active 8 Dec protocol uses normal carries (§2.5); carry-based fit/apply remains to be implemented. | Historical tool tests in §2.4; physical evaluation pending |
| Workspace limits | Removed from the bridges (±10 m). | Config loads; warm-up test reads the swept region from its new place |
| Moving bases | Implemented after the legacy velocity splitter; **off** (`base_mode: 'off'`) until the bench tests B1–B3. | 5 unit tests of the split, 1 guard test |
| Nudging | Redesigned (`mode: gated`); November runs replay as they ran (`legacy`). | 3 new unit tests; replay of all 48 closed-loop runs (§4.3) |
| Twin–estimate mismatch | Measured on 48 runs: corners agree, the body does not (§5). Twin and estimator now share one grip projection. | 4 unit tests of the projection; mismatch analysis |
| Estimator `degraded` flag | Was set on 100 % of hardware estimates (a latency rule). Fixed. | Estimator suite (30 passed) |
| Second sheet | `fabric_run.sh material bend/set/show/restore`: mass and bending into the cell, with backup; the force-identified stretch is tied to its sheet | Round trip on the cell (§8) |
| Readiness | `fabric_run.sh replay-check <run>`: the laptop's live nodes on a recorded run, offline, PASS/FAIL | November run live_010204 (§8) |

The lab procedure, step by step, is in [hardware2_procedure.md](hardware2_procedure.md).

**Nothing is committed yet.** The helpers deploy from `fork/jazzy-platform-hardening`. The code must be committed and
pushed, then `fabric_run.sh deploy-helpers` run, before any of it reaches the robots (§8).

## 1. Wrist F/T calibration (H5, H6)

### 1.1 Why

The calibration in use (`src/oarbot_launch/config/oarbot_{blue,silver}_ft.yaml`) comes from the Jazzy port. It uses
a tool mass of 1.19 kg. The cell later added about 0.95 kg to each wrist (the camera stack, its mount and its cables),
so about 9.3 N of tool weight is not compensated. With the tool held at a fixed orientation, the error is a constant
offset. As the wrist turns, its direction in the sensor frame changes with it.

### 1.2 What was built

- `scripts/hw/ft_poses.py`: calibration poses around the experiment's grasp pose. Only the wrist moves (joints 4 and 5
  by ±0.6 rad, joint 6 by ±90°, 27 poses), so the camera and cables hang as they do in the runs. Checked with the
  robot's own URDF (xacro, `base_link → j2n6s300_ft_measurement`, the same chain the calibration node uses):
  design-matrix condition 14, gravity spread 103° in the sensor frame. It also writes 8 held-out validation poses
  (±0.3 rad, ±45°). The poses are visited in a serpentine order, so joint 6 never jumps more than 90° between
  neighbours (the camera cable winds less). Files: `experiments/hardware/cell/ft_poses_{blue,silver}.csv` and
  `*_validate.csv`.
- `scripts/hw/ft_validate.py` (runs on the helper) has four checks, plus `record` for the capacity tests (P0):

  | Mode | What it does | Pass criterion |
  | --- | --- | --- |
  | `rest` | Held-out poses; compensated force at rest | median < 1 N, max < 2 N |
  | `load` | Known masses hung from the grip on timed cues | change within 5 % of m·g, direction within 5° |
  | `drift` | 10 min at rest | slope < 0.2 N/min, range < 1 N |
  | `motion` | p95 \|f\| while the arm moves, no sheet (gate H6) | reported only |
  | `record` | N seconds of compensated force while a person loads the grip (slip, margin, comfort) | peak, its time, p95, 10 Hz trace |

  The pass criteria are engineering targets, not inherited limits: 1 N is about the smallest cloth pull the force test
  must resolve (§2.2). The last line printed is `RESULT <json>`.
- `fabric_run.sh ft …` subcommands:

  | Command | What it does |
  | --- | --- |
  | `poses <robot>` | Writes the pose files |
  | `calibrate <robot>` | Restarts the robot's session with `setup_mode:=true` (Kinova position actions), runs `force_torque_calibration` through the poses, copies the result to `experiments/hardware/sessions/<date>_ft/` |
  | `apply <robot> <yaml>` | Writes `oarbot_<robot>_ft.yaml` with a provenance header |
  | `validate <robot> rest\|load\|drift\|motion\|record` | Runs the checks on the helper, saves the JSON. They read the **deployed** compensation (`force_torque_calibrated`) |
  | `session <robot> setup\|normal` | Restarts the session in setup mode (Kinova position actions: `calibrate`, `validate rest/motion`) or normally |

### 1.3 Test

`force_torque_calibration`'s own tests need `kinova_msgs`, which exists only on the helpers. The pose set was tested
offline instead: the measurements at the 27 poses were simulated with the package's own `design_matrix` for a 2.14 kg
tool (centre of mass moved, the old biases), with 0.25 N / 0.01 N·m of noise per sample, and solved with the package's
`solve_calibration`.

| Robot | Mass found (true 2.14 kg) | COM error | Held-out \|f\| median / max | Old calibration at the held-out poses |
| --- | --- | --- | --- | --- |
| Blue | 2.141 kg | < 1 mm | 0.024 / 0.028 N | 9.28 N |
| Silver | 2.139 kg | < 1 mm | 0.016 / 0.022 N | 9.28 N |

The simulation does not include cable drag or the sensor's temperature drift. On hardware, `validate rest` and `drift`
measure them.

### 1.4 Lab procedure (F1–F3)

| Step | Action |
| --- | --- |
| F1 | Sheet off. Camera, mount and cables fixed as in the runs. `fabric_run.sh ft calibrate blue`, then `ft apply blue <yaml>`; same for Silver. Blue's sensor is read on Silver's laptop (`fabric-ft-blue`), so Silver's session must be running. Commit, push, `deploy-helpers` (the checks read the deployed compensation). |
| F2 | `ft session <robot> setup`, `ft validate <robot> rest`, `ft session <robot> normal`; then `load` (0.2, 0.5, 1 kg) and `drift` (10 min). Silver's setup-mode checks first (its restart also restarts Blue's F/T node). Gate H5 passes when all three pass on both robots. |
| F3 | `ft validate <robot> motion`. Compare with the November motion level (§2.2: 5 N p50 unfiltered while moving). Gate H6 decides the filter (1 s mean below) and whether the force test uses holds only. |

Raw F/T and joint states are in every November bag. Once F1 is done, the November force data can be re-compensated
offline with the new calibration (`rokubi::compensate`: `to_measurement(raw) − m g_sensor − bias`). The pilot in §2.2
can then be repeated on correct absolute forces.

## 2. Testing the force claim

**Protocol update, 8 Dec 2026.** Normal full hand-following carries replace the pull staircase. The active sequence
is development carries with the shape-fitted twin, force comparison, optional correction, frozen-model validation
on fresh carries, then interleaved live force-on/off trials. Repeat on sheet B for material adaptation. The CBF uses
twin-calculated force and wrist F/T provides the independent physical reference. The implementation inventory and
6 Dec test results below describe the tools built at that time. Active operating instructions are in
[hardware2_procedure.md, F–H](hardware2_procedure.md#f-force-validation-during-normal-carries-p1p3).

### 2.1 What would show it

Three observable statements:
1. **Force prediction.** During fresh normal carries, the frozen twin predicts the load measured at each wrist.
   Report error in newtons, bias and peak underprediction over the observed load range, with quasi-static pauses
   and moving intervals scored separately using the independently measured sensor uncertainty.
2. **Control benefit.** With the frozen model's force constraint active, matched carries show reduced measured
   load exceedances. Record clearance, grip slip and constraint activity alongside load.
3. **Material adaptation.** On two real sheets, one common force limit adapts the permitted motion to the
   sheet-specific twin. Compare with a grasp-distance baseline, and evaluate each frozen model against both
   materials' held-out carries. The data must establish whether distinct material fits are identifiable.

The shape fit already shows the problem. The cell's `twin.yaml` notes the fitted stretch at ×0.034–×0.040 of nominal
at 8×6 and 16×10 with point grips, and at ×0.93–×1.13 at 12×8. Solver settings alone moved it by more than an order of
magnitude, so the shape-fitted stretch is a property of the solver, not of the fabric. Force-based identification of
cloth stiffness is the standard approach in graphics and textiles: tensile and bending measurements fitted to the
simulation model (Wang, O'Brien & Ramamoorthi 2011, *Data-driven elastic models for cloth*; Miguel et al. 2012,
*Data-driven estimation of cloth simulation models*; the KES-F fabric tests).

### 2.2 Pilot on the November data

`experiments/hardware/analysis/force_hw2.py` (`fabric_run.sh paper force`) compares the twin's pull on the robot
patches, logged in the CBF debug stream as `tension`, with the change of the measured wrist force since the bridge
armed. The change is used because gate H5 was open. It covers all 48 closed-loop runs, both robots. Results are in
`experiments/hardware/results/paper/hw2/force.json`.

| | Spearman (median over runs) | Measured change p50 | Twin pull p50 | Rest noise (σ, 3 axes) |
| --- | --- | --- | --- | --- |
| Unfiltered 100 Hz | 0.00 (IQR −0.04…0.04) | 5.4 N | 0.69 N | 0.26 N |
| 1 s moving mean | −0.03 (IQR −0.14…0.05) | 0.74 N | 0.69 N | |

Grip-pair extension, the physical cause of pull, was checked as a third variable:
- The measured force does not follow the extension either (ρ −0.2…+0.3, even in the E4 over-pull runs).
- The twin's pull does follow the twin's own extension (ρ 0.3–0.6).

**Conclusion.** The November carries never loaded the grips enough to test force. The cloth pull was under about 1 N.
While the arm moves, the 100 Hz sensor is dominated by motion vibration (about 5 N p50 unfiltered), and at rest its
noise is 0.26 N. The data neither supports nor contradicts the claim. A test must load the grips on purpose and
include quasi-static pauses within the normal carries: §2.5.

### 2.3 What was built

| Part | Where | What |
| --- | --- | --- |
| Grip-pull meter | `fabric_twin/cbf.py` `GripPull`; node | The twin's pull on each grip patch, as a world vector, from its full mesh (`capsule_cbf.ClothMechanics.resultant`, the same quantity as the CBF tension row). Logged on every control update in **every** mode as debug `grip_pull_n` (corners 0 Blue, 1 Silver, 2 right hand, 3 left hand). Before, it was only available inside the CBF. |
| Pull staircase | `fabric_twin/warmup.py` (`pull_m`, `pull_abort_n`); node | Both robot grips step **away** from the hands (default 0.5, 1, 1.5, 2, 3, 4 cm at 1 cm/s, 4 s holds), then back down the same steps (hysteresis), then return. The node subscribes to the wrist forces, records the pull at the start, logs `measured_pull_change_n`, and ends the staircase (straight back to the start) when the measured change exceeds `pull_abort_n` or a wrist force is older than 0.2 s. Without a fresh force at the start, the staircase does not run. |
| Run profile | `PROFILE=pull fabric_run.sh warmup-twin` | The warm-up session (CBF and guard off, deadman supervised) with only the staircase, on the cell's own material. `PULL_STEPS`, `PULL_ABORT_N` (default **8 N: placeholder**, above the 5.7 N 1 s-mean p95 the November carries put on the grips without slip; to be replaced by half the measured grip slip force, test guide §3.4). Start it with `fabric_run.sh warmup --nominal --wait 30` (MATERIAL is nominal on purpose; the bank result is not used). |
| Identification | `experiments/hardware/analysis/pull_identify.py` (`fabric_run.sh paper pull <run> [--replay]`) | Finds the holds (staircase frames, command < 3 mm/s for ≥ 1.5 s). First-order estimate: stretch scale = Σmp/Σp² from logged twin pull p and measured pull m, with R², leave-one-hold-out error and loading/unloading pairs. `--replay` (GPU) re-simulates the logged grips at stretch × s on a log grid, for the run's solver and a converged one (default `8x6,32x20`), and picks the s with the smallest hold RMS (plus a parabolic refinement). |
| Apply | `fabric_run.sh pull-apply <run> [solver]` | Writes `experiments/hardware/cell/stretch_force.yaml`, with the sheet it was identified on (`cell/material.txt`). Refuses when the best grid point is at the end of the grid. |
| Second sheet | `fabric_run.sh material bend <mass_g> <l_cm>…`, `material set <name> <mass_g> [G]`, `show`, `restore <backup>` | Peirce cantilever bending (ASTM D1388, as on 17 Nov: G = W (l/2)³, reproduces November's 1.39e-5 N·m); areal density into `twin.yaml` and `estimator.yaml`, bending into `twin.yaml`; backup in `sessions/<date>_material/`; `SHEET=` in every run's `condition.txt`. `set` moves the old sheet's `stretch_force.yaml` into the backup and `restore` puts it back; `go` refuses `TWIN=force` with a stretch identified on another sheet. `fit-apply` takes `FIT_RANGE="lo hi"` (log10 search bounds) for a sheet far from the current one. |
| New-run force check | `fabric_run.sh paper force --runs <run>…` | For runs recorded with the new code: absolute force and change since arming against `grip_pull_n`, over the commanded window and the quasi-static moments (command < 1 cm/s for ≥ 1 s); appends to `results/paper/hw2/force_new_runs.csv`. |
| Run conditions | `fabric_run.sh go` | `NUDGE=gated\|gated_k25\|legacy\|off` (§4.3). `TWIN=force`: the run's twin uses the force-identified stretch. `FORCE=on`: the CBF's model-tension rows at `FORCE_LIMIT_N` and the strain rows; it needs `TWIN=fitted` or `TWIN=force`, `CBF=on` and explicit `FORCE_LIMIT_N` (one common value or Blue/Silver pair, revised 8 Dec). Recorded in `condition.txt` (`FORCE`, `FORCE_LIMIT_N`, `PROFILE`). |

### 2.4 Tests

- `test_warmup.py`: the staircase labels, insets and path; abort from a hold; invalid settings refused (5 cases).
- `test_twin.py::test_grip_pull_meter_rises_when_the_robot_edge_is_pulled_taut`: on the real twin (GPU), pulling the
  robot edge 2 cm past the sheet's rest size raises the robot-grip pull by more than 3×; the pull points into the
  sheet and is mirror-symmetric between the robots.
- `test_warmup_control.py::test_pull_staircase_ends_on_the_measured_pull_and_on_a_stale_sensor`: the node's abort
  fires on +6 N against a 5 N limit and on a stale sensor, does not fire on +4 N, and refuses to start without a force.
- **End-to-end synthetic identification**, setup:
  - "true" sheet: stretch ×3 of the cell's, converged 32×20 solver; it gives the "measured" pull, plus 0.1 N noise;
  - live twin: the cell's stretch and 8×6 solver, logging `grip_pull_n` as the node does;
  - staircase: 0.5, 1, 2 cm.

  Results:

  | Method | Stretch scale found | Hold RMS |
  | --- | --- | --- |
  | First order | ×2.45 (R² 0.98) | |
  | Replay, 8×6 | ×3.0 (grid) | 1.21 N |
  | Replay, 32×20 | ×3.0 (grid) | 0.40 N |
  | Parabolic refinement on the coarse grid | ×2.84 | |

  The replay is the method to use. The first-order estimate is biased because, at 8×6, the pull is not linear in the
  stiffness. Run a second, finer `--scales` pass around the best grid point. Files:
  `/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/hw2prep/pull_synth/`.
- The `fabric_run.sh` changes were checked offline: the `pull-apply`, `TWIN=force FORCE=on` and `PROFILE=pull`
  snippets were run on scratch copies of the cell. The resulting `twin.yaml` files load through
  `fabric_twin.node.load_twin_config`, and the CBF settings load with `tension_limit` 12, `strain_enabled` true.

### 2.5 Active protocol (one material per block, revised 8 Dec)

| Step | What | Output |
| --- | --- | --- |
| P0 | Weigh the sheet, retain calibration and capacity checks, select the model-force limit from measured capacities. | sensor uncertainty, capacities and limit in log |
| P1 | Normal full carries with `TWIN=fitted CBF=on FORCE=off`, with ordinary load/unload movement and brief pauses. Verify both wrist and twin force traces on the first saved run. | development carries and synchronized force data |
| P2 | Compare the existing twin against wrist measurements. Correct the twin only if needed using development runs. Freeze the model, solver and force-processing rules with provenance. | frozen model and fit source runs |
| P3 | Fresh carries with the frozen model and force rows off. Score bias, error in newtons, peak underprediction and observed load range, per wrist, with shape error. Tuning uses a new development revision followed by new held-out runs. | held-out prediction result |
| P4 | Matched full carries with model-force constraints on/off, interleaved; three per condition as an initial target. Log constraint activity, measured load exceedances, clearance and slip. Compare original/corrected twins if a correction was made. | live controller comparison |
| P5 | Repeat on B with separate fit/held-out runs. Add a grasp-distance baseline on both sheets and use one common force limit where capacities permit it. Replay each frozen model against both sheets' held-out carries. | physical two-material comparison |

`paper force --runs` accepts the normal carries for a diagnostic report. `paper pull` and `pull-apply` still require
staircase data. Carry-based fitting/apply needs implementation if correction is required; the launcher now permits `TWIN=fitted FORCE=on` for the existing fit. A sheet-specific
`stretch_force.yaml` remains required for `TWIN=force`. `FORCE_LIMIT_N="5.5 11.1"` sets Blue/Silver limits
confirmed by the user on 8 Dec; hand-corner constraints use 5.5 N. See procedure F2 for that dependency. Any force correction must be consistent with the CBF's force
prediction and command sensitivities. Preserve independent F/T calibration and raw measurements.

`FORCE=on` currently switches both tension and strain rows. Isolating force requires independent selection with
strain held fixed. Ranking requires an explicit priority comparison. Interpret the existing switch as a combined
constraint-block comparison.

Support comes from accurate force prediction on held-out carries near the intended limit, measured control benefit
when the constraint activates, and material adaptation relative to the distance baseline. Report uncertainty from
C2, motion-induced wrist residuals, underprediction and shape error. A force correction fitted after a run supports
replay evaluation; live control results refer to the frozen model that generated the executed commands. Low-load
runs establish the observed range. Poor agreement, unresolved motion artifacts or insufficient load variation
limit the conclusions and must remain in the recorded results.

---

## 3. Workspace limits removed

`experiments/hardware/cell/bridge.yaml`: the per-robot boxes are gone; `common` keeps ±10 m, i.e. no restriction.
The walls blocked the CBF's correction at 21 of 29 contacts in the November runs. The two robots may touch each other
(user decision).

What still bounds motion:
- Kinova's own joint limits (joints 2, 3);
- the damped least-squares IK near singular poses;
- `max_speed_mps` 0.15;
- the deadman.

The swept region of 19 Nov is kept as a record (`swept_region`); nothing enforces it. The warm-up pose test now reads
it from there. The twin's `cbf.workspace_box` is not set on hardware, so the CBF has no walls either.

Risks to watch:
- the wrist camera cable (joint 6 reached 118° in the sweep);
- the arms passing close to each other's wrist cameras;
- singular poses (slow, not stopped).

## 4. Nudging redesign

### 4.1 What was wrong

The November nudger (`mode: legacy`, kept so the recorded runs replay as they ran):
- pushed every particle, including the edges;
- used the full 3-D error, including the in-plane component the depth cameras barely observe;
- used a stiffness of 25–40 s⁻² with an integral of up to 5 m/s²;
- weighted the estimate only by its ensemble spread, against a fixed 2 cm.

The edges are where the estimator is least informed: they are hidden by hands and grippers, carry the grip-offset
error, and lie half a coarse cell from the nearest interior vertex. The in-plane error shears the cloth. Together these
twisted the edges in the recordings.

### 4.2 Design (`fabric_twin/feedback.py`, `mode: gated`, the cell default)

This is observation nudging as in mesoscale data assimilation (Hoke & Anthes 1976; Stauffer & Seaman 1990). The
weight is a product of factors, each of which can switch an observation off, with an optimal-interpolation gain and a
background quality check (Lorenc & Hammon 1988):

    w_i = support_i · confident_i · gain_i · robust_i          (per estimator vertex)
    a_p = edge_mask_p · lift(w · (K e_n + D ė_n + integral))   (per twin particle)

| Factor | Rule | Setting |
| --- | --- | --- |
| support | Vertex OBSERVED by a camera; weight falls linearly with observation age; inferred or stale vertices get 0 | 0.5 s |
| confident | 0 if the estimate's σ (ensemble spread × `spread_scale`, floored at 5 mm) > `max_estimate_sigma_m`: **low-confidence estimates are ignored, not down-weighted** | 3 cm |
| gain | σ_t² / (σ_t² + σ_e²), the OI weight of an estimate against the twin as background | σ_t 3 cm (A7 depth RMS) |
| robust | Huber on r = \|e\| / √(σ_t²+σ_e²); 0 beyond 5σ (gross error) | c 2.5, gate 5 |
| normal only | Only the error along the twin's surface normal | on |
| edge mask | 0 within 12 cm of any edge (in material coordinates), cosine ramp to 1 over the next 6 cm | **no force on the outer 12 cm** |
| gains | Critically damped, about 1 s relaxation (stiffness 4 s⁻², damping 4 s⁻¹, integral 10 s⁻³ capped at 0.5 m/s², total cap 2 m/s² ≈ 0.2 g) | about 10× weaker than legacy |
| degraded | An analysis flagged degraded is skipped (the integral only leaks) | |
| divergence | Re-place the twin only when ≥ 4 vertices are used and their p95 error exceeds 0.25 m | |

A `twin.yaml` written before 6 Dec has no `mode` and loads as `legacy`. The cell and the `fabric_cell` package config
now carry the gated profile; the simulation configs were left as they were (they load as legacy).

Tests (`test_twin.py`):
- the edge band gets exactly zero force while the middle is still corrected;
- low-confidence, unobserved, degraded and gross-error estimates give zero force;
- only the normal component is used.

### 4.3 On / off replay on the November data

`experiments/hardware/analysis/nudge_hw2.py` (`fabric_run.sh paper nudge replay|report`) replays each closed-loop
run's commanded window four ways:
- **free**: nudging off;
- **legacy**: as it ran;
- **gated**: new;
- **gated_k25**: new gating, legacy gains.

Each starts from the live twin's recorded state, on the recorded grips and estimates, applied as the node applied them.
Each is scored against depth per region (edge band < 12 cm vs interior), on Silver's withheld wrist camera where it was
up, and on edge kinking (second difference along the boundary) and edge strain. Results are in
`experiments/hardware/results/paper/hw2/nudge.json` and `nudge_runs.csv`.

Four variants were replayed (`gated_k25` = the gated design at legacy strength: stiffness 25 s⁻², damping 10 s⁻¹,
cap 5 m/s²; it separates the effect of the gating from that of the gain). All 48 runs, 563 nudger updates per run
(median). Paired difference against **free** per run, median and IQR in mm; Wilcoxon signed-rank p; "better" =
runs where the variant's error is lower:

| Region / metric | legacy − free | gated − free | gated_k25 − free |
| --- | --- | --- | --- |
| Interior RMS | **−2.29** (−7.69…−1.44), 45/48, p 5e-13 | −0.18 (−1.03…−0.02), 36/48, p 0.001 | −0.51 (−1.80…−0.25), 42/48, p 2e-8 |
| Edge band RMS | −1.15 (−3.50…−0.60), 43/48, p 2e-9 | −0.12 (−0.69…0.01), 34/48, p 0.0008 | −0.23 (−0.99…0.01), 35/48, p 6e-5 |
| Silver's withheld camera, interior (21 runs) | −2.88, 19/21 | −0.11, 19/21 | −0.38, 20/21 |
| Silver's withheld camera, edge | −1.84, 19/21 | −0.12, 19/21 | −0.15, 19/21 |
| Edge kinking | −0.04 (ns, p 0.09) | −0.003 (ns) | −0.05, 31/48, p 0.009 |
| Edge strain p95 | **+0.0008, worse in 35/48, p 0.03** | 0 (ns) | 0 (ns) |
| Divergence re-places | 0 | 0 | 0 |

Absolute levels (median over runs): free interior 35.3 mm, edge 28.4 mm; legacy 29.5 / 26.1; gated 31.7 / 28.2;
gated_k25 31.1 / 28.1 (medians of run values, so they do not subtract to the paired medians). Gated weights: of the
64 estimator vertices, 62 observed, 63 confident, 59 used per update (median), no gross errors, never an update with
none used. As §5.1 found, the confidence factor rarely rejects anything on this data.

Reading:
- Every variant reduces the depth error, also on the withheld camera (an independent check, not used by the
  nudger). The gains are small against a 30 mm error: legacy 6–7 %, gated_k25 1.5 %, gated 0.5 %. Nudging cannot
  remove the body error of §5.1 (a 3.3 cm interior bias from the twin's model). That is a model problem, for the
  force identification (§2), not for a stronger nudger.
- Legacy buys its larger gain by stretching the edges: edge strain p95 rises in 35 of 48 runs. That is the
  "twisted edge" seen in November. It does not reduce kinking.
- The gated variants never add edge strain. gated_k25 also reduces edge kinking slightly (p 0.009), although it puts
  no force on the edge band: a better interior pulls the edges straighter.
- Gated at the reduced gain is safe but nearly inert. gated_k25 gets about three times its effect at no cost the
  replay can see.

Decision (pre-registered rule: not worse at the edges, better in the interior):
- legacy fails (edge strain);
- gated and gated_k25 both pass.

The cell keeps `gated` as its default, as requested (reduced force). The hardware nudging block (procedure G2)
compares off, gated and gated_k25 live. If gated_k25 is not worse than gated at the edges (kinking, strain) and
better in the interior, switch the cell's feedback gains to it (stiffness 25, damping 10, cap 5 in
`experiments/hardware/cell/twin.yaml` `feedback`).

## 5. Twin–estimate mismatch and grasp positions

### 5.1 Where the twin and the estimate disagree

`experiments/hardware/analysis/mismatch_hw2.py` (`fabric_run.sh paper mismatch`), 48 runs, every estimator analysis
against the twin at its measurement time, per region of the estimator's 8×8 mesh. Medians over runs:

| Region | Distance p50 | p95 | Twin − estimate height p50 | EnKF σ p50 | Observed | corr(σ, error) |
| --- | --- | --- | --- | --- | --- | --- |
| Corners (grips) | 0.25 mm | 6.2 mm | 0 | 7.1 mm | 100 % | 0.15 |
| Edge band | 5.4 cm | 15.1 cm | −0.5 cm | 1.6 cm | 94 % | 0.23 |
| Interior | 6.0 cm | 13.4 cm | **−3.3 cm** (estimate lower) | 1.4 cm | 99.7 % | 0.19 |

Hand corners: p50 1.3 mm, p95 1.0 cm. A hand beyond the sheet's reach occurred in a median of 0 % of analyses.

Findings:
1. **The grips are not the cause.** Twin and estimate are held at the same corners to within a millimetre. The
   disagreement is in the body of the sheet.
2. **The body mismatch is twin model error.**
   - The estimate sits 3.3 cm below the twin in the interior.
   - The 8×6 solver does not converge within a frame, and the stretch is an effective ×0.034 of nominal fitted to shape.
   - The twin's sheet is stiffer and flatter in the middle than the real one.
   - The nudger pulled hard on exactly this, and on the edges, where the error is mixed with curl and occlusion.
3. **The estimator's σ does not rank its own error** (correlation 0.15–0.23), and nearly every vertex is "observed".
   - With 3 cm as the confidence limit, almost every November estimate passes the confidence factor.
   - In the gated nudger, what limits the correction on this data is the edge mask, the normal projection and the
     weak gain.
   - An innovation-based calibration of σ (Desroziers et al. 2005: E[d dᵀ] = R + H B Hᵀ) would make the confidence
     factor bite. It is listed as open (§9), not done.
4. **`degraded` was true for 100 % of hardware analyses**, set by the estimator's rule "latency > 100 ms". Every
   hardware analysis took longer. Fixed (§6); the diagnostics still warn above 100 ms.
5. The estimator rarely published predictions: observation age 245 ms exceeds the 0.2 s limit. RViz timing between
   the two displays is a small effect.

### 5.2 One grip projection for both

When a measured hand is farther from a robot grip than the sheet allows, it is moved back into reach.
- **Before:** the twin did this its own way (hands moved along fixed pairs); the estimator did its own projection.
- **Now:** both call `human_hand_tracking.reach.project_into_reach` with the same spans, the same slack (0.002 m) and
  the same variances.

The projection is a covariance-weighted constraint projection, as in equality-constrained Kalman filtering (Simon &
Chia 2002; Simon 2010), solved by Gauss–Seidel sweeps like position-based dynamics distance constraints (Müller et al.
2007), with the variance as inverse mass:
- robot grips (TF, variance 0) never move;
- a hand moves in proportion to its filter variance (trace(cov)/3);
- a hand not seen for a while gets (2 cm)² and moves first.

The trustworthy positions (robots) are therefore kept, and twin and estimate get identical corners. The twin reports
the shift (`reach_shift_m`). Tests: `test_reach.py` (4).

## 6. Estimator change

`fabric_state_estimator/node.py`: `degraded` no longer includes `latency > 100 ms`. The other reasons are unchanged:
no visual factors, unobserved hand, large innovation, collapsed ensemble, strain violation. Without this fix, the gated
nudger would ignore every hardware estimate. The replays of §4.3 do not pass the recorded flag, for the same reason.

## 7. Moving bases (`base_mode: split`, **off** until B1–B3)

Follows the lab's legacy velocity splitter (rpiRobotics/Assistive-Robotics, `assistive_controllers/vel_splitter`,
C.-L. E. Lu). It is a weighted split, min w_arm\|v_arm\|² + w_base\|v_base\|² subject to v_arm + v_base = v, with
the legacy weight law w_r = log2(R − r) + 3 − log2(R) and inward motion left to the arm. This is macro–mini
manipulation: a slow, large-range carrier with a fast, small-range arm.

Cell-specific choices (`oarbot_runtime/base_split.py`):
- the Dingo-O takes only the horizontal share and holds its heading;
- vertical motion stays with the arm;
- r is the grip's horizontal distance from its grasp position (R = 0.20 m);
- the arm is commanded relative to the moving base (v_arm = v − v_base measured by odometry), so the grip keeps its
  world velocity while the base lags.

Wiring:

| Part | Where | What |
| --- | --- | --- |
| Bridge | `fabric_cbf_bridge.py` | Publishes `commands/fabric_cbf/base` (TwistStamped, base_link). Arming refuses without base pose or fresh odometry; it trips on stale odometry or base pose. Diagnostics carry `base_mode` and `base_share`. |
| Guard | `command_guard.py`, `guard.py` | In Fabric Follow the base takes the bridge's split instead of teleop. It still needs the tablet's base enable and the deadman. |
| Base pose | `base_pose_tf.py` (new node) | world → base_link = calibrated park pose ∘ odom(anchor)⁻¹ ∘ odom(t), the REP 105 arrangement with the overhead calibration as the map fix; `~/reanchor` service. |
| Static TF | calibration publisher | `dynamic_children` leaves the moving base_links out of the static TF. |
| Odometry | `oarbot_{blue,silver}_dingo_bridge.yaml` | Bridges `dingo/platform/odom/filtered` and `odom`. **The topic name must be verified on site.** |

Bench tests before enabling:

| Test | What | Pass |
| --- | --- | --- |
| B1 | Odometry arrives on the robot domain (`ros2 topic hz /oarbot_<r>/dingo/platform/odom/filtered`); `base_pose_tf` publishes; `fabric_run.sh bases` before and after a 30 cm manual drive matches odometry to within 1 cm | odometry drift < 1 cm / 30 cm |
| B2 | Wheels off the floor (or robot on blocks): `base_mode: split`, deadman held, follow a hand moved 30 cm sideways. The split shifts to the base past 20 cm; releasing the deadman stops both | base command appears only beyond R; zero on release |
| B3 | On the floor, no sheet, one robot: the same 30 cm move. Grip world error during the move compared with arm-only | grip error not worse than arm-only |

Risks:
- cables: Blue's F/T USB runs to Silver's laptop, so the robots may not separate far;
- the Dingo E-stop must be forwarded and tested;
- motor enable on each Dingo's HMI;
- odometry drift over a long run (re-anchor at the park pose).

If B1–B3 fail or the cables cannot be freed, keep `base_mode: 'off'`; nothing else depends on it.

Tests:
- `test_base_split.py` (5):
  - near the grasp the arm does nearly everything;
  - toward the radius the base takes over, never vertically or inward;
  - the base command is in the base frame, capped, and holds the heading;
  - an unarmed split does nothing;
  - the base's motion is seen at the grip.
- `test_guard.py`: in Fabric Follow the base moves only from the fabric bridge, and only with base enable.

## 8. Tests run (6 Dec)

| Suite | Result |
| --- | --- |
| `fabric_twin` (GPU) | 128 passed, 1 failed. The failure, `test_warmup_control.py::test_frame_loop_uses_only_the_requested_controller_and_stops_at_completion[False-ended]` (the fake node has no `guard`), is pre-existing: it fails the same way with the 6 Dec changes stashed. |
| `oarbot_runtime` | 38 passed |
| `human_hand_tracking` | 18 passed |
| `fabric_state_estimator` | 30 passed |
| `force_torque_calibration` | not collectable here (`kinova_msgs` only on the helpers); pose set tested offline (§1.3) |
| `fabric_run.sh` | `bash -n` OK; new snippets run offline (§2.4) |
| `pull-apply` and `TWIN=force` | On the synthetic pull run: writes `sheet: november`; the `go` cell block accepts it on the same sheet and refuses it once `material.txt` names another sheet |
| `material set` / `restore` | Round trip on the real cell: `set testB 300 2.5e-5` wrote the density and bending and moved `stretch_force.yaml` into the backup; `restore` gave back `twin.yaml` and `estimator.yaml` byte-identical (md5) and `stretch_force.yaml`; the test backup was deleted |
| Analyses | `paper force` (48 runs), `paper mismatch` (48), `paper nudge` (48), synthetic `paper pull --replay` |

### Readiness replay (`fabric_run.sh replay-check`)

The laptop's live nodes (current code and cell; estimator, twin with gated nudging, CBF, no commands) on the
recorded inputs of November run live_010204 (TF, joint states, calibrated wrist force, the three cameras'
observations and gloves), sim time, ROS domain 44 on localhost only, 150 s from 25 s into the run.

| Check | Result |
| --- | --- |
| Estimator publishes; degraded share < 50 % | PASS, 24 % (the rest: glove dropouts and large innovations) |
| Twin status; nudging active | PASS |
| Corners on used analyses: robots p95 < 2 mm, hands < 2.5 cm | PASS: robots 0.9 / 1.0 mm, hands 18.1 / 6.5 mm (66 analyses during glove dropouts skipped: hands p95 44 mm there) |
| Faulted analyses skipped by the nudger | PASS: 55 of 56 marked degraded |
| No faults except start-up and glove dropouts | PASS (a hand grip missing in 24 % of status rows: the November glove dropouts) |
| `grip_pull_n` on every control update | PASS, 1797 / 1797; robot-grip pull p50 0.95 N |
| Frame time p95 < 16.7 ms | PASS, **10.5 ms** with the GPU idle (18.9 ms in a first run with the nudging replay sharing the GPU; November live: 15.7 ms) |

Not tested: anything on the robots. That covers the F/T calibration itself, the staircase with real sensors, the base
split on hardware, the odometry topic name, and the deploy.

## 9. Placeholders and open items

| Item | Value | Replace with |
| --- | --- | --- |
| `PULL_ABORT_N` (legacy pull profile) | Blue 5.5 N, Silver 11.1 N, 7 Dec | per-sheet measured capacity; normal carries use the F–H procedure |
| `FORCE_LIMIT_N` | none (must be given) | smallest of arm margin, half slip force, person's comfortable pull |
| Gated nudging σ_t | 3 cm (A7 depth RMS) | innovation-based estimate (Desroziers et al. 2005) once the twin is force-identified |
| `max_estimate_sigma_m` | 3 cm | after σ calibration, the σ at which estimate error exceeds the twin's |
| Odometry topic | `dingo/platform/odom/filtered` | verify on site (B1) |
| `base_radius_m` | 0.20 m | B3 |

Open:
- an innovation-calibrated `spread_scale`, so the confidence factor discriminates;
- converged-solver timing for a live twin at the force-identified stiffness (a 32×20 solver does not run in real time
  at 28×28; the live twin uses the stretch identified at its own solver, `pull-apply … 8x6`);
- re-compensating the November F/T after F1.

### Deploy

1. Commit and push the branch (`jazzy-platform-hardening`).
2. `fabric_run.sh deploy-helpers`.
3. `fabric_run.sh check`.

Until then the robots run the November code. None of this has been committed.

## 10. Files

New:
- `scripts/hw/ft_poses.py`, `scripts/hw/ft_validate.py`
- `scripts/hw/replay_check.py`, `scripts/hw/replay_check.launch.py`
- `docs/hardware2_procedure.md` (the lab procedure)
- `experiments/hardware/cell/ft_poses_{blue,silver}{,_validate}.csv`
- `src/oarbot_runtime/oarbot_runtime/base_split.py`, `base_pose_tf.py`, `test/test_base_split.py`
- `src/human_hand_tracking/human_hand_tracking/reach.py`, `test/test_reach.py`
- `experiments/hardware/analysis/{force_hw2,pull_identify,nudge_hw2,mismatch_hw2}.py`

Changed:
- `fabric_twin`: `feedback.py`, `node.py`, `cbf.py`, `warmup.py`, configs, tests
- `fabric_state_estimator`: `node.py`, `config.py`
- `oarbot_runtime`: `fabric_cbf_bridge.py`, `cbf_bridge.py`, `command_guard.py`, `guard.py`, `setup.py`, `package.xml`,
  `test_guard.py`
- `fabric_cell` launch files, `fabric_sim_cell/nodes.py`, `scripts/hw/cell_bridge.launch.py`
- `oarbot_launch` Dingo bridge configs
- `experiments/hardware/cell/{bridge,twin,estimator}.yaml`
- `scripts/hw/fabric_run.sh` (`ft`, `pull-apply`, `material`, `replay-check`, `PROFILE`, `TWIN=force`, `FORCE`, `NUDGE`,
  `FIT_RANGE`), `scripts/hw/cell_check.py`

### References

- Desroziers, G., Berre, L., Chapnik, B., Poli, P. (2005). Diagnosis of observation, background and analysis-error statistics in observation space. *Q. J. R. Meteorol. Soc.* 131.
- Hoke, J. E., Anthes, R. A. (1976). The initialization of numerical models by a dynamic-initialization technique. *Mon. Weather Rev.* 104.
- Khatib, O. (1995). Inertial properties in robotic manipulation: an object-level framework. *Int. J. Robot. Res.* 14 (macro–mini).
- Lorenc, A. C., Hammon, O. (1988). Objective quality control of observations using Bayesian methods. *Q. J. R. Meteorol. Soc.* 114.
- Miguel, E., Bradley, D., Thomaszewski, B., Bickel, B., Matusik, W., Otaduy, M. A., Marschner, S. (2012). Data-driven estimation of cloth simulation models. *Comput. Graph. Forum* 31 (Eurographics).
- Müller, M., Heidelberger, B., Hennix, M., Ratcliff, J. (2007). Position based dynamics. *J. Vis. Commun. Image R.* 18.
- Simon, D., Chia, T. L. (2002). Kalman filtering with state equality constraints. *IEEE Trans. Aerosp. Electron. Syst.* 38.
- Simon, D. (2010). Kalman filtering with state constraints: a survey of linear and nonlinear algorithms. *IET Control Theory Appl.* 4.
- Stauffer, D. R., Seaman, N. L. (1990). Use of four-dimensional data assimilation in a limited-area mesoscale model. Part I. *Mon. Weather Rev.* 118.
- Wang, H., O'Brien, J. F., Ramamoorthi, R. (2011). Data-driven elastic models for cloth: modeling and measurement. *ACM Trans. Graph.* 30 (SIGGRAPH).
- Lu, C.-L. E. vel_splitter, rpiRobotics/Assistive-Robotics (lab repository).
